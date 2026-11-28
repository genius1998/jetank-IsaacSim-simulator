"""Isaac Sim JETANK 웹 조종 서버 (실제 JETANK jetank_control.py 와 같은 조작 방식).

- 페이지가 눌린 키 목록을 200 ms 마다 POST /key 로 보낸다. 0.7 s 동안 POST 가 없으면 정지(deadman).
- 20 Hz 컨트롤러: 키를 누르고 있는 동안 서보 목표각을 속도(deg/s)만큼 움직이고, 바퀴는 left=f+t, right=f-t.
- 서보 ID: 1 팔 회전(-80..80, 48°/s), 2 어깨(-45..45, 24), 3 팔꿈치(-45..45, 24), 4 그리퍼(-90 닫힘..0 열림, 40),
  5 카메라 틸트(-45..25, 24). HOME = 모두 0°.
- 키: W/S/A/D·방향키 주행, Q/E 서보1, R/F 서보2, T/G 서보3, Y/H 서보5, Z/X 그리퍼 닫기/열기,
  Shift 미세(x0.25), P HOME, Space STOP.
- 실제 로봇 코드 호환: POST /servo {id, deg, speed}, POST /motors {left, right} (sim_shim.py 가 사용).
- 스트림: GET /stream/main.mjpg, /stream/onboard.mjpg  상태: GET /state
기본은 127.0.0.1 에만 바인드 (외부 노출 안 함).
"""
import hmac
import json
import math
import secrets
import urllib.parse
import os
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

HERE = os.path.dirname(os.path.abspath(__file__))

SERVOS = {  # id: (이름, 최소, 최대, 키 + 방향, 키 - 방향, deg/s)
    1: ('팔 회전', -80.0, 80.0, 'q', 'e', 48.0),
    2: ('어깨', -45.0, 45.0, 'r', 'f', 24.0),
    3: ('팔꿈치', -45.0, 45.0, 't', 'g', 24.0),
    4: ('그리퍼', -90.0, 0.0, 'x', 'z', 40.0),  # z 닫기(-), x 열기(+)
    5: ('카메라 틸트', -45.0, 25.0, 'y', 'h', 24.0),
}
DRIVE_MAX, FINE, DEADZONE, DEADMAN_S = 0.35, 0.25, 0.06, 0.7
KEY_TURN, HOME_SPEED = 0.6, 5.0  # jetank_control.py 와 같음 (A/D 회전 세기, HOME 이동 5°/s)


class Controller:
    def __init__(self):
        self.lock = threading.Lock()
        self.keys, self.last_key_t = set(), 0.0
        self.goal = {i: 0.0 for i in SERVOS}      # 목표각 (deg)
        self.cmd = {i: 0.0 for i in SERVOS}       # 지금 보내는 각 (속도 제한 적용)
        self.speed = {i: SERVOS[i][5] for i in SERVOS}
        self.motor = [0.0, 0.0]                   # left, right (-1..1)
        self.shim_motor, self.shim_t = None, 0.0  # /motors (실제 Robot API) 로 받은 값
        self.actual = {i: 0.0 for i in SERVOS}
        self.stats = {}
        self.homing = False
        self.reset_req = None

    # ---- 입력
    def set_keys(self, keys):
        with self.lock:
            self.keys = {k.lower() for k in keys}
            self.last_key_t = time.time()
            if 'p' in self.keys:
                self.home()
            if ' ' in self.keys or 'space' in self.keys:
                self.stop()

    def home(self):  # 실물처럼 5°/s 로 천천히, 수동 입력이 들어오면 취소
        self.homing = True
        for i in SERVOS:
            self.goal[i] = 0.0
            self.speed[i] = HOME_SPEED

    def stop(self):
        self.keys = set()
        self.motor = [0.0, 0.0]
        self.shim_motor = None
        for i in SERVOS:
            self.goal[i] = self.cmd[i]

    def reset(self, mode):
        with self.lock:
            self.reset_req = 'here' if mode == 'here' else 'start'
            self.keys, self.motor, self.shim_motor, self.homing = set(), [0.0, 0.0], None, False
            for i in SERVOS:
                self.goal[i] = self.cmd[i] = 0.0
                self.speed[i] = SERVOS[i][5]

    def servo(self, sid, deg, speed=None):
        with self.lock:
            lo, hi = SERVOS[sid][1], SERVOS[sid][2]
            self.goal[sid] = max(lo, min(hi, float(deg)))
            self.speed[sid] = float(speed) if speed else SERVOS[sid][5]

    def motors(self, left, right):
        with self.lock:
            self.shim_motor = (max(-1.0, min(1.0, float(left))), max(-1.0, min(1.0, float(right))))

    # ---- 20 Hz 갱신
    def step(self, dt):
        with self.lock:
            now = time.time()
            keys = self.keys if now - self.last_key_t < DEADMAN_S else set()
            fine = FINE if 'shift' in keys else 1.0
            for i, (_, lo, hi, kp, km, rate) in SERVOS.items():
                d = (kp in keys) - (km in keys)
                if d and self.homing:  # 수동 입력이 HOME 을 취소
                    self.homing = False
                    for j in SERVOS:
                        self.goal[j], self.speed[j] = self.cmd[j], SERVOS[j][5]
                if d:
                    self.goal[i] = max(lo, min(hi, self.cmd[i] + d * rate * fine * max(dt, 0.05)))
                    self.speed[i] = rate * fine
                diff = self.goal[i] - self.cmd[i]
                mx = self.speed[i] * dt
                self.cmd[i] += max(-mx, min(mx, diff))
            f = (('w' in keys or 'arrowup' in keys) - ('s' in keys or 'arrowdown' in keys))
            t = (('d' in keys or 'arrowright' in keys) - ('a' in keys or 'arrowleft' in keys)) * KEY_TURN
            if f or t:
                left, right = f + t, f - t
                m = max(abs(left), abs(right), 1.0)
                left, right = [v / m * DRIVE_MAX * fine for v in (left, right)]
                left, right = [0.0 if abs(v) < DEADZONE * fine else v for v in (left, right)]
                self.motor = [left, right]
                self.shim_motor = None
            elif self.shim_motor is not None:
                self.motor = list(self.shim_motor)
            else:
                self.motor = [0.0, 0.0]
            return dict(self.cmd), tuple(self.motor)

    def state(self):
        with self.lock:
            return {'servo_cmd': {i: round(v, 1) for i, v in self.cmd.items()},
                    'servo_goal': {i: round(v, 1) for i, v in self.goal.items()},
                    'servo_actual': {i: round(v, 1) for i, v in self.actual.items()},
                    'motor': [round(v, 3) for v in self.motor], 'keys': sorted(self.keys),
                    'deadman': time.time() - self.last_key_t >= DEADMAN_S, 'stats': self.stats,
                    'servos': {i: {'name': s[0], 'min': s[1], 'max': s[2]} for i, s in SERVOS.items()}}


class Frames:
    def __init__(self):
        self.cond = threading.Condition()
        self.jpg = {'main': None, 'onboard': None}
        self.t = {'main': 0.0, 'onboard': 0.0}
        self.seq = {'main': 0, 'onboard': 0}
        self.raw = {}  # 원본 BGR (데이터 수집·추론용)

    def push(self, name, jpg, t_capture):
        with self.cond:
            self.jpg[name], self.t[name] = jpg, t_capture
            self.seq[name] += 1
            self.cond.notify_all()


LOGIN_PAGE = """<!DOCTYPE html><html lang="ko"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1"><title>JETANK 조종 로그인</title>
<style>body{margin:0;min-height:100vh;display:grid;place-items:center;background:#111315;color:#ebe9e4;
font:16px system-ui,"Malgun Gothic",sans-serif}form{background:#1b1e21;padding:28px;border-radius:10px;width:min(92vw,360px)}
h1{font-size:20px;margin:0 0 16px}input,button{width:100%;font:inherit;padding:12px;border-radius:8px;border:1px solid #2b2f33;
box-sizing:border-box}input{background:#111315;color:inherit;margin-bottom:12px}button{background:#2f6fdb;color:#fff;border:0}
p{color:#e0726a;min-height:1.2em;margin:10px 0 0;font-size:14px}</style></head><body>
<form method="post" action="/login"><h1>JETANK 조종 · Isaac Sim</h1>
<input type="password" name="password" placeholder="비밀번호" autocomplete="current-password" autofocus required>
<button type="submit">로그인</button><p>%MSG%</p></form></body></html>"""


class Auth:
    """비밀번호 로그인 + HttpOnly 세션 쿠키 + 로그인 시도 제한."""
    COOKIE = 'jt_session'

    def __init__(self, path=os.path.join(HERE, 'teleop_password.txt')):
        if os.path.isfile(path):
            self.password = open(path, encoding='utf-8').read().strip()
        else:
            self.password = secrets.token_urlsafe(18)  # 24자
            with open(path, 'w', encoding='utf-8') as f:
                f.write(self.password + '\n')
        self.sessions, self.fails, self.lock = {}, {}, threading.Lock()
        self.global_fails = []

    def check_cookie(self, header):
        if not header:
            return False
        for part in header.split(';'):
            k, _, v = part.strip().partition('=')
            if k == self.COOKIE:
                with self.lock:
                    exp = self.sessions.get(v)
                    return bool(exp and exp > time.time())
        return False

    def try_login(self, ip, pw):
        now = time.time()
        with self.lock:
            self.global_fails = [t for t in self.global_fails if now - t < 600]
            f = [t for t in self.fails.get(ip, []) if now - t < 300]
            if len(f) >= 5 or len(self.global_fails) >= 30:
                return None, '시도가 너무 많습니다. 몇 분 뒤 다시 하세요.'
            if pw and hmac.compare_digest(pw.encode(), self.password.encode()):
                tok = secrets.token_urlsafe(32)
                self.sessions[tok] = now + 12 * 3600
                self.fails.pop(ip, None)
                return tok, ''
            f.append(now)
            self.fails[ip] = f
            self.global_fails.append(now)
            return None, '비밀번호가 맞지 않습니다.'


def make_handler(ctl, frames, auth, routes):
    page_path = os.path.join(HERE, 'teleop_page.html')

    class H(BaseHTTPRequestHandler):
        protocol_version = 'HTTP/1.1'

        def log_message(self, *a):
            pass

        def _json(self, obj, code=200):
            b = json.dumps(obj, ensure_ascii=False).encode()
            self.send_response(code)
            self.send_header('Content-Type', 'application/json; charset=utf-8')
            self.send_header('Content-Length', str(len(b)))
            self.send_header('Cache-Control', 'no-store')
            self.end_headers()
            self.wfile.write(b)

        def _send_bytes(self, ctype, data, filename=None):
            self.send_response(200)
            self.send_header('Content-Type', ctype)
            self.send_header('Content-Length', str(len(data)))
            self.send_header('Cache-Control', 'no-store')
            if filename:
                self.send_header('Content-Disposition', f'attachment; filename="{filename}"')
            self.end_headers()
            self.wfile.write(data)

        def _body(self):
            n = int(self.headers.get('Content-Length') or 0)
            if n > 65536:  # 비정상적으로 큰 본문은 읽지 않고 연결을 닫는다
                self.close_connection = True
                return None
            raw = self.rfile.read(n) if n else b''
            try:
                return json.loads(raw or b'null')
            except ValueError:
                return None

        def _authed(self):
            return auth.check_cookie(self.headers.get('Cookie'))

        def _deny(self):
            if self.command == 'GET' and self.path in ('/', '/index.html'):
                self.send_response(303)
                self.send_header('Location', '/login')
                self.send_header('Content-Length', '0')
                self.end_headers()
            else:
                self._json({'error': 'login required'}, 401)

        def _login_page(self, msg='', code=200):
            b = LOGIN_PAGE.replace('%MSG%', msg).encode()
            self.send_response(code)
            self.send_header('Content-Type', 'text/html; charset=utf-8')
            self.send_header('Content-Length', str(len(b)))
            self.send_header('Cache-Control', 'no-store')
            self.end_headers()
            self.wfile.write(b)

        def do_GET(self):
            if self.path.startswith('/login'):
                return self._login_page()
            if not self._authed():
                return self._deny()
            if self.path in ('/', '/index.html'):
                page = open(page_path, 'rb').read()
                self.send_response(200)
                self.send_header('Content-Type', 'text/html; charset=utf-8')
                self.send_header('Content-Length', str(len(page)))
                self.end_headers()
                self.wfile.write(page)
            elif self.path.startswith('/state'):
                self._json(ctl.state())
            elif self.path.startswith('/stream/'):
                name = 'onboard' if 'onboard' in self.path else 'main'
                self.protocol_version = 'HTTP/1.0'
                self.send_response(200)
                self.send_header('Content-Type', 'multipart/x-mixed-replace; boundary=frame')
                self.send_header('Cache-Control', 'no-store')
                self.end_headers()
                last = -1
                try:
                    while True:
                        with frames.cond:
                            frames.cond.wait_for(lambda: frames.seq[name] != last and frames.jpg[name] is not None, 2.0)
                            jpg, tc, last = frames.jpg[name], frames.t[name], frames.seq[name]
                        if jpg is None:
                            continue
                        self.wfile.write(b'--frame\r\nContent-Type: image/jpeg\r\nX-Capture-Time: %.4f\r\n'
                                         b'Content-Length: %d\r\n\r\n' % (tc, len(jpg)) + jpg + b'\r\n')
                except (BrokenPipeError, ConnectionResetError, ConnectionAbortedError, OSError):
                    return
            else:
                for r in routes:
                    if r.get(self):
                        return
                self.send_error(404)

        def do_POST(self):
            if self.path.startswith('/models/upload'):  # 큰 본문: 스트리밍으로 받음
                if not self._authed():
                    self.close_connection = True
                    return self._deny()
                for r in routes:
                    if hasattr(r, 'upload'):
                        return r.upload(self)
            if self.path == '/login':
                n = min(int(self.headers.get('Content-Length') or 0), 4096)
                form = urllib.parse.parse_qs(self.rfile.read(n).decode('utf-8', 'replace'))
                ip = self.headers.get('CF-Connecting-IP') or self.client_address[0]
                tok, msg = auth.try_login(ip, (form.get('password') or [''])[0])
                if not tok:
                    return self._login_page(msg, 401)
                https = self.headers.get('X-Forwarded-Proto') == 'https' or 'CF-Connecting-IP' in self.headers
                self.send_response(303)
                self.send_header('Set-Cookie', f'{auth.COOKIE}={tok}; Path=/; HttpOnly; SameSite=Strict; Max-Age=43200'
                                 + ('; Secure' if https else ''))
                self.send_header('Location', '/')
                self.send_header('Content-Length', '0')
                self.end_headers()
                return
            b = self._body()  # 거부하더라도 본문은 먼저 읽어야 keep-alive 연결이 꼬이지 않음
            if not self._authed():
                return self._deny()
            if self.path == '/key':
                ctl.set_keys(b if isinstance(b, list) else (b or {}).get('keys', []))
                self._json({'ok': True, 't': time.time()})
            elif self.path == '/servo' and isinstance(b, dict):
                ctl.servo(int(b['id']), b['deg'], b.get('speed'))
                self._json({'ok': True})
            elif self.path == '/motors' and isinstance(b, dict):
                ctl.motors(b.get('left', 0), b.get('right', 0))
                self._json({'ok': True})
            elif self.path == '/home':
                with ctl.lock:
                    ctl.home()
                self._json({'ok': True})
            elif self.path == '/reset':
                ctl.reset((b or {}).get('mode', 'start') if isinstance(b, dict) else 'start')
                self._json({'ok': True})
            elif self.path == '/stop':
                with ctl.lock:
                    ctl.stop()
                self._json({'ok': True})
            else:
                for r in routes:
                    if r.post(self, b):
                        return
                self.send_error(404)
    return H


class TeleopServer:
    def __init__(self, host='127.0.0.1', port=8899):
        self.ctl, self.frames, self.auth = Controller(), Frames(), Auth()
        self.routes = []  # 확장 기능 (teleop_data 등): get(h) / post(h, body) 가 True 면 처리됨
        self.httpd = ThreadingHTTPServer((host, port), make_handler(self.ctl, self.frames, self.auth, self.routes))
        self.httpd.daemon_threads = True
        self.addr = f'http://{host}:{port}/'

    def start(self):
        threading.Thread(target=self.httpd.serve_forever, daemon=True).start()
        print('[teleop] web UI', self.addr, flush=True)
        return self


# 서보 각(deg) -> 시뮬 관절(rad). 부호/영점은 실제 로봇과 맞춰 보정 필요하면 여기만 고치면 됨.
def servo_to_joints(cmd, grip_open):
    r = math.radians
    # 시뮬 URDF FK 로 확인한 방향: arm_yaw + = 로봇 왼쪽(위에서 반시계), shoulder/elbow/camera_tilt + = 아래쪽.
    # 실물 규칙(+ = 위로, ID1 + = 반시계 추정)에 맞추려고 ID2/3/5 부호를 뒤집음. 영점은 모두 0° = 시뮬 0 rad (추정).
    return {'arm_yaw_joint': SIGN[1] * r(cmd[1]), 'arm_shoulder_joint': SIGN[2] * r(cmd[2]),
            'arm_elbow_joint': SIGN[3] * r(cmd[3]),
            'grip': (cmd[4] + 90.0) / 90.0 * grip_open,  # -90 닫힘 -> 0, 0 열림 -> grip_open
            'camera_tilt_joint': SIGN[5] * r(cmd[5])}


SIGN = {1: 1.0, 2: -1.0, 3: -1.0, 5: -1.0}
