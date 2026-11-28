"""teleop 서버 지연 측정 (로컬).
1) POST /key 왕복 시간
2) 키 입력 -> 시뮬 관절이 실제로 움직이기 시작할 때까지 (/state 의 servo_actual 변화)
3) MJPEG 프레임 지연 (캡처 시각 X-Capture-Time -> 수신 시각) 과 스트림 fps
   python teleop_latency.py [http://127.0.0.1:8899]
"""
import json
import statistics as st
import sys
import threading
import time
import urllib.error
import urllib.request

import http.cookiejar as _cj
import os as _os
import urllib.parse as _up
_JAR = _cj.CookieJar()
_OPENER = urllib.request.build_opener(urllib.request.HTTPCookieProcessor(_JAR))


def _login(base):
    """웹 UI 비밀번호 로그인 (JETANK_SIM_PASSWORD 또는 jetank_isaac/teleop_password.txt)."""
    pw = _os.environ.get('JETANK_SIM_PASSWORD')
    if not pw:
        f = _os.path.join(_os.path.dirname(_os.path.abspath(__file__)), 'teleop_password.txt')
        pw = open(f, encoding='utf-8').read().strip()
    _OPENER.open(urllib.request.Request(base + '/login', data=_up.urlencode({'password': pw}).encode()), timeout=5)


def _open(req, timeout=3):
    if isinstance(req, str):
        req = urllib.request.Request(req)
    try:
        return _OPENER.open(req, timeout=timeout)
    except urllib.error.HTTPError as e:
        if e.code != 401:
            raise
        base = req.full_url.split('/', 3)
        _login(base[0] + '//' + base[2])
        req = urllib.request.Request(req.full_url, data=req.data, headers=dict(req.header_items()), method=req.get_method())
        return _OPENER.open(req, timeout=timeout)

BASE = (sys.argv[1] if len(sys.argv) > 1 else 'http://127.0.0.1:8899').rstrip('/')


def post(path, obj):
    req = urllib.request.Request(BASE + path, data=json.dumps(obj).encode(), headers={'Content-Type': 'application/json'})
    return json.loads(_open(req, timeout=3).read())


def state():
    return json.loads(_open(BASE + '/state', timeout=3).read())


def stream_lat(name, secs=5.0):
    r = _open(f'{BASE}/stream/{name}.mjpg', timeout=5)
    lats, n, t0 = [], 0, time.time()
    while time.time() - t0 < secs:
        line = r.readline()
        if line.startswith(b'X-Capture-Time:'):
            tc = float(line.split(b':')[1])
            lats.append((time.time() - tc) * 1000)
        elif line.startswith(b'Content-Length:'):
            ln = int(line.split(b':')[1])
            r.readline()
            r.read(ln)
            n += 1
    return n / secs, lats


# 1) 왕복
rt = []
for _ in range(20):
    t0 = time.perf_counter()
    post('/key', [])
    rt.append((time.perf_counter() - t0) * 1000)
print(f'POST /key 왕복: 중앙값 {st.median(rt):.1f} ms, 최대 {max(rt):.1f} ms')

# 2) 키 -> 관절 움직임 (서보1 팔 회전, Q)
post('/home', {})
time.sleep(3)
base = state()['servo_actual']['1']
stop = threading.Event()


def hold():
    while not stop.is_set():
        post('/key', ['q'])
        time.sleep(0.2)


th = threading.Thread(target=hold, daemon=True)
t0 = time.perf_counter()
th.start()
moved = None
while time.perf_counter() - t0 < 3:
    a = state()['servo_actual']['1']
    if abs(a - base) > 0.5:
        moved = (time.perf_counter() - t0) * 1000
        break
    time.sleep(0.01)
time.sleep(1.0)
stop.set()
post('/key', [])
t1 = time.perf_counter()
s1 = state()['servo_actual']['1']
time.sleep(1.2)  # deadman 0.7 s 후 멈추는지
s2 = state()['servo_actual']['1']
print(f'키 Q -> 관절 0.5° 이상 움직임: {moved:.0f} ms' if moved else '관절이 움직이지 않음')
print(f'키 뗀 뒤 1.2 s 동안 추가 이동: {abs(s2 - s1):.1f}° (0 에 가까우면 정지 정상)')

# 3) 스트림
for nm in ('main', 'onboard'):
    fps, lats = stream_lat(nm)
    if lats:
        print(f'스트림 {nm}: {fps:.1f} fps, 프레임 지연 중앙값 {st.median(lats):.0f} ms (캡처->수신)')
post('/home', {})
print('state:', {k: v for k, v in state().items() if k in ('servo_actual', 'motor', 'stats')})
