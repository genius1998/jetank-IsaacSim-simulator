"""실제 JETANK 코드를 Isaac Sim 으로 돌리기 위한 호환 층.

노트북/스크립트에서 import 만 바꾸면 같은 코드가 시뮬레이터를 움직인다:
    # from SCSCtrl import TTLServo          (실물)
    # from jetbot import Robot              (실물)
    from sim_shim import TTLServo, Robot    (Isaac, jetank_isaac.py --scenario teleop 가 켜져 있어야 함)

    TTLServo.servoAngleCtrl(1, 30, 1, 150)  # ID1 팔 회전 30°
    robot = Robot(); robot.left_motor.value = 0.3; robot.right_motor.value = 0.3; robot.stop()
서버 주소는 환경변수 JETANK_SIM_URL (기본 http://127.0.0.1:8899).
speed 인자는 실물 SCServo 단위(대략 0~1000)라 deg/s 로 바꿔 쓴다: deg/s = speed * 0.32 (실측 보정 필요).
"""
import json
import os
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

URL = os.environ.get('JETANK_SIM_URL', 'http://127.0.0.1:8899').rstrip('/')
SPEED_TO_DEGS = 0.32


def _post(path, obj):
    req = urllib.request.Request(URL + path, data=json.dumps(obj).encode(), headers={'Content-Type': 'application/json'})
    return json.loads(_open(req, timeout=2).read())


class TTLServo:
    @staticmethod
    def servoAngleCtrl(servo_id, angle, direction=1, speed=150):
        """실물과 같은 시그니처. direction 은 각도 부호 (1 또는 -1)."""
        return _post('/servo', {'id': int(servo_id), 'deg': float(angle) * (1 if direction >= 0 else -1),
                                'speed': max(1.0, float(speed) * SPEED_TO_DEGS)})

    @staticmethod
    def servoStop(servo_id):
        st = json.loads(_open(URL + '/state', timeout=2).read())
        return _post('/servo', {'id': int(servo_id), 'deg': st['servo_actual'][str(servo_id)]})


class _Motor:
    def __init__(self, robot):
        self._robot, self._value = robot, 0.0

    @property
    def value(self):
        return self._value

    @value.setter
    def value(self, v):
        self._value = max(-1.0, min(1.0, float(v)))
        self._robot._send()


class Robot:
    """jetbot.Robot 과 같은 이름: left_motor/right_motor.value, set_motors, forward, backward, left, right, stop."""

    def __init__(self, *a, **k):
        self.left_motor, self.right_motor = _Motor(self), _Motor(self)

    def _send(self):
        _post('/motors', {'left': self.left_motor.value, 'right': self.right_motor.value})

    def set_motors(self, left, right):
        self.left_motor._value, self.right_motor._value = float(left), float(right)
        self._send()

    def forward(self, speed=1.0, duration=None):
        self.set_motors(speed, speed)

    def backward(self, speed=1.0):
        self.set_motors(-speed, -speed)

    def left(self, speed=1.0):
        self.set_motors(-speed, speed)

    def right(self, speed=1.0):
        self.set_motors(speed, -speed)

    def stop(self):
        _post('/stop', {})
        self.left_motor._value = self.right_motor._value = 0.0
