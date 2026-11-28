"""넘어짐 재현 테스트: 팔을 앞으로 뻗은 채 전진/제자리 회전/급정지/후진을 반복하며 최대 기울기를 기록.
   python teleop_tip_test.py [http://127.0.0.1:8899]
"""
import json
import sys
import threading
import time

sys.path.insert(0, __import__('os').path.dirname(__file__))
import sim_shim  # noqa: E402  (로그인 쿠키 처리)

BASE = (sys.argv[1] if len(sys.argv) > 1 else 'http://127.0.0.1:8899').rstrip('/')
sim_shim.URL = BASE


def state():
    return json.loads(sim_shim._open(BASE + '/state').read())


def hold(keys, secs):
    t0, mx = time.time(), 0.0
    while time.time() - t0 < secs:
        sim_shim._post('/key', keys)
        mx = max(mx, state()['stats'].get('tilt', 0.0))
        time.sleep(0.15)
    return mx


sim_shim._post('/reset', {'mode': 'start'})
time.sleep(2)
for sid, deg in ((2, -40), (3, -40)):  # 팔을 앞으로 내림 (무게중심이 앞으로)
    sim_shim.TTLServo.servoAngleCtrl(sid, deg, 1, 300)
time.sleep(3)
res = {}
for name, keys, secs in (('전진 shift 없음', ['w'], 2.5), ('급정지', [], 1.0), ('제자리 좌회전', ['a'], 3.0),
                         ('제자리 우회전', ['d'], 3.0), ('전진+좌회전', ['w', 'a'], 3.0), ('후진', ['s'], 2.0),
                         ('후진+우회전', ['s', 'd'], 3.0), ('급정지2', [], 1.0)):
    res[name] = hold(keys, secs)
for k, v in res.items():
    print(f'{k:12s} 최대 기울기 {v:5.1f}°')
s = state()
print('최종 기울기', s['stats'].get('tilt'), '위치', s['stats'].get('pos'))
sim_shim._post('/reset', {'mode': 'start'})
time.sleep(1.5)
print('리셋 후 기울기', state()['stats'].get('tilt'))
