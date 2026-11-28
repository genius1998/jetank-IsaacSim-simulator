"""학습·추론 파이프라인 점검 (테스트용 소량 데이터를 만들고, 짧게 학습하고, 추론을 켜 본 뒤 테스트 데이터·모델을 지운다).
   python teleop_learn_test.py
"""
import json
import os
import random
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from sim_shim import _open, _post  # noqa: E402

B = 'http://127.0.0.1:8899'
made = {'road': [], 'blocked': [], 'free': []}
for i in range(24):
    r = _post('/dataset/capture', {'kind': 'road', 'x': random.uniform(-1, 1), 'y': random.uniform(-1, 1)})
    made['road'].append(r['name'])
    time.sleep(0.05)
for k in ('blocked', 'free'):
    for i in range(8):
        made[k].append(_post('/dataset/capture', {'kind': k})['name'])
        time.sleep(0.05)
print('captured', {k: len(v) for k, v in made.items()})


def train(kind):
    print('start', kind, _post('/train/start', {'kind': kind, 'epochs': 2}))
    t0 = time.time()
    while time.time() - t0 < 900:
        s = json.loads(_open(B + '/train/status').read())
        if not s['running'] and s.get('state') in ('done', 'error', 'stopped'):
            break
        time.sleep(2)
    print(kind, s.get('state'), s.get('device'), s.get('msg'), s.get('history'), f'{time.time() - t0:.0f}s')
    return s


sr = train('road')
sc = train('collision')
print('models', json.loads(_open(B + '/train/status').read())['models'])
print(_post('/infer/load', {'kind': 'road', 'name': 'best_steering_model_xy.pth'}))
print(_post('/infer/load', {'kind': 'collision', 'name': 'best_model.pth'}))
print(_post('/infer/start', {'mode': 'both'}))
time.sleep(2)
print('infer state', json.loads(_open(B + '/infer/state').read()))
print(_post('/infer/stop', {}))
_post('/reset', {'mode': 'start'})
for k, v in made.items():
    for n in v:
        _post('/dataset/delete', {'kind': k, 'name': n})
print('cleaned', json.loads(_open(B + '/dataset/list?kind=road').read())['counts'])
