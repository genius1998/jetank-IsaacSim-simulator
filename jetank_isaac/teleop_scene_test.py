"""팔 IK·시점·장면 도구 점검: 각 시점의 3인칭 프레임을 저장해 확인용 타일 이미지를 만든다.
   python teleop_scene_test.py <출력 png>
"""
import json
import os
import sys
import time

import cv2
import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from sim_shim import _open, _post  # noqa: E402

B = 'http://127.0.0.1:8899'
out = sys.argv[1] if len(sys.argv) > 1 else 'scene_test.png'


def frame():
    r = _open(B + '/stream/main.mjpg', timeout=5)
    for _ in range(3):  # 최신 프레임까지 몇 장 버림
        while True:
            line = r.readline()
            if line.startswith(b'Content-Length:'):
                n = int(line.split(b':')[1])
                r.readline()
                jpg = r.read(n)
                break
    r.close()
    return cv2.imdecode(np.frombuffer(jpg, np.uint8), 1)


def label(img, t):
    img = cv2.resize(img, (480, 270))
    cv2.putText(img, t, (8, 24), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 0, 0), 4, cv2.LINE_AA)
    cv2.putText(img, t, (8, 24), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 255), 2, cv2.LINE_AA)
    return img


tiles = []
_post('/reset', {'mode': 'start'})
time.sleep(1.5)
print('arm check', _post('/arm/check', {'x': 225, 'y': 0, 'z': 85}))
print('arm goto', _post('/arm/goto', {'x': 225, 'y': 0, 'z': 85}))
time.sleep(3.5)
print('arm pose', json.loads(_open(B + '/arm/pose').read()))
print('xy', _post('/arm/xy', {'x': 170, 'y': -60}))
time.sleep(3)
print('arm pose after xy', json.loads(_open(B + '/arm/pose').read()))
for k in ('box', 'cylinder', 'person'):
    _post('/scene/add', {'kind': k, 'front': True, 'dist': 0.22 if k != 'person' else 0.5,
                         'lateral': {'box': 0.0, 'cylinder': 0.12, 'person': -0.2}[k]})
time.sleep(1.0)
st = json.loads(_open(B + '/scene/state').read())
print('objects', [(o['kind'], round(o['x'], 2), round(o['y'], 2)) for o in st['objects']], st['msg'])
for v in ('fixed', 'chase', 'top', 'side', 'orbit', 'gripper', 'onboard'):
    _post('/scene/view', {'mode': v, 'az': -120, 'el': 30, 'dist': 1.0})
    time.sleep(1.2)
    tiles.append(label(frame(), 'view: ' + v))
for pr in ('harsh', 'night'):
    _post('/scene/preset', {'name': pr})
    _post('/scene/view', {'mode': 'fixed'})
    time.sleep(1.5)
    tiles.append(label(frame(), 'light: ' + pr))
_post('/scene/preset', {'name': 'default'})
for fl in ('dark', 'faded', 'noisy'):
    _post('/scene/floor', {'name': fl})
    time.sleep(1.5)
    tiles.append(label(frame(), 'floor: ' + fl))
_post('/scene/floor', {'name': 'normal'})
print('scene msg', json.loads(_open(B + '/scene/state').read())['msg'])
while len(tiles) % 3:
    tiles.append(np.zeros_like(tiles[0]))
rows = [np.hstack(tiles[i:i + 3]) for i in range(0, len(tiles), 3)]
cv2.imwrite(out, np.vstack(rows))
_post('/scene/clear', {})
_post('/scene/view', {'mode': 'fixed'})
_post('/reset', {'mode': 'start'})
print('saved', out)
