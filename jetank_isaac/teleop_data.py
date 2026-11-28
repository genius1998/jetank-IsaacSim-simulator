"""데이터 수집 (실물 JETANK 노트북과 같은 형식).

- 카메라: 로봇 카메라 224x224 BGR (160° 어안, jetbot Camera() 출력과 같은 크기). 저장은 bgr8_to_jpeg 와 같은
  cv2.imencode('.jpg', image) (기본 품질 95).
- 도로 주행: datasets/dataset_xy_test/xy_%03d_%03d_%s.jpg % (x*50+50, y*50+50, uuid1())
  x, y 는 -1..1 (x: 왼쪽 -1 → 오른쪽 +1, y: 위 -1 → 아래 +1), 이미지에서 클릭한 목표점.
- 충돌 회피: datasets/dataset/blocked, datasets/dataset/free  (파일명 uuid1().jpg)
"""
import io
import os
import re
import threading
import time
import uuid
import zipfile

import cv2
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.join(HERE, 'datasets')
DIRS = {'road': os.path.join(ROOT, 'dataset_xy_test'),
        'blocked': os.path.join(ROOT, 'dataset', 'blocked'),
        'free': os.path.join(ROOT, 'dataset', 'free')}
NAME_RE = re.compile(r'^[A-Za-z0-9_.-]{1,120}\.jpg$')


class Dataset:
    def __init__(self, frames):
        self.frames = frames
        self.lock = threading.Lock()
        for d in DIRS.values():
            os.makedirs(d, exist_ok=True)
        self.noise = 0.0  # 0 = 없음, 예: 3.0 = 표준편차 3 (0..255) 가우시안 노이즈

    def latest(self):
        img = self.frames.raw.get('onboard')
        if img is None:
            return None
        img = img.copy()
        if self.noise > 0:
            n = np.random.normal(0, self.noise, img.shape)
            img = np.clip(img.astype(np.float32) + n, 0, 255).astype(np.uint8)
        return img

    def capture(self, kind, x=None, y=None):
        img = self.latest()
        if img is None:
            return {'error': '로봇 카메라 영상이 없습니다 (로봇 카메라를 끈 -Light 모드에서는 수집 불가)'}
        if kind == 'road':
            x = max(-1.0, min(1.0, float(x)))
            y = max(-1.0, min(1.0, float(y)))
            name = 'xy_%03d_%03d_%s.jpg' % (x * 50 + 50, y * 50 + 50, uuid.uuid1())
        elif kind in ('blocked', 'free'):
            name = '%s.jpg' % uuid.uuid1()
        else:
            return {'error': 'kind'}
        ok, jpg = cv2.imencode('.jpg', img)
        with self.lock:
            with open(os.path.join(DIRS[kind], name), 'wb') as f:
                f.write(jpg.tobytes())
        return {'ok': True, 'name': name, 'counts': self.counts()}

    def counts(self):
        return {k: len([f for f in os.listdir(d) if f.endswith('.jpg')]) for k, d in DIRS.items()}

    def listing(self, kind, limit=300):
        d = DIRS[kind]
        fs = sorted((f for f in os.listdir(d) if f.endswith('.jpg')),
                    key=lambda f: os.path.getmtime(os.path.join(d, f)), reverse=True)
        return fs[:limit]

    def path(self, kind, name):
        if kind not in DIRS or not NAME_RE.match(name or ''):
            return None
        p = os.path.join(DIRS[kind], name)
        return p if os.path.isfile(p) else None

    def delete(self, kind, name):
        p = self.path(kind, name)
        if p:
            os.remove(p)
        return {'ok': bool(p), 'counts': self.counts()}

    def export_zip(self, which):
        """which = road | collision. 노트북과 같은 폴더 구조로 zip."""
        buf = io.BytesIO()
        kinds = ['road'] if which == 'road' else ['blocked', 'free']
        with zipfile.ZipFile(buf, 'w', zipfile.ZIP_STORED) as z:
            for k in kinds:
                rel = os.path.relpath(DIRS[k], ROOT)
                for f in os.listdir(DIRS[k]):
                    if f.endswith('.jpg'):
                        z.write(os.path.join(DIRS[k], f), os.path.join(rel, f).replace('\\', '/'))
        return buf.getvalue()


class DataRoutes:
    """teleop_server 의 라우트 확장."""

    def __init__(self, ds):
        self.ds = ds

    def get(self, h):
        u = h.path
        if u.startswith('/cam/onboard.jpg'):
            img = self.ds.latest()
            if img is None:
                h._json({'error': 'no frame'}, 404)
                return True
            h._send_bytes('image/jpeg', cv2.imencode('.jpg', img)[1].tobytes())
            return True
        if u.startswith('/dataset/list'):
            q = dict(p.split('=', 1) for p in (u.split('?', 1)[1].split('&') if '?' in u else []) if '=' in p)
            kind = q.get('kind', 'road')
            if kind not in DIRS:
                h._json({'error': 'kind'}, 400)
                return True
            h._json({'kind': kind, 'files': self.ds.listing(kind), 'counts': self.ds.counts()})
            return True
        m = re.match(r'^/dataset/img/(road|blocked|free)/([^/?]+)$', u)
        if m:
            p = self.ds.path(m.group(1), m.group(2))
            if not p:
                h._json({'error': 'not found'}, 404)
                return True
            h._send_bytes('image/jpeg', open(p, 'rb').read())
            return True
        m = re.match(r'^/dataset/export/(road|collision)$', u)
        if m:
            data = self.ds.export_zip(m.group(1))
            fn = 'dataset_xy_test.zip' if m.group(1) == 'road' else 'dataset_collision.zip'
            h._send_bytes('application/zip', data, filename=fn)
            return True
        return False

    def post(self, h, b):
        if h.path == '/dataset/capture' and isinstance(b, dict):
            h._json(self.ds.capture(b.get('kind'), b.get('x'), b.get('y')))
            return True
        if h.path == '/dataset/delete' and isinstance(b, dict):
            h._json(self.ds.delete(b.get('kind'), b.get('name')))
            return True
        if h.path == '/dataset/noise' and isinstance(b, dict):
            self.ds.noise = max(0.0, min(30.0, float(b.get('sigma', 0))))
            h._json({'ok': True, 'noise': self.ds.noise})
            return True
        return False
