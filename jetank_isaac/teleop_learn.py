"""웹 UI: 학습 실행(별도 프로세스, GPU) + 추론 주행 (실물 LiveDemo 와 같은 계산).

학습 파이썬 선택 (JETANK_TRAIN_PY 환경변수가 최우선):
  1) WSL Ubuntu 에 CUDA torch 가 있으면 WSL 에서 (이 데스크톱: torch 2.5.1+cu121)
  2) 아니면 지금 파이썬 (CPU 일 수 있음)
추론은 Isaac 프로세스 안에서 별도 스레드로 (CPU torch 도 충분: resnet18 1장 ~20 ms).
"""
import json
import math
import os
import re
import shutil
import subprocess
import sys
import threading
import time

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
DATA = os.path.join(HERE, 'datasets')
MODELS = os.path.join(HERE, 'models')
os.makedirs(MODELS, exist_ok=True)
MEAN = np.array([0.485, 0.456, 0.406], np.float32)
STD = np.array([0.229, 0.224, 0.225], np.float32)


def to_wsl(p):
    p = os.path.abspath(p)
    return '/mnt/' + p[0].lower() + p[2:].replace('\\', '/')


WSL_DISTRO = os.environ.get('JETANK_WSL_DISTRO', 'Ubuntu-22.04')
WSL_USER = os.environ.get('JETANK_WSL_USER', '')  # 비우면 WSL 기본 사용자


def wsl_cmd(*a):
    c = ['wsl', '-d', WSL_DISTRO]
    if WSL_USER:
        c += ['-u', WSL_USER]
    return c + ['--', *a]


class TrainManager:
    def __init__(self):
        self.proc, self.kind = None, None
        self.status_path = os.path.join(MODELS, 'train_status.json')
        self.stop_path = os.path.join(MODELS, 'train_stop.flag')
        self.runner = None  # ('wsl' | 'local', python)
        threading.Thread(target=self.pick_runner, daemon=True).start()  # WSL 확인은 느려서 미리

    def pick_runner(self):
        if self.runner:
            return self.runner
        env = os.environ.get('JETANK_TRAIN_PY')
        if env:
            self.runner = ('local', env)
        elif shutil.which('wsl'):
            try:
                r = subprocess.run(wsl_cmd('python3', '-c',
                                    'import torch,torchvision;print(torch.cuda.is_available())'),
                                   capture_output=True, text=True, timeout=60)
                if 'True' in r.stdout:
                    self.runner = ('wsl', 'python3')
            except Exception:
                pass
        if not self.runner:
            self.runner = ('local', sys.executable)
        return self.runner

    def start(self, kind, epochs):
        if self.proc and self.proc.poll() is None:
            return {'error': '이미 학습 중입니다'}
        if os.path.exists(self.stop_path):
            os.remove(self.stop_path)
        if os.path.exists(self.status_path):
            os.remove(self.status_path)
        mode, py = self.pick_runner()
        script = os.path.join(HERE, 'teleop_train.py')
        a = ['--kind', kind, '--epochs', str(int(epochs or 0))]
        if mode == 'wsl':
            cmd = wsl_cmd(py, to_wsl(script), *a, '--data', to_wsl(DATA),
                          '--out', to_wsl(MODELS), '--status', to_wsl(self.status_path), '--stop', to_wsl(self.stop_path))
        else:
            cmd = [py, script, *a, '--data', DATA, '--out', MODELS, '--status', self.status_path,
                   '--stop', self.stop_path]
        self.log = open(os.path.join(MODELS, f'train_{kind}.log'), 'w', encoding='utf-8')
        self.proc = subprocess.Popen(cmd, stdout=self.log, stderr=subprocess.STDOUT,
                                     creationflags=getattr(subprocess, 'CREATE_NO_WINDOW', 0))
        self.kind = kind
        return {'ok': True, 'runner': mode}

    def stop(self):
        open(self.stop_path, 'w').close()
        return {'ok': True}

    def status(self):
        s = {}
        try:
            s = json.load(open(self.status_path, encoding='utf-8'))
        except Exception:
            pass
        s['running'] = bool(self.proc and self.proc.poll() is None)
        s['runner'] = self.runner[0] if self.runner else None
        if self.proc and self.proc.poll() not in (None, 0) and s.get('state') not in ('error', 'stopped'):
            s['state'] = 'error'
            try:
                s['msg'] = open(os.path.join(MODELS, f'train_{self.kind}.log'), encoding='utf-8',
                                errors='replace').read()[-600:]
            except Exception:
                pass
        s['models'] = sorted(f for f in os.listdir(MODELS) if f.endswith('.pth'))
        return s


class Inferencer:
    """실물 LiveDemo_road_following / LiveDemo_collision 과 같은 계산."""

    def __init__(self, frames):
        self.frames = frames
        self.lock = threading.Lock()
        self.active, self.mode = False, 'road'
        self.road = self.col = None
        self.road_name = self.col_name = None
        self.p = {'speed_gain': 0.2, 'steering_gain': 0.2, 'steering_dgain': 0.0, 'steering_bias': 0.0,
                  'threshold': 0.5, 'action': 'left', 'col_speed': 0.2}
        self.angle_last = 0.0
        self.out = {'left': 0.0, 'right': 0.0}
        self.pred = {}
        self.error = None
        threading.Thread(target=self._loop, daemon=True).start()

    def _torch(self):
        import torch
        import torchvision
        return torch, torchvision

    def load(self, kind, path):
        torch, tv = self._torch()
        try:
            state = torch.load(path, map_location='cpu', weights_only=True)
            if kind == 'road':
                m = tv.models.resnet18(weights=None)
                m.fc = torch.nn.Linear(512, 2)
            else:
                m = tv.models.alexnet(weights=None)
                m.classifier[6] = torch.nn.Linear(m.classifier[6].in_features, 2)
            m.load_state_dict(state)
            m.eval()
        except Exception as e:
            return {'error': f'모델을 읽지 못했습니다: {type(e).__name__}: {str(e)[:200]}'}
        with self.lock:
            if kind == 'road':
                self.road, self.road_name = m, os.path.basename(path)
            else:
                self.col, self.col_name = m, os.path.basename(path)
        return {'ok': True}

    def _tensor(self, img, rgb):
        torch, _ = self._torch()
        x = img[:, :, ::-1] if rgb else img  # road: 노트북처럼 BGR 그대로, collision: RGB 로 바꿈
        x = (np.ascontiguousarray(x).astype(np.float32) / 255.0 - MEAN) / STD
        return torch.from_numpy(x.transpose(2, 0, 1).copy())[None]

    def _loop(self):
        while True:
            time.sleep(1 / 21.0)  # 실물 카메라 약 21 fps
            if not self.active:
                continue
            img = self.frames.raw.get('onboard')
            if img is None:
                continue
            try:
                self._step(img)
                self.error = None
            except Exception as e:  # noqa
                self.error = f'{type(e).__name__}: {e}'

    def _step(self, img):
        torch, _ = self._torch()
        p = self.p
        pred = {}
        left = right = 0.0
        blocked = False
        with torch.no_grad():
            if self.mode in ('collision', 'both') and self.col is not None:
                y = torch.softmax(self.col(self._tensor(img, True)), dim=1).flatten()
                pb = float(y[0])  # ImageFolder 순서: 0 = blocked, 1 = free
                pred['prob_blocked'] = round(pb, 3)
                blocked = pb > p['threshold']
            if self.mode in ('road', 'both') and self.road is not None:
                xy = self.road(self._tensor(img, False)).flatten()
                x, yy = float(xy[0]), (0.5 - float(xy[1])) / 2.0
                angle = math.atan2(x, yy)
                pid = angle * p['steering_gain'] + (angle - self.angle_last) * p['steering_dgain']
                self.angle_last = angle
                steering = pid + p['steering_bias']
                left = max(min(p['speed_gain'] + steering, 1.0), 0.0)
                right = max(min(p['speed_gain'] - steering, 1.0), 0.0)
                pred.update({'x': round(float(xy[0]), 3), 'y': round(float(xy[1]), 3), 'angle': round(angle, 3)})
            elif self.mode == 'collision':
                left = right = p['col_speed']  # LiveDemo_collision: 열림이면 전진
        if blocked:
            s = p['col_speed']
            left, right = {'left': (-s, s), 'right': (s, -s), 'stop': (0.0, 0.0)}[p['action']]
            pred['action'] = p['action']
        with self.lock:
            self.out = {'left': left, 'right': right}
            self.pred = pred

    def motors(self):
        with self.lock:
            return (self.out['left'], self.out['right']) if self.active else None

    def state(self):
        with self.lock:
            return {'active': self.active, 'mode': self.mode, 'road_model': self.road_name,
                    'col_model': self.col_name, 'params': self.p, 'pred': self.pred, 'out': self.out,
                    'error': self.error}


NAME_OK = re.compile(r'^[A-Za-z0-9_.-]{1,80}\.pth$')


class LearnRoutes:
    def __init__(self, trainer, inf, ctl):
        self.t, self.inf, self.ctl = trainer, inf, ctl

    def get(self, h):
        if h.path.startswith('/train/status'):
            h._json(self.t.status())
            return True
        if h.path.startswith('/infer/state'):
            h._json(self.inf.state())
            return True
        m = re.match(r'^/models/download/([^/?]+)$', h.path)
        if m and NAME_OK.match(m.group(1)) and os.path.isfile(os.path.join(MODELS, m.group(1))):
            h._send_bytes('application/octet-stream', open(os.path.join(MODELS, m.group(1)), 'rb').read(),
                          filename=m.group(1))
            return True
        return False

    def post(self, h, b):
        u = h.path
        if u == '/train/start' and isinstance(b, dict):
            k = b.get('kind')
            h._json(self.t.start(k, b.get('epochs')) if k in ('road', 'collision') else {'error': 'kind'})
            return True
        if u == '/train/stop':
            h._json(self.t.stop())
            return True
        if u == '/infer/load' and isinstance(b, dict):
            name, kind = b.get('name', ''), b.get('kind')
            if kind not in ('road', 'collision') or not NAME_OK.match(name):
                h._json({'error': 'name/kind'}, 400)
                return True
            h._json(self.inf.load(kind, os.path.join(MODELS, name)))
            return True
        if u == '/infer/start' and isinstance(b, dict):
            mode = b.get('mode', 'road')
            need = {'road': [self.inf.road], 'collision': [self.inf.col], 'both': [self.inf.road, self.inf.col]}[mode]
            if any(m is None for m in need):
                h._json({'error': '먼저 필요한 모델을 불러오세요'})
                return True
            self.inf.mode, self.inf.angle_last, self.inf.active = mode, 0.0, True
            h._json({'ok': True})
            return True
        if u == '/infer/stop':
            self.inf.active = False
            with self.ctl.lock:
                self.ctl.motor = [0.0, 0.0]
            h._json({'ok': True})
            return True
        if u == '/infer/params' and isinstance(b, dict):
            for k in ('speed_gain', 'steering_gain', 'steering_dgain', 'steering_bias', 'threshold', 'col_speed'):
                if k in b:
                    self.inf.p[k] = float(b[k])
            if b.get('action') in ('left', 'right', 'stop'):
                self.inf.p['action'] = b['action']
            h._json({'ok': True, 'params': self.inf.p})
            return True
        return False

    def upload(self, h):
        """POST /models/upload?name=xxx.pth  (본문 = 파일 바이트, 최대 300 MB)"""
        q = dict(p.split('=', 1) for p in h.path.split('?', 1)[1].split('&') if '=' in p) if '?' in h.path else {}
        name = os.path.basename(q.get('name', ''))
        n = int(h.headers.get('Content-Length') or 0)
        if not NAME_OK.match(name) or n <= 0 or n > 300 * 1024 * 1024:
            h.close_connection = True
            h._json({'error': '파일 이름(.pth)이나 크기(최대 300 MB)가 맞지 않습니다'}, 400)
            return
        dst = os.path.join(MODELS, name)
        with open(dst + '.part', 'wb') as f:
            left = n
            while left > 0:
                chunk = h.rfile.read(min(1 << 20, left))
                if not chunk:
                    break
                f.write(chunk)
                left -= len(chunk)
        os.replace(dst + '.part', dst)
        h._json({'ok': True, 'name': name, 'size': n})
