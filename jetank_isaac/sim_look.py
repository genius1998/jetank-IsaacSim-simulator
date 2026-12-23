"""시뮬 온보드 카메라를 실물 JETANK 카메라 사진(dataset_xy_test, 187장)처럼 보이게.

실물 사진과 시뮬 화면을 비교해서 찾은 차이 (real_vs_sim.py):
- 시뮬은 매트 밖이 회색 하늘·빈 바닥뿐인데, 실물은 초록 인조잔디 위에 매트가 깔려 있고
  둘레에 나무 의자·책상 다리, 흰 벽, 짙은 선반이 보인다 → build_room()
- 시뮬은 과노출 (매트 밝기 216 vs 실물 151), 채도가 낮음 (17 vs 40), 흐림 (Laplacian 분산 149 vs 813)
  → RealLook: 노출·감마·채도·주변부 어두움(비네팅)·선명화·센서 노이즈
- 화각·카메라 각도는 --fish_fov / --camera_tilt 로 맞춘다 (fit_camera.py 결과)
"""
import math

import numpy as np

WOOD = [(0.55, 0.40, 0.26), (0.62, 0.47, 0.30), (0.45, 0.32, 0.20)]
TURF = (0.10, 0.16, 0.07)
WALL = [(0.80, 0.80, 0.78), (0.70, 0.72, 0.72), (0.88, 0.88, 0.86)]
DARK = [(0.14, 0.18, 0.26), (0.20, 0.20, 0.22), (0.12, 0.25, 0.30)]


def _box(stage, path, center, size, color):
    from pxr import Gf, UsdGeom
    c = UsdGeom.Cube.Define(stage, path)
    c.CreateSizeAttr(1.0)
    x = UsdGeom.Xformable(c.GetPrim())
    x.AddTranslateOp().Set(Gf.Vec3d(*center))
    x.AddScaleOp().Set(Gf.Vec3f(*size))
    c.CreateDisplayColorAttr([Gf.Vec3f(*color)])


def _cyl(stage, path, center, radius, height, color):
    from pxr import Gf, UsdGeom
    c = UsdGeom.Cylinder.Define(stage, path)
    c.CreateRadiusAttr(radius)
    c.CreateHeightAttr(height)
    c.CreateAxisAttr('Z')
    UsdGeom.Xformable(c.GetPrim()).AddTranslateOp().Set(Gf.Vec3d(*center))
    c.CreateDisplayColorAttr([Gf.Vec3f(*color)])


def build_room(stage, mat_size, rng, furniture=False):
    """보이기만 하는 방 (충돌 없음): 인조잔디 바닥, 벽, 의자·책상. 배치는 seed 마다 달라진다."""
    h = mat_size / 2
    _box(stage, '/World/room/turf', (0, 0, 0.0002), (9.0, 9.0, 0.0004), TURF)
    # 벽: 매트 중심에서 2.0~3.0 m, 높이 2.6 m, 아래 걸레받이 + 군데군데 짙은 선반/창
    for k, (ax, sgn) in enumerate(((0, 1), (0, -1), (1, 1), (1, -1))):
        d = rng.uniform(2.0, 3.0)
        col = WALL[int(rng.integers(len(WALL)))]
        if ax == 0:
            ctr, size = (sgn * d, 0, 1.3), (0.05, 8.0, 2.6)
        else:
            ctr, size = (0, sgn * d, 1.3), (8.0, 0.05, 2.6)
        _box(stage, f'/World/room/wall{k}', ctr, size, col)
        bb = list(ctr); bb[2] = 0.05
        bs = list(size); bs[2] = 0.10; bs[ax] = 0.07
        _box(stage, f'/World/room/base{k}', tuple(bb), tuple(bs), (0.25, 0.25, 0.27))
        for j in range(int(rng.integers(1, 4))):  # 선반·창·간판 같은 짙은 판
            u = rng.uniform(-2.5, 2.5)
            w = rng.uniform(0.4, 1.4)
            z0, z1 = rng.uniform(0.0, 0.6), rng.uniform(1.0, 2.2)
            p = [0.0, 0.0, (z0 + z1) / 2]
            s = [0.0, 0.0, z1 - z0]
            p[ax] = sgn * (d - 0.04)
            p[1 - ax] = u
            s[ax] = 0.03
            s[1 - ax] = w
            _box(stage, f'/World/room/panel{k}_{j}', tuple(p), tuple(s), DARK[int(rng.integers(len(DARK)))])
    n = 0
    if not furniture:  # 기본: 바닥·벽만 (주변 소품은 주행 판단에 큰 의미 없음)
        print('[look] room: turf + walls (no furniture)', flush=True)
        return
    # 의자 (다리 4개 + 앉는 판)
    for i in range(int(rng.integers(5, 9))):
        a = rng.uniform(0, 2 * math.pi)
        r = h * 1.15 + rng.uniform(0.35, 1.4)
        cx, cy = r * math.cos(a), r * math.sin(a)
        if max(abs(cx), abs(cy)) < h + 0.12:
            continue
        sh = rng.uniform(0.42, 0.75)   # 의자/스툴 높이
        sw = rng.uniform(0.32, 0.42)
        col = WOOD[int(rng.integers(len(WOOD)))]
        yaw = rng.uniform(0, math.pi / 2)
        for lx, ly in ((1, 1), (1, -1), (-1, 1), (-1, -1)):
            ox = (lx * math.cos(yaw) - ly * math.sin(yaw)) * sw / 2 * 0.85
            oy = (lx * math.sin(yaw) + ly * math.cos(yaw)) * sw / 2 * 0.85
            _cyl(stage, f'/World/room/chair{n}_leg{lx}{ly}'.replace('-', 'm'), (cx + ox, cy + oy, sh / 2), 0.014, sh, col)
        _box(stage, f'/World/room/chair{n}_seat', (cx, cy, sh), (sw, sw, 0.03), col)
        n += 1
    # 책상 2~3개 (더 멀리)
    for i in range(int(rng.integers(2, 4))):
        a = rng.uniform(0, 2 * math.pi)
        r = rng.uniform(1.4, 2.0)
        cx, cy = r * math.cos(a), r * math.sin(a)
        col = WOOD[int(rng.integers(len(WOOD)))]
        tw, td = rng.uniform(0.8, 1.4), rng.uniform(0.6, 0.8)
        _box(stage, f'/World/room/table{i}_top', (cx, cy, 0.74), (tw, td, 0.04), col)
        for lx, ly in ((1, 1), (1, -1), (-1, 1), (-1, -1)):
            _box(stage, f'/World/room/table{i}_leg{lx}{ly}'.replace('-', 'm'),
                 (cx + lx * (tw / 2 - 0.05), cy + ly * (td / 2 - 0.05), 0.36), (0.04, 0.04, 0.72), col)
    print(f'[look] room: {n} chairs, walls, turf', flush=True)


class RealLook:
    """렌더된 224x224 BGR 어안 영상 → 실물 카메라 느낌 (노출·감마·채도·비네팅·선명화·노이즈).
    기본값은 real_vs_sim.py 로 실물 187장 통계에 맞춘 값."""

    def __init__(self, rng, gain=0.85, gamma=1.15, sat=1.1, vignette=0.35, sharpen=0.5, noise=5.0, jitter=0.12):
        import cv2
        self.cv2, self.rng = cv2, rng
        self.gain, self.gamma, self.sat = gain, gamma, sat
        self.sharpen, self.noise, self.jitter = sharpen, noise, jitter
        yy, xx = np.mgrid[0:224, 0:224]
        rr = np.hypot(xx - 111.5, yy - 111.5) / 158.0
        self.vig = (1.0 - vignette * rr ** 2).astype(np.float32)[..., None]
        self.bright = 1.0
        self.tint = np.ones(3, np.float32)

    def __call__(self, img):
        cv2 = self.cv2
        if self.rng.random() < 0.05:  # 자동 노출·화이트밸런스가 가끔 바뀜
            self.bright = 1.0 + self.rng.uniform(-self.jitter, self.jitter)
            self.tint = (1.0 + self.rng.uniform(-0.04, 0.04, 3)).astype(np.float32)
        x = img.astype(np.float32) / 255.0
        x = np.power(np.clip(x, 0, 1), self.gamma) * self.gain * self.bright
        x = x * self.vig * self.tint
        x = np.clip(x, 0, 1)
        hsv = cv2.cvtColor((x * 255).astype(np.uint8), cv2.COLOR_BGR2HSV).astype(np.float32)
        hsv[..., 1] = np.clip(hsv[..., 1] * self.sat, 0, 255)
        y = cv2.cvtColor(hsv.astype(np.uint8), cv2.COLOR_HSV2BGR).astype(np.float32)
        if self.sharpen > 0:
            bl = cv2.GaussianBlur(y, (0, 0), 1.2)
            y = y + self.sharpen * (y - bl)
        if self.noise > 0:
            y = y + self.rng.normal(0, self.noise, y.shape)
        return np.clip(y, 0, 255).astype(np.uint8)
