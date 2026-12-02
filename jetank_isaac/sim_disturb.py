"""실제 매트·바닥 환경의 방해 요소 (평가용, --disturb).

  glare   : 코팅된 매트의 빛 반사 (낮은 거칠기 + 클리어코트) + 천장 조명 2개 → 화면에 반짝이는 하이라이트
  fold    : 4등분으로 접었던 자국 (도드라진 접힘 능선 + 대각 접힘 2개, 접힌 선을 따라 하얗게 바랜 자국)
  wrinkle : 넓은 물결 주름 + 국소 볼록 (매트가 바닥에서 들뜬 곳)
  dirt    : 먼지 점, 회갈색 번짐, 커피 자국 고리, 검은 신발 자국·긁힘 (일부는 선 근처)
  objects : 매트 밖 물건 (상자·컵·병·검은 케이블·가방 등, 일부는 매트 가장자리에 걸침) + 그 그림자
  person  : 매트 옆을 천천히 지나가는 사람 크기 물체 → 매트 위를 쓸고 지나가는 큰 그림자
  all     : 전부

학습에는 쓰지 않고, 이 환경에서도 주행이 되는지만 본다.
"""
import math

import cv2
import numpy as np

ALL = ('glare', 'fold', 'wrinkle', 'dirt', 'objects', 'person')


def parse(s):
    if not s:
        return set()
    k = set(x.strip() for x in s.split(',') if x.strip())
    return set(ALL) if 'all' in k else k


# ---------------------------------------------------------------- 텍스처 (먼지·얼룩·접힌 자국)
def make_texture(src, dst, kinds, rng):
    img = cv2.imread(src).astype(np.float32)
    H, W = img.shape[:2]
    S = W / 1.4  # 픽셀/미터 (매트 1.4 m)
    if 'dirt' in kinds:
        # 먼지 점
        n = 6000
        xs, ys = rng.integers(0, W, n), rng.integers(0, H, n)
        for x, y in zip(xs, ys):
            r = int(rng.integers(1, 4))
            c = float(rng.uniform(90, 170))
            cv2.circle(img, (int(x), int(y)), r, (c * 0.95, c, c * 1.05), -1)
        # 넓은 번짐 (회갈색, 반투명)
        over = np.zeros_like(img); a = np.zeros((H, W), np.float32)
        for _ in range(14):
            cx, cy = rng.uniform(0, W), rng.uniform(0, H)
            ax, ay = rng.uniform(0.04, 0.14) * S, rng.uniform(0.03, 0.10) * S
            m = np.zeros((H, W), np.float32)
            cv2.ellipse(m, (int(cx), int(cy)), (int(ax), int(ay)), float(rng.uniform(0, 180)), 0, 360, 1.0, -1)
            m = cv2.GaussianBlur(m, (0, 0), ax * 0.35)
            col = np.array([rng.uniform(60, 110), rng.uniform(80, 125), rng.uniform(100, 140)], np.float32)
            k = m * rng.uniform(0.15, 0.35)
            img = img * (1 - k[..., None]) + col * k[..., None]
        # 커피 자국 고리
        for _ in range(5):
            cx, cy, r = int(rng.uniform(0, W)), int(rng.uniform(0, H)), int(rng.uniform(0.025, 0.045) * S)
            m = np.zeros((H, W), np.float32)
            cv2.circle(m, (cx, cy), r, 1.0, max(2, int(0.004 * S)))
            cv2.circle(m, (cx, cy), int(r * 0.9), 0.35, -1)
            m = cv2.GaussianBlur(m, (0, 0), 2.0) * 0.45
            img = img * (1 - m[..., None]) + np.array([40, 75, 120], np.float32) * m[..., None]
        # 검은 신발 자국·긁힘 (선처럼 보일 수 있는 어두운 줄)
        for _ in range(9):
            cx, cy = rng.uniform(0, W), rng.uniform(0, H)
            L, th = rng.uniform(0.04, 0.12) * S, rng.uniform(0, math.pi)
            p1 = (int(cx - L / 2 * math.cos(th)), int(cy - L / 2 * math.sin(th)))
            p2 = (int(cx + L / 2 * math.cos(th)), int(cy + L / 2 * math.sin(th)))
            m = np.zeros((H, W), np.float32)
            cv2.line(m, p1, p2, 1.0, max(2, int(rng.uniform(0.003, 0.010) * S)))
            m = cv2.GaussianBlur(m, (0, 0), 1.5) * rng.uniform(0.35, 0.7)
            img = img * (1 - m[..., None]) + np.array([35, 35, 38], np.float32) * m[..., None]
    if 'fold' in kinds:
        # 접힌 선을 따라 하얗게 바랜 자국 + 옆의 옅은 그늘 (지오메트리 능선과 같은 위치)
        for (x0, y0, x1, y1) in fold_lines():
            p1 = (int((x0 + 0.7) * S), int((0.7 - y0) * S)); p2 = (int((x1 + 0.7) * S), int((0.7 - y1) * S))
            m = np.zeros((H, W), np.float32)
            cv2.line(m, p1, p2, 1.0, max(2, int(0.003 * S)))
            m = cv2.GaussianBlur(m, (0, 0), 1.2)
            img = img * (1 - 0.45 * m[..., None]) + 245 * 0.45 * m[..., None]
    cv2.imwrite(dst, np.clip(img, 0, 255).astype(np.uint8))
    return dst


def fold_lines():
    """접힌 자국 (월드 m): 4등분 접힘 + 대각 2개."""
    return [(0.0, -0.7, 0.0, 0.7), (-0.7, 0.0, 0.7, 0.0), (-0.7, 0.35, -0.05, 0.7), (0.25, -0.7, 0.7, -0.2)]


# ---------------------------------------------------------------- 매트 지오메트리 (접힘 능선·주름)
def height_field(X, Y, kinds, rng):
    Z = np.zeros_like(X)
    if 'fold' in kinds:
        for (x0, y0, x1, y1) in fold_lines():
            dx, dy = x1 - x0, y1 - y0
            L = math.hypot(dx, dy)
            d = np.abs((X - x0) * dy - (Y - y0) * dx) / L          # 선까지 거리
            Z += 0.0035 * np.exp(-(d / 0.006) ** 2) - 0.0008 * np.exp(-(d / 0.03) ** 2)
    if 'wrinkle' in kinds:
        for _ in range(5):
            k = rng.uniform(2 * math.pi / 0.35, 2 * math.pi / 0.15)
            th, ph = rng.uniform(0, math.pi), rng.uniform(0, 2 * math.pi)
            Z += 0.0012 * np.sin(k * (X * math.cos(th) + Y * math.sin(th)) + ph)
        for _ in range(6):  # 들뜬 곳
            cx, cy, s = rng.uniform(-0.6, 0.6), rng.uniform(-0.6, 0.6), rng.uniform(0.03, 0.07)
            Z += rng.uniform(0.003, 0.006) * np.exp(-((X - cx) ** 2 + (Y - cy) ** 2) / (2 * s * s))
    return Z


def build_mat_mesh(stage, path, size, kinds, rng, n=180):
    from pxr import Gf, UsdGeom, Vt
    h = size / 2
    u = np.linspace(-h, h, n + 1)
    X, Y = np.meshgrid(u, u)
    Z = 0.0008 + np.maximum(height_field(X, Y, kinds, rng), -0.0005)
    gy, gx = np.gradient(Z, u, u)
    N = np.stack([-gx, -gy, np.ones_like(Z)], -1)
    N /= np.linalg.norm(N, axis=-1, keepdims=True)
    pts = np.stack([X, Y, Z], -1).reshape(-1, 3)
    st = np.stack([(X + h) / size, (Y + h) / size], -1).reshape(-1, 2)
    idx = np.arange((n + 1) * (n + 1)).reshape(n + 1, n + 1)
    quads = np.stack([idx[:-1, :-1], idx[:-1, 1:], idx[1:, 1:], idx[1:, :-1]], -1).reshape(-1)
    mesh = UsdGeom.Mesh(stage.GetPrimAtPath(path))
    mesh.GetPointsAttr().Set(Vt.Vec3fArray.FromNumpy(pts.astype(np.float32)))
    mesh.GetFaceVertexCountsAttr().Set(Vt.IntArray([4] * (n * n)))
    mesh.GetFaceVertexIndicesAttr().Set(Vt.IntArray(quads.tolist()))
    mesh.GetNormalsAttr().Set(Vt.Vec3fArray.FromNumpy(N.reshape(-1, 3).astype(np.float32)))
    pv = UsdGeom.PrimvarsAPI(mesh).GetPrimvar('st')
    pv.Set(Vt.Vec2fArray.FromNumpy(st.astype(np.float32)))
    return float(Z.max() - 0.0008)


# ---------------------------------------------------------------- 물체
def _box(stage, path, c, s, col, rot=0.0):
    from pxr import Gf, UsdGeom
    g = UsdGeom.Cube.Define(stage, path); g.CreateSizeAttr(1.0)
    x = UsdGeom.Xformable(g.GetPrim())
    x.AddTranslateOp().Set(Gf.Vec3d(*c)); x.AddRotateZOp().Set(float(rot)); x.AddScaleOp().Set(Gf.Vec3f(*s))
    g.CreateDisplayColorAttr([Gf.Vec3f(*col)])
    return g


def _cyl(stage, path, c, r, hgt, col):
    from pxr import Gf, UsdGeom
    g = UsdGeom.Cylinder.Define(stage, path); g.CreateRadiusAttr(r); g.CreateHeightAttr(hgt); g.CreateAxisAttr('Z')
    UsdGeom.Xformable(g.GetPrim()).AddTranslateOp().Set(Gf.Vec3d(c[0], c[1], hgt / 2))
    g.CreateDisplayColorAttr([Gf.Vec3f(*col)])


def add_objects(stage, size, rng):
    h = size / 2
    cols = [(0.05, 0.05, 0.06), (0.75, 0.15, 0.12), (0.15, 0.3, 0.7), (0.85, 0.75, 0.6), (0.2, 0.5, 0.25), (0.35, 0.35, 0.38)]
    n = 0
    for side in range(4):
        for _ in range(3):
            t = rng.uniform(-h * 0.9, h * 0.9)
            d = h + rng.uniform(0.02, 0.35)
            x, y = [(d, t), (-d, t), (t, d), (t, -d)][side]
            kind = rng.choice(['box', 'cup', 'bottle', 'bag'])
            col = cols[int(rng.integers(len(cols)))]
            if kind == 'box':
                s = (rng.uniform(0.08, 0.25), rng.uniform(0.08, 0.25), rng.uniform(0.05, 0.25))
                _box(stage, f'/World/disturb/obj{n}', (x, y, s[2] / 2), s, col, rng.uniform(0, 90))
            elif kind == 'cup':
                _cyl(stage, f'/World/disturb/obj{n}', (x, y), 0.04, 0.10, col)
            elif kind == 'bottle':
                _cyl(stage, f'/World/disturb/obj{n}', (x, y), 0.035, 0.25, col)
            else:  # 가방: 낮고 넓은 상자, 매트 가장자리에 걸침
                xe, ye = [(h + 0.06, t), (-h - 0.06, t), (t, h + 0.06), (t, -h - 0.06)][side]
                _box(stage, f'/World/disturb/obj{n}', (xe, ye, 0.06), (0.32, 0.22, 0.12), col, rng.uniform(0, 90))
            n += 1
    # 검은 케이블: 매트 가장자리를 따라 바닥에 놓임 (선처럼 보이는 방해물)
    _box(stage, '/World/disturb/cable0', (0.0, -h - 0.03, 0.004), (1.0, 0.008, 0.008), (0.03, 0.03, 0.03), 4.0)
    _box(stage, '/World/disturb/cable1', (h + 0.025, 0.2, 0.004), (0.008, 0.6, 0.008), (0.03, 0.03, 0.03), -6.0)
    return n + 2


class Disturb:
    def __init__(self, stage, args, rng, sun, dome, mat_tex_src, mat_tex_dst):
        from pxr import Gf, Sdf, UsdGeom, UsdLux, UsdShade
        self.kinds = parse(args.disturb)
        self.person = None
        msg = []
        if self.kinds & {'dirt', 'fold'}:
            make_texture(mat_tex_src, mat_tex_dst, self.kinds, rng)
            UsdShade.Shader(stage.GetPrimAtPath('/World/ssafy_mat_material/tex')).GetInput('file').Set(mat_tex_dst.replace('\\', '/'))
            msg.append('texture(' + ','.join(sorted(self.kinds & {'dirt', 'fold'})) + ')')
        if self.kinds & {'fold', 'wrinkle'}:
            zmax = build_mat_mesh(stage, '/World/ssafy_mat', args.mat, self.kinds, rng)
            msg.append(f'mesh relief max {zmax * 1000:.1f} mm')
        if 'glare' in self.kinds:
            sh = UsdShade.Shader(stage.GetPrimAtPath('/World/ssafy_mat_material/shader'))
            sh.GetInput('roughness').Set(0.12)
            sh.CreateInput('clearcoat', Sdf.ValueTypeNames.Float).Set(1.0)
            sh.CreateInput('clearcoatRoughness', Sdf.ValueTypeNames.Float).Set(0.03)
            for k, (x, y) in enumerate(((-0.25, 0.15), (0.3, -0.2))):  # 천장 조명 → 매트 위 반사 하이라이트
                lp = UsdLux.SphereLight.Define(stage, f'/World/disturb/lamp{k}')
                lp.CreateIntensityAttr(25000.0); lp.CreateRadiusAttr(0.06)
                UsdGeom.Xformable(lp.GetPrim()).AddTranslateOp().Set(Gf.Vec3d(x, y, 0.9))
            msg.append('glossy mat + 2 ceiling lamps')
        if 'objects' in self.kinds:
            n = add_objects(stage, args.mat, rng)
            msg.append(f'{n} objects off/at the mat edge')
        if 'person' in self.kinds:
            # 사람 크기 (어깨 0.45, 두께 0.25, 키 1.7 m). 해를 낮춰 그림자가 매트 위로 길게
            self.person = _box(stage, '/World/disturb/person', (0, 0, 0.85), (0.45, 0.25, 1.7), (0.3, 0.3, 0.35))
            self.pop = UsdGeom.Xformable(self.person.GetPrim()).GetOrderedXformOps()[0]
            sun.GetIntensityAttr().Set(4500.0)
            UsdGeom.Xformable(sun.GetPrim()).GetOrderedXformOps()[0].Set(Gf.Vec3f(-58.0, 0.0, 0.0))
            msg.append('walking person (long shadow)')
        if 'objects' in self.kinds and 'person' not in self.kinds:  # 물체 그림자가 매트에 닿도록 해를 조금 낮춤
            UsdGeom.Xformable(sun.GetPrim()).GetOrderedXformOps()[0].Set(Gf.Vec3f(-55.0, 25.0, 0.0))
        self.h = args.mat / 2
        print('[disturb] ' + '; '.join(msg), flush=True)

    def step(self, t):
        if self.person is None:
            return
        from pxr import Gf
        # 매트 위쪽(+y, 녹화 카메라 반대편) 바깥 0.5 m 를 따라 좌우로 천천히 왕복 (약 0.25 m/s)
        x = 1.1 * math.sin(2 * math.pi * t / 18.0)
        self.pop.Set(Gf.Vec3d(x, self.h + 0.55, 0.85))
