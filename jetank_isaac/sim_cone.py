"""미니 트래픽콘 (실제 책상용 미니 콘 모양): 주황 원뿔 몸통 + 흰 반사띠 2줄 + 검은 사각 받침.

크기 (기본): 높이 5 cm, 몸통 아래 반지름 1.3 cm, 받침 3 cm 정사각 x 0.5 cm.
(빨강 갈림은 두 선 간격이 최대 9.5 cm 인데 JETANK 바퀴 바깥 반폭이 약 8 cm 라 콘이 더 크면 옆 길로도 못 지나감)
물리: 강체 40 g (로봇이 부딪히면 밀리거나 넘어짐). 충돌 = 원뿔(몸통) + 상자(받침).
"""
import math

from pxr import Gf, UsdGeom, UsdPhysics, Vt

ORANGE = (1.0, 0.33, 0.02)
WHITE = (0.95, 0.95, 0.95)
BASE = (0.08, 0.08, 0.08)


def _frustum(stage, path, r0, r1, z0, z1, color, n=32):
    m = UsdGeom.Mesh.Define(stage, path)
    pts, idx, cnt = [], [], []
    for k in range(n):
        a = 2 * math.pi * k / n
        pts.append(Gf.Vec3f(r0 * math.cos(a), r0 * math.sin(a), z0))
        pts.append(Gf.Vec3f(r1 * math.cos(a), r1 * math.sin(a), z1))
    for k in range(n):
        a0, b0 = 2 * k, 2 * k + 1
        a1, b1 = 2 * ((k + 1) % n), 2 * ((k + 1) % n) + 1
        idx += [a0, a1, b1, b0]
        cnt.append(4)
    m.CreatePointsAttr(Vt.Vec3fArray(pts))
    m.CreateFaceVertexIndicesAttr(idx)
    m.CreateFaceVertexCountsAttr(cnt)
    m.CreateDisplayColorAttr([Gf.Vec3f(*color)])
    m.CreateDoubleSidedAttr(True)
    return m


def make_cone(stage, path, height=0.05, radius=0.013, base=0.03, base_h=0.005, mass=0.03):
    xf = UsdGeom.Xform.Define(stage, path)
    prim = xf.GetPrim()
    UsdPhysics.RigidBodyAPI.Apply(prim)
    UsdPhysics.MassAPI.Apply(prim).CreateMassAttr(mass)

    b = UsdGeom.Cube.Define(stage, path + '/base')
    b.CreateSizeAttr(1.0)
    bx = UsdGeom.Xformable(b.GetPrim())
    bx.AddTranslateOp().Set(Gf.Vec3d(0, 0, base_h / 2))
    bx.AddScaleOp().Set(Gf.Vec3f(base, base, base_h))
    b.CreateDisplayColorAttr([Gf.Vec3f(*BASE)])
    UsdPhysics.CollisionAPI.Apply(b.GetPrim())

    c = UsdGeom.Cone.Define(stage, path + '/body')
    c.CreateHeightAttr(height)
    c.CreateRadiusAttr(radius)
    c.CreateAxisAttr('Z')
    UsdGeom.Xformable(c.GetPrim()).AddTranslateOp().Set(Gf.Vec3d(0, 0, base_h + height / 2))
    c.CreateDisplayColorAttr([Gf.Vec3f(*ORANGE)])
    UsdPhysics.CollisionAPI.Apply(c.GetPrim())

    def r_at(z):  # 몸통 반지름 (받침 위 높이 z)
        return radius * (1 - z / height)
    eps = 0.0006
    for k, (f0, f1) in enumerate(((0.38, 0.52), (0.62, 0.72))):  # 흰 반사띠 2줄
        z0, z1 = f0 * height, f1 * height
        _frustum(stage, f'{path}/band{k}', r_at(z0) + eps, r_at(z1) + eps, base_h + z0, base_h + z1, WHITE)
    return prim
