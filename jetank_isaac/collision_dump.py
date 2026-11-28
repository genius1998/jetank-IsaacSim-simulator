"""Isaac 스테이지의 실제 충돌 형상을 조사해서 표(collision_report.md)와 비교 이미지를 저장한다.

jetank_isaac.py --dump_collision <폴더> 에서 호출. 시뮬 동작은 바꾸지 않는다.
- 링크별 충돌 prim: 종류(Mesh/Cube/Cylinder), PhysX 근사(approximation), 꼭짓점 수
- 메시 충돌은 볼록 껍질(convex hull)로 쿠킹되므로 같은 껍질을 직접 계산해서 빨간 메시로 그린다
- STL 원본 부피 대비 볼록 껍질 부피(= 얼마나 '부풀려졌는지')
"""
import os
import re

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
MESH_DIR = os.path.join(os.path.dirname(HERE), 'jetank_gazebo', 'jetank_gazebo', 'meshes')


def _gf_pose(pos, quat_wxyz):
    from pxr import Gf
    m = Gf.Matrix4d(1.0)
    w, x, y, z = map(float, quat_wxyz)
    m.SetRotateOnly(Gf.Quatd(w, Gf.Vec3d(x, y, z)))
    m.SetTranslateOnly(Gf.Vec3d(*map(float, pos)))
    return m


def _link_of(prim):
    from pxr import UsdPhysics
    p = prim.GetParent()
    while p and p.IsValid() and not p.IsPseudoRoot():
        if p.HasAPI(UsdPhysics.RigidBodyAPI):
            return p
        p = p.GetParent()
    return None


def _local_points(prim):
    """prim 자기 좌표계의 점들 (Mesh 는 꼭짓점, Cube/Cylinder 는 표면 샘플)."""
    from pxr import UsdGeom
    t = prim.GetTypeName()
    if t == 'Mesh':
        return np.array(UsdGeom.Mesh(prim).GetPointsAttr().Get(), float)
    if t == 'Cube':
        s = UsdGeom.Cube(prim).GetSizeAttr().Get() / 2.0
        return np.array([[x, y, z] for x in (-s, s) for y in (-s, s) for z in (-s, s)], float)
    if t == 'Cylinder':
        c = UsdGeom.Cylinder(prim)
        r, h, ax = c.GetRadiusAttr().Get(), c.GetHeightAttr().Get(), c.GetAxisAttr().Get()
        a = np.linspace(0, 2 * np.pi, 32, endpoint=False)
        ring = np.stack([r * np.cos(a), r * np.sin(a)], 1)
        pts = []
        for zz in (-h / 2, h / 2):
            for u, v in ring:
                pts.append({'X': (zz, u, v), 'Y': (u, zz, v)}.get(ax, (u, v, zz)))
        return np.array(pts, float)
    if t == 'Sphere':
        r = UsdGeom.Sphere(prim).GetRadiusAttr().Get()
        g = np.random.default_rng(0).normal(size=(200, 3))
        return r * g / np.linalg.norm(g, axis=1, keepdims=True)
    return None


_cook_logged = [False]


def _vhacd(wpts, tri, prm):
    """omni.convexdecomposition(= PhysX 가 쓰는 V-HACD) 로 같은 파라미터 분해. 월드 좌표 조각 리스트."""
    from omni.convexdecomposition.bindings import _convexdecomposition as cd
    import time
    iface = cd.acquire_convexdecomposition_interface()
    sm = cd.SimpleMesh()
    sm.vertices = [float(v) for v in wpts.reshape(-1)]
    sm.indices = [int(v) for v in tri.reshape(-1)]
    mp = cd.Parameters()
    mp.max_convex_hull_count = prm['hulls']
    mp.max_hull_vertices = 64
    mp.voxel_resolution = prm['voxel']
    mp.error_percentage = prm['err']
    h = iface.create_vhacd()
    iface.begin_vhacd(h, sm, mp)
    t0 = time.time()
    while not iface.is_complete(h) and time.time() - t0 < 120:
        time.sleep(0.05)
    out = []
    for k in range(iface.get_convex_hull_count(h)):
        o = cd.SimpleMesh()
        if iface.get_convex_hull(h, k, o):
            v = np.array(o.vertices, float).reshape(-1, 3)
            if len(v) >= 4:
                out.append(v)
    iface.release_vhacd(h)
    return out


def _physx_volumes(stage, root):
    """PhysX 가 실제 만든 콜라이더의 부피 (prim 경로 -> m³). 쿠킹 결과를 그대로 반영."""
    import omni.usd
    from omni.physx import get_physx_property_query_interface
    from omni.physx.bindings._physx import PhysxPropertyQueryMode
    from pxr import PhysicsSchemaTools, Usd, UsdPhysics
    q = get_physx_property_query_interface()
    sid = omni.usd.get_context().get_stage_id()
    vols = {}

    def col(r):
        vols[PhysicsSchemaTools.intToSdfPath(r.path_id).pathString] = r.volume

    for p in Usd.PrimRange(stage.GetPrimAtPath(root)):
        if p.HasAPI(UsdPhysics.RigidBodyAPI):
            q.query_prim(stage_id=sid, prim_id=PhysicsSchemaTools.sdfPathToInt(p.GetPath()),
                         query_mode=PhysxPropertyQueryMode.QUERY_RIGID_BODY_WITH_COLLIDERS, timeout_ms=10000,
                         collider_fn=col)
    return vols

def _stl_stats(name):
    import trimesh
    path = os.path.join(MESH_DIR, name)
    if not os.path.isfile(path):
        return None
    m = trimesh.load(path, force='mesh')
    hull = m.convex_hull.volume
    vol = abs(m.volume) if m.is_watertight else float('nan')
    return {'faces': len(m.faces), 'watertight': m.is_watertight, 'vol': vol, 'hull': hull,
            'ratio': (hull / vol) if vol and vol == vol else float('nan')}


def dump_collision(out_dir, stage, root, world, robot, targets, send, idx, grip_joints, grip_open,
                   Camera, usd_camera, look_at_quat, set_pinhole, rgba_to_bgr, urdf_text, dec_hulls=32):
    import cv2
    from pxr import Gf, Usd, UsdGeom, UsdPhysics, Vt
    from scipy.spatial import ConvexHull
    from isaacsim.core.prims import SingleXFormPrim

    os.makedirs(out_dir, exist_ok=True)

    # 집기 직전 자세 + 그리퍼 활짝 (손가락 모양이 잘 보이게)
    targets.update({'arm_yaw_joint': 0.0, 'arm_shoulder_joint': 0.389, 'arm_elbow_joint': 0.994})
    for j in grip_joints:
        targets[j] = grip_open
    for _ in range(240):
        send()
        world.step(render=False)

    # ---- 충돌 prim 수집 (인스턴스 프록시 안까지)
    rows, hulls = [], []
    mass_urdf = {m.group(1): float(m.group(2)) for m in
                 re.finditer(r'<link name="([^"]+)">\s*<inertial>.*?<mass value="([0-9.eE+-]+)"', urdf_text, re.S)}
    link_pose_cache = {}
    physx_vol = _physx_volumes(stage, root)
    print('[dump] physx colliders', len(physx_vol), flush=True)
    dec_params = {'hulls': dec_hulls, 'voxel': 500000, 'err': 2.0}
    for prim in Usd.PrimRange(stage.GetPrimAtPath(root), Usd.TraverseInstanceProxies()):
        if not prim.HasAPI(UsdPhysics.CollisionAPI):
            continue
        link = _link_of(prim)
        if link is None:
            continue
        lp = link.GetPath().pathString
        if lp not in link_pose_cache:
            link_pose_cache[lp] = SingleXFormPrim(lp).get_world_pose()
        enabled = UsdPhysics.CollisionAPI(prim).GetCollisionEnabledAttr().Get()
        if enabled is False:
            continue
        t = prim.GetTypeName()
        # Xform 에 CollisionAPI 가 붙은 경우: 그 아래 Mesh 들이 실제 형상 (PhysX 는 자손 메시 전부를 쓴다)
        geoms = [prim] if t in ('Mesh', 'Cube', 'Cylinder', 'Sphere', 'Capsule') else \
            [d for d in Usd.PrimRange(prim, Usd.TraverseInstanceProxies()) if d.GetTypeName() == 'Mesh']
        approx = 'primitive'
        approx_set = set()
        for q in [prim] + geoms:
            if q.HasAPI(UsdPhysics.MeshCollisionAPI):
                approx_set.add(str(UsdPhysics.MeshCollisionAPI(q).GetApproximationAttr().Get()))
        if any(g.GetTypeName() == 'Mesh' for g in geoms):
            approx = ','.join(sorted(approx_set)) or 'none (동적 바디 -> convexHull 로 처리)'
        schemas = ','.join(s for s in prim.GetAppliedSchemas() if 'Collision' in s or 'Convex' in s or 'SDF' in s)
        # 링크 기준 상대 변환(USD 저작값, 고정) x 링크의 현재 월드 포즈(Fabric 반영)
        tc = Usd.TimeCode.Default()
        link_inv = UsdGeom.Xformable(link).ComputeLocalToWorldTransform(tc).GetInverse()
        link_now = _gf_pose(*link_pose_cache[lp])
        allp, pieces = [], []
        for g in geoms:
            pts = _local_points(g)
            if pts is None:
                continue
            now = UsdGeom.Xformable(g).ComputeLocalToWorldTransform(tc) * link_inv * link_now
            gw = [list(now.Transform(Gf.Vec3d(*p))) for p in pts]
            allp += gw
            if 'convexDecomposition' in approx and g.GetTypeName() == 'Mesh':
                tri = np.array(UsdGeom.Mesh(g).GetFaceVertexIndicesAttr().Get(), int)
                pieces += _vhacd(np.array(gw), tri, dec_params)
        wpts = np.array(allp) if allp else None
        nverts = len(allp)
        vol = physx_vol.get(prim.GetPath().pathString)
        t = f'{t}({len(geoms)} mesh)' if t == 'Xform' else t
        if pieces:  # PhysX 와 같은 V-HACD 파라미터로 분해한 조각들
            for c in pieces:
                try:
                    hulls.append((link.GetName(), c, ConvexHull(c).simplices))
                except Exception:
                    pass
            rows.append({'link': link.GetName(), 'prim': prim.GetName(), 'type': t, 'approx': approx,
                         'enabled': enabled, 'nverts': nverts, 'hullv': f'조각 {len(pieces)}개', 'vol': vol,
                         'ext': (np.ptp(wpts, 0) * 1000).round(1).tolist()})
            continue
        t = f'{t}({len(geoms)} mesh)' if t == 'Xform' else t
        approx = f'{approx} [{schemas}]' if schemas else approx
        hull_info = ''
        if wpts is not None and len(wpts) >= 4:
            try:
                h = ConvexHull(wpts)
                hulls.append((link.GetName(), wpts, h.simplices))
                hull_info = f'{len(h.vertices)}'
            except Exception as e:  # 평면 등
                hull_info = f'실패 {e.__class__.__name__}'
        rows.append({'link': link.GetName(), 'prim': prim.GetName(), 'type': t, 'approx': approx,
                     'enabled': enabled, 'nverts': nverts, 'hullv': hull_info, 'vol': physx_vol.get(prim.GetPath().pathString),
                     'ext': (np.ptp(wpts, 0) * 1000).round(1).tolist() if wpts is not None else ''})

    # ---- 질량
    view = robot._articulation_view
    try:
        masses = np.array(view.get_body_masses()).reshape(-1)
        body_names = list(view.body_names)
    except Exception:
        masses, body_names = [], []

    # ---- 보고서
    lines = ['# Isaac Sim JETANK 충돌 형상 (실제 스테이지)', '',
             '| 링크 | 충돌 prim | 종류 | PhysX 근사 | 사용 | 원본 점 수 | 껍질/조각 | PhysX 충돌 부피 cm³ | 크기 x,y,z (mm, 월드) |',
             '|---|---|---|---|---|---|---|---|---|']
    for r in rows:
        lines.append(f"| {r['link']} | {r['prim']} | {r['type']} | {r['approx']} | {r['enabled']} | {r['nverts']} | "
                     f"{r['hullv']} | {('%.2f' % (r['vol'] * 1e6)) if r.get('vol') else ''} | {r['ext']} |")
    lines += ['', '## STL 원본 vs 볼록 껍질 부피', '', '| STL | 면 수 | 닫힌 메시 | 부피 cm³ | 껍질 부피 cm³ | 껍질/원본 |',
              '|---|---|---|---|---|---|']
    for f in sorted(os.listdir(MESH_DIR)) if os.path.isdir(MESH_DIR) else []:
        if f.lower().endswith('.stl'):
            s = _stl_stats(f)
            if s:
                k = 1e6 if s['hull'] < 1 else 1e-3  # m³ 또는 mm³ 단위 추정 -> cm³
                lines.append(f"| {f} | {s['faces']} | {s['watertight']} | {s['vol'] * k:.2f} | {s['hull'] * k:.2f} | "
                             f"{s['ratio']:.2f} |")
    lines += ['', '## 링크 질량 (kg)', '', '| 링크 | URDF | Isaac |', '|---|---|---|']
    for n, m in zip(body_names, masses):
        lines.append(f'| {n} | {mass_urdf.get(n, "")} | {float(m):.4f} |')
    open(os.path.join(out_dir, 'collision_report.md'), 'w', encoding='utf-8').write('\n'.join(lines) + '\n')
    print('\n'.join(lines), flush=True)

    # ---- 빨간 껍질 메시 (렌더 전용, 물리 없음)
    viz = UsdGeom.Xform.Define(stage, '/World/colviz')
    for i, (ln, wpts, simp) in enumerate(hulls):
        m = UsdGeom.Mesh.Define(stage, f'/World/colviz/h{i}_{ln}')
        m.CreatePointsAttr(Vt.Vec3fArray([Gf.Vec3f(*p) for p in wpts]))
        m.CreateFaceVertexCountsAttr([3] * len(simp))
        m.CreateFaceVertexIndicesAttr([int(v) for v in simp.reshape(-1)])
        m.CreateDoubleSidedAttr(True)
        m.CreateSubdivisionSchemeAttr('none')
        col = [(1.0, 0.05, 0.05), (0.72, 0.02, 0.03), (0.95, 0.12, 0.25)][i % 3]
        m.CreateDisplayColorAttr([Gf.Vec3f(*col)])

    def vis(path, on):
        p = stage.GetPrimAtPath(path)
        if p and p.IsValid():
            img = UsdGeom.Imageable(p)
            img.MakeVisible() if on else img.MakeInvisible()

    # ---- 카메라
    gc = np.mean([SingleXFormPrim(p).get_world_pose()[0] for p in
                  [r.GetPath().pathString for r in Usd.PrimRange(stage.GetPrimAtPath(root))
                   if r.GetName() in ('GRIPPER_L2', 'GRIPPER_R2', 'GRIPPER_BASE')]], axis=0)
    rb = np.array(robot.get_world_pose()[0], float)
    shots = {
        'overview': ((rb[0] + 0.42, rb[1] - 0.40, 0.30), (rb[0] + 0.06, rb[1], 0.08), 0.85),
        'gripper': (tuple(gc + np.array([0.10, -0.11, 0.06])), tuple(gc), 0.55),
        'gripper_front': (tuple(gc + np.array([0.15, 0.0, 0.02])), tuple(gc), 0.55),
    }
    cams = {}
    for k, (eye, tgt, hfov) in shots.items():
        path = f'/World/dbg_{k}'
        usd_camera(stage, path, eye, look_at_quat(eye, tgt))
        set_pinhole(stage.GetPrimAtPath(path), hfov, 1280, 720, near=0.005)
        c = Camera(prim_path=path, resolution=(1280, 720))
        c.initialize()
        cams[k] = c

    def grab():
        for _ in range(12):
            world.render()
        return {k: rgba_to_bgr(c.get_rgba()) for k, c in cams.items()}

    vis('/World/colviz', False)
    vis_a = grab()
    for p in (root, '/World/ssafy_mat', '/World/ground', '/World/pick_cube'):
        vis(p, False)
    vis('/World/colviz', True)
    col_b = grab()

    saved = []
    for k in shots:
        a, b = vis_a[k], col_b[k]
        if a is None or b is None or a.size == 0 or b.size == 0:
            print('[dump] 이미지 없음', k, flush=True)
            continue
        bi = b.astype(int)
        mask = ((bi.max(2) - bi.min(2)) > 45).astype(np.uint8) * 255  # 배경(회색) 이 아닌 곳 = 충돌 형상
        over = a.copy()
        red = np.zeros_like(a)
        red[:] = (30, 30, 235)
        over[mask > 0] = (0.45 * a[mask > 0] + 0.55 * red[mask > 0]).astype(np.uint8)
        outline = a.copy()
        cnts, _ = cv2.findContours(mask, cv2.RETR_LIST, cv2.CHAIN_APPROX_NONE)
        cv2.drawContours(outline, cnts, -1, (0, 0, 255), 2)
        panels = [(a, 'visual (STL)'), (b, 'collision (PhysX)'),
                  (over, 'overlay'), (outline, 'collision outline on visual')]
        tiles = []
        for img, label in panels:
            t = cv2.resize(img, (960, 540))
            cv2.putText(t, label, (14, 34), cv2.FONT_HERSHEY_SIMPLEX, 0.9, (20, 20, 20), 4, cv2.LINE_AA)
            cv2.putText(t, label, (14, 34), cv2.FONT_HERSHEY_SIMPLEX, 0.9, (255, 255, 255), 2, cv2.LINE_AA)
            tiles.append(t)
        grid = np.vstack([np.hstack(tiles[:2]), np.hstack(tiles[2:])])
        out = os.path.join(out_dir, f'isaac_collision_{k}.png')
        cv2.imwrite(out, grid)
        saved.append(out)
    print('[dump] saved', saved, flush=True)
