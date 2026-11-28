"""웹 UI: 시점 전환 + 장면 도구 (물체·조명·바닥). USD/물리 변경은 반드시 Isaac 메인 루프에서 해야 하므로
HTTP 요청은 큐에 넣고 SceneTools.process() 가 매 프레임 처리한다.

시점(view): fixed(기본 3인칭) / chase(뒤따라가기) / top(위에서) / side(옆) / orbit(마우스로 회전·확대) /
            gripper(그리퍼 근접) / onboard(로봇 카메라 크게)
물체: box, cylinder, person(사람 크기 1.7 m 실루엣), cone. 움직이지 않는(고정) 충돌체 + 그림자.
조명: sun(방향광), dome(하늘), spot(스포트), point(점광원), headlight(로봇 카메라에 붙은 전조등)
프리셋: default, dim(어둡게), harsh(강한 옆빛), night(밤 + 전조등)
바닥: normal, dark, bright, warm, cool, faded(선 흐리게), noisy(얼룩)
"""
import math
import os
import queue
import threading

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
VIEWS = ('fixed', 'chase', 'top', 'side', 'orbit', 'gripper', 'onboard')
FLOORS = ('normal', 'dark', 'bright', 'warm', 'cool', 'faded', 'noisy')
PRESETS = ('default', 'dim', 'harsh', 'night')


class SceneTools:
    def __init__(self, stage, world, robot, usd_camera, look_at_quat, mat_png, cam_link, tool_fn):
        self.stage, self.world, self.robot = stage, world, robot
        self.usd_camera, self.look_at_quat = usd_camera, look_at_quat
        self.mat_png, self.cam_link, self.tool_fn = mat_png, cam_link, tool_fn
        self.q = queue.Queue()
        self.lock = threading.Lock()
        # orbit: Gazebo 처럼 회전(az, el)·확대(dist)·이동(center). follow=True 면 회전 중심이 로봇을 따라감
        self.view = {'mode': 'fixed', 'az': -40.0, 'el': 25.0, 'dist': 0.9, 'follow': True, 'center': [0.0, 0.0, 0.08]}
        self.objects = {}  # id -> dict
        self.next_id = 1
        self.lights = {}
        self.floor = 'normal'
        self.preset = 'default'
        self.msg = ''

    # ---------------- HTTP 쪽 (스레드)
    def submit(self, cmd):
        self.q.put(cmd)
        return {'ok': True}

    def state(self):
        with self.lock:
            return {'view': self.view, 'objects': list(self.objects.values()), 'lights': self.lights,
                    'floor': self.floor, 'preset': self.preset, 'msg': self.msg,
                    'views': VIEWS, 'floors': FLOORS, 'presets': PRESETS}

    # ---------------- 메인 루프
    def process(self):
        while True:
            try:
                c = self.q.get_nowait()
            except queue.Empty:
                break
            try:
                getattr(self, '_' + c['op'])(c)
                self.msg = ''
            except Exception as e:  # noqa
                self.msg = f'{c.get("op")}: {type(e).__name__}: {e}'
                print('[scene]', self.msg, flush=True)

    def camera_pose(self):
        """현재 시점의 (eye, target, hfov) 또는 None(onboard)."""
        v = self.view
        pos, quat = self.robot.get_world_pose()
        pos = np.asarray(pos, float)
        w, x, y, z = map(float, quat)
        yaw = math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
        fwd = np.array([math.cos(yaw), math.sin(yaw), 0.0])
        left = np.array([-math.sin(yaw), math.cos(yaw), 0.0])
        c = pos + np.array([0, 0, 0.08])
        m = v['mode']
        if m == 'chase':
            return c - 0.55 * fwd + np.array([0, 0, 0.30]), c + 0.25 * fwd, 1.0
        if m == 'top':
            return c + np.array([0.001, 0, 1.1]), c, 1.0
        if m == 'side':
            return c + 0.7 * left + np.array([0, 0, 0.12]), c, 0.9
        if m == 'orbit':
            with self.lock:
                if v['follow']:
                    v['center'] = [round(float(a), 4) for a in c]
                cc = np.asarray(v['center'], float)
                az, el, d = math.radians(v['az']), math.radians(v['el']), v['dist']
            off = np.array([math.cos(el) * math.cos(az), math.cos(el) * math.sin(az), math.sin(el)]) * d
            return cc + off, cc, 0.9
        if m == 'gripper':
            t = np.asarray(self.tool_fn(), float)
            return t + 0.16 * left - 0.05 * fwd + np.array([0, 0, 0.06]), t, 0.8
        return None

    def _view(self, c):
        with self.lock:
            if c.get('mode') in VIEWS:
                self.view['mode'] = c['mode']
            for k, lo, hi in (('az', -3600, 3600), ('el', -10, 89), ('dist', 0.12, 6.0)):
                if k in c:
                    self.view[k] = max(lo, min(hi, float(c[k])))
            if c.get('follow'):  # 다시 로봇 따라가기
                self.view['follow'] = True
            if 'pan' in c:  # 화면 끌기(px) -> 회전 중심을 바닥과 평행하게 이동 (화면이 마우스를 따라 움직이도록)
                dx, dy = (float(a) for a in c['pan'])
                az = math.radians(self.view['az'])
                right = np.array([-math.sin(az), math.cos(az), 0.0])  # 화면 오른쪽 (카메라가 fwd 를 볼 때)
                fwd = np.array([-math.cos(az), -math.sin(az), 0.0])
                k = self.view['dist'] * 0.0022
                cc = np.asarray(self.view['center'], float) - right * dx * k + fwd * dy * k
                self.view['center'] = [round(float(a), 4) for a in cc]
                self.view['follow'] = False

    # ---- 물체
    def _add(self, c):
        from isaacsim.core.api.objects import FixedCuboid, FixedCylinder, FixedCone
        kind = c.get('kind', 'box')
        oid = self.next_id
        self.next_id += 1
        x, y = float(c.get('x', 0.35)), float(c.get('y', -0.15))
        if c.get('front'):  # 로봇 앞 dist m 에 놓기 (충돌 회피 데이터 수집용)
            pos, quat = self.robot.get_world_pose()
            w, qx, qy, qz = map(float, quat)
            yaw = math.atan2(2 * (w * qz + qx * qy), 1 - 2 * (qy * qy + qz * qz))
            d = float(c.get('dist', 0.22)) + float(c.get('lateral', 0) or 0) * 0
            lat = float(c.get('lateral', 0) or 0)
            x = float(pos[0]) + d * math.cos(yaw) - lat * math.sin(yaw)
            y = float(pos[1]) + d * math.sin(yaw) + lat * math.cos(yaw)
        col = np.array(c.get('color', [0.85, 0.55, 0.15]), float)
        path = f'/World/obst_{oid}'
        if kind == 'box':
            s = float(c.get('size', 0.06))
            self.world.scene.add(FixedCuboid(path, name=f'obst_{oid}', position=np.array([x, y, s / 2]),
                                             scale=np.array([s, s, s]), size=1.0, color=col))
            h = s
        elif kind == 'cylinder':
            r, h = float(c.get('radius', 0.03)), float(c.get('height', 0.10))
            self.world.scene.add(FixedCylinder(path, name=f'obst_{oid}', position=np.array([x, y, h / 2]),
                                               radius=r, height=h, color=col))
        elif kind == 'cone':
            r, h = float(c.get('radius', 0.04)), float(c.get('height', 0.10))
            self.world.scene.add(FixedCone(path, name=f'obst_{oid}', position=np.array([x, y, h / 2]),
                                           radius=r, height=h, color=col))
        elif kind == 'person':
            h = 1.7  # 사람 크기 실루엣 (몸통 + 머리)
            self.world.scene.add(FixedCuboid(path, name=f'obst_{oid}', position=np.array([x, y, 0.75]),
                                             scale=np.array([0.25, 0.45, 1.5]), size=1.0,
                                             color=np.array([0.2, 0.2, 0.22])))
            from pxr import UsdGeom, Gf
            head = UsdGeom.Sphere.Define(self.stage, path + '_head')
            head.CreateRadiusAttr(0.11)
            head.AddTranslateOp().Set(Gf.Vec3d(x, y, 1.6))
            head.CreateDisplayColorAttr([Gf.Vec3f(0.2, 0.2, 0.22)])
        else:
            raise ValueError('kind')
        with self.lock:
            self.objects[oid] = {'id': oid, 'kind': kind, 'x': x, 'y': y, 'yaw': 0.0, 'path': path}

    def _move(self, c):
        oid = int(c['id'])
        o = self.objects[oid]
        x, y = float(c.get('x', o['x'])), float(c.get('y', o['y']))
        yaw = float(c.get('yaw', o['yaw']))
        obj = self.world.scene.get_object(f'obst_{oid}')
        p, _ = obj.get_world_pose()
        obj.set_world_pose(np.array([x, y, p[2]]),
                           np.array([math.cos(math.radians(yaw) / 2), 0, 0, math.sin(math.radians(yaw) / 2)]))
        if o['kind'] == 'person':
            from pxr import UsdGeom, Gf
            hp = self.stage.GetPrimAtPath(o['path'] + '_head')
            UsdGeom.Xformable(hp).GetOrderedXformOps()[0].Set(Gf.Vec3d(x, y, 1.6))
        with self.lock:
            o.update(x=x, y=y, yaw=yaw)

    def _remove(self, c):
        oid = int(c['id'])
        o = self.objects.pop(oid)
        self.world.scene.remove_object(f'obst_{oid}')
        if self.stage.GetPrimAtPath(o['path'] + '_head'):
            self.stage.RemovePrim(o['path'] + '_head')

    def _clear(self, c):
        for oid in list(self.objects):
            self._remove({'id': oid})

    # ---- 조명
    def _light(self, c):
        from pxr import UsdLux, UsdGeom, Gf
        name = c['name']
        paths = {'sun': '/World/sun', 'dome': '/World/dome', 'spot': '/World/spot', 'point': '/World/point',
                 'headlight': self.cam_link + '/headlight'}
        path = paths[name]
        prim = self.stage.GetPrimAtPath(path)
        if not prim:
            if name == 'spot':
                L = UsdLux.SphereLight.Define(self.stage, path)
                L.CreateRadiusAttr(0.02)
                UsdLux.ShapingAPI.Apply(L.GetPrim()).CreateShapingConeAngleAttr(35)
                xf = UsdGeom.Xformable(L.GetPrim())
                xf.AddTranslateOp().Set(Gf.Vec3d(0.6, -0.6, 0.8))
                xf.AddRotateXYZOp().Set(Gf.Vec3f(45, 0, 45))
            elif name == 'point':
                L = UsdLux.SphereLight.Define(self.stage, path)
                L.CreateRadiusAttr(0.03)
                UsdGeom.Xformable(L.GetPrim()).AddTranslateOp().Set(Gf.Vec3d(-0.3, 0.3, 0.5))
            elif name == 'headlight':  # 로봇 카메라 방향(+X)으로 비추는 전조등
                L = UsdLux.SphereLight.Define(self.stage, path)
                L.CreateRadiusAttr(0.01)
                UsdLux.ShapingAPI.Apply(L.GetPrim()).CreateShapingConeAngleAttr(40)
                UsdGeom.Xformable(L.GetPrim()).AddRotateXYZOp().Set(Gf.Vec3f(0, -90, 0))  # -Z 를 +X 로
            prim = self.stage.GetPrimAtPath(path)
        L = UsdLux.LightAPI(prim)
        if 'intensity' in c:
            L.CreateIntensityAttr().Set(float(c['intensity']))
        if 'color' in c:
            L.CreateColorAttr().Set(Gf.Vec3f(*map(float, c['color'])))
        if 'on' in c:
            img = UsdGeom.Imageable(prim)
            img.MakeVisible() if c['on'] else img.MakeInvisible()
        if 'angle' in c and name in ('sun', 'spot'):  # 고도/방위 (deg)
            el, az = map(float, c['angle'])
            xf = UsdGeom.Xformable(prim)
            ops = [o for o in xf.GetOrderedXformOps() if o.GetOpType() == UsdGeom.XformOp.TypeRotateXYZ]
            rot = Gf.Vec3f(-(90 - el), 0, az)
            (ops[0] if ops else xf.AddRotateXYZOp()).Set(rot)
        with self.lock:
            d = self.lights.setdefault(name, {})
            d.update({k: c[k] for k in ('intensity', 'color', 'on', 'angle') if k in c})

    def _preset(self, c):
        p = c['name']
        base = [('sun', {'on': True, 'intensity': 2500, 'color': [1, 1, 1], 'angle': [55, 15]}),
                ('dome', {'on': True, 'intensity': 900, 'color': [1, 1, 1]}),
                ('spot', {'on': False}), ('point', {'on': False}), ('headlight', {'on': False})]
        if p == 'dim':
            base[0][1].update(intensity=600)
            base[1][1].update(intensity=200)
        elif p == 'harsh':
            base[0][1].update(intensity=6000, angle=[12, 90], color=[1, 0.93, 0.82])
            base[1][1].update(intensity=150)
        elif p == 'night':
            base[0][1].update(on=False)
            base[1][1].update(intensity=25, color=[0.6, 0.7, 1.0])
            base[4] = ('headlight', {'on': True, 'intensity': 60000, 'color': [1, 0.97, 0.9]})
        for name, kw in base:
            self._light(dict(name=name, **kw))
        with self.lock:
            self.preset = p

    # ---- 바닥
    def _floor(self, c):
        import cv2
        from pxr import UsdShade, Sdf, Gf
        f = c['name']
        tex = UsdShade.Shader(self.stage.GetPrimAtPath('/World/ssafy_mat_material/tex'))
        scale = {'normal': (1, 1, 1), 'dark': (0.45, 0.45, 0.45), 'bright': (1.25, 1.25, 1.25),
                 'warm': (1.1, 0.95, 0.75), 'cool': (0.8, 0.95, 1.15)}.get(f, (1, 1, 1))
        png = self.mat_png
        if f != 'normal':  # 텍스처 이미지를 직접 바꿔서 저장 (USD scale 입력은 RTX 에서 잘 안 먹음)
            img = cv2.imread(self.mat_png)
            if f in ('dark', 'bright', 'warm', 'cool'):
                img = np.clip(img.astype(np.float32) * np.array(scale[::-1], np.float32), 0, 255).astype(np.uint8)
                scale = (1, 1, 1)
            elif f == 'faded':  # 검은 선을 회색으로 흐리게
                img = cv2.addWeighted(img, 0.55, np.full_like(img, 235), 0.45, 0)
            else:  # 얼룩·조명 불균일
                h, w = img.shape[:2]
                n = cv2.resize(np.random.default_rng(1).normal(0, 1, (12, 12)).astype(np.float32), (w, h),
                               interpolation=cv2.INTER_CUBIC)
                img = np.clip(img.astype(np.float32) * (1 + 0.18 * n[..., None]), 0, 255).astype(np.uint8)
            png = os.path.join(HERE, 'datasets', f'floor_{f}.png')
            os.makedirs(os.path.dirname(png), exist_ok=True)
            cv2.imwrite(png, img)
        tex.GetInput('file').Set(Sdf.AssetPath(png.replace('\\', '/')))
        inp = tex.GetInput('scale') or tex.CreateInput('scale', Sdf.ValueTypeNames.Float4)
        inp.Set(Gf.Vec4f(scale[0], scale[1], scale[2], 1))
        with self.lock:
            self.floor = f


class SceneRoutes:
    def __init__(self, tools):
        self.t = tools

    def get(self, h):
        if h.path.startswith('/scene/state'):
            h._json(self.t.state())
            return True
        return False

    def post(self, h, b):
        if not h.path.startswith('/scene/') or not isinstance(b, dict):
            return False
        op = h.path.split('/')[2]
        if op not in ('view', 'add', 'move', 'remove', 'clear', 'light', 'preset', 'floor'):
            return False
        if op == 'floor' and b.get('name') not in FLOORS or op == 'preset' and b.get('name') not in PRESETS:
            h._json({'error': 'name'}, 400)
            return True
        h._json(self.t.submit(dict(b, op=op)))
        return True
