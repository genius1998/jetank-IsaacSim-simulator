"""색상 큐브 분류 미션 (jetank_isaac.py road 시나리오의 --sort 1).

선 따라 달리다가 → 카메라로 빨강/초록/파랑 큐브를 찾으면 → 옆에 왔을 때 멈추고 → 팔을 돌려 카메라로 다시 보고
→ 팔(IK)로 집고 → 다시 선을 따라 같은 색 수거함까지 가서 → 넣고 → 다음 큐브. 큐브 3개를 다 넣으면 끝.

실물에서 그대로 쓸 수 있는 정보만 쓴다:
- 카메라: 실물과 같은 224x224 어안 영상 (--look real 톤, --real 1 이면 0.12 s 지연 + 노이즈) 에서 HSV 색 검출.
  어안 픽셀 → (fisheye 맵) → 핀홀 픽셀 → 광선 → 차체 기준 바닥면(큐브 중심 높이)과 교점 = 큐브 위치.
  카메라 외부 파라미터(차체 기준 위치·각도)는 시작할 때 한 번만 잰다 (= 실물의 캘리브레이션).
- JETANK 카메라는 팔 회전대(ARM_LOWER)에 붙어 있어서 팔 yaw 와 같이 돈다.
  → 달릴 때는 팔 yaw 0 (카메라 정면, 선 추종), 큐브 옆에 멈추면 팔을 큐브 쪽으로 돌려 카메라로 한 번 더 보고 위치를 다듬는다.
  → 큐브를 들고 달릴 때도 팔 yaw 0 + 팔을 위로 세운 자세 (카메라 시야를 가리지 않음).
- 위치 추적: 모터 명령 → 공칭 모터 모델(데드밴드·1차 지연·궤도 회전 효율)로 적분한 추측 항법(오도메트리).
  실제 차체 움직임은 sim_realism 의 좌우 편차까지 들어간 값이라 오도메트리와 조금씩 어긋난다.
- 큐브가 옆으로 오면 정면 카메라 시야 밖이라, 마지막으로 본 위치를 오도메트리로 옮겨 멈출 곳을 정한다.
- 집었는지 확인: 그리퍼 서보 각도 (물체가 있으면 끝까지 안 닫힘).

시뮬레이터 정답(큐브 실제 위치)은 로그·평가에만 쓴다.
"""
import collections
import math

import numpy as np

COLORS = {'red': (0.85, 0.06, 0.05), 'green': (0.06, 0.62, 0.12), 'blue': (0.05, 0.18, 0.85)}
DRAW = {'red': (40, 40, 255), 'green': (40, 220, 40), 'blue': (255, 120, 40)}
# 매트 위 자리: (이름, 선 위 대략 위치, 진행 방향 기준 옆(+왼쪽/-오른쪽), 선에서 떨어진 거리 m)
# 로봇은 시계 방향으로 돈다 (왼쪽 직선 북쪽 → 위 → 오른쪽 → 아래). 왼쪽 = 매트 바깥, 오른쪽 = 안쪽.
# 매트 색 사각형들은 선에서 ±11 cm 안이라, 큐브·수거함은 그 밖에 둔다.
# 실물 모델(best_steering_model_xy_test)은 선보다 약 7 cm 왼쪽으로 치우쳐 달려서 그만큼 반영 (TROUBLESHOOTING 참고).
CUBE_SPOTS = [('left', (-0.483, 0.08), +1, 0.25), ('top', (-0.05, 0.497), +1, 0.25), ('bottom', (0.20, -0.48), +1, 0.25)]
BIN_SPOTS = [(0.498, 0.16), (0.498, 0.03), (0.498, -0.10)]
BIN_SIDE, BIN_OFF = -1, 0.14
BIN_IN, BIN_WALL_H, BIN_T = 0.08, 0.04, 0.004
CUBE = 0.03
ARM_AXIS_X = 0.0445   # base_footprint 에서 팔 yaw 축까지 (앞쪽)
REACH = (0.155, 0.212)
UP_Q = (0.0, -0.7, 0.0)  # 팔을 위로 세운 자세 (yaw, shoulder, elbow)  # 바닥 큐브를 집을 수 있는 팔 반경 (yaw 축 기준, IK 로 확인)


def _spot(path, xy, side, off, yaw_jitter=0.0):
    i, _ = path.closest(np.array(xy))
    p, h = path.pose_at(i)
    n = np.array([-math.sin(h), math.cos(h)])  # 진행 방향 왼쪽
    q = p + side * off * n
    return float(q[0]), float(q[1]), h + yaw_jitter


def _quat_z(yaw):
    return np.array([math.cos(yaw / 2), 0.0, 0.0, math.sin(yaw / 2)])


def _rel_to_world(start, rel):
    sx, sy, syaw = start
    return (sx + math.cos(syaw) * rel[0] - math.sin(syaw) * rel[1], sy + math.sin(syaw) * rel[0] + math.cos(syaw) * rel[1])


def _add_cube(world, pm, col, x, y, yaw):
    from isaacsim.core.api.objects import DynamicCuboid
    return world.scene.add(DynamicCuboid(f'/World/sort_cube_{col}', name=f'sort_cube_{col}', size=CUBE, mass=0.02,
                                         position=np.array([x, y, CUBE / 2 + 0.002]), orientation=_quat_z(yaw),
                                         color=np.array(COLORS[col]), physics_material=pm))


def _add_bin(world, col, x, y, yaw):
    from isaacsim.core.api.objects import FixedCuboid
    R = np.array([[math.cos(yaw), -math.sin(yaw)], [math.sin(yaw), math.cos(yaw)]])
    o = BIN_IN / 2 + BIN_T / 2
    parts = [((0, 0), (BIN_IN + 2 * BIN_T, BIN_IN + 2 * BIN_T, BIN_T), BIN_T / 2),
             ((o, 0), (BIN_T, BIN_IN + 2 * BIN_T, BIN_WALL_H), BIN_WALL_H / 2),
             ((-o, 0), (BIN_T, BIN_IN + 2 * BIN_T, BIN_WALL_H), BIN_WALL_H / 2),
             ((0, o), (BIN_IN, BIN_T, BIN_WALL_H), BIN_WALL_H / 2),
             ((0, -o), (BIN_IN, BIN_T, BIN_WALL_H), BIN_WALL_H / 2)]
    for j, (dxy, sc, z) in enumerate(parts):
        c = R @ np.array(dxy)
        world.scene.add(FixedCuboid(f'/World/sort_bin_{col}/p{j}', name=f'sort_bin_{col}_{j}', size=1.0,
                                    position=np.array([x + c[0], y + c[1], z + 0.001]), orientation=_quat_z(yaw),
                                    scale=np.array(sc), color=np.array(COLORS[col]) * 0.9))


def build_scene(world, path, cfg, rng, start):
    """큐브 3개 (DynamicCuboid, 3 cm 20 g) + 수거함 3개 (FixedCuboid 바닥+벽 4개). world.reset() 전에 부른다.
    cfg: random | "cubes=red,green,blue;bins=blue,red,green" | "test:0.18" (팔 동작만 시험: 출발점 바로 옆 큐브 1개 + 반대편 수거함)"""
    from isaacsim.core.api.materials import PhysicsMaterial
    pm = PhysicsMaterial('/World/pm_sortcube', static_friction=2.0, dynamic_friction=2.0)
    cubes, truth = [], {'cubes': {}, 'bins': {}, 'test': None}
    if cfg.startswith(('test', 'eval')):
        ev = cfg.startswith('eval')
        lat = 0.18 if ev else (float(cfg.split(':')[1]) if ':' in cfg else 0.18)
        jit = 0.0 if ev else (float(cfg.split(':')[2]) if cfg.count(':') >= 2 else 0.0)
        cx, cy = _rel_to_world(start, (ARM_AXIS_X + 0.02, lat))
        cubes.append(('red', _add_cube(world, pm, 'red', cx, cy, start[2] + math.radians(jit))))
        truth['cubes']['red'] = (cx, cy, 'test')
        bx, by = _rel_to_world(start, (ARM_AXIS_X + 0.02, -0.20))
        _add_bin(world, 'red', bx, by, start[2])
        truth['bins']['red'] = (bx, by)
        truth['test'] = lat
        truth['start'] = start
        if ev:  # "eval:N" — 한 번 켠 Isaac 안에서 큐브 위치·각도를 바꿔 가며 N 번 집기·넣기
            truth['eval'] = int(cfg.split(':')[1]) if ':' in cfg else 40
        print(f'[sort] TEST: cube lateral {lat} m (yaw jitter {jit} deg), bin lateral -0.20 m', flush=True)
        return cubes, truth
    names = list(COLORS)
    jitter = cfg == 'jitter'  # 색 배치 무작위 + 큐브 자리(선에서 20~30 cm, 앞뒤 ±5 cm)·각도(±45도)도 무작위
    if cfg in ('random', 'jitter'):
        cube_cols = list(rng.permutation(names))
        bin_cols = list(rng.permutation(names))
    else:  # "cubes=red,green,blue;bins=blue,red,green" (자리 순서: left, top, bottom / 수거함 진행 순서)
        d = dict(kv.split('=') for kv in cfg.split(';'))
        cube_cols, bin_cols = d['cubes'].split(','), d['bins'].split(',')
    for (nm, xy, side, off), col in zip(CUBE_SPOTS, cube_cols):
        if jitter:
            i0, _ = path.closest(np.array(xy))
            xy = path.p[(i0 + int(round(rng.uniform(-0.05, 0.05) / path.step))) % len(path.p)]
            off = rng.uniform(0.20, 0.30)
        x, y, yaw = _spot(path, xy, side, off, math.radians(rng.uniform(-45, 45) if jitter else rng.uniform(-10, 10)))
        cubes.append((col, _add_cube(world, pm, col, x, y, yaw)))
        truth['cubes'][col] = (x, y, nm, yaw - _spot(path, xy, side, off)[2], off)
    for xy, col in zip(BIN_SPOTS, bin_cols):
        x, y, yaw = _spot(path, xy, BIN_SIDE, BIN_OFF)
        _add_bin(world, col, x, y, yaw)
        truth['bins'][col] = (x, y)
    print(f'[sort] cubes left/top/bottom = {cube_cols}, bins (along route) = {bin_cols}' + (' (jitter)' if jitter else ''), flush=True)
    print('[sort] cube spots ' + str({c: (round(v[0], 3), round(v[1], 3), v[2], round(math.degrees(v[3]), 1), round(v[4], 3)) for c, v in truth['cubes'].items()}), flush=True)
    return cubes, truth


class NominalOdom:
    """모터 명령 → 공칭 모터 모델 → (x, y, th) 적분. 좌우 편차·실제 미끄러짐은 모른다 (실물과 같은 조건)."""

    def __init__(self, a):
        self.a = a
        d = a.real_deadband
        self.vmax = a.real_v015 * (1 - d) / max(0.15 - d, 1e-3)
        self.vl = self.vr = 0.0
        self.x = self.y = self.th = 0.0
        self.hist = collections.deque(maxlen=200)

    def step(self, t, cmd, dt):
        a = self.a

        def motor(u):
            return 0.0 if abs(u) <= a.real_deadband else math.copysign((abs(u) - a.real_deadband) / (1 - a.real_deadband), u) * self.vmax
        k = 1.0 - math.exp(-dt / max(a.real_tau, 1e-3))
        self.vl += (motor(cmd[0]) - self.vl) * k
        self.vr += (motor(cmd[1]) - self.vr) * k
        v, w = (self.vl + self.vr) / 2, (self.vr - self.vl) / 0.12 * a.real_turn_eff
        self.x += v * math.cos(self.th) * dt
        self.y += v * math.sin(self.th) * dt
        self.th += w * dt
        self.hist.append((t, self.x, self.y, self.th))
        return v, w

    def at(self, t):
        for h in reversed(self.hist):
            if h[0] <= t + 1e-6:
                return h[1:]
        return (self.x, self.y, self.th)

    def to_robot(self, p, pose=None):
        x, y, th = pose or (self.x, self.y, self.th)
        dx, dy = p[0] - x, p[1] - y
        return np.array([math.cos(th) * dx + math.sin(th) * dy, -math.sin(th) * dx + math.cos(th) * dy])

    def to_odom(self, q, pose):
        x, y, th = pose
        return np.array([x + math.cos(th) * q[0] - math.sin(th) * q[1], y + math.sin(th) * q[0] + math.cos(th) * q[1]])


class Detector:
    """224 어안 BGR → 색 덩어리 → 차체 좌표 바닥 위치 + 폭 (m)."""

    def __init__(self, cv2, maps, pin_w, pin_h, hfov, R_rc, p_rc):
        self.cv2 = cv2
        self.mx, self.my = maps
        self.f = (pin_w / 2) / math.tan(hfov / 2)
        self.cx, self.cy = pin_w / 2, pin_h / 2
        self.R0, self.p0 = R_rc, p_rc  # 팔 yaw 0 일 때: USD 카메라 축 → 차체(base_footprint) 축, 카메라 위치
        self.set_yaw(0.0)

    def set_yaw(self, yaw):
        """카메라가 팔 회전대에 붙어 있으므로 팔 yaw 축(차체 x=0.0445) 둘레로 같이 돈다."""
        c, s = math.cos(yaw), math.sin(yaw)
        Rz = np.array([[c, -s, 0], [s, c, 0], [0, 0, 1.0]])
        a = np.array([ARM_AXIS_X, 0.0, 0.0])
        self.R = Rz @ self.R0
        self.p = Rz @ (self.p0 - a) + a

    def ground(self, us, vs, h):
        """어안 픽셀들 → 차체 기준 높이 h 평면 위 점들 (N, 2). 위로 향한 광선은 nan."""
        pu, pv = self.mx[vs, us], self.my[vs, us]
        d = np.stack([(pu - self.cx) / self.f, -(pv - self.cy) / self.f, -np.ones_like(pu)], 1) @ self.R.T
        s = (h - self.p[2]) / np.where(d[:, 2] < -1e-6, d[:, 2], np.nan)
        return self.p[None, :2] + d[:, :2] * s[:, None]

    def masks(self, bgr):
        cv2 = self.cv2
        hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
        H, S, V = hsv[..., 0], hsv[..., 1], hsv[..., 2]
        self._S = S
        sat = (S > 150) & (V > 70)
        return {'red': sat & ((H < 7) | (H > 172)), 'green': sat & (H > 45) & (H < 80), 'blue': sat & (H > 100) & (H < 125)}

    def __call__(self, bgr, h=CUBE / 2):
        cv2 = self.cv2
        out = []
        hh, ww = bgr.shape[:2]
        for col, m in self.masks(bgr).items():
            n, lab, st, _ = cv2.connectedComponentsWithStats(m.astype(np.uint8), connectivity=8)
            for k in range(1, n):
                x, y, w, hb, area = st[k]
                if area < 5 or x <= 1 or y <= 1 or x + w >= ww - 1 or y + hb >= hh - 1:
                    continue  # 너무 작거나 화면 가장자리에 걸림 (잘린 매트 사각형 등)
                vs, us = np.nonzero(lab[y:y + hb, x:x + w] == k)
                g = self.ground(us + x, vs + y, h)
                g = g[np.isfinite(g[:, 0])]
                if len(g) < 3:
                    continue
                c = g.mean(0)
                # 폭 = 시선에 수직인 방향의 퍼짐 (시선 방향은 높이 때문에 길게 늘어나므로 뺀다)
                u = (c - self.p[:2]) / max(np.linalg.norm(c - self.p[:2]), 1e-6)
                ext = float(np.ptp(g @ np.array([-u[1], u[0]])))
                kind = 'cube' if 0.012 <= ext <= 0.06 else ('bin' if 0.06 < ext <= 0.16 else None)
                sat = float(self._S[y:y + hb, x:x + w][lab[y:y + hb, x:x + w] == k].mean())
                out.append(dict(color=col, xy=c, size=ext, kind=kind, box=(int(x), int(y), int(w), int(hb)), area=int(area), sat=sat))
        return out


class SortMission:
    def __init__(self, args, robot, onboard, real, follower, ik, targets, grip_joints, grip_open, idx, cubes, truth,
                 maps, pin, cv2, fps, path, log_path=''):
        self.a, self.robot, self.onboard, self.real, self.follower = args, robot, onboard, real, follower
        self.ik, self.targets, self.GJ, self.GO, self.idx = ik, targets, grip_joints, grip_open, idx
        self.cubes, self.truth, self.maps, self.pin, self.cv2, self.fps, self.path = cubes, truth, maps, pin, cv2, fps, path
        self.odom = NominalOdom(args)
        self.det = None
        self.state, self.state_t = 'DRIVE', 0.0
        self.carry = None          # 들고 있는 색
        self.track = None          # {'kind','color','xy'(odom),'n','last'}
        self.plan, self.goal_q, self.wait_until = [], None, 0.0
        self.drive_q = np.array([targets[j] for j in ik.JOINTS], float)
        lim = ik.limits()
        self.drive_q = np.clip(self.drive_q, lim[:, 0], lim[:, 1])  # shoulder -0.9 → 관절 한계 -0.7
        self.arm_q = self.drive_q.copy()
        for j in self.GJ:  # 주행 자세(home): 실물처럼 그리퍼 열어 둠
            self.targets[j] = self.GO
        self.done_cubes, self.events = [], []
        self.cool = 0.0
        self.look = None
        self.last_dets, self.last_fish = [], None
        self.pending_check = None
        self.grasp_ok = None
        self.dlog = None
        self.log = open(log_path, 'w', encoding='utf-8') if log_path else None
        if self.log:
            self.log.write('t,event,color,est_x,est_y,true_x,true_y,err_cm,detail\n')
            self.dlog = open(log_path.replace('.csv', '') + '_det.csv', 'w', encoding='utf-8')
            self.dlog.write('t,state,color,x,y,size,area,kind,true_x,true_y,sat\n')
        self.finished_t = None
        self.eval = None
        self.reset_hold = False

    # ------------------------------------------------------------ 준비
    def calibrate(self):
        """카메라 외부 파라미터 (차체 기준, 팔 yaw 0). 실물에서 한 번 재는 값과 같다."""
        from sim_road_tools import FisheyeProjector as FP
        cp, cq = self.onboard.get_world_pose(camera_axes='usd')
        rp, rq = self.robot.get_world_pose()
        Rr, Rc = FP.quat_to_R(rq), FP.quat_to_R(cq)
        R_rc = Rr.T @ Rc
        p_rc = Rr.T @ (np.asarray(cp, float) - np.asarray(rp, float))
        p_rc[2] += float(rp[2])  # 차체 원점(base_footprint)은 바닥 높이 → 바닥 기준 카메라 높이
        self.det = Detector(self.cv2, self.maps, self.pin[0], self.pin[1], self.pin[2], R_rc, p_rc)
        jy = float(self.robot.get_joint_positions()[self.idx['arm_yaw_joint']])
        print(f'[sort] camera extrinsic (base frame, arm yaw {jy:+.3f}): pos={np.round(p_rc, 4).tolist()}', flush=True)
        if self.truth.get('eval'):
            self.eval = dict(n=self.truth['eval'], i=0, rng=np.random.default_rng(int(self.a.seed) + 7000), rows=[], trial=None)
            self.state = 'EVAL_IDLE'
        elif self.truth.get('test') is not None:  # 팔 동작 시험: 큐브 위치를 정답으로 주고 바로 멈춤 상태에서 시작
            self.track = dict(kind='cube', color='red', xy=self._true_robot(self.truth['cubes']['red'][:2]), n=99, last=0, first=0)
            self.state = 'STOPPING'

    # ------------------------------------------------------------ 자동 평가 (eval:N)
    def _eval_start(self, t):
        """로봇을 출발점에 되돌리고 큐브를 무작위 위치·각도에 놓는다. 처음 추정 위치 = 정답 + 2 cm 잡음
        (달리면서 본 위치 오차를 흉내, 실제 주행에서 2~3 cm). 그 뒤는 미션과 똑같이 카메라로 다시 보고 집는다."""
        E = self.eval
        rng = E['rng']
        lat, dx, yaw = rng.uniform(0.12, 0.30), rng.uniform(-0.05, 0.10), rng.uniform(-45, 45)
        sx, sy, syaw = self.truth['start']
        self.robot.set_world_pose(np.array([sx, sy, 0.004]), _quat_z(syaw))
        self.robot.set_linear_velocity(np.zeros(3))
        self.robot.set_angular_velocity(np.zeros(3))
        jp = np.array(self.robot.get_joint_positions(), float)
        for j, q in zip(self.ik.JOINTS, self.drive_q):
            jp[self.idx[j]] = q
            self.targets[j] = float(q)
        for j in self.GJ:
            jp[self.idx[j]] = self.GO
            self.targets[j] = self.GO
        self.robot.set_joint_positions(jp)
        self.robot.set_joint_velocities(np.zeros(len(jp)))
        self.arm_q = self.drive_q.copy()
        cx, cy = _rel_to_world((sx, sy, syaw), (ARM_AXIS_X + 0.02 + dx, lat))
        cube = dict(self.cubes)['red']
        cube.set_world_pose(np.array([cx, cy, CUBE / 2 + 0.002]), _quat_z(syaw + math.radians(yaw)))
        cube.set_linear_velocity(np.zeros(3))
        cube.set_angular_velocity(np.zeros(3))
        self.truth['cubes']['red'] = (cx, cy, 'eval')
        self.odom = NominalOdom(self.a)
        if self.real is not None:
            self.real.set_motors(0.0, 0.0)
            self.real.vl = self.real.vr = 0.0
        self.reset_hold = True
        est = np.array([ARM_AXIS_X + 0.02 + dx, lat]) + rng.normal(0, 0.02, 2)
        self.track = dict(kind='cube', color='red', xy=est, n=99, last=t, first=t)
        self.carry, self.pending_check, self.plan, self.goal_q = None, None, [], None
        self.state, self.state_t = 'STOPPING', t + 1.0
        E['trial'] = dict(i=E['i'], lat=lat, dx=dx, yaw=yaw, t0=t, ev0=len(self.events))
        print(f'[eval] trial {E["i"]}: lat={lat:.3f} dx={dx:+.3f} yaw={yaw:+.1f}deg', flush=True)

    def _eval_check(self, t):
        E = self.eval
        tr = E['trial']
        evs = [e[1] for e in self.events[tr['ev0']:]]
        outcome = None
        if 'result' in evs:
            outcome = 'success' if self.done_cubes and self.done_cubes[-1][1] else 'drop_miss'
        elif t - tr['t0'] > 90:
            outcome = 'timeout'
        elif self.state == 'DRIVE' and 'release' not in evs:
            outcome = 'lost' if 'lost_cube' in evs else ('grasp' if 'pick_failed' in evs else 'other')
        if outcome is None:
            return
        cp, _ = dict(self.cubes)['red'].get_world_pose()
        row = dict(trial=tr['i'], lat=tr['lat'], dx=tr['dx'], yaw=tr['yaw'], outcome=outcome, time=t - tr['t0'],
                   tries=evs.count('pick_failed') + (1 if 'carrying' in evs else 0), adjusts=evs.count('adjust'),
                   slipped=evs.count('slipped'), cube_x=float(cp[0]), cube_y=float(cp[1]))
        E['rows'].append(row)
        print(f'[eval] trial {tr["i"]} -> {outcome} ({row["time"]:.1f}s, tries={row["tries"]}, adjusts={row["adjusts"]})', flush=True)
        if self.log:
            if 'eval_head' not in E:
                self.log_eval = open(self.log.name.replace('.csv', '') + '_eval.csv', 'w', encoding='utf-8')
                self.log_eval.write(','.join(row) + '\n')
                E['eval_head'] = True
            self.log_eval.write(','.join(f'{v:.4f}' if isinstance(v, float) else str(v) for v in row.values()) + '\n')
            self.log_eval.flush()
        E['i'] += 1
        E['trial'] = None
        self.done_cubes = []
        if E['i'] >= E['n']:
            ok = sum(r['outcome'] == 'success' for r in E['rows'])
            print(f'[eval] DONE {ok}/{len(E["rows"])} success', flush=True)
            self.finished_t = t
        self.state = 'EVAL_IDLE'

    def _true_robot(self, wxy):
        rp, rq = self.robot.get_world_pose()
        yaw = math.atan2(2 * (rq[0] * rq[3] + rq[1] * rq[2]), 1 - 2 * (rq[2] ** 2 + rq[3] ** 2))
        dx, dy = wxy[0] - rp[0], wxy[1] - rp[1]
        return np.array([math.cos(yaw) * dx + math.sin(yaw) * dy, -math.sin(yaw) * dx + math.cos(yaw) * dy])

    def _event(self, t, ev, color='', est=None, true=None, detail=''):
        err = float(np.linalg.norm(np.asarray(est) - np.asarray(true))) * 100 if est is not None and true is not None else float('nan')
        msg = f'[sort] t={t:.1f} {ev} {color} ' + (f'est={np.round(est, 3).tolist()} true={np.round(true, 3).tolist()} err={err:.1f}cm ' if est is not None and true is not None else '') + detail
        print(msg, flush=True)
        self.events.append((t, ev, color))
        if self.log:
            e = list(est) if est is not None else [float('nan')] * 2
            tr = list(true) if true is not None else [float('nan')] * 2
            self.log.write(f'{t:.2f},{ev},{color},{e[0]:.4f},{e[1]:.4f},{tr[0]:.4f},{tr[1]:.4f},{err:.2f},{detail}\n')
            self.log.flush()

    def _truth_rel(self, kind, col):
        if kind == 'cube':  # 평가용 정답: 시뮬 속 큐브의 지금 위치 (놓쳐서 굴러간 경우도 맞게)
            w = dict(self.cubes)[col].get_world_pose()[0][:2]
        else:
            w = self.truth['bins'][col]
        return self._true_robot(w)

    # ------------------------------------------------------------ 팔
    def _arm_step(self, t):
        """웨이포인트 실행 (pick 시나리오와 같은 방식: 관절 공간 등속 보간). 끝나면 True."""
        if t < self.wait_until:
            return False
        if not self.plan and self.goal_q is None:
            return True
        if self.goal_q is None:
            kind = self.plan[0][0]
            if kind == 'grip':
                _, frac, w = self.plan.pop(0)
                for j in self.GJ:
                    self.targets[j] = frac * self.GO
                self.wait_until = t + w
                return False
            if kind == 'call':
                self.plan.pop(0)[1](t)
                return False
            if kind == 'joints':
                self.goal_q = np.array(self.plan.pop(0)[1], float)
            else:
                xyz = self.plan.pop(0)[1]
                self.goal_q, err = self.ik.solve(xyz, q0=self._ik_seed(xyz))
                if err > 0.008:
                    print(f'[sort] IK err {err * 1000:.0f} mm at {np.round(xyz, 3).tolist()}', flush=True)
        d = self.goal_q - self.arm_q
        n = float(np.max(np.abs(d)))
        st = 1.2 / self.fps
        if n <= st:
            self.arm_q = self.goal_q.copy()
            self.goal_q = None
            self.wait_until = t + 0.4
        else:
            self.arm_q = self.arm_q + d * st / n
        for j, q in zip(self.ik.JOINTS, self.arm_q):
            self.targets[j] = float(q)
        return False

    @staticmethod
    def _ik_seed(xyz):
        """IK 초기값을 지금 팔 각도가 아니라 '팔을 세운 자세 + 목표 방향' 으로 고정한다.
        home(팔 앞으로 뻗음)에서 풀면 다른 해(손목이 기운 자세)로 수렴해 그리퍼가 큐브를 쳐서 밀어냈다."""
        return np.array([math.atan2(xyz[1], xyz[0] - ARM_AXIS_X), -0.7, 0.0])

    def _grip_angle(self):
        jp = self.robot.get_joint_positions()
        return float(jp[self.idx[self.GJ[0]]])

    @staticmethod
    def _yaw_to(xy):
        return max(-1.55, min(1.55, math.atan2(xy[1], xy[0] - ARM_AXIS_X)))

    # ------------------------------------------------------------ 계획
    def _pick_plan(self, xy):
        x, y = float(xy[0]), float(xy[1])
        r = math.hypot(x - ARM_AXIS_X, y)
        ux, uy = (x - ARM_AXIS_X) / r, y / r
        if r < REACH[0]:  # 너무 가까우면 닿는 반경까지 바깥으로 (큐브 가장자리 쪽을 잡음)
            x, y = ARM_AXIS_X + ux * REACH[0], uy * REACH[0]
        elif r > REACH[1]:
            x, y = ARM_AXIS_X + ux * REACH[1], uy * REACH[1]
        gz = self.a.grasp_z
        return [('grip', 1.0, 0.6),
                ('move', (x + 0.025 * ux, y + 0.025 * uy, 0.085)),   # 큐브 바깥 위 (pick 시나리오와 같은 접근)
                ('move', (x, y, gz)),
                ('grip', 0.0, 1.5),
                ('call', self._check_grasp),
                ('move', (x, y, self._feasible_z(x, y, (0.10, 0.08, 0.06)))),
                # 팔을 뻗은 채 yaw 를 돌리면 큐브가 원심력으로 빠져 날아갔다 → 팔을 세운 뒤 돌리고, 마지막에 home 으로
                ('joints', [self._yaw_to((x, y)), UP_Q[1], UP_Q[2]]),
                ('joints', list(UP_Q)),
                ('joints', list(self.drive_q)),                        # home 자세 (yaw 0: 카메라 정면) 로 들고 달림
                ('call', self._check_hold)]                            # 들어 올리는 중에 미끄러졌는지 한 번 더

    def _drop_plan(self, xy):
        x, y = float(xy[0]), float(xy[1])
        x = max(x, min(ARM_AXIS_X + 0.012, x + 0.025))  # 수거함 안(8 cm) 에서 팔 yaw 가 ±90도 안에 들도록 조금 앞쪽에 놓는다
        r = math.hypot(x - ARM_AXIS_X, y)
        if r > 0.235:  # 0.11 m 높이에서 닿는 반경
            x, y = ARM_AXIS_X + (x - ARM_AXIS_X) * 0.235 / r, y * 0.235 / r
        elif r < 0.19:  # 가까우면 높이 들 수 없음 → 수거함 안에서 바깥쪽으로 최대 2.5 cm
            k = min(0.19, r + 0.025) / r
            x, y = ARM_AXIS_X + (x - ARM_AXIS_X) * k, y * k
        z = self._feasible_z(x, y, (0.11, 0.10, 0.09, 0.08))  # 큐브 밑면 = 도구점 - 3.3 cm > 벽 4 cm
        return [('move', (x, y, z)),
                ('grip', 1.0, 1.2),
                ('call', self._dropped),
                ('move', (x, y, z + 0.01)),
                ('joints', list(self.drive_q)),
                ('grip', 1.0, 0.3)]

    def _feasible_z(self, x, y, zs):
        for z in zs:
            _, err = self.ik.solve((x, y, z), q0=self._ik_seed((x, y, z)))
            if err < 0.005:
                return z
        return zs[-1]

    def _check_grasp(self, t):
        g = self._grip_angle()
        self.grasp_ok = g > 0.04  # 물체가 손가락 사이에 있으면 끝까지 안 닫힌다
        self._event(t, 'grasp_check', self.track['color'], detail=f'gripper={g:.3f}rad held={self.grasp_ok}')

    def _check_hold(self, t):
        g = self._grip_angle()
        if self.grasp_ok and g < 0.03:  # 들다가 빠지면 그리퍼가 끝까지 닫힌다
            self.grasp_ok = False
            self._event(t, 'slipped', self.track['color'], detail=f'gripper={g:.3f}rad')

    def _dropped(self, t):
        cp, _ = dict(self.cubes)[self.carry].get_world_pose()
        self.pending_check = (t + 1.5, self.carry)
        self._event(t, 'release', self.carry, detail=f'cube_z={cp[2]:.3f}')

    # ------------------------------------------------------------ 메인
    def step(self, t, frame_i, fish):
        """매 렌더 프레임. fish = 지금 렌더된 224 어안 (실물 톤 포함). 반환 (v, w)."""
        a = self.a
        if self.det is None:
            self.calibrate()
        dt = 1.0 / self.fps
        img = self.real.frame(t, fish) if self.real is not None else fish
        img_t = t - (a.real_latency if self.real is not None else 0.0)
        if img is not None:
            self.last_fish = img

        if self.pending_check and t >= self.pending_check[0]:
            self._result(t)
        if self.eval is not None:
            if self.eval['trial'] is not None:
                self._eval_check(t)
            if self.state == 'EVAL_IDLE' and self.finished_t is None:
                self._eval_start(t)
            if self.state in ('DRIVE', 'EVAL_IDLE'):  # 평가에서는 주행하지 않음
                if self.real is not None:
                    self.real.set_motors(0.0, 0.0)
                self.odom.step(t, (0.0, 0.0), dt)
                return self.real.twist(dt) if self.real is not None else (0.0, 0.0)

        if self.state == 'DRIVE':
            if self.real is not None:
                if img is not None and self.real.due(t):
                    _, _, l, r = self.follower.step(img)
                    self.real.set_motors(l, r)
                    if t > self.cool:
                        self._detect(t, img, img_t)
                cmd = self.real.cmd
            else:
                _, _, l, r = self.follower.step(fish)
                cmd = (l, r)
                if t > self.cool:
                    self._detect(t, fish, t)
            self._maybe_stop(t)
        else:
            cmd = self._adjust_cmd(t) if self.state == 'ADJUST' else (0.0, 0.0)
            if self.real is not None:
                self.real.set_motors(*cmd)
        self.odom.step(t, cmd, dt)
        if self.state == 'STOPPING' and t >= self.state_t:
            self._begin_look(t)
        elif self.state == 'TURN':
            if self._arm_step(t):
                self.state, self.look = 'LOOK', dict(t0=t + 0.35, t1=t + 1.2, obs=[])
        elif self.state == 'LOOK':
            self._look_step(t, img, img_t)
        elif self.state in ('PICK', 'DROP', 'RECOVER'):
            if self._arm_step(t):
                self._finish_manip(t)
        if self.real is not None:
            return self.real.twist(dt)
        from jetank_gazebo.road_following import motors_to_twist
        return motors_to_twist(cmd[0], cmd[1], a.max_wheel_speed, 0.12)

    def _result(self, t):
        col = self.pending_check[1]
        cp, _ = dict(self.cubes)[col].get_world_pose()
        inside = [bc for bc, (bx, by) in self.truth['bins'].items()
                  if abs(cp[0] - bx) < BIN_IN / 2 + 0.005 and abs(cp[1] - by) < BIN_IN / 2 + 0.005 and cp[2] < BIN_WALL_H]
        self._event(t, 'result', col, detail=f'in_bin={inside[0] if inside else "none"} correct={inside == [col]} cube={np.round(cp, 3).tolist()}')
        self.done_cubes.append((col, inside == [col]))
        self.pending_check = None
        if len(self.done_cubes) == len(self.cubes) and self.eval is None:
            self.finished_t = t

    def _log_dets(self, t, dets):
        if self.dlog is None:
            return
        for d in dets:
            tx = ty = float('nan')
            tr_ = self.truth['cubes'].get(d['color'])
            if tr_ is not None:
                tx, ty = self._true_robot(tr_[:2])
            self.dlog.write(f"{t:.2f},{self.state},{d['color']},{d['xy'][0]:.4f},{d['xy'][1]:.4f},{d['size']:.4f},"
                            f"{d['area']},{d['kind']},{tx:.4f},{ty:.4f},{d['sat']:.0f}\n")

    def _detect(self, t, img, img_t):
        dets = self.det(img)
        self.last_dets = dets
        self._log_dets(t, dets)
        pose = self.odom.at(img_t)
        want_kind = 'bin' if self.carry else 'cube'
        best = None
        for d in dets:
            x, y = d['xy']
            side_ok = (0.11 <= y <= 0.34) if d['kind'] == 'cube' else (-0.34 <= y <= -0.10)
            if d['kind'] != want_kind or not side_ok or not (0.10 <= x <= 0.75):
                continue
            if self.carry and d['color'] != self.carry:
                continue
            if best is None or x < best['xy'][0]:
                best = d
        if best is None:
            return
        o = self.odom.to_odom(best['xy'], pose)
        tr = self.track
        if tr is not None and tr['color'] == best['color'] and np.linalg.norm(tr['xy'] - o) < 0.08:
            k = 1.0 / min(tr['n'] + 1, 6)
            tr['xy'] = tr['xy'] * (1 - k) + o * k
            tr['n'] += 1
            tr['last'] = t
        elif tr is None or t - tr['last'] > 0.4:  # 다른 위치에서 다시 보이면 새로 (커브에서 오도메트리 방향 오차로 어긋난 추적 버림)
            self.track = dict(kind=want_kind, color=best['color'], xy=o, n=1, last=t, first=t)
            self._event(t, f'see_{want_kind}', best['color'], detail=f'robot_xy={np.round(best["xy"], 3).tolist()} size={best["size"]:.3f}')

    def _maybe_stop(self, t):
        tr = self.track
        if tr is None:
            return
        rel = self.odom.to_robot(tr['xy'])
        if tr['n'] < 3:
            if t - tr['last'] > 1.0:
                self.track = None
            return
        # 멈추는 데 걸리는 거리(제어 주기 + 모터 1차 지연, 실측 약 2 cm) 만큼 일찍 + 팔 yaw 가 ±90도 넘지 않게 큐브를 약간 앞에 둔다
        lead = 0.035
        y = abs(rel[1])
        rr = 0.165 if tr['kind'] == 'cube' else 0.20  # 수거함은 높이 들고 넣어야 해서 반경이 더 커야 한다
        dx = math.sqrt(max(rr ** 2 - y ** 2, 0.0)) if y < rr else 0.0  # 옆 거리가 가까우면 반경을 맞추려 조금 앞에서
        if rel[0] - ARM_AXIS_X - dx <= lead:
            band = (0.10, 0.32) if tr['kind'] == 'cube' else (-0.32, -0.05)  # 팔이 바로 안 닿아도 차체를 옮겨 맞춤
            if not band[0] <= rel[1] <= band[1]:  # 놓아둔 자리 옆줄이 아님 (커브에서 본 매트 색 사각형 등) → 무시
                self._event(t, 'reject_offside', tr['color'], detail=f'{tr["kind"]} rel={np.round(rel, 3).tolist()}')
                self.track, self.cool = None, t + 2.0
                return
            if y > 0.33:  # 팔이 안 닿음 → 이번엔 지나감
                self._event(t, 'skip_unreachable', tr['color'], detail=f'{tr["kind"]} rel={np.round(rel, 3).tolist()}')
                self.track, self.cool = None, t + 3.0
                return
            self.state, self.state_t = 'STOPPING', t + 0.8
            self._event(t, 'stop', tr['color'], detail=f'{tr["kind"]} rel={np.round(rel, 3).tolist()} obs={tr["n"]}')
        elif rel[0] < -0.1:
            self.track = None

    def _begin_look(self, t):
        """멈춘 뒤: 팔(=카메라)을 목표 쪽으로 돌려서 한 번 더 본다."""
        tr = self.track
        rel = tr['rel'] if 'tries' in tr else (self.odom.to_robot(tr['xy']) if tr['n'] < 99 else tr['xy'])
        tr['radius'] = max(tr.get('radius', 0.07), 0.07)
        tr['rel'] = rel
        self._event(t, f'look_{tr["kind"]}', tr['color'], est=rel, true=self._truth_rel(tr['kind'], tr['color']))
        q = self.arm_q.copy()
        q[0] = self._yaw_to(rel)
        if self.carry:  # 큐브를 든 채로는 팔을 세운 뒤 돌린다 (뻗은 채 돌리면 빠짐)
            self.plan = [('joints', list(UP_Q)), ('joints', [q[0], UP_Q[1], UP_Q[2]])]
        else:
            self.plan = [('joints', list(q))]
        self.goal_q = None
        self.state = 'TURN'

    def _look_step(self, t, img, img_t):
        lk, tr = self.look, self.track
        if img is not None and img_t >= lk['t0']:
            self.det.set_yaw(float(self.arm_q[0]))
            dets = self.det(img, CUBE / 2 if tr['kind'] == 'cube' else BIN_WALL_H / 2)
            self.det.set_yaw(0.0)
            self.last_dets = dets
            near = [d for d in dets if d['color'] == tr['color'] and np.linalg.norm(d['xy'] - tr['rel']) < tr.get('radius', 0.07)]
            if near:
                lk['obs'].append(min(near, key=lambda d: np.linalg.norm(d['xy'] - tr['rel']))['xy'])
        if t < lk['t1']:
            return
        if not lk['obs']:  # 옆에서 다시 봤는데 없음 → 잘못 멈춘 것 (추적이 어긋남): 아무것도 하지 않고 계속 주행
            self._event(t, f'lost_{tr["kind"]}', tr['color'], est=tr['rel'], true=self._truth_rel(tr['kind'], tr['color']))
            self.plan, self.goal_q = [('joints', list(self.drive_q))], None
            self.state = 'RECOVER'
            return
        rel = np.mean(lk['obs'], 0)
        tr['rel'] = rel
        true = self._truth_rel(tr['kind'], tr['color'])
        self._event(t, f'refined_{tr["kind"]}', tr['color'], est=rel, true=true, detail=f'side_view_obs={len(lk["obs"])}')
        if self._plan_adjust(t, rel):
            return
        if tr['kind'] == 'cube':
            self.grasp_ok = None
            self.plan, self.goal_q = self._pick_plan(rel), None
            self.state = 'PICK'
        else:
            self.plan, self.goal_q = self._drop_plan(rel), None
            self.state = 'DROP'

    # ------------------------------------------------------------ 자리 맞추기 (차체 이동)
    def _plan_adjust(self, t, rel):
        """목표가 팔이 잘 닿는 자리(큐브: 팔 축 2 cm 앞, 옆 18 cm / 수거함: 옆 20 cm) 에서 벗어났으면
        차체를 움직여 맞춘다: 뒤로 b → 30도 돌기 → 앞으로 L → 되돌기 (+ 앞뒤 마무리). 오도메트리로 실행하고 다시 본다."""
        tr = self.track
        if tr['kind'] == 'cube':
            yd = 0.18
            xd = ARM_AXIS_X + 0.02
            ok = abs(rel[1] - yd) <= 0.022 and abs(rel[0] - xd) <= 0.02
        else:
            yd = -0.20
            xd = ARM_AXIS_X + 0.03
            r = math.hypot(rel[0] - ARM_AXIS_X, rel[1])
            ok = 0.17 <= r <= 0.235 and rel[0] >= ARM_AXIS_X - 0.01
        n = tr.get('adjusts', 0)
        if ok or n >= 2:
            return False
        tr['adjusts'] = n + 1
        ax, ay = rel[0] - xd, rel[1] - yd   # 차체가 (지금 차체 기준) 이만큼 옮겨 가야 함
        tr['shift'] = tr.get('shift', 0.0) + (ay if abs(ay) > 0.012 else 0.0)  # 끝나고 선으로 되돌아갈 옆 이동량
        prims = []
        if abs(ay) > 0.012:
            phi = math.copysign(math.radians(30), ay)
            L = abs(ay) / math.sin(abs(phi))
            fwd = L * math.cos(phi)
            b = fwd - ax
            if b > 0.005:
                prims.append(('move', -b))
            prims += [('turn', phi), ('move', L), ('turn', -phi)]
            if b < -0.005:
                prims.append(('move', -b))
        elif abs(ax) > 0.005:
            prims.append(('move', ax))
        self._event(t, 'adjust', tr['color'], detail=f'{tr["kind"]} move=({ax:+.3f},{ay:+.3f}) {prims}')
        self.adj = dict(prims=prims, cur=None, pose0=(self.odom.x, self.odom.y, self.odom.th))
        self.state = 'ADJUST'
        return True

    def _adjust_cmd(self, t):
        a = self.adj
        if a['cur'] is None:
            if not a['prims'] and a.get('ret'):  # 선으로 되돌아옴 → 주행 재개
                self.state, self.cool = 'DRIVE', t + 0.5
                self._event(t, 'resume', '', detail='back to line')
                return (0.0, 0.0)
            if not a['prims']:  # 다 움직였으면 목표 쪽으로 다시 보기 (오도메트리로 옮긴 목표 위치부터)
                tr = self.track
                tr['xy'] = self.odom.to_odom(tr['rel'], a['pose0'])
                tr.pop('tries', None)
                tr['n'] = 50
                self._begin_look(t)
                return (0.0, 0.0)
            if t < a.get('settle', 0.0):
                return (0.0, 0.0)
            kind, val = a['prims'].pop(0)
            a['cur'] = (kind, val, (self.odom.x, self.odom.y, self.odom.th))

        kind, val, p0 = a['cur']
        u = 0.15
        vstop = 0.067 * self.a.real_tau  # 1차 지연 동안 더 가는 거리
        if kind == 'move':
            d = math.hypot(self.odom.x - p0[0], self.odom.y - p0[1])
            if d >= abs(val) - vstop:
                a['cur'], a['settle'] = None, t + 0.4
                return (0.0, 0.0)
            return (u, u) if val > 0 else (-u, -u)
        dth = math.atan2(math.sin(self.odom.th - p0[2]), math.cos(self.odom.th - p0[2]))
        if abs(dth) >= abs(val) - 0.06:
            a['cur'], a['settle'] = None, t + 0.4
            return (0.0, 0.0)
        return (-u, u) if val > 0 else (u, -u)

    def _return_to_line(self, t, shift):
        """자리 맞추기로 옆으로 옮긴 만큼 앞으로 가면서 되돌린다 (선에서 벗어난 채 출발하면 매트 아래쪽 교차 선을 잘못 따라간 적이 있음)."""
        if abs(shift) <= 0.012:
            return False
        phi = math.copysign(math.radians(30), -shift)
        L = abs(shift) / math.sin(abs(phi))
        prims = [('turn', phi), ('move', L), ('turn', -phi)]
        self._event(t, 'return_to_line', '', detail=f'shift={-shift:+.3f} {prims}')
        self.adj = dict(prims=prims, cur=None, pose0=(self.odom.x, self.odom.y, self.odom.th), ret=True)
        self.state = 'ADJUST'
        return True

    def _finish_manip(self, t):
        tr = self.track
        shift = tr.get('shift', 0.0) if tr else 0.0
        if self.state == 'RECOVER':
            self.track = None
            if self._return_to_line(t, shift):
                return
            self.state, self.cool = 'DRIVE', t + 0.3
            self._event(t, 'resume', '')
            return
        if self.state == 'PICK':
            if self.grasp_ok:
                self.carry = tr['color']
                self._event(t, 'carrying', self.carry)
            else:
                tries = tr.get('tries', 1)
                self._event(t, 'pick_failed', tr['color'], detail=f'try {tries}')
                if tries < 3:  # 놓친 큐브는 대개 바로 옆에 있다 → 그 자리에서 다시 보고 다시 집기
                    tr['tries'], tr['radius'] = tries + 1, 0.10
                    for j in self.GJ:
                        self.targets[j] = self.GO
                    self._begin_look(t)
                    return
                self.plan, self.goal_q = [('grip', 1.0, 0.3), ('joints', list(self.drive_q))], None
                self.state = 'RECOVER'
                return
        elif self.state == 'DROP':
            self.carry = None
        self.track = None
        self.state, self.cool = 'DRIVE', t + 1.5
        if self.truth.get('test') is None and self._return_to_line(t, shift):
            return
        if self.truth.get('test') is not None and self.carry:  # 시험: 바로 반대편 수거함에
            self.track = dict(kind='bin', color=self.carry, xy=self._true_robot(self.truth['bins'][self.carry]), n=99, last=t, first=t)
            self.state, self.state_t = 'STOPPING', t
        self._event(t, 'resume', '')

    # ------------------------------------------------------------ 화면
    def status(self):
        s = {'DRIVE': 'DRIVE (line following)' + (f' -> carrying {self.carry.upper()} to its bin' if self.carry else ' -> looking for cubes'),
             'STOPPING': 'STOP', 'ADJUST': 'ADJUST position (odometry)', 'TURN': 'TURN camera/arm to target', 'LOOK': 'LOOK (side view refine)',
             'PICK': f'PICK {self.track["color"].upper() if self.track else ""}',
             'DROP': f'DROP into {self.carry.upper() if self.carry else ""} bin', 'RECOVER': 'PICK FAILED -> resume', 'EVAL_IDLE': 'EVAL reset'}[self.state]
        ok = sum(1 for _, v in self.done_cubes if v)
        return f'{s} | sorted {ok}/{len(self.cubes)}'

    def inset(self, fish):
        img = (self.last_fish if self.last_fish is not None else fish).copy()
        for d in self.last_dets:
            x, y, w, h = d['box']
            th = 2 if d.get('kind') else 1
            self.cv2.rectangle(img, (x - 2, y - 2), (x + w + 1, y + h + 1), DRAW[d['color']], th)
            if d.get('kind'):
                self.cv2.putText(img, d['kind'], (x, max(8, y - 4)), self.cv2.FONT_HERSHEY_SIMPLEX, 0.3, DRAW[d['color']], 1)
        return img

    def close(self):
        if self.log:
            self.log.close()
        if self.dlog:
            self.dlog.close()
        ok = sum(1 for _, v in self.done_cubes if v)
        print(f'[sort] RESULT sorted {ok}/{len(self.cubes)} events={len(self.events)} results={self.done_cubes}', flush=True)
