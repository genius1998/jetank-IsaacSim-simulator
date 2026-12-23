"""갈림길 + 트래픽콘 회피 모드 (jetank_isaac.py road 시나리오의 --route 1).

모델 출력 6개: [xL, yL, xR, yR, blockL_logit, blockR_logit]
  - (xL, yL): 갈림에서 왼쪽 가지로 갈 때의 목표점 (겨냥점 라벨, LiveDemo 조향식 그대로)
  - (xR, yR): 오른쪽 가지로 갈 때
  - blockL / blockR: 그 가지로 갈 경우 앞 3~45 cm 안에 콘이 있는지
결정: 한쪽만 막혔으면 다른 쪽 헤드, 둘 다 안 막혔으면 이전 선택 유지.

expert 1 = 전문가 주행 + 수집, expert 3 = 모델 주행 + 전문가 라벨 (DAgger), expert 0 = 모델 평가.
"""
import csv
import math
import os
import uuid

import numpy as np

from sim_road_tools import pure_pursuit
from sim_route_tools import RouteGraph

FORK_BRANCHES = {'red': ('S2L', 'S2R'), 'blue': ('S4L', 'S4R'), 'green': ('S5L', 'S5R')}
NEXT_FORK = {'S1': 'red', 'S2L': 'blue', 'S2R': 'blue', 'S3': 'blue', 'S4L': 'green', 'S4R': 'green', 'S5L': 'red', 'S5R': 'red'}


def ms_map(seg):
    """다음 갈림에서 (본선, 샛길) 이 L/R 중 무엇인지. red/blue 는 본선=왼쪽, green 은 본선=오른쪽."""
    return ('L', 'R') if NEXT_FORK[seg] in ('red', 'blue') else ('R', 'L')
HIDE = {'red': (3.0, 3.0), 'blue': (3.2, 3.0), 'green': (3.4, 3.0)}


class RouteModel:
    def __init__(self, path, device=None):
        import torch
        import torchvision
        self.torch = torch
        self.dev = torch.device(device or ('cuda' if torch.cuda.is_available() else 'cpu'))
        m = torchvision.models.resnet18(weights=None)
        sd = torch.load(path, map_location='cpu', weights_only=True)
        self.nout = int(sd['fc.weight'].shape[0])  # 6 = 조향+막힘, 9 = + 콘 위치
        m.fc = torch.nn.Linear(512, self.nout)
        m.load_state_dict(sd)
        self.m = m.to(self.dev).eval()
        self.mean = torch.tensor([0.485, 0.456, 0.406], device=self.dev)[:, None, None]
        self.std = torch.tensor([0.229, 0.224, 0.225], device=self.dev)[:, None, None]

    def __call__(self, bgr):
        t = self.torch
        with t.no_grad():
            x = t.from_numpy(np.ascontiguousarray(bgr)).to(self.dev).permute(2, 0, 1).float() / 255.0
            o = self.m(((x - self.mean) / self.std)[None])[0].float().cpu().numpy()
        pl, pr = 1 / (1 + math.exp(-o[4])), 1 / (1 + math.exp(-o[5]))
        self.cone = (1 / (1 + math.exp(-o[6])), float(o[7]), float(o[8])) if self.nout == 9 else None
        return (o[0], o[1]), (o[2], o[3]), pl, pr


class SplitModels:
    """사용자 제안 구조: 직진 모델(기존 도로 주행) + 샛길 모델 + 충돌 감지 모델 (각각 resnet18).
    RouteModel 과 같은 형식으로 반환: (직진 x, y), (샛길 x, y), 직진경로_막힘_확률, 0."""

    def __init__(self, spec):
        import torch
        import torchvision
        self.torch = torch
        self.dev = torch.device('cuda' if torch.cuda.is_available() else 'cpu')
        self.cone = None
        self.nets = []
        for p in spec.split(','):
            sd = torch.load(p, map_location='cpu', weights_only=True)
            m = torchvision.models.resnet18(weights=None)
            m.fc = torch.nn.Linear(512, int(sd['fc.weight'].shape[0]))
            m.load_state_dict(sd)
            self.nets.append(m.to(self.dev).eval())
        self.mean = torch.tensor([0.485, 0.456, 0.406], device=self.dev)[:, None, None]
        self.std = torch.tensor([0.229, 0.224, 0.225], device=self.dev)[:, None, None]

    def __call__(self, bgr):
        t = self.torch
        with t.no_grad():
            x = t.from_numpy(np.ascontiguousarray(bgr)).to(self.dev).permute(2, 0, 1).float() / 255.0
            x = ((x - self.mean) / self.std)[None]
            om, os_, ob = (n(x)[0].float().cpu().numpy() for n in self.nets)
        return (om[0], om[1]), (os_[0], os_[1]), 1 / (1 + math.exp(-ob[0])), 0.0


def steer_from_xy(x, y, gain, speed, alast, dgain=0.0, bias=0.0):
    ang = math.atan2(x, (0.5 - y) / 2.0)
    st = ang * gain + (ang - alast) * dgain + bias
    return max(min(speed + st, 1.0), 0.0), max(min(speed - st, 1.0), 0.0), ang


class RouteMode:
    def __init__(self, a, robot, onboard, drive, proj, cones, rng, fps, cv2, rfm, layout_json):
        self.a, self.robot, self.onboard, self.drive = a, robot, onboard, drive
        self.proj, self.cones, self.rng, self.fps, self.cv2, self.rfm = proj, cones, rng, fps, cv2, rfm
        self.g = RouteGraph(layout_json, a.mat)
        self.loc = None
        self.head = 'L'
        self.hold = 0.0
        self.ou = 0.0
        self.ep_t = 0.0
        self.skip = 10
        self.alast = 0.0
        self.saved = 0
        self.cone_cfg = {}
        self.cone_pos = {}
        self.cone_home = {}
        if a.expert in (0, 3) and a.split:
            self.model = SplitModels(a.split)  # 직진, 샛길, 충돌감지 순서
        else:
            self.model = RouteModel(a.model) if (a.expert in (0, 3) and a.model) else None
        # 라벨의 조향 역산 계수: 조향값 st 일 때 각속도 w = -k_turn * st / 0.12
        #   이상적 모터: k_turn = 2 * max_wheel_speed, 속도 = speed_gain * max_wheel_speed
        #   --label_real 1: 실물 프로필 모터 (데드밴드 위 기울기 vmax/(1-d), 궤도 회전 효율) 기준으로 역산
        self.k_turn, self.v_lab = 2 * a.max_wheel_speed, a.speed_gain * a.max_wheel_speed
        if getattr(a, 'label_real', 0):
            d = a.real_deadband
            vmax = a.real_v015 * (1 - d) / max(0.15 - d, 1e-3)
            self.k_turn = 2 * vmax / (1 - d) * a.real_turn_eff
            self.v_lab = max(a.speed_gain - d, 0.0) / (1 - d) * vmax
            print(f'[route] labels for real motors: k_turn {self.k_turn:.3f} (ideal {2 * a.max_wheel_speed:.3f}), v {self.v_lab:.3f} m/s', flush=True)
        self.real = None
        if a.real and a.expert in (0, 3, 4):  # 실물 프로필은 모델이 운전할 때만 (전문가 주행은 정답이므로 그대로)
            from sim_realism import RealProfile
            self.real = RealProfile(a, rng)
        self.writer = None
        if a.collect:
            os.makedirs(a.collect, exist_ok=True)
            newf = not os.path.exists(os.path.join(a.collect, 'labels.csv'))
            self.lf = open(os.path.join(a.collect, 'labels.csv'), 'a', newline='', encoding='utf-8')
            self.writer = csv.writer(self.lf)
            if newf:
                self.writer.writerow(['name', 'xL', 'yL', 'xR', 'yR', 'bL', 'bR', 'seg', 'cte', 'head', 'cvis', 'cu', 'cv', 'bNear', 'toJ'])
        self.log = None
        if a.track_log:
            os.makedirs(os.path.dirname(os.path.abspath(a.track_log)), exist_ok=True)
            self.log = open(a.track_log, 'w', encoding='utf-8')
            self.log.write('t,x,y,yaw,seg,cte,line_dist,head,pL,pR,gbL,gbR,cones\n')
        self.hits = set()
        # cycle: 한 바퀴마다 콘 배치를 바꿔 가며 평가 (왼쪽 세로선 S1 에 들어설 때 교체)
        self.cycle = None
        self.laps = []
        if a.cone_cfg.startswith('seq:'):  # 바퀴마다 정해진 배치: "seq:red=L,blue=L,green=R;red=R,..."
            self.cycle = [self.parse_cfg(s) for s in a.cone_cfg[4:].split(';')]
            self.cycle_i = 0
            cfg0 = self.cycle[0]
        elif a.cone_cfg.startswith('cycle'):
            sides = ['L', 'R', 'none']
            allc = [{'red': r, 'blue': b, 'green': g} for r in sides for b in sides for g in sides]
            self.rng.shuffle(allc)
            first = [{'red': 'L', 'blue': 'L', 'green': 'L'}, {'red': 'R', 'blue': 'R', 'green': 'R'}]
            self.cycle = first + [c for c in allc if c not in first]
            self.cycle_i = 0
            cfg0 = self.cycle[0]
        elif a.cone_cfg == 'random':
            cfg0 = self.random_cfg()
        else:
            cfg0 = self.parse_cfg(a.cone_cfg)
        self.prev_seg = None
        self.apply_cones(cfg0)

    # ---------------- 콘
    @staticmethod
    def parse_cfg(s):
        d = {}
        for part in s.split(','):
            k, v = part.split('=')
            d[k.strip()] = v.strip()
        return d

    def random_cfg(self):
        return {fk: self.rng.choice(['none', 'L', 'R'], p=[0.3, 0.35, 0.35]) for fk in FORK_BRANCHES}

    def apply_cones(self, cfg, avoid_xy=None):
        self.cone_cfg = dict(cfg)
        self.cone_pos = {}
        for k, fk in enumerate(('red', 'blue', 'green')):
            side = cfg.get(fk, 'none')
            if side in ('L', 'R'):
                seg = FORK_BRANCHES[fk][0 if side == 'L' else 1]
                frac = 0.5 + (self.rng.uniform(-0.12, 0.12) if self.a.cone_cfg == 'random' else 0.0)
                p = self.g.cone_spot(seg, frac)
                if avoid_xy is not None and np.hypot(p[0] - avoid_xy[0], p[1] - avoid_xy[1]) < 0.15:
                    side = 'none'
                    self.cone_cfg[fk] = 'none'
            if side in ('L', 'R'):
                xy = (float(p[0]), float(p[1]))
                self.cone_pos[fk] = xy
            else:
                xy = HIDE[fk]
            yaw = self.rng.uniform(0, 2 * math.pi)
            self.cones[k].set_world_pose(np.array([xy[0], xy[1], 0.0005]), np.array([math.cos(yaw / 2), 0, 0, math.sin(yaw / 2)]))
            self.cones[k].set_linear_velocity(np.zeros(3))
            self.cones[k].set_angular_velocity(np.zeros(3))
            self.cone_home[fk] = xy

    def cone_xy_list(self):
        return list(self.cone_pos.values())

    def check_hits(self):
        for k, fk in enumerate(('red', 'blue', 'green')):
            if fk not in self.cone_pos:
                continue
            p, _ = self.cones[k].get_world_pose()
            if math.hypot(p[0] - self.cone_home[fk][0], p[1] - self.cone_home[fk][1]) > 0.01 or p[2] > 0.01 or p[2] < -0.005:
                if fk not in self.hits and self.a.expert in (0, 4):
                    rp, _ = self.robot.get_world_pose()
                    print(f'[route] HIT {fk} cone at {np.round(p, 3).tolist()} (home {self.cone_home[fk]}) robot {np.round(rp, 3).tolist()} seg={self.loc} head={self.head}', flush=True)
                self.hits.add(fk)

    def real_step(self, t, fish):
        """실물 프로필: 지연 버퍼에 넣고, 제어 주기이며 지연된 영상이 있으면 True (self.real_fish 에 담음)."""
        f = self.real.frame(t, fish)
        if f is not None and self.real.due(t):
            self.real_fish = f
            return True
        return False

    # ---------------- 순간이동 (수집용)
    def teleport_random(self):
        if self.rng.random() < self.a.fork_bias:  # 갈림 20~60 cm 앞에서 시작 (콘 판단 장면을 많이)
            seg = self.rng.choice(['S1', 'S3', 'S4L', 'S4R'])
            pts = self.g.segs[seg]
            back = int(self.rng.uniform(0.20, 0.60) / self.g.step)
            i = max(0, len(pts) - 1 - back)
        else:
            seg = self.rng.choice(list(self.g.segs))
            pts = self.g.segs[seg]
            i = int(self.rng.integers(0, max(1, len(pts) - 2)))
        t = pts[min(i + 1, len(pts) - 1)] - pts[max(i - 1, 0)]
        h0 = math.atan2(t[1], t[0])
        off = self.rng.uniform(-self.a.perturb[0], self.a.perturb[0])
        hy = h0 + math.radians(self.rng.uniform(-self.a.perturb[1], self.a.perturb[1]))
        nx, ny = pts[i][0] - math.sin(h0) * off, pts[i][1] + math.cos(h0) * off
        self.apply_cones(self.random_cfg(), avoid_xy=(nx, ny))
        self.robot.set_world_pose(np.array([nx, ny, 0.004]), np.array([math.cos(hy / 2), 0, 0, math.sin(hy / 2)]))
        self.robot.set_linear_velocity(np.zeros(3))
        self.robot.set_angular_velocity(np.zeros(3))
        self.loc, self.ou, self.ep_t, self.skip = None, 0.0, 0.0, 6
        self.head = self.rng.choice(['L', 'R'])
        self.hold = 0.0

    def margin_shift(self, tgt, tseg, h):
        """목표점이 갈림 가지 위이고 형제 가지에 콘이 있으면, 콘 반대쪽으로 avoid_margin 만큼 옮김
        (차체가 길어 입구에서 앞 모서리가 콘을 스치지 않도록 모범 주행에 여유를 줌)."""
        m = self.a.avoid_margin
        if m <= 0:
            return tgt
        for fk, (bl, br) in FORK_BRANCHES.items():
            if tseg in (bl, br) and fk in self.cone_pos:
                sib = br if tseg == bl else bl
                if self.cone_cfg.get(fk) != ('L' if sib == bl else 'R'):
                    return tgt  # 콘이 내 가지에 있음 (여기로 오면 안 됨)
                p = self.g.segs[tseg]
                i = int(np.argmin(np.sum((p - tgt) ** 2, 1)))
                t = p[min(i + 1, len(p) - 1)] - p[max(i - 1, 0)]
                t = t / (np.linalg.norm(t) + 1e-9)
                left = np.array([-t[1], t[0]])
                return tgt + left * (m if h == 'L' else -m)  # L 가지는 더 왼쪽, R 가지는 더 오른쪽
        return tgt

    # ---------------- 라벨
    def labels(self, seg, idx, rpos, ryaw, cpos, cq):
        a = self.a
        out = {}
        cl = self.cone_xy_list()
        for h in ('L', 'R'):
            tgt, tseg = self.g.ahead(seg, idx, a.pp_ahead, h)
            tgt = self.margin_shift(tgt, tseg, h)
            _, wc = pure_pursuit(rpos, ryaw, tgt, self.v_lab)
            pp = None
            for la in (a.label_ahead, a.label_ahead * 0.8, a.label_ahead * 0.6, a.label_ahead * 0.4):
                q, _ = self.g.ahead(seg, idx, la, h)
                pp = self.proj.project(cpos, cq, (q[0], q[1], 0.001))
                if pp is not None:
                    break
            ok = pp is not None  # 목표점이 화면 밖이면 이 장면은 저장하지 않음 (조향은 그대로 계산)
            # y 가 0.5 를 넘으면 LiveDemo 조향식 atan2(x, (0.5-y)/2) 의 분모가 음수가 되어 조향 방향이 뒤집힌다
            # (급커브에서 가까운 대체 목표점이 화면 아래로 내려갈 때). 그래서 y 는 0.3 이하로 제한.
            ly = min(self.proj.to_xy(*pp)[1], 0.3) if ok else 0.3
            ang = max(-1.3, min(1.3, -wc * 0.12 / (self.k_turn * a.steering_gain)))
            lx = max(-1.0, min(1.0, (0.5 - ly) / 2.0 * math.tan(ang)))
            out[h] = (lx, ly, wc, self.g.blocked(seg, idx, h, cl), ok)
        # 화면 속 가장 가까운(화면 아래쪽) 콘 위치: (보임 0/1, u, v) ∈ [-1, 1]
        best = (0, 0.0, -1.0)
        for c in cl:
            for z in (0.03, 0.015):
                q = self.proj.project(cpos, cq, (c[0], c[1], z))
                if q is not None:
                    u, vv = self.proj.to_xy(*q)
                    if vv > best[2] or best[0] == 0:
                        if best[0] == 0 or vv > best[2]:
                            best = (1, u, vv)
                    break
        out['cone'] = best
        # 사용자 기준 '지금 꺾어야 하는 막힘': 직진(본선) 경로 앞에 콘이 있고, 갈림 입구가 near_junction 안에 있거나
        # 이미 갈림 구간(본선 쪽 가지)에 들어와 있음. 콘이 멀어 아직 안 꺾어도 되면 False.
        m, _ = ms_map(seg)
        to_j = (len(self.g.segs[seg]) - 1 - idx) * self.g.step if seg in ('S1', 'S3', 'S4L', 'S4R') else 0.0
        in_fork_main = seg in ('S2L', 'S5R')  # 빨강·초록의 본선 가지 안 (S4L 은 초록 갈림 접근 구간으로 위에서 처리)
        out['near'] = bool(out[m][3] and (to_j <= self.a.near_junction if seg in ('S1', 'S3', 'S4L', 'S4R') else in_fork_main))
        out['to_j'] = to_j
        return out

    # ---------------- 매 프레임
    def step(self, t, frame_i, fish):
        a = self.a
        rpos, rq = self.robot.get_world_pose()
        ryaw = math.atan2(2 * (rq[0] * rq[3] + rq[1] * rq[2]), 1 - 2 * (rq[2] ** 2 + rq[3] ** 2))
        seg, idx = self.g.locate(rpos, self.loc, self.head)
        self.loc = (seg, idx)
        if self.cycle is not None and seg == 'S1' and self.prev_seg not in (None, 'S1'):
            self.check_hits()
            self.laps.append({'cones': dict(self.cone_cfg), 'hits': sorted(self.hits), 'max_line_cm': round(self.lap_max * 100, 2)})
            print(f'[route] lap {len(self.laps)} cones={self.cone_cfg} hits={sorted(self.hits)} max_line={self.lap_max*100:.2f}cm', flush=True)
            self.hits = set()
            self.cycle_i = (self.cycle_i + 1) % len(self.cycle)
            self.apply_cones(self.cycle[self.cycle_i])
            self.lap_max = 0.0
        self.prev_seg = seg
        cte = self.g.signed_cte(seg, idx, rpos)
        line_d = self.g.nearest_line_dist(rpos)
        self.lap_max = max(getattr(self, 'lap_max', 0.0), line_d)
        cpos, cq = self.onboard.get_world_pose(camera_axes='usd')
        lab = self.labels(seg, idx, rpos, ryaw, cpos, cq) if (a.collect or self.log is not None or a.expert) else None
        gbL = lab['L'][3] if lab else False
        gbR = lab['R'][3] if lab else False
        dt = 1.0 / self.fps
        self.hold = max(0.0, self.hold - dt)
        pL = pR = float('nan')
        v0 = a.speed_gain * a.max_wheel_speed

        ms_m, ms_s = ms_map(seg)  # 다음 갈림에서 본선/샛길이 L/R 중 어느 쪽인지 (정답 위치로만 계산, 라벨·기록용)
        if a.expert == 1 and a.heads == 'ms':  # 전문가 (본선/샛길): 본선 앞에 콘이 있을 때만 샛길
            if lab['near'] and not lab[ms_s][3]:  # 지금 꺾어야 하는 막힘일 때만 샛길 (사용자 기준과 같게)
                self.head, self.hold = ms_s, a.cone_hold
            elif self.hold <= 0:
                self.head = ms_m
            w = lab[self.head][2]
            v = v0
            self.ou += -self.ou * (2.0 / self.fps) + a.steer_noise * math.sqrt(2.0 / self.fps) * self.rng.normal()
            w += self.ou
        elif a.expert == 1:  # 전문가: 막힌 쪽 피함
            if gbL and not gbR:
                self.head = 'R'
            elif gbR and not gbL:
                self.head = 'L'
            w = lab[self.head][2]
            v = v0
            self.ou += -self.ou * (2.0 / self.fps) + a.steer_noise * math.sqrt(2.0 / self.fps) * self.rng.normal()
            w += self.ou
        elif self.real is not None and not self.real_step(t, fish):
            v, w = self.real.twist(dt)  # 실물 프로필: 이번 프레임은 새 판단 없음 (이전 모터값 유지, 모터 지연 반영)
        else:  # 모델 운전 (평가, DAgger)
            if self.real is not None:
                fish = self.real_fish  # 지연·노이즈 섞인 영상으로 판단
            if a.expert == 4:  # '완벽한 모델': 정답 라벨을 모델 출력 자리에 넣어 실물 프로필(지연·모터)로 달려 봄 (라벨 검증용)
                hm, hs = ms_m, ms_s
                (xl, yl), (xr, yr) = lab[hm][:2], lab[hs][:2]
                pL, pR = float(lab['near'] and not lab[hs][3]), 0.0
                cone = None
            else:
                (xl, yl), (xr, yr), pL, pR = self.model(fish)
                cone = self.model.cone
            bl, br = pL > 0.5, pR > 0.5
            if a.heads == 'ms':
                ms_out = ((xl, yl), (xr, yr), pL)  # 본선 조향, 샛길 조향, 본선 막힘 확률
                bl = br = False                     # 아래 L/R 판단은 끄고, 맨 끝에서 본선/샛길 규칙으로 덮어씀
            elif cone is not None and a.decide == 'cone':
                # 규칙: 갈림에서 두 조향점이 벌어지면(=지금 갈림 안), 보이는 콘이 어느 조향점 쪽에 있는지로 막힌 가지 판단
                cvp, cu, cvv = cone
                bl = br = False
                if cvp > 0.5 and cvv > a.cone_vmin and abs(xl - xr) > a.fork_div:
                    if cu < (xl + xr) / 2:
                        bl = True
                    else:
                        br = True
                pL, pR = float(bl), float(br)
            if bl and not br:
                self.head, self.hold = 'R', a.cone_hold
            elif br and not bl:
                self.head, self.hold = 'L', a.cone_hold
            elif self.hold <= 0 and not (bl or br):
                pass  # 이전 선택 유지
            x, y = (xl, yl) if self.head == 'L' else (xr, yr)
            self.dbg = (x, y, lab[self.head][0] if lab else float('nan'), lab[self.head][1] if lab else float('nan'))
            if a.overlay_check and frame_i % 15 == 0 and getattr(self, 'ndump', 0) < 80:
                os.makedirs(a.overlay_check, exist_ok=True)
                o = fish.copy()
                self.cv2.circle(o, (int((x + 1) * 112), int((y + 1) * 112)), 5, (0, 255, 0), 2)
                if lab:
                    self.cv2.circle(o, (int((lab[self.head][0] + 1) * 112), int((lab[self.head][1] + 1) * 112)), 5, (0, 0, 255), 2)
                self.cv2.imwrite(os.path.join(a.overlay_check, f't{t:06.2f}_{seg}_p{x:+.2f}_{y:+.2f}.png'), o)
                self.ndump = getattr(self, 'ndump', 0) + 1
            spd = 0.0 if (bl and br) else a.speed_gain
            # 피하는 중(hold)에는 막힌 가지 반대쪽으로 조금 더 붙어서 달림: 차체 길이가 19 cm 라
            # 갈림 입구에서 꺾을 때 앞 모서리가 옆 가지의 콘을 스치는 것을 막는다
            extra = 0.0
            # 바이어스 시작 시점 = 콘 때문에 가지를 고른 상태(hold)에서 두 조향점이 벌어지는 순간(=갈림 입구)
            if self.hold > 0 and abs(xl - xr) > a.fork_div and t - getattr(self, 't_switch', -99.0) > a.cone_hold:
                self.t_switch = t
            if t - getattr(self, 't_switch', -99.0) < a.avoid_time:  # 갈림 입구부터 avoid_time 초 동안만
                extra = a.avoid_bias if self.head == 'R' else -a.avoid_bias
            if a.heads == 'ms':
                # 규칙 (사용자 제안): 본선 앞에 콘이 있으면 샛길, 없으면 본선. 샛길을 고르면 cone_hold 초 동안 유지
                (xm, ym), (xs, ys), pM = ms_out
                self.last_pM = pM
                if pM > 0.5 and (getattr(a, 'hold_mode', 'refresh') == 'refresh' or self.hold <= 0):
                    # refresh: 막힘이 보이는 동안 계속 연장 / rise: 처음 막힘을 본 순간부터 cone_hold 초만 (샛길 위에서 콘이
                    # 계속 보여도 연장하지 않음 → 샛길 끝의 다음 갈림까지 샛길 모델이 이어지는 것을 막음)
                    self.hold = a.cone_hold
                use_side = self.hold > 0
                x, y = (xs, ys) if use_side else (xm, ym)
                self.head = ms_s if use_side else ms_m  # 평가 기록·위치 추적용 (제어에는 안 씀)
                pL, pR = pM, float(use_side)
                extra = 0.0
            lm, rm, self.alast = steer_from_xy(x, y, a.steering_gain, spd, self.alast, a.steering_dgain, a.steering_bias + extra)
            if self.real is not None:
                self.real.set_motors(lm, rm)
                v, w = self.real.twist(dt)
            else:
                v, w = self.rfm.motors_to_twist(lm, rm, a.max_wheel_speed, 0.12)
        self.drive(v, max(-3.0, min(3.0, w)))
        self.stuck = (getattr(self, 'stuck', 0.0) + dt) if v < 0.01 else 0.0
        if a.expert in (0, 4) and (line_d > 0.12 or self.stuck > 4.0):  # 선을 놓침 / 양쪽 다 막혔다고 멈춤 → 기록하고 시작 위치로
            why = 'off_track_seg' if line_d > 0.12 else 'stuck_seg'
            print(f'[route] {"OFF TRACK" if line_d > 0.12 else "STUCK"} at t={t:.1f} seg={seg} cones={self.cone_cfg}', flush=True)
            self.laps.append({'cones': dict(self.cone_cfg), 'hits': sorted(self.hits), 'off_track_seg': seg} if why == 'off_track_seg'
                             else {'cones': dict(self.cone_cfg), 'hits': sorted(self.hits), 'off_track_seg': 'stuck@' + seg})
            self.stuck = 0.0
            p = self.g.segs['S1']
            hy = math.atan2(p[5][1] - p[0][1], p[5][0] - p[0][0])
            self.robot.set_world_pose(np.array([p[0][0], p[0][1], 0.004]), np.array([math.cos(hy / 2), 0, 0, math.sin(hy / 2)]))
            self.robot.set_linear_velocity(np.zeros(3)); self.robot.set_angular_velocity(np.zeros(3))
            self.loc, self.prev_seg, self.lap_max, self.hits = None, None, 0.0, set()
            if self.cycle is not None:
                self.cycle_i = (self.cycle_i + 1) % len(self.cycle)
                self.apply_cones(self.cycle[self.cycle_i])
            return

        if self.log is not None:
            self.log.write(f'{t:.3f},{rpos[0]:.4f},{rpos[1]:.4f},{ryaw:.4f},{seg},{cte:.4f},{line_d:.4f},{self.head},'
                           f'{pL:.3f},{pR:.3f},{int(gbL)},{int(gbR)},{"|".join(f"{k}={v}" for k, v in self.cone_cfg.items())}\n')
        self.check_hits()

        # 수집
        if a.collect and lab is not None:
            if self.skip > 0:
                self.skip -= 1
            elif frame_i % a.collect_every == 0 and lab['L'][4] and lab['R'][4]:
                name = f'{uuid.uuid1()}.jpg'
                self.cv2.imwrite(os.path.join(a.collect, name), fish)
                cv_, cu_, cvv_ = lab['cone']
                h1, h2 = (ms_m, ms_s) if a.heads == 'ms' else ('L', 'R')  # ms: L 열 = 본선, R 열 = 샛길
                self.writer.writerow([name] + [f'{lab[h1][0]:.4f}', f'{lab[h1][1]:.4f}', f'{lab[h2][0]:.4f}', f'{lab[h2][1]:.4f}',
                                               int(lab[h1][3]), int(lab[h2][3]), seg, f'{cte:.4f}', self.head,
                                               cv_, f'{cu_:.4f}', f'{cvv_:.4f}', int(lab['near']), f'{lab["to_j"]:.3f}'])
                self.saved += 1
            self.ep_t += dt
            if self.ep_t > a.episode or abs(cte) > (0.07 if a.expert == 3 else 0.10) or self.hits:
                self.hits = set()
                self.teleport_random()

    def close(self):
        if self.writer is not None:
            self.lf.close()
        if self.log is not None:
            self.log.close()
        print(f'[route] saved {self.saved} images, cone hits {sorted(self.hits)}', flush=True)
        if self.laps:
            ok = sum(1 for l in self.laps if not l['hits'] and 'off_track_seg' not in l)
            print(f'[route] SUMMARY laps {len(self.laps)}, clean {ok}, '
                  f'cone hits {sum(len(l["hits"]) for l in self.laps)}, off-track {sum("off_track_seg" in l for l in self.laps)}', flush=True)
            for i, l in enumerate(self.laps):
                print(f'[route] lap {i + 1}: {l}', flush=True)
