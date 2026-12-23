# -*- coding: utf-8 -*-
"""달리며 집어서 옮기기: 선을 따라가다 큐브 옆에 멈춰 집고, 다시 달려 선 양쪽 어디든 같은 색 수거함에 놓는다. 남은 색이 있으면 되풀이

시뮬레이션 sim_sort_mode.py 와 같은 순서 (JETANK 실물용, Python 3.6).
  - 달리는 것은 기존 자동 주행(AutoDriver)이 그대로 한다. 이 파일은 같은 카메라 화면에서 물체를 찾다가 멈추라고만 한다.
  - 모서리를 돈 뒤에는 차체가 바깥을 향해 왼쪽 큐브가 화면 밖(사각지대)이라, 직선에 들어설 때 멈춰 카메라를 좌우 90도까지 돌려 본다.
  - 본 큐브와 수거함은 매트 위 자리로 기억해 두고(Memo), 그 옆에 왔을 때 멈춘다. 멀리서 봤거나 화면 끝에서 사라져도 지나치지 않는다.
  - 물체가 옆에 오면 정면 카메라에서 사라지므로, 마지막으로 본 위치를 달린 거리만큼 옮겨서 멈출 때를 정한다.
  - 멈춘 뒤 팔(카메라)을 돌려 다시 재고, 팔이 안 닿으면 차체를 앞뒤로 조금 옮긴다.
차체 좌표: 팔 회전축 기준 앞 x, 왼쪽 y (m)
"""
import math
import time

import pick_arm as A
import pick_vision as V
import pick_place as PP
from pick_place import PickPlace, PickError, Dropped, KO

M_PER_SPEED = 0.15         # 속도 1.0 일 때 1초에 가는 거리 (m, 매트 한 변 1m 기준)
NUDGE = 0.18               # 차체를 조금 옮길 때의 속도
ORDER = ("red", "green", "blue")     # 고를 수 있는 색. 한 색에 하나씩, 먼저 만난 큐브부터 옮긴다
CUBE_R = (0.140, 0.159)    # 집기 좋은 거리: 팔 축에서 큐브까지 (17cm 를 넘으면 아슬아슬하게 집혔음)
TURN, TURN_W = 0.28, 1.5   # 제자리에서 돌 때의 바퀴 속도, 속도 1.0 일 때 도는 빠르기(rad/s, 돌고 나서 큐브로 다시 잼)
TURN_IN = (40.0, 55.0)     # 큐브가 멀면 차체를 큐브 쪽으로 돌리는 각도 (옆 20cm 까지, 그보다 멀 때)
TURN_STEP = 35.0           # 한 번에 도는 각도. 바닥에 따라 도는 양이 달라서, 나눠 돌며 큐브를 다시 본다
ALIGN = 10.0               # 큐브가 이보다 많이 돌아가 있으면(도) 면을 마주 보는 자리로 옮겨서 집는다
SPEED_MAX = 0.35           # 찾으면서 달릴 때의 최고 속도
SLOW, SLOW_AT = 0.20, 0.26 # 물체가 이만큼(m) 앞까지 오면 이 속도로 줄인다 (실물에서 확인한 속도. 지나치지 않고 옆에 서기 위해)
FAR = {"cube": 0.34, "bin": 0.40}                 # 옆으로 이보다 멀면 다가가지 않는다
BIN_SIDE = 0.075           # 매트 위치를 모를 때, 옆으로 이보다 가까운 수거함은 매트의 색 칸으로 본다
# 매트의 색 칸 자리 (x 최소, 최대, y 최소, 최대). 물체로 본 것이 여기 있으면 칸을 잘못 본 것
CELLS = {"green": ((0.600, 0.752, 0.072, 0.220),),
         "blue": ((0.076, 0.232, 0.248, 0.396), (0.252, 0.404, 0.072, 0.220)),        # 파랑, 보라
         "red": ((0.080, 0.232, 0.596, 0.744), (0.776, 0.928, 0.416, 0.568),         # 빨강, 주황
                 (0.080, 0.232, 0.370, 0.470))}        # 멀리서 본 빨강 칸이 선에 가려 여기 있는 것처럼 보임
CELL_PAD = 0.045
EDGE = {"cube": -0.26, "bin": -0.26}   # 매트 끝에서 이만큼 바깥(-)까지만 물체로 본다 (실물에서 매트 밖 카펫에도 놓음)
GO_FAR = {"cube": 0.40, "bin": 0.40}           # 달리면서 볼 거리 (카메라 기준). 멀리서 미리 보면 급히 도는 곳에서도 놓치지 않는다
SEE_FAR = {"cube": 0.42, "bin": 0.48}          # 멈춰서 둘러볼 때 볼 거리 (카메라 기준)
SIDE = {"cube": (0.0, 0.33), "bin": (0.04, 0.38)}      # 달리면서 물체로 볼 옆 거리 (양쪽)
AHEAD_SEE = (0.02, 0.42)   # 달리면서 물체로 볼 앞 거리
CONFIRM = 3                # 이어진 화면 이만큼에서 같은 자리여야 믿는다
LAP = 5.4                  # 이만큼(m) 달려도 없으면 그만둔다 (한 바퀴 약 2.6m)
CUBE_NEAR = 0.30           # 이 안의 큐브는 둘레(검은 선, 색 칸)를 따지지 않는다
SCAN_SPEED = 110          # 둘러볼 때 카메라를 돌리는 빠르기 (220 이면 1초에 약 47도). 도는 동안에도 화면을 본다
SCAN_YAWS = (45.0, 90.0, -45.0, -90.0)          # 직선에 들어서면 멈춰서 카메라를 차체 앞에서 이만큼 돌려 본다 (서보는 +-88도까지)
SCAN_MAX = 0.70            # 직선 입구를 못 알아봐도 이만큼(m) 달리면 한 번 본다
POSE_SEC, POSE_ERR = 0.8, 0.47      # 매트 위 위치를 계산하는 간격과 믿을 오차
# 직선 입구: 카메라의 매트 위치 x 최소, 최대, y 최소, 최대 (매트 한 변 1, x 오른쪽, y 아래)
STRAIGHTS = (("파랑-빨강", 0.05, 0.27, 0.33, 0.48), ("빨강-노랑", 0.34, 0.50, 0.78, 0.96),
             ("주황-초록", 0.78, 0.99, 0.55, 0.70), ("초록-보라", 0.52, 0.68, 0.04, 0.22))
HOLD = {True: "[큐브 들고 있음] ", False: "[빈 집게] ", None: "[집게 확인 전] "}      # GUI 에 보이는 상태
DONE = "(담음: %s) "
MISSES = 4                 # 기억한 자리에 가 보니 없을 때 다시 찾는 횟수
DROPS = 2                  # 옮기다 놓치면 큐브 찾기부터 다시 하는 횟수
MAT_MIN, OFF_SEC = 0.13, 1.5         # 흰 매트가 이보다 적게 보이는 채로 이만큼(초) 달리면 길을 벗어난 것
LINK_WAIT = 40.0           # 통신이 끊기면 멈춰서 이만큼(초) 기다렸다가, 돌아오면 이어서 한다
K_W, STEER_ZERO = 1.5, -0.03       # 왼쪽 회전(rad/s) = -K_W * (조향 - STEER_ZERO), 실물 주행 기록에서 구함
YAWS = {"cube": (0.0, 40.0, -40.0, 70.0), "bin": (-75.0, -50.0, -90.0)}       # 멈춘 뒤 둘러볼 방향


def off_normal(avoid, kind, X, Y):
    """매트 위 (X, Y)가 콘 때문에 못 가는 구간(노랑 ~ 주황)에서만 닿는 자리인지"""
    import numpy as np
    n = avoid.normal
    if float(np.hypot(n[:, 0] - X, n[:, 1] - Y).min()) > FAR[kind] + 0.05:
        return False
    L = avoid.loc_loop
    T = np.roll(L, -1, 0) - np.roll(L, 1, 0)
    h = np.arctan2(T[:, 1], T[:, 0])
    go = ~((L[:, 0] > 0.36) & (L[:, 1] > 0.70)) & ~((L[:, 0] > 0.78) & (L[:, 1] > 0.34))      # 사선으로 갈 때도 지나는 본선
    dx, dy = X - L[:, 0], Y - L[:, 1]
    x, y = dx * np.cos(h) + dy * np.sin(h), dx * np.sin(h) - dy * np.cos(h)
    return not (go & (x > -0.04) & (x < 0.20) & (np.abs(y) < FAR[kind])).any()


def stop_x(kind, side, drive_yaw):
    """옆 거리 side(+ = 왼쪽)인 물체를 팔이 잡거나 놓을 수 있는 앞 위치 (최소, 최대). 없으면 None"""
    lo, hi = CUBE_R if kind == "cube" else PP.BIN_REACH
    ok = []
    for i in range(-10, 41):
        x = i * 0.005
        yaw = math.degrees(math.atan2(side, x)) + drive_yaw
        if lo + 0.003 <= math.hypot(x, side) <= hi - 0.003 and abs(yaw) <= A.YAW_MAX - 2:
            ok.append(x)
    return (ok[0], ok[-1]) if len(ok) > 1 else None


def to_mat(q, x, y):
    """차체 기준 (앞 x, 왼쪽 y) -> 매트 위치. q: 카메라의 매트 위치"""
    c, s, f = math.cos(q[2]), math.sin(q[2]), x - V.AXIS_TO_CAM
    return q[0] + f * c + y * s, q[1] + f * s - y * c


def to_body(q, X, Y):
    """매트 위치 -> 차체 기준 (앞 x, 왼쪽 y)"""
    c, s, dx, dy = math.cos(q[2]), math.sin(q[2]), X - q[0], Y - q[1]
    return dx * c + dy * s + V.AXIS_TO_CAM, dx * s - dy * c


def on_cell(q, x, y, color):
    """차체 기준 (앞 x, 왼쪽 y)에 보인 것이 매트의 같은 색 칸인지. q: 카메라의 매트 위치"""
    X, Y = to_mat(q, x, y)
    p = CELL_PAD + min(0.065, 0.42 * max(0.0, math.hypot(x - V.AXIS_TO_CAM, y) - 0.20))      # 멀면 칸의 가까운 쪽만 보여 자리가 당겨져 보인다
    return any(a - p < X < b + p and d - p < Y < e + p for a, b, d, e in CELLS[color])


class Track(object):
    """매트 위치를 이어서 본다. 매트가 반 바퀴 돌려도 비슷해서 가끔 정반대로 나오는 것을 바로잡는다"""
    def __init__(self):
        self.q, self.t = None, 0.0

    def add(self, q, t):
        """새로 잰 위치 q (못 쟀으면 None), 시각 t -> 믿을 위치 또는 None"""
        if q is None:
            return None
        if self.q is not None:
            far = 0.10 + 0.04 * (t - self.t)
            for c in (q, (1.01 - q[0], 0.99 - q[1], q[2] + math.pi)):
                if math.hypot(c[0] - self.q[0], c[1] - self.q[1]) < far:
                    self.q, self.t = c, t
                    return c
            if t - self.t < 6.0:       # 이만큼(초) 계속 어긋나면 새로 잰 쪽을 믿는다
                return None
        self.q, self.t = q, t
        return q


class Memo(object):
    """본 큐브와 수거함의 매트 위 자리. 두 번 넘게 같은 자리에서 본 것만 믿는다"""
    def __init__(self):
        self.d = {}                    # (종류, 색) -> [[X, Y, 본 횟수, 마지막 시각], ...]

    def add(self, kind, color, X, Y, n=1, t=None):
        t = time.time() if t is None else t
        a = self.d.setdefault((kind, color), [])
        for p in a:
            if math.hypot(p[0] - X, p[1] - Y) < 0.09:
                k = max(0.35, float(n) / (p[2] + n))
                p[0], p[1], p[2], p[3] = p[0] + k * (X - p[0]), p[1] + k * (Y - p[1]), p[2] + n, t
                return
        a.append([X, Y, n, t])
        a.sort(key=lambda p: -p[3])
        del a[4:]

    def known(self, kind, colors):
        """[(색, X, Y)]. 한 색에 여러 자리면(옮겼거나 잘못 봄) 가장 최근에 본 자리"""
        out = []
        for c in colors:
            a = [p for p in self.d.get((kind, c), []) if p[2] >= CONFIRM]
            if a:
                p = max(a, key=lambda p: p[3])
                out.append((c, p[0], p[1]))
        return out

    def forget(self, kind, color):
        self.d.pop((kind, color), None)


class Watch(object):
    """달리는 동안 물체 하나를 따라간다"""
    def __init__(self, kind, color, drive_yaw):
        self.kind, self.drive_yaw = kind, drive_yaw
        self.colors = {c: V.COLORS[c] for c in ((color,) if isinstance(color, str) else color)}
        self.t = None              # [색, 앞, 옆, 본 횟수]

    def moved(self, d, turn=0.0):
        """차체가 d(m) 앞으로 가고 왼쪽으로 turn(rad) 돌았다"""
        if self.t:
            c, s, x, y = math.cos(turn), math.sin(turn), self.t[1] - d, self.t[2]
            self.t[1], self.t[2] = c * x + s * y, c * y - s * x
            if self.t[1] < -0.10 or (self.t[3] < CONFIRM and self.t[1] < 0.02):
                self.t = None

    def see(self, img, size):
        objs = V.find(img, size, 0.0, self.colors, self.kind, near=CUBE_NEAR)
        hit = [o for o in objs if (o["ok"] or o["part"]) and SIDE[self.kind][0] < abs(o["y"]) < SIDE[self.kind][1]
               and AHEAD_SEE[0] < o["x"] < AHEAD_SEE[1]]
        same = [o for o in hit if self.t and o["color"] == self.t[0] and math.hypot(o["x"] - self.t[1], o["y"] - self.t[2]) < 0.05]
        if same:
            o = same[0]
            self.t[1] += 0.6 * (o["x"] - self.t[1])
            self.t[2] += 0.4 * (o["y"] - self.t[2])
            self.t[3] += 1
        elif self.t and self.t[3] < CONFIRM:
            self.t = None          # 이어지지 않으면 잘못 본 것
        if self.t is None and hit:
            self.t = [hit[0]["color"], hit[0]["x"], hit[0]["y"], 1]
        return objs

    def arrived(self):
        if not self.t or self.t[3] < CONFIRM:
            return False
        if abs(self.t[2]) > FAR[self.kind] - 0.01:
            return False               # 여기서는 닿지 않음. 더 가까워지는 곳까지 달린다
        w = stop_x(self.kind, self.t[2], self.drive_yaw)
        return self.t[1] <= (0.09 if w is None else (w[0] + w[1]) / 2) + 0.005


class NotFound(PickError):
    """두 바퀴를 달려도 못 찾음"""


class Missed(PickError):
    """있을 자리에 가 보니 없음"""


def gap(ox, oy):
    """지금 차체와 (ox, oy) 사이 거리"""
    return math.hypot(max(-0.135 - ox, ox - 0.07, 0.0), max(abs(oy) - 0.0925, 0.0))


def clear(x, y, ox, oy, pad):
    """차체(원점이 팔 회전축인 자세 (x, y, h) 기준으로 이미 바꾼 물체 위치)와 물체 사이가 pad 넘게 떨어져 있는지"""
    dx = max(-0.135 - ox, ox - 0.07, 0.0)
    dy = max(abs(oy) - 0.0925, 0.0)
    return math.hypot(dx, dy) > pad


def plan(fx, fy, face, drive_yaw, others=(), tol=5.0):
    """큐브(차체 기준 fx, fy)를 면을 마주 보고 집을 수 있는 자리로 가는 움직임 (돌기1 도, 앞으로 m, 돌기2 도). 없으면 None
    face: 큐브 면의 방향(차체 기준 도, 왼쪽 +, 90도마다 같음), None 이면 아무 방향이나. others: 부딪히면 안 되는 것들 (x, y, 반지름)"""
    import numpy as np
    t = np.radians(np.arange(-120, 121, 5.0))[:, None]
    d = np.arange(-30, 31)[None, :] * 0.01
    px, py = d * np.cos(t), d * np.sin(t)
    ux, uy = fx - px, fy - py
    R, b = np.hypot(ux, uy), np.degrees(np.arctan2(uy, ux))         # 그 자리에서 큐브까지 거리와 방향
    ok = (R > CUBE_R[0] + 0.003) & (R < CUBE_R[1] - 0.003)
    if face is not None:
        ok &= np.abs((b - face + 45.0) % 90.0 - 45.0) < tol
    deg = np.degrees(t)
    yaw = (b - deg + 180.0) % 360.0 - 180.0                          # 돌기1 뒤에 팔이 볼 방향 (차체 기준)
    lo, hi = -70.0, 65.0
    t2 = np.where(yaw > hi, yaw - hi, np.where(yaw < lo, yaw - lo, 0.0))
    cost = np.abs(deg) / 20.0 + np.abs(d) / 0.027 + np.abs(t2) / 20.0 + 0.8 * (np.abs(deg) > 1) + 0.8 * (np.abs(t2) > 1)
    cost = np.where(ok, cost, 1e9)
    things = [(fx, fy, 0.030)] + list(others)

    def free(x, y, h):
        c, s = math.cos(h), math.sin(h)
        return all(clear(x, y, (ox - x) * c + (oy - y) * s, (oy - y) * c - (ox - x) * s, pad) for ox, oy, pad in things)

    for k in np.argsort(cost, axis=None)[:400]:
        i, j = np.unravel_index(k, cost.shape)
        if cost[i, j] >= 1e9:
            return None
        a, dd, a2 = float(deg[i, 0]), float(d[0, j]), float(t2[i, j])
        h = math.radians(a)
        way = [(0.0, 0.0, h * n / 6.0) for n in range(1, 7)] + [(dd * n / 6.0 * math.cos(h), dd * n / 6.0 * math.sin(h), h) for n in range(1, 7)]
        way += [(way[-1][0], way[-1][1], h + math.radians(a2) * n / 4.0) for n in range(1, 5)]
        if all(free(*p) for p in way):
            return a, dd, a2
    return None


class DrivePick(PickPlace):
    hold, _state, saved = None, "", ()        # saved: 수거함에 담은 색들. 정지했다가 다시 시작해도 남는다

    @property
    def state(self):
        """GUI 에 보내는 글. 맨 앞에 집게 상태와 담은 색을 붙인다"""
        return HOLD[self.hold] + (DONE % ", ".join(KO[c] for c in self.saved) if self.saved else "") + self._state

    @state.setter
    def state(self, s):
        for k, p in HOLD.items():
            if s.startswith(p):            # 코드를 새로 읽을 때 넘겨받은 글이면 집게 상태도 이어받는다
                self.hold, s = k, s[len(p):]
        if s.startswith("(담음: ") and ") " in s:
            s = s.split(") ", 1)[1]
        self._state = s

    def _go(self, goals, speed=PP.SPEED, strict=True):
        if goals.get(4, -99.0) > -30.0:    # 집게를 벌리면 빈 집게
            self.hold = False
        return PickPlace._go(self, goals, speed, strict)

    def _see_held(self, color):
        self.hold = PickPlace._see_held(self, color)
        return self.hold

    def __init__(self, get_image, stop_wheels, on_done, auto=None, wheels=None, **k):
        """auto: AutoDriver, wheels(left, right): 바퀴 (_nudge 에서만 직접 쓴다)"""
        PickPlace.__init__(self, get_image, stop_wheels, on_done, **k)
        self.auto, self.wheels, self.driving, self.found = auto, wheels, False, None
        self.track, self.bin_color = Track(), "green"
        self.moved_any, self.now = False, None               # now: 카메라의 지금 매트 위치 (움직인 만큼 고쳐 간다)
        self.back, self.pose0, self.turn_w = [], None, TURN_W      # 되돌아갈 움직임, 다가가기 전 위치
        self.run, self.colors = (0.18, 0.10, 0.15), ORDER
        self.fresh, self.prio = [], False
        self.memo, self.face, self.expect, self.plans = Memo(), None, None, 0

    cone = False          # 노란 갈림길에서 콘을 보면 사선으로 우회한다

    def start_drive(self, size=0.03, dx=0.0, dz=0.0, speed=0.18, gain=0.10, trim=0.15, colors="", prio=False, cone=False):
        """colors: 옮길 색들 "red,green,blue" (비우면 모두). prio: 적은 순서대로 옮긴다 (아니면 먼저 보이는 큐브부터)"""
        if self.busy:
            return "팔이 이미 움직이는 중 (정지 후 다시 누르세요)"
        self.size = max(0.015, min(0.05, size))
        self.dx, self.dz, self.aim_only = max(-0.04, min(0.04, dx)), max(-0.03, min(0.04, dz)), False
        self.tune(speed, gain, trim)
        self.want, self.cone = None, bool(cone) and getattr(self.auto, "avoid", None) is not None
        self.colors = tuple(c for c in ORDER if c in colors.split(",")) or ORDER
        if prio:
            self.colors = tuple(sorted(self.colors, key=lambda c: colors.split(",").index(c) if c in colors.split(",") else 9))
        self.prio = bool(prio) and len(self.colors) > 1
        return self._launch(self._tour)

    def tune(self, speed, gain, trim):
        """이동 속도와 조향. 달리는 중에 바꿔도 바로 쓰인다"""
        self.run = (max(0.12, min(SPEED_MAX, speed)), gain, trim)

    def _pace(self, w):
        """지금 달릴 속도: 화면에서 정한 값, 물체가 가까우면 줄인다"""
        return min(self.run[0], SLOW) if w.t and w.t[1] < SLOW_AT else self.run[0]

    # ------------------------------------------------------------ 통신 끊김
    def _link(self):
        return getattr(getattr(self.get_image, "__self__", None), "link_ok", True)

    def stop(self):
        """통신이 끊겨서 부른 정지면 끝내지 않고 _check 에서 기다린다. 사용자가 누른 정지는 바로 끝낸다"""
        if self.driving and not self._link():
            return
        PickPlace.stop(self)

    def _check(self):
        """멈춰서 기다렸으면 True"""
        PickPlace._check(self)
        if not self.driving or self._link():
            return False
        self.stop_wheels()
        old, t0 = self.state, time.time()
        self._say("통신이 끊겨 멈춤, 돌아오면 이어서 함")
        while not self._link():
            PickPlace._check(self)
            if time.time() - t0 > LINK_WAIT:
                self._stop.set()
                raise PickError("통신이 %.0f초 넘게 끊김" % LINK_WAIT)
            time.sleep(0.05)
        time.sleep(0.2)                                # 자동 주행이 먼저 다시 켜지도록
        self._say(old)
        return True

    def _launch(self, job):
        if not self.busy:
            self.driving = job == self._tour
            if not self.driving:
                self.want = None
        return PickPlace._launch(self, job)

    def _run(self, job):
        def safe():
            try:
                return job()
            finally:
                if self.auto is not None and self.driving:
                    self.auto.disable()        # 어떤 이유로 끝나도 바퀴는 멈춘다
        PickPlace._run(self, safe)

    # ------------------------------------------------------------ 주행
    def _tour(self):
        self._say("출발 준비 중")
        self._to_carry()            # 팔을 든 채 달린다 (멈춰서 옆을 볼 때 팔이 차체에 걸리지 않게)
        self._go({1: self.drive[1]})
        self.back, self.pose0 = [], None
        self.track, self.memo = Track(), Memo()
        self.moved_any, self.tried = False, []
        if self.cone:
            self.auto.avoid.reset()
            self.auto.fresh = False
        old = [c for c in self.saved if c in self.colors]
        if len(old) == len(self.colors):
            old = []                                       # 고른 색을 모두 담았던 뒤면 처음부터 다시
        self.saved = tuple(old)
        left, done, drops, lost = [c for c in self.colors if c not in old], list(old), 0, 0
        if old:
            self.log("[PICK] 이미 담은 색: %s (바닥에서 다시 보이면 또 옮김)" % ", ".join(KO[c] for c in old))
        if self.prio:
            self.tell("옮길 순서: %s" % " → ".join(KO[c] for c in left))
        skipped = []                                       # 순서대로 옮길 때: 한 바퀴 돌아도 없어서 뒤로 미룬 색
        color, at = self._holding(), (0.0, 0.0, 0.0)
        while color or left:
            if color is None:                              # 빈 집게: 남은 색 가운데 먼저 만난 큐브를 집는다
                try:
                    self._ride("cube", (left[0],) if self.prio else tuple(left) + tuple(c for c in old if c not in left))
                except NotFound as e:
                    if self.prio:
                        skipped.append(left[0])
                        left.append(left.pop(0))           # 맨 뒤로 미루고 다음 순위로
                        if left[0] not in skipped:
                            self._say("%s 큐브가 한 바퀴를 돌아도 없어서 다음 순위 %s 큐브로 넘어감" % (KO[left[-1]], KO[left[0]]))
                            continue
                    if not done:
                        raise
                    self._home_job()
                    return "%s 큐브를 수거함에 놓음, %s" % (", ".join(KO[c] for c in done), e)
                self.want = self.found[0]
                if self.want in done:                      # 전에 담은 색이 바닥에 다시 있음
                    done.remove(self.want)
                    left.append(self.want)
                    self.saved = tuple(done)
                b = math.degrees(math.atan2(self.found[2], self.found[1]))
                self.back, self.pose0 = [], self._pose()
                self.now, self.face, self.expect, self.plans = self.pose0, None, None, 0
                try:
                    got = self._pick([b] + [y for y in YAWS["cube"] if abs(y - b) > 12])
                except PickError as e:
                    self._go_back()
                    self.memo.forget("cube", self.want)
                    lost += 1
                    if lost > MISSES or not str(e).startswith("큐브를 못 찾음"):
                        raise
                    self._say("큐브가 그 자리에 없어서 다시 찾음")
                    self._to_carry()
                    self._go({1: self.drive[1]})
                    continue
                color, at = got[0], got[1:]
                self.memo.forget("cube", color)
                self._go_back()
            self._ride("bin", color)                       # 큐브를 들고 있음: 같은 색 수거함을 찾아 담는다
            self.back, self.pose0 = [], self._pose()
            self.now = self.pose0
            try:
                self._place(color, *at)
                if color not in done:
                    done.append(color)
                self.saved = tuple(done)                   # 놓은 바로 뒤에 기록한다
                skipped = []                               # 하나 옮긴 뒤에는 미뤘던 색도 한 번 더 찾아본다
                self.log("[PICK] 지금까지 담은 색: %s" % ", ".join(KO[c] for c in done))
                self.tell("%s 큐브를 수거함에 넣었음 (지금까지 담은 색: %s)" % (KO[color], ", ".join(KO[c] for c in done)))
                if color in old:
                    old.remove(color)
                self._go_back()
                self.moved_any = True
                if color in left:
                    left.remove(color)
            except Missed as e:
                self._go_back()
                self.memo.forget("bin", color)
                lost += 1
                if lost > MISSES:
                    raise PickError("%s. 큐브는 든 채로 멈춤" % e)
                self._say("%s, 다시 찾음" % e)
                self._to_carry()
                self._go({1: self.drive[1]})
                continue
            except Dropped as e:
                self._go_back()
                drops += 1
                if drops > DROPS:
                    raise
                if color not in left:
                    left.append(color)
                self._say("%s, 큐브부터 다시 찾음" % e)
            except PickError:
                self._go_back()
                raise
            color, at, self.want = None, (0.0, 0.0, 0.0), None
            if left:
                self._to_carry()                           # 다음 색을 찾으러 다시 달린다
                self._go({1: self.drive[1]})
        return "%s 큐브를 수거함에 놓음" % ", ".join(KO[c] for c in done)

    def _mission(self):
        """제자리 집기도 이미 들고 있으면 수거함부터"""
        self._to_carry()
        color = self._holding()
        if color is None:
            return PickPlace._mission(self)
        if self.aim_only:
            return "이미 큐브를 들고 있음 ('조준만' 을 끄고 누르면 수거함에 담음)"
        return self._place(color, 0.0, 0.0, 0.0)

    def _holding(self):
        """들고 있는 큐브의 색. 빈 집게면 None. 그리퍼 각도와 카메라로 확인"""
        self._say("집게에 큐브가 있는지 확인 중")
        if not -52.0 < self._bus.read(4) < -30.0:
            self.hold = False
            return None
        self._go({5: PP.CAM_UP}, strict=False)
        self._line(0.175, PP.SAFE_Z + 0.03)
        self._sleep(0.4)
        img = self.get_image()
        px = {} if img is None else {c: V.held_pixels(img, c) for c in ORDER}
        c = max(px, key=px.get) if px else ORDER[0]
        held = c if self._see_held(c) else None
        self._to_carry()
        self._say("이미 큐브를 들고 있어서 수거함부터 찾음" if held else "빈 집게라서 큐브부터 찾음")
        return held

    def _resume(self, moved=False):
        """선을 따라 (다시) 달린다. 콘 우회를 켰으면 갈림길에서 정한 길을 이어 간다"""
        sp, gain, trim = self.run
        if not self.cone:
            return self.auto.enable(sp, gain, False, trim)
        self._fresh()
        a = self.auto.avoid
        a.rest(moved)
        d = a.missed_gate(self._pose() or self.track.q)
        if d > 0.01:                                   # 콘을 확인하지 않은 채 갈림길을 지나쳐 있음
            self._say("갈림길에서 콘을 확인하려고 물러나는 중 (%.0fcm)" % (d * 100))
            self._straight(-d)
            a.rest(True)
        self.auto.enable(sp, gain, True, trim, keep=True)

    def _tell_route(self, what):
        """갈림길에서 하는 일을 GUI 글과 로그로 남긴다. 멈춰서 집어도 되는 곳이면 True"""
        a = self.auto.avoid
        s = self.auto.state
        if a.mode == "look":
            s = "갈림길에서 트래픽콘 확인하는 중" if a.look_msg == "갈림길 확인 중" else a.look_msg
        elif a.mode == "diag":
            s = "정상 경로에 콘이 있어 사선 길로 우회하는 중" if s == "주행 중" else s
        elif s == "주행 중":
            s = ""
        if s != self.route_msg and not (a.mode == "road" and s and s != "바로 앞에 콘"):
            if s:
                self._say(s)
            elif self.route_msg:
                self._say("선 따라 달리며 %s 찾는 중" % what)
            self.route_msg = s
        return a.free()

    def _ride(self, kind, color):
        """물체 옆에 올 때까지 선을 따라 달리고 멈춘다"""
        import numpy as np
        what = "%s %s" % ("/".join(KO[c] for c in ((color,) if isinstance(color, str) else color)), "큐브" if kind == "cube" else "수거함")
        self._say("선 따라 달리며 %s 찾는 중" % what)
        self._go({5: PP.CAM_LOOK}, strict=False)
        self._sleep(0.3)
        lap = LAP / 2 if (self.moved_any or self.prio) and kind == "cube" else LAP           # 하나라도 옮긴 뒤에는 한 바퀴만 더 찾아본다
        want = (color,) if isinstance(color, str) else tuple(color)
        w = Watch(kind, color, self.drive[1])
        sp = self.run[0]
        last, told, odo, seen_at, zone, t_pose, q, checked = None, False, 0.0, 0.0, "", 0.0, None, []
        self.route_msg, took, free = "", self.auto.avoid.took if self.cone else 0, True
        if self.cone:
            self.auto.avoid.want_here = lambda q: self._reach(kind, want, q, w.t) is not None
        self._resume(True)
        tp = on_mat = time.time()
        try:
            while True:
                if self._check():
                    tp = time.time()
                if not self.auto.enabled or self.auto.paused:
                    raise PickError("자동 주행이 멈춤 (%s)" % (self.auto.error or self.auto.state))
                now = time.time()
                tp = max(tp, now - 0.6)
                l, r = getattr(self.auto, "out", (sp, sp))
                step = (now - tp) * (l + r) / 2.0 * M_PER_SPEED      # 갈림길에서 멈춰 있거나 물러나는 동안은 가지 않은 것으로 센다
                w.moved(step, -K_W * (getattr(self.auto, "steer", STEER_ZERO) - STEER_ZERO) * (now - tp) if l or r else 0.0)
                odo += max(0.0, step)
                if self.cone:
                    free = self._tell_route(what)
                tp = now
                sp = self._pace(w)
                self.auto.tune(sp, self.run[1], self.run[2])
                if w.t is None:
                    told = False
                z = zone
                if now - t_pose > POSE_SEC:
                    t_pose, img = now, self.get_image()
                    q = self._pose(img)
                    if q is not None:
                        z = self._where(q) or zone
                        self._note(img, q)
                        t = self._near(kind, want, q)
                        if t is not None:
                            w.t = t
                        known = [k[0] for k in self.memo.known(kind, want)]
                        new = [p for p in self.fresh if p[0] == kind and p[1] in want and p[1] not in known
                               and all(math.hypot(p[2] - a, p[3] - b) > 0.12 for a, b in checked)]
                        if new and not told and free:               # 찾던 색이 처음 보임: 지나치기 전에 멈춰서 제대로 본다
                            checked.append(new[0][2:])
                            self.auto.disable()
                            self._confirm(new[0])
                            if self.cone:
                                self._fresh()
                            q = self._pose() or q
                            w.t = self._near(kind, want, q) or w.t
                            if not w.arrived():
                                self._resume()
                            tp = on_mat = now = time.time()
                known = self.memo.known(kind, want)
                if self.cone and self.auto.avoid.took - took >= 2 and known and odo > 1.0 and free:
                    if all(off_normal(self.auto.avoid, kind, X, Y) for _, X, Y in known) and (kind == "bin" or len(known) == len(want)):
                        raise NotFound("%s 콘으로 막힌 길에만 있어 갈 수 없음 (콘을 치우고 다시 누르면 이어서 함)" % (what + ("가" if kind == "cube" else "이")))
                if not told and free and (z != zone or odo - seen_at >= SCAN_MAX):
                    self.log("[PICK] 직선 입구 %s, 달린 거리 %.2fm" % (z if z != zone else "(모름)", odo))
                    zone, seen_at = z, odo
                    if not known:                          # 있는 자리를 이미 알면 멈추지 않고 간다
                        self.auto.disable()
                        self._scan(w, want)
                        if not w.arrived():
                            self._resume()
                        tp = on_mat = now = time.time()
                img = self.get_image()
                if img is not None and img is not last:
                    last = img
                    if V.mat_share(np.ascontiguousarray(img)) >= MAT_MIN:
                        on_mat = now
                    elif now - on_mat > OFF_SEC:
                        raise PickError("매트를 벗어나서 멈춤 (선 위에 다시 놓고 '출발' 을 누르면 이어서 함)")
                    objs = w.see(np.ascontiguousarray(img), self.size)
                    self.view = (img, now, [list(o["box"]) + [o["color"], round(o["r"] * 100, 1), 1] for o in objs if o["ok"]])
                if w.t and w.t[3] >= CONFIRM and not told and self._is_cell(q, w.t[1], w.t[2], w.t[0], kind):
                    w.t = None                         # 매트의 색 칸을 잘못 본 것
                if w.t and w.t[3] >= CONFIRM and not told:
                    told = True
                    self._say("%s %s 발견 (앞 %.0fcm, 옆 %.0fcm), 옆까지 가는 중" % (
                        KO.get(w.t[0], w.t[0]), "큐브" if kind == "cube" else "수거함", w.t[1] * 100, abs(w.t[2]) * 100))
                if self.cone and self.auto.avoid.ask_scan:
                    self._peek()
                    self._resume()
                    tp = on_mat = time.time()
                    continue
                if self.cone and self.auto.avoid.pick_first:      # 콘 때문에 사선으로 빠지면 지나치게 되는 것: 갈림길에 멈춘 채 다가간다
                    w.t = self._reach(kind, want, self.auto.avoid.pose, w.t) or w.t
                    if w.t is not None:
                        break
                if free and w.arrived():
                    break
                if odo > lap + (0.6 if told else 0.0):     # 방금 찾은 것은 옆까지 가 본다
                    if self.cone and self.auto.avoid.took > took and known and all(off_normal(self.auto.avoid, kind, X, Y) for _, X, Y in known):
                        raise NotFound("%s 콘으로 막힌 길에 있어 가지 못함" % "/".join(KO[k[0]] + (" 큐브는" if kind == "cube" else " 수거함은") for k in known))
                    raise NotFound("끝까지 달려도 %s 못 찾음" % (what + ("를" if kind == "cube" else "을")))
                time.sleep(0.03)
        finally:
            self.auto.disable()
        self.found = tuple(w.t)
        if self.cone and self.auto.avoid.pick_first:
            self.tried.append(to_mat(self.auto.avoid.pose, w.t[1], w.t[2]))
        self.log("[PICK] 정지: %s, 계산상 앞 %.1fcm 옆 %.1fcm" % (w.t[0], w.t[1] * 100, w.t[2] * 100))
        self._sleep(0.5)

    def _note(self, img, q):
        """달리는 화면에 보인 큐브와 수거함을 모두 기억한다"""
        import numpy as np
        img, bins, self.fresh = np.ascontiguousarray(img), [], []
        self._tell_things()
        for kind in ("bin", "cube"):
            for o in V.find(img, self.size, 0.0, V.COLORS, kind, near=0.0, far=GO_FAR[kind]):
                if o["ok"] and not self._is_cell(q, o["x"], o["y"], o["color"], kind):
                    X, Y = to_mat(q, o["x"], o["y"])
                    if kind == "bin":
                        bins.append((o["color"], X, Y))
                    elif any(c == o["color"] and math.hypot(X - a, Y - b) < 0.09 for c, a, b in bins):
                        continue                           # 수거함의 한쪽 면을 큐브로 본 것
                    self.fresh.append((kind, o["color"], X, Y))
                    self.memo.add(kind, o["color"], X, Y, 1.5 if self.cone and self.auto.out == (0.0, 0.0) else 0.75)        # 달리는 중에는 네 번 봐야 믿는다

    def _fresh(self):
        """카메라가 앞으로 다 돌아온 뒤에 찍힌 화면이 올 때까지 기다린다. 도는 중에 찍힌 화면으로는 자리를 틀리게 안다"""
        self._sleep(0.2)
        last, got, t0 = self.get_image(), 0, time.time()
        while got < 2 and time.time() - t0 < 2.0:
            self._sleep(0.02)
            img = self.get_image()
            if img is not None and img is not last:
                last, got = img, got + 1

    def _tell_things(self):
        """사선으로 갈 때 부딪히지 않게, 기억한 것들의 자리를 갈림길 코드에 알려 준다"""
        if self.cone:
            self.auto.avoid.things = [(X, Y, r) for k, r in (("bin", 0.044), ("cube", 0.016)) for _, X, Y in self.memo.known(k, ORDER)]

    def _peek(self):
        """정상 경로에 콘이 있음: 사선으로 들어가기 전에 왼쪽 앞을 둘러본다. 갈림길에서는 이쪽이 화면 밖이다"""
        a = self.auto.avoid
        self.auto.disable()
        self._say("정상 경로에 콘이 있어 사선 쪽을 둘러보는 중")
        self._sleep(0.3)
        q = tuple(float(v) for v in a.pose)
        for y in (30.0, 70.0):
            self._go({1: min(A.YAW_MAX, self.drive[1] + y)}, 220)
            for k, c, fx, fy in self._look_all():
                if not self._is_cell(q, fx, fy, c, k):
                    X, Y = to_mat(q, fx, fy)
                    self.memo.add(k, c, X, Y, CONFIRM)
                    self.log("[PICK] 사선 쪽에 %s %s (매트 %.2f, %.2f)" % (KO[c], "큐브" if k == "cube" else "수거함", X, Y))
        self._go({1: self.drive[1]}, 220)
        self._go({1: self.drive[1]}, 60)
        self._sleep(0.3)
        self._tell_things()
        self._fresh()
        a.pose = a.pose * 0 + q      # 서 있었으니 자리는 둘러보기 전 그대로
        a.ask_scan, a.scanned, a.votes, a.sure, a.t_look = False, True, [], [], time.time()

    def _confirm(self, p):
        """처음 보인 것(종류, 색, 매트 위치) 쪽으로 카메라를 돌려, 멈춘 채 다시 보고 맞으면 바로 믿는다"""
        self._say("%s %s 같은 것이 보여서 멈춰 확인하는 중" % (KO[p[1]], "큐브" if p[0] == "cube" else "수거함"))
        self._sleep(0.3)
        q = self._pose() or self.track.q
        x, y = to_body(q, p[2], p[3])
        self._go({1: max(-A.YAW_MAX, min(A.YAW_MAX, self.drive[1] + math.degrees(math.atan2(y, x))))}, 220)
        n = 0
        for k, c, fx, fy in self._look_all():
            if not self._is_cell(q, fx, fy, c, k):
                X, Y = to_mat(q, fx, fy)
                self.memo.add(k, c, X, Y, CONFIRM)
                n += (k, c) == p[:2] and math.hypot(X - p[2], Y - p[3]) < 0.15
        self.log("[PICK] 멈춰 확인: %s %s (매트 %.2f, %.2f) %s" % (KO[p[1]], "큐브" if p[0] == "cube" else "수거함", p[2], p[3], "맞음" if n else "아님"))
        self._go({1: self.drive[1]}, 220)
        self._go({1: self.drive[1]}, 60)

    def _reach(self, kind, want, q, t=None):
        """갈림길에 멈춘 자리에서 조금만 다가가면 닿는, 기억한 것 -> 따라갈 값. 이미 여기서 놓쳤던 것은 빼고"""
        near = [(t[0],) + to_mat(q, t[1], t[2])] if t and t[3] >= CONFIRM and not self._is_cell(q, t[1], t[2], t[0], kind) else []
        for c, X, Y in near + self.memo.known(kind, want):
            x, y = to_body(q, X, Y)
            if 0.0 < x < 0.34 and abs(y) < 0.30 and not any(math.hypot(X - a, Y - b) < 0.10 for a, b in self.tried):
                return [c, x, y, CONFIRM]
        return None

    def _near(self, kind, want, q):
        """기억한 것 가운데 곧 옆을 지날 것 -> 따라갈 값 [색, 앞, 옆, 본 횟수]"""
        best = None
        for c, X, Y in self.memo.known(kind, want):
            x, y = to_body(q, X, Y)
            if -0.08 < x < 0.42 and SIDE[kind][0] - 0.02 < abs(y) < FAR[kind] and (best is None or x < best[1]):
                best = [c, x, y, CONFIRM]
        return best

    def _pose(self, img=None):
        """카메라의 매트 위 위치 (x, y, 방향). 모르면 None. 카메라가 앞을 볼 때만 맞다"""
        a, img = getattr(self.auto, "avoid", None), self.get_image() if img is None else img
        if a is None or img is None:
            return None
        import numpy as np
        if self.cone and a.mode == "diag" and a.pose is not None:      # 사선에서는 이미 위치를 따라가고 있다
            if self.auto.enabled and self.auto.out != (0.0, 0.0):
                return self.track.add(tuple(float(v) for v in a.pose), time.time())
            img = np.ascontiguousarray(img)                # 서 있을 때는 코스 전체에서 다시 찾아 확인한다. 자리가 틀리면 매트의 색 칸을 수거함으로 본다
            (q, e), (p, e2) = a._search(img, a.all_cand, 6), a.loc.refine(a.pose, a.loc.observe(img), 8)
            if e < e2 - 0.03 and math.hypot(q[0] - p[0], q[1] - p[1]) > 0.03:
                self.log("[PICK] 사선에서 자리를 고침 (%.2f, %.2f, %.0f도) 오차 %.2f -> (%.2f, %.2f, %.0f도) 오차 %.2f" % (p[0], p[1], math.degrees(p[2]), e2, q[0], q[1], math.degrees(q[2]), e))
                self.track.q, a.pose = None, q
            else:
                a.pose = p
            return self.track.add(tuple(float(v) for v in a.pose), time.time())
        q, e = a._search(np.ascontiguousarray(img), a.all_cand, 4)
        k = self.track
        if self.cone and k.q is not None and time.time() - k.t < 3.0:      # 방금 있던 자리 둘레도 비슷하게 맞으면 그쪽이 맞다 (모서리에서 엉뚱한 곳에 붙는 일이 있음)
            p, e2 = a.loc.refine(k.q, a.loc.observe(np.ascontiguousarray(img)), 8)
            if e2 < e + 0.04 and math.hypot(p[0] - k.q[0], p[1] - k.q[1]) < 0.09:
                q, e = p, e2
        return self.track.add(tuple(float(v) for v in q) if e <= POSE_ERR else None, time.time())

    def _is_cell(self, q, x, y, color, kind):
        """매트의 색 칸으로 봐야 하는지. 위치를 못 쟀으면 수거함은 믿지 않고 다음 화면을 기다린다"""
        if q is None:
            return kind == "bin" and (getattr(self.auto, "avoid", None) is not None or abs(y) < BIN_SIDE)
        X, Y = to_mat(q, x, y)
        e = EDGE[kind]
        return on_cell(q, x, y, color) or not (e < X < 1.0 - e and e < Y < 1.0 - e)

    def _where(self, q):
        """지금 직선 입구에 있으면 그 이름. 아니거나 모르면 None (사선 우회에 쓰는 위치 계산을 빌려 씀)"""
        for name, x0, x1, y0, y1 in STRAIGHTS:
            if x0 < q[0] < x1 and y0 < q[1] < y1:
                return name
        return None

    def _look_all(self, n=4):
        """멈춘 채 화면 n장에서 큐브와 수거함을 모두 찾는다 -> [(종류, 색, 차체 앞, 옆)]"""
        import numpy as np
        self._sleep(0.4)
        yaw = math.radians(self._bus.read(1) - self.drive[1])
        last, got, seen, t0 = self.get_image(), 0, {}, time.time()
        while got < n and time.time() - t0 < 3.0:
            if self._check():
                t0 = time.time()
            img = self.get_image()
            if img is None or img is last:
                time.sleep(0.01)
                continue
            last, got = img, got + 1
            for kind in ("bin", "cube"):
                for o in V.find(np.ascontiguousarray(img), self.size, yaw, V.COLORS, kind, near=0.0, far=SEE_FAR[kind]):
                    if not o["ok"]:
                        continue
                    a = seen.setdefault((kind, o["color"]), [])
                    for p in a:
                        if math.hypot(p[0][0] - o["x"], p[0][1] - o["y"]) < 0.05:
                            p.append((o["x"], o["y"]))
                            break
                    else:
                        a.append([(o["x"], o["y"])])
        out = []
        for kind, c in sorted(seen):                       # bin 이 먼저
            for p in seen[kind, c]:
                if len(p) * 2 > got:
                    x, y = [float(t) for t in np.median(np.array(p), 0)]
                    if kind == "cube" and any(b[0] == "bin" and b[1] == c and math.hypot(b[2] - x, b[3] - y) < 0.09 for b in out):
                        continue
                    out.append((kind, c, x, y))
        return out

    def _sweep(self, y, kind, want, q, skip):
        """차체에서 본 방향 y(도)까지 천천히 돌면서 화면마다 찾는다. 찾는 것이 보이면 바로 서고 그 방향(도)을 돌려준다"""
        import numpy as np
        goal = max(-A.YAW_MAX, min(A.YAW_MAX, self.drive[1] + y))
        now = self._bus.read(1)
        far = abs(goal - now)
        if far > 3.0:
            self._bus.move({1: goal}, {1: SCAN_SPEED})
        need, last, t0 = far * self._bus.k / SCAN_SPEED, self.get_image(), time.time()
        while time.time() - t0 < need + 0.3 and abs(goal - now) > 1.5:
            if self._check():
                break
            now, img = self._bus.read(1), self.get_image()
            if img is None or img is last:
                time.sleep(0.01)
                continue
            last = img
            yaw = math.radians(now - self.drive[1])
            for o in V.find(np.ascontiguousarray(img), self.size, yaw, {c: V.COLORS[c] for c in want}, kind, near=0.0, far=SEE_FAR[kind]):
                if not o["ok"] or self._is_cell(q, o["x"], o["y"], o["color"], kind):
                    continue
                b = math.degrees(math.atan2(o["y"], o["x"]))
                if abs(b) > 100 or any(abs(b - t) < 20 for t in skip):
                    continue
                self._bus.move({1: now}, {1: 220})
                return b
        self._go({1: goal}, 220)
        return None

    def _scan(self, w, want):
        """멈춘 채 카메라를 좌우 90도까지 돌려 보이는 것을 모두 기억하고, 다시 앞을 본다"""
        kind = w.kind
        self._say("직선 입구에서 멈춰 좌우 90도로 %s 찾는 중" % ("큐브" if kind == "cube" else "수거함"))
        self._sleep(0.3)
        q = self._pose() or (self.track.q if time.time() - self.track.t < 3.0 else None)
        views, was, skip = list(SCAN_YAWS), 0.0, []
        while views:
            y = views.pop(0)
            if was * y < 0:                                # 이미 본 앞쪽까지는 빨리 돌아온다
                self._go({1: self.drive[1]}, 220)
            t = self._sweep(y, kind, want, q, skip)
            if t is not None:                              # 도는 중에 찾는 것이 보임: 그쪽을 보고 멈춰서 확인한다
                self.log("[PICK] 도는 중에 %s 같은 것이 보여서 멈춰 확인 (%+.0f도)" % ("큐브" if kind == "cube" else "수거함", t))
                skip.append(t)
                views.insert(0, y)
                y = t
                self._go({1: max(-A.YAW_MAX, min(A.YAW_MAX, self.drive[1] + y))}, 220)
            was, hit = y, None
            for k, c, fx, fy in self._look_all():
                cell = self._is_cell(q, fx, fy, c, k)
                self.log("[PICK] 둘러보기 %+.0f도: %s %s 앞 %.1fcm 옆 %.1fcm%s" % (
                    y, KO[c], "큐브" if k == "cube" else "수거함", fx * 100, fy * 100, " (매트의 색 칸이거나 매트 밖)" if cell else ""))
                if cell:
                    continue
                if q is not None:
                    X, Y = to_mat(q, fx, fy)
                    self.memo.add(k, c, X, Y, CONFIRM)
                if k == kind and c in want and (hit is None or math.hypot(fx, fy) < math.hypot(hit[1], hit[2])):
                    hit = [c, fx, fy, CONFIRM]
            if hit is not None:
                if q is None and -0.05 < hit[1] and SIDE[kind][0] <= abs(hit[2]) < FAR[kind]:
                    w.t = hit                              # 매트 위치를 모르면 달린 거리로만 따라간다
                break
        self._go({1: self.drive[1]}, 220)
        self._go({1: self.drive[1]}, 60)              # 카메라 방향이 주행에 중요해서 한 번 더 맞춘다
        if q is not None:
            w.t = self._near(kind, want, q) or w.t

    # ------------------------------------------------------------ 자리 맞추기
    def _need(self, kind, x, y, o3=None):
        """서보 1번 기준 위치 -> 차체를 앞으로 옮길 거리"""
        a = math.radians(self.drive[1])
        fx, fy = x * math.cos(a) + y * math.sin(a), y * math.cos(a) - x * math.sin(a)
        w = stop_x(kind, fy, self.drive[1])
        if w is None and not self.back and 0.10 < abs(fy) < FAR[kind]:
            return "turn", math.copysign(TURN_IN[0 if abs(fy) < (0.20 if kind == "cube" else 0.27) else 1], fy), o3
        if w is None:
            raise (Missed if kind == "bin" and self.driving and abs(fy) > 0.15 else PickError)("%s 이 선에서 %s (팔 축에서 옆으로 %.1fcm, %s)" % (
                "큐브" if kind == "cube" else "수거함", "너무 멂" if abs(fy) > 0.15 else "너무 가까움", abs(fy) * 100,
                "15cm 쯤에 놓아 주세요" if kind == "cube" else "17cm 쯤에 놓아 주세요"))
        self.log("[PICK] %s 차체 기준 앞 %.1fcm 옆 %.1fcm, 닿는 앞 거리 %.1f~%.1fcm" % (kind, fx * 100, fy * 100, w[0] * 100, w[1] * 100))
        if w[0] - 0.002 <= fx <= w[1] + 0.002:
            return 0.0
        return fx - (w[0] + w[1]) / 2

    def _need_move(self, o):
        """0 이면 그 자리에서 집는다. 아니면 옮길 거리나 ("plan", 움직임, 큐브)"""
        if not self.driving:
            return 0.0
        a = math.radians(self.drive[1])
        fx, fy = o[1] * math.cos(a) + o[2] * math.sin(a), o[2] * math.cos(a) - o[1] * math.sin(a)
        turned = self.face is not None and abs(self.face) > (ALIGN if self.plans == 0 else ALIGN + 5.0)      # 한 번 옮긴 뒤 조금 남은 것은 집게가 맞춰 준다
        if self.plans < 3 and (turned or stop_x("cube", fy, self.drive[1]) is None):
            face = None if self.face is None else math.degrees(math.atan2(fy, fx)) - self.face
            others = []
            if self.now is not None:
                for k, r in (("bin", 0.07), ("cube", 0.03)):
                    for c, X, Y in self.memo.known(k, ORDER):
                        x, y = to_body(self.now, X, Y)
                        if (k, c) != ("cube", o[0]):
                            others.append((x, y, r))
            if self.cone and self.now is not None:         # 갈림길 옆에서 집을 때 콘 쪽으로 가지 않게
                for X, Y in self.auto.avoid.known():
                    x, y = to_body(self.now, X, Y)
                    others.append((x, y, 0.06))
            p = None
            for k in (1.0, 0.75):                          # 길이 없으면 둘레 물건과의 여유를 조금 줄여서 다시 찾는다
                near = [(x, y, t) for x, y, t in ((x, y, min(k * r, gap(x, y) - 0.003)) for x, y, r in others) if t > 0]      # 이미 가까운 것에는 더 가까워지지만 않게
                p = p or plan(fx, fy, face, self.drive[1], near) or plan(fx, fy, face, self.drive[1], near, 10.0)
            self.log("[PICK] 큐브가 %s도 돌아가 있음, 앞 %.1fcm 옆 %.1fcm -> 옮길 길 %s" % (
                "?" if self.face is None else "%+.0f" % self.face, fx * 100, fy * 100, "없음" if p is None else "%+.0f도, %+.0fcm, %+.0f도" % (p[0], p[1] * 100, p[2])))
            self.plans += 1
            if p is not None:
                return "plan", p, o
        return self._need("cube", o[1], o[2], o)

    def _aim_cube(self, yaws):
        """큐브를 찾아 가운데에 놓고, 얼마나 돌아가 있는지도 잰다"""
        if self.expect is not None:
            yaws = [self.expect] + list(yaws)
        o = PickPlace._aim_cube(self, yaws)
        self.face = None
        if o is None or not self.driving:
            return o
        self.expect = math.degrees(math.atan2(o[2], o[1])) - self.drive[1]
        got = self._face(o)
        if self.face is None and got is not None:            # 그림자 때문에 각도를 못 쟀으면 고개를 조금 돌려 다시 잰다
            b = math.degrees(math.atan2(o[2], o[1]))
            for off in (-14.0, 14.0):
                if abs(b + off) < A.YAW_MAX:
                    self._go({1: b + off})
                    self._sleep(0.45)
                    got = self._face(o) or got
                    if self.face is not None:
                        break
            self._go({1: max(-A.YAW_MAX, min(A.YAW_MAX, b))})
        self.log("[PICK] 큐브 면의 각도: %s" % ("모름" if self.face is None else "%+.0f도" % self.face))
        if not got and self.now is not None:
            a = math.radians(self.drive[1])
            X, Y = to_mat(self.now, o[1] * math.cos(a) + o[2] * math.sin(a), o[2] * math.cos(a) - o[1] * math.sin(a))
            if not (0.0 < X < 1.0 and 0.0 < Y < 1.0):
                self.log("[PICK] 매트 밖에 보인 것이 큐브 모양이 아님 (손이나 신발일 수 있음)")
                return None
        return o

    def _face(self, o):
        """지금 화면에서 큐브가 팔 방향에서 돌아간 각도를 재서 self.face 에 넣는다. 각도를 잰 화면들을 돌려준다"""
        import numpy as np
        b = math.degrees(math.atan2(o[2], o[1]))
        yaw = math.radians(self._bus.read(1))
        got, last, t0 = [], None, time.time()
        while len(got) < 3 and time.time() - t0 < 2.0:
            self._check()
            img = self.get_image()
            if img is None or img is last:
                time.sleep(0.01)
                continue
            last, img = img, np.ascontiguousarray(img)
            c = [t for t in V.find(img, self.size, yaw, {o[0]: V.COLORS[o[0]]}) if t["ok"] and math.hypot(t["x"] - o[1], t["y"] - o[2]) < 0.04]
            a = V.cube_turn(img, c[0], self.size) if c else None
            if a is not None:                              # 고개를 돌려 쟀으면, 큐브 쪽을 볼 때의 각도로 바꾼다
                a = (a + math.degrees(math.atan2(c[0]["y"], c[0]["x"])) - b + 45.0) % 90.0 - 45.0
            got.append(a)
        got = [t for t in got if t is not None]
        if len(got) >= 2:
            z = [math.radians(4 * t) for t in got]                 # 90도마다 같으므로 4배 각도로 평균
            c, s = sum(math.cos(t) for t in z), sum(math.sin(t) for t in z)
            if math.hypot(c, s) > 0.8 * len(z):
                self.face = math.degrees(math.atan2(s, c)) / 4.0
        return got

    def _follow(self, p, o):
        """plan 의 움직임대로 간다. 되돌아올 수 있게 모두 적어 둔다"""
        a, d, a2 = p
        if not self.back:
            self.back = []
        b = math.degrees(math.atan2(o[2], o[1])) - self.drive[1]             # 차체에서 본 큐브 방향
        R = o[3]
        for turn in (True, False):
            deg = a if turn else a2
            if abs(deg) > 1:
                left, seen, m = deg, True, 0
                while abs(left) > (1 if left == deg else 8) and seen and m < 6:      # 나눠 돌면서 큐브를 다시 보고, 실제로 돈 만큼 뺀다
                    m += 1
                    step = math.copysign(min(abs(left), TURN_STEP), left)
                    if abs(b - step + self.drive[1]) > A.YAW_MAX - 3:
                        break
                    c = math.radians(b + self.drive[1])
                    n = self._turn_in(step, (o[0], R * math.cos(c), R * math.sin(c), R))
                    seen = n is not None
                    if seen:
                        t = math.degrees(math.atan2(n[2], n[1])) - self.drive[1]
                        left -= b - t
                        b, R = t, n[3]
                    else:
                        left -= step
                        b -= step
                deg = left if abs(left) > 8 or left == deg else 0.0
                if deg:                                     # 큐브가 안 보이는 방향으로 남은 만큼
                    self._say("큐브 면을 마주 보려고 도는 중 (%+.0f도)" % deg)
                    self._turn(deg)
                    self.back.append(("turn", deg))
                    if self.now is not None:
                        self.now = (self.now[0], self.now[1], self.now[2] - math.radians(deg))
                    b -= deg
            if turn and abs(d) > 0.004:
                self._say("큐브 면을 마주 보는 자리로 가는 중 (%+.0fcm)" % (d * 100))
                self.back.append(("go", d))
                self._straight(d)
                if self.now is not None:
                    self.now = (self.now[0] + d * math.cos(self.now[2]), self.now[1] + d * math.sin(self.now[2]), self.now[2])
                x, y = R * math.cos(math.radians(b)) - d, R * math.sin(math.radians(b))
                b, R = math.degrees(math.atan2(y, x)), math.hypot(x, y)
        self.expect = b

    def _lost(self):
        """다가가다 큐브를 놓침: 발밑이나 바로 옆이면 카메라에 안 보이므로, 온 길을 되돌아가 처음 보인 자리에서 다시 본다"""
        if self.driving and self.back:
            self.log("[PICK] 다가가다 큐브가 안 보여서, 처음 보인 자리로 돌아가 다시 봄")
            self._go_back()
            self.now, self.expect, self.plans = self._pose() or self.pose0, None, 2

    def _nudge(self, d, kind="cube"):
        """바퀴로 앞(+)뒤(-)로 조금. ("turn", 각도, 큐브) 면 큐브 쪽으로 돈다"""
        if isinstance(d, tuple) and d[0] == "plan":
            return self._follow(d[1], d[2])
        if isinstance(d, tuple):
            return self._turn_in(d[1], d[2], kind)
        d = max(-0.10, min(0.10, d))
        self._say("%s (%+.1fcm)" % (("%s에 다가가는 중" % ("큐브" if kind == "cube" else "수거함")) if self.back else "자리 맞추는 중", d * 100))
        if self.back:
            self.back.append(("go", d))
        self._straight(d)
        if self.now is not None:
            self.now = (self.now[0] + d * math.cos(self.now[2]), self.now[1] + d * math.sin(self.now[2]), self.now[2])

    def _straight(self, d):
        s = math.copysign(NUDGE, d)
        end = time.time() + abs(d) / (NUDGE * M_PER_SPEED)
        try:
            while time.time() < end:
                self._check()
                self.wheels(s, s)
                time.sleep(0.02)
        finally:
            self.stop_wheels()
        self._sleep(0.4)

    def _turn(self, deg):
        """제자리에서 왼쪽(+)으로 deg 도"""
        s = math.copysign(TURN, deg)
        end = time.time() + math.radians(abs(deg)) / (TURN * self.turn_w)
        try:
            while time.time() < end:
                self._check()
                self.wheels(-s, s)
                time.sleep(0.02)
        finally:
            self.stop_wheels()
        self._sleep(0.4)

    def _turn_in(self, deg, o, kind="cube"):
        """큐브가 멀 때: 큐브 쪽으로 돌고, 큐브 방향이 바뀐 만큼으로 실제로 돈 각도를 잰다"""
        self._say("%s 멀어서 그쪽으로 도는 중 (%.0f도)" % ("큐브가" if kind == "cube" else "수거함이", abs(deg)))
        was = math.degrees(math.atan2(o[2], o[1]))
        self._turn(deg)
        self.back.append(("turn", deg))
        self._go({1: max(-A.YAW_MAX, min(A.YAW_MAX, was - deg))})
        self.now = None if self.now is None else (self.now[0], self.now[1], self.now[2] - math.radians(deg))
        n = self._look(kind, o[0], bad=self._cell if kind == "bin" else None)
        if n is None:
            return None
        real = was - math.degrees(math.atan2(n[2], n[1]))
        self.log("[PICK] 돌기: 목표 %.0f도, 실제 %.0f도" % (deg, real))
        if 0.4 < real / deg < 2.6:
            if abs(deg) >= 15.0:                           # 작은 회전은 재는 오차가 커서 도는 빠르기를 고치는 데 쓰지 않는다
                self.turn_w = max(0.6, min(3.0, self.turn_w * max(0.7, min(1.4, real / deg))))      # 한 번 잘못 잰 것에 크게 끌려가지 않게 조금씩
            self.back[-1] = ("turn", real)
            if self.now is not None:
                self.now = (self.now[0], self.now[1], self.now[2] + math.radians(deg - real))
        return n

    def _go_back(self):
        """다가간 순서를 거꾸로 해서 선 위 제자리로. 끝나면 매트 위치로 방향을 한 번 더 맞춘다"""
        self._go({1: self.drive[1]})
        if not self.back:
            return
        self._say("다가간 만큼 되돌아가는 중")
        todo, self.back = self.back[::-1], []
        for what, v in todo:
            (self._straight if what == "go" else self._turn)(-v)
        self._go({5: PP.CAM_LOOK}, strict=False)
        for k in range(4):
            self._sleep(0.4)
            a, b = self.pose0, self._pose()
            if a is None or b is None:
                break
            c = V.AXIS_TO_CAM                                  # 도는 중심(팔 축)의 자리로 비교한다
            dx = (a[0] - c * math.cos(a[2])) - (b[0] - c * math.cos(b[2]))
            dy = (a[1] - c * math.sin(a[2])) - (b[1] - c * math.sin(b[2]))
            gap = math.hypot(dx, dy)
            off = (math.degrees(b[2] - a[2]) + 180.0) % 360.0 - 180.0      # 매트 각도는 왼쪽으로 돌면 줄어든다
            self.log("[PICK] 되돌아온 위치 차이 %.1fcm, 방향 차이 %+.0f도" % (gap * 100, off))
            if gap > 0.30:
                break
            if gap > 0.035 and k < 2:                         # 많이 어긋났으면 제자리 쪽으로 돌아서 간다
                t = (math.degrees(b[2] - math.atan2(dy, dx)) + 180.0) % 360.0 - 180.0
                s = 1.0
                if abs(t) > 90.0:
                    t, s = t - math.copysign(180.0, t), -1.0
                self._turn(t)
                self._straight(s * gap)
                self._turn((math.degrees((b[2] - math.radians(t)) - a[2]) + 180.0) % 360.0 - 180.0)
            elif abs(off) > 5.0:
                self._turn(off)
            else:
                break

    def _cell(self, x, y):
        """팔 기준 (x, y)가 매트의 색 칸 자리인지"""
        a = math.radians(self.drive[1])
        return self.now is not None and on_cell(self.now, x * math.cos(a) + y * math.sin(a), y * math.cos(a) - x * math.sin(a), self.bin_color)

    def _see_bin(self, color, t):
        """있을 자리 t(팔 기준)를 보고, 없으면 그 둘레를 본다"""
        for off, m in ((0, 0.10), (0, 0.18), (25, 0.20), (-25, 0.20)):
            self._go({1: max(-A.YAW_MAX, min(A.YAW_MAX, math.degrees(math.atan2(t[1], t[0])) + off))})
            o = self._look("bin", color, t, near_m=m, bad=self._cell)
            if o is not None:
                return o
        return None

    def _find_bin(self, color):
        if not self.driving:
            return PickPlace._find_bin(self, color)
        self.bin_color = color
        a = math.radians(self.drive[1])
        x, y = self.found[1], self.found[2]
        t = (x * math.cos(a) - y * math.sin(a), x * math.sin(a) + y * math.cos(a))
        o = None
        for _ in range(6):
            for _ in range(2):                             # 찾은 뒤 가운데 놓고 다시 잰다
                n = self._see_bin(color, t)
                if n is None:
                    raise Missed("%s 수거함이 있을 자리에 없음" % KO[color])
                o, t = n, (n[1], n[2])
            d = self._need("bin", o[1], o[2], o)
            if not d:
                break
            n = self._nudge(d, "bin")
            if n is not None:
                t = (n[1], n[2])
            elif not isinstance(d, tuple):
                t = (t[0] - d * math.cos(a), t[1] - d * math.sin(a))
        return math.degrees(math.atan2(o[2], o[1])), o[3]

    def _put_back(self, yaw, r, z):
        if not self.driving and r > 0:
            return PickPlace._put_back(self, yaw, r, z)
        return ". 큐브는 든 채로 멈춤"
