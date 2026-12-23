# -*- coding: utf-8 -*-
"""노란 갈림길에서 정상 경로 / 사선 경로 고르기 (JETANK 실물용, Python 3.6 / numpy 1.19 / torch 1.7)

  1. 평소에는 도로 모델이 달린다 (step 이 None 을 돌려준다).
  2. 노란 칸 앞에 오면 잠깐 멈추고, 정상 경로(노랑 -> 모서리 -> 주황)에 트래픽콘이 있는지 여러 장을 본다.
  3. 콘이 없으면 그대로 정상 경로 (도로 모델). 콘이 있으면 매트 도면 위 위치를 보며 사선 길로 가서
     주황 칸에서 본선에 합류한 뒤 도로 모델에게 다시 넘긴다. 두 길 다 막히면 멈춰서 기다린다.

사선 테이프를 그대로 밟고 가면 차체가 정상 경로의 첫 콘에 닿으므로(약 1.6 cm), 조금 일찍 꺾고
테이프의 왼쪽으로 SHIFT 만큼 붙어서 간다. 좌표: 매트 한 변 = 1, x 오른쪽, y 아래, 각도는 시계 방향이 +.
"""
import math
from cone_avoid import Localizer, ConeFinder, cam_rays, CAM_FWD, V_K  # noqa: E402

K_TURN = 1.0                   # 회전(rad/s) = K_TURN * 조향 (실물 사선 주행에서 0.7~1.05)
SHIFT = 0.070                  # 사선 테이프에서 왼쪽으로 비켜 가는 거리
DIAG_A, DIAG_B = (0.577, 0.747), (0.847, 0.444)      # 사선 테이프 위 두 점
GATE_X, GATE_Y, GATE_TH = (0.30, 0.44), 0.78, 0.42   # 카메라가 여기 오면 멈춰서 본다
GATE_ERR = 0.43                # 화면과 도면이 이보다 잘 맞아야 위치를 믿는다
GATE_ERR2, GATE_GAP = 0.51, 0.03      # 수거함 같은 것이 놓여 화면이 도면과 덜 맞을 때: 콘이 보이면 이 값까지 후보로 보고, 멈춰서 다른 자리들보다 GATE_GAP 만큼 더 맞으면 믿는다
GATE_FAR = 0.62                # 정상 경로에 콘이 보이면 카메라가 여기까지 지나쳤어도 물러나서 사선으로 간다
DIAG_LOST_ERR = 0.52
LOOK_SEC, LOOK_N = 1.0, 6      # 멈춰서 보는 시간과 최소 화면 수
LOOK_TH = 0.18                 # 멈춰서 볼 때는 희미한 콘도 센다 (선 위에 있는 것만, 여러 장의 절반 이상)
ON_PATH = 0.055                # 콘이 선에서 이 거리 안이면 그 길이 막힌 것
LOOK_AHEAD = 0.09
BACK_X, BACK_SEC = 0.33, 1.5    # 갈림길을 지나쳐 섰으면 카메라가 여기 올 때까지 물러난 뒤 꺾는다. BACK_SEC: 계산한 시간에 더하는 여유
STEER_MAX = 0.95               # 속도 대비 최대 조향
DIAG_SPEED = 0.35              # 사선에서의 최고 속도
LOST_SEC = 1.0                 # 사선에서 위치를 이만큼 잃으면 정지
NEAR_F, NEAR_R = 0.24, 0.06    # 바로 앞 콘이면 정지 (갈림길을 못 알아본 경우 포함)
BODY_W = 0.0955                # 차체 반폭 + 여유 3mm (12-23 15:10 실물: 여유가 커서 지나갈 수 있는 큐브 앞에서 멈췄음). 사선 옆의 큐브와 수거함을 볼 때 쓴다
BOX_R, BOX_H = 0.022, 0.068      # GUI 에 그릴 콘 상자 크기 (받침 반폭, 높이). 판단에는 쓰지 않음
MERGED_Y = 0.36                # 사선이 본선에 붙어 나란해진 뒤 (카메라 y). 여기부터는 멈춰서 집어도 된다
REARM = 8.0                    # 갈림길을 지난 뒤 (속도 x 초) 만큼 달려야 다시 살핀다


def _wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def looks_cone(img, u, v):
    """콘 후보 (u, v = 받침) 둘레가 주황색인지. 빨강 큐브나 수거함을 콘으로 잘못 보는 것을 막는다"""
    import cv2
    u, v = int(round(u)), int(round(v))
    import pick_vision                               # 화면이 푸르게 나올 때는 색을 되돌려서 본다
    p = pick_vision.balance(img)[max(0, v - 14):v + 4, max(0, u - 7):u + 8]
    if p.size == 0:
        return False
    h = cv2.cvtColor(p, cv2.COLOR_BGR2HSV).astype(int)
    H, on, n = h[..., 0], (h[..., 1] >= 70) & (h[..., 2] >= 40), float(p.shape[0] * p.shape[1])
    orange, red = (on & (H >= 6) & (H <= 28)).sum() / n, (on & ((H <= 4) | (H >= 168))).sum() / n
    green = (on & (H >= 36) & (H <= 95)).sum() / n
    if orange < .10 or orange < red or orange < green:
        return False
    return not (u < 12 and red > .10)               # 화면 왼쪽 끝은 노랗게 나와서 빨강이 주황처럼 보인다


def _dense(P, n=300):
    import numpy as np
    P = np.array(P, float)
    c = np.r_[0, np.cumsum(np.hypot(*np.diff(P, axis=0).T))]
    s = np.linspace(0, c[-1], n)
    return np.c_[np.interp(s, c, P[:, 0]), np.interp(s, c, P[:, 1])]


def diag_path():
    """도는 중심이 따라갈 길: 노랑 앞 -> (일찍 꺾기) -> 사선 왼쪽 -> 주황에서 본선 합류"""
    import numpy as np
    a, b = np.array(DIAG_A), np.array(DIAG_B)
    t = (b - a) / np.hypot(*(b - a))
    n = np.array([t[1], -t[0]])                     # 진행 방향의 왼쪽
    p, q = a + n * SHIFT - t * .09, a + n * SHIFT + t * .385
    g = np.radians(np.arange(0, -91, -10))          # 합류: 본선을 넘지 않게 왼쪽에서 붙어 모서리를 따라 계속 왼쪽으로 돈다
    arc = [(.703 + .142 * math.cos(v), .288 + .142 * math.sin(v)) for v in g]
    P = _dense([(.22, .85), (.29, .840), tuple(p), tuple(q), (.833, .335)] + arc + [(.50, .146)], 700)
    k = np.hanning(61)
    k /= k.sum()
    pad = 30
    Q = np.vstack([2 * P[0] - P[pad:0:-1], P, 2 * P[-1] - P[-2:-pad - 2:-1]])
    return np.stack([np.convolve(Q[:, i], k, 'valid') for i in (0, 1)], 1)


class DiagDriver(object):
    """step(img, now, speed) -> None(도로 모델이 운전) 또는 (left, right, route, state)"""

    def __init__(self, map_npz, cone_pth, dev, half, log=print):
        import numpy as np
        self.np, self.log = np, log
        self.tell = lambda s: None                  # 진행 기록을 GUI 로 보내는 함수 (AutoDriver 가 지정)
        z = np.load(map_npz)
        self.cam = [float(v) for v in z["cam"]]
        self.loc = Localizer(z["tex"], self.cam, z["loop"])
        self.loc_loop = z["loop"]
        c = self.loc.cand                           # 갈림길로 다가오는 자세만 찾는다 (전체 탐색은 느림)
        k = (c[:, 0] > .10) & (c[:, 0] < .48) & (c[:, 1] > .72) & (c[:, 2] > -.6) & (c[:, 2] < 1.5)
        self.all_cand, self.loc.cand = c, c[k]
        self.near_cand = c[(c[:, 0] > .24) & (c[:, 0] < GATE_FAR + .04) & (c[:, 1] > .72) & (abs(c[:, 2]) < .9)]
        self.find = ConeFinder(cone_pth, dev, half)
        L = z["loop"]
        i = int(np.hypot(L[:, 0] - .50, L[:, 1] - .846).argmin())
        L = np.roll(L, -i, 0)
        j = int(np.hypot(L[:, 0] - .851, L[:, 1] - .47).argmin())
        self.normal = _dense(L[:j + 1])             # 정상 경로: 노랑 교차점 다음 ~ 사선이 합류하기 전
        self.diag = _dense([DIAG_A, DIAG_B])
        self.path = P = diag_path()
        T, C = np.gradient(P, axis=0), []           # 사선에서 위치를 놓쳤을 때 다시 찾을 자세들
        for i in range(40, len(P), 18):
            h = math.atan2(T[i, 1], T[i, 0])
            for o in (-.05, 0., .05):
                for a in (-.4, -.2, 0., .2, .4):
                    C.append((P[i, 0] - o * math.sin(h) + CAM_FWD * math.cos(h + a),
                              P[i, 1] + o * math.cos(h) + CAM_FWD * math.sin(h + a), h + a))
        self.diag_cand = np.array(C, np.float32)
        self.want_here = None                       # 집기 코드가 넣는 함수 (매트 위치) -> 여기서 집거나 놓을 것이 있는지
        self.things = []                            # 집기 코드가 알려 주는 큐브와 수거함 [(X, Y, 반지름)]
        self.reset()

    def reset(self):
        self.pick_first = False                     # 정상 경로가 막혔는데 집을 것이 여기서 닿음: 집기 코드가 가져간다
        self.ask_scan, self.scanned = False, False  # 사선으로 가기 전에 집기 코드가 사선 쪽을 둘러보게 한다
        self.took = 0                               # 사선으로 돌아간 횟수
        self.mode = "road"                          # road / look / diag
        self.pose, self.err, self.t_last, self.t_ok = None, 1., None, 0.
        self.guess, self.n, self.run, self.passed = None, 0, 0., False
        self.votes, self.sure, self.t_look, self.back_until = [], [], 0., 0.
        self.steer, self.bias, self.cmd = 0., 0., (0., 0.)
        self.hold, self.checked, self.prior = 0., False, 0
        self.stopped = False
        self.near_try, self.near_t, self.near_why = 0, -9., ""
        self.near_n, self.cones, self.hit, self.look_msg = 0, [], 0, ""
        self.cone_n, self.cone_told = 0, False      # 진행 기록용: 콘이 이어서 보인 화면 수
        self.raw, self.view = None, None            # GUI 표시용: 판단에 쓴 화면과 그 화면의 콘

    def free(self):
        """멈춰서 집거나 둘러봐도 되는지. 갈림길 확인 중과 사선 위에서는 안 된다"""
        return self.mode == "road" or (self.mode == "diag" and self.pose is not None and
                                        self.pose[1] < MERGED_Y and _wrap(self.pose[2]) < -1.1)

    def rest(self, moved):
        """집기 코드가 멈췄다가 이어서 달리기 직전에 부른다. moved: 그 사이에 차체를 움직였는지"""
        self.t_last, self.cmd, self.near_n, self.raw, self.pick_first = None, (0., 0.), 0, None, False
        if self.mode == "diag" and moved:           # 사선이 끝난 자리에서 집고 돌아옴: 도로 모델이 이어서 간다
            self.mode, self.pose, self.passed, self.run = "road", None, True, 0.
        elif moved:
            self.mode, self.pose, self.guess = "road", None, None

    def missed_gate(self, q):
        """아직 길을 고르지 않았는데 갈림길 확인 자리를 지나쳐 서 있으면 물러날 거리. 아니면 0"""
        if self.passed or self.mode != "road" or q is None:
            return 0.
        if GATE_X[1] - .03 < q[0] < .62 and q[1] > .74 and abs(_wrap(q[2])) < .8:
            return min(.25, (q[0] - .37) / max(.6, math.cos(q[2])))
        return 0.

    def _thing_on(self, P):
        """차체가 길 P 를 따라갈 때 스치는 큐브나 수거함"""
        np = self.np
        for X, Y, r in self.things:
            if len(P) and float(np.hypot(P[:, 0] - X, P[:, 1] - Y).min()) < BODY_W + r:
                return X, Y
        return None

    def known(self):
        return [(c[0], c[1]) for c in self.cones]

    # ---- 위치
    def _track(self, img, dt):
        """지금 자세에서 이어서 맞춘다. 성공하면 True"""
        o = self.loc.observe(img)
        p, th = self.pose.copy(), self.pose[2]
        v, w = self.cmd
        p[2] += w * dt
        p[0] += v * dt * math.cos(th) - CAM_FWD * w * dt * math.sin(th)
        p[1] += v * dt * math.sin(th) + CAM_FWD * w * dt * math.cos(th)
        q, e = self.loc.refine(p, o)
        self.err = e
        if e < DIAG_LOST_ERR and math.hypot(q[0] - p[0], q[1] - p[1]) < .06 and abs(q[2] - p[2]) < .35:
            self.pose = q
            return True
        return False

    def _search(self, img, cand=None, top=3):
        """갈림길로 다가오는 자세 전체에서 찾기 (JETANK 에서 빠르게 돌도록 점과 후보를 줄임)"""
        np, L, o = self.np, self.loc, self.loc.observe(img)
        cand = L.cand if cand is None else cand
        sub = slice(None, None, 4)
        e = []
        for k in range(0, len(cand), 400):
            _, _, ix, iy = L._px(cand[k:k + 400], sub)
            e.append(np.minimum(((L.maps[0][0][iy, ix] - o[None, sub]) ** 2).sum(2), .3).mean(1))
        return min((L.refine(cand[j], o, 8) for j in np.argsort(np.concatenate(e))[:top]), key=lambda z: z[1])

    def _really_here(self, img):
        """멈춘 자리에서 코스 전체와 비교해 정말 노란 갈림길 앞인지 확인 (다른 색 칸 앞에서 착각하지 않게)"""
        np, p, c = self.np, self.pose, self.all_cand
        q, e = self._search(img, c, 8)
        if not (e > self.err - .02 or math.hypot(q[0] - p[0], q[1] - p[1]) < .08):
            return False
        if self.err < GATE_ERR:
            return True
        far = (np.hypot(c[:, 0] - p[0], c[:, 1] - p[1]) > .2) | (np.abs((c[:, 2] - p[2] + math.pi) % (2 * math.pi) - math.pi) > .8)
        return self._search(img, c[far], 8)[1] - self.err > GATE_GAP      # 다른 자리로는 이만큼 잘 맞지 않아야 한다

    def _find_on_diag(self, img, lost):
        """사선에서 위치를 놓쳤을 때: 마지막 위치보다 조금 뒤 ~ 앞쪽에서 다시 찾는다"""
        np, p, c = self.np, self.pose, self.diag_cand
        k = np.hypot(c[:, 0] - p[0], c[:, 1] - p[1]) < .22
        if not k.any():
            return False
        q, e = self._search(img, c[k], 4)
        far = math.hypot(q[0] - p[0], q[1] - p[1])
        if e < (.49 if lost else self.err - (.008 if far < .06 else .04)) and far < .25:
            self.pose, self.err = q, e
            return True
        return False

    def warm_up(self):
        """첫 계산이 느려서 출발 전에 한 번 돌려 둔다"""
        img = self.np.full((224, 224, 3), 128, self.np.uint8)
        self._see(img)
        self._search(img)

    def _acquire(self, img, lim=GATE_ERR):
        """갈림길 근처인지 찾는다. 두 번 이어서 같은 곳이어야 믿는다"""
        q, e = self._search(img)
        self.err = e
        if e < lim and self.loc.on_mat(q) > .45:
            g, self.guess = self.guess, q
            if g is not None and math.hypot(q[0] - g[0], q[1] - g[1]) < .07 and abs(q[2] - g[2]) < .3:
                self.pose, self.guess = q, None
        else:
            self.guess = None

    # ---- 콘
    def _see(self, img, th=.35):
        """[(앞, 오른쪽)] 카메라 기준 콘 위치"""
        np, out = self.np, []
        raw = []
        for u, v, p in self.find(img, th):
            f, r, ok = cam_rays(self.cam, np.array([u]), np.array([v]))
            if ok[0] and f[0] < .75 and looks_cone(img, u, v):
                out.append((float(f[0]), float(r[0])))
                raw.append((float(u), float(v), p))
        self.raw = (img, raw, out)
        return out

    def _pixel(self, f, r, z):
        """바닥에서 높이 z 인 점 (앞 f, 오른쪽 r) -> 화면 좌표 (cam_rays 의 반대)"""
        fx, fy, cx, cy, p, ro, h, k = self.cam
        d = h - z
        Z, Y = f * math.cos(p) + d * math.sin(p), d * math.cos(p) - f * math.sin(p)
        X, Y = r * math.cos(ro) + Y * math.sin(ro), Y * math.cos(ro) - r * math.sin(ro)
        s = math.hypot(X, Y)
        th = math.atan2(s, Z)
        q = th
        for _ in range(6):
            q -= (q * (1 + k * q * q) - th) / (1 + 3 * k * q * q)
        return cx + fx * q * X / max(s, 1e-6), cy + fy * q * Y / max(s, 1e-6)

    def _make_view(self, now):
        """방금 판단에 쓴 콘을 GUI 가 그릴 수 있게 정리: [왼쪽, 위, 오른쪽, 아래, 확률 %, 정상 경로를 막는지]"""
        img, raw, out = self.raw
        mat = self._to_mat(out) if self.pose is not None else [None] * len(out)
        box = []
        for (_, _, p), (f, r), m in zip(raw, out, mat):
            q = [self._pixel(f + a * BOX_R, r + b * BOX_R, 0.) for a in (-1, 1) for b in (-1, 1)] + [self._pixel(f, r, BOX_H)]
            x, y = [c[0] for c in q], [c[1] for c in q]
            box.append([round(min(x), 1), round(min(y), 1), round(max(x), 1), round(max(y), 1), int(round(p * 100)),
                        int(m is not None and self._dist(self.normal, m) < ON_PATH)])
        self.view = (img, now, box)

    def _to_mat(self, s):
        x, y, th = self.pose
        c, d = math.cos(th), math.sin(th)
        return [(x + f * c - r * d, y + f * d + r * c) for f, r in s]

    def _dist(self, line, c):
        return float(self.np.hypot(line[:, 0] - c[0], line[:, 1] - c[1]).min())

    # ---- 한 프레임
    def step(self, img, now, speed):
        dt = 0. if self.t_last is None else min(now - self.t_last, .5)
        self.t_last = now
        self.n += 1
        self.raw = None
        res = (self._look if self.mode == "look" else self._diag if self.mode == "diag" else self._road)(img, now, dt, speed)
        if self.raw is not None:
            self._tell_cone([o for o, r in zip(self.raw[2], self.raw[1]) if r[2] > .35])
            try:
                self._make_view(now)
            except Exception:                       # 표시용이라 실패해도 주행에는 영향 없음
                self.view = None
        return res

    def _tell_cone(self, seen):
        """콘이 이어서 세 번 보이면 한 번만 기록하고, 한동안 안 보이면 다음 콘을 기다린다"""
        self.cone_n = min(self.cone_n + 1, 12) if seen else max(self.cone_n - 1, 0)
        if self.cone_n == 0:
            self.cone_told = False
        elif self.cone_n >= 3 and not self.cone_told:
            self.cone_told, self.cone_n = True, 12
            self.tell("트래픽콘 인식 (카메라 앞 약 %.0fcm)" % (min(math.hypot(f, r) for f, r in seen) * 100))

    def _road(self, img, now, dt, speed):
        self.cmd = (V_K * speed, 0.)
        seen = self._see(img)
        self.near_n = min(self.near_n + 1, 5) if any(.02 < f < NEAR_F and abs(r) < NEAR_R for f, r in seen) \
            else max(self.near_n - 1, 0)
        lim = GATE_ERR2 if any(f < .55 for f, r in seen) else GATE_ERR      # 콘이 보일 때만 느슨하게 (멈춰서 다시 확인한다)
        if self.near_n:
            self.near_t = now
        elif now - self.near_t > 2.:
            self.near_try, self.near_why = 0, ""
        if self.passed:
            self.run += speed * dt
            if self.run > REARM:
                self.passed = False
        elif self.pose is not None:
            if not self._track(img, dt) or self.err > lim:
                old = self.pose                     # 이어 맞추기 실패: 같은 화면에서 바로 다시 찾는다
                q, e = self._search(img)
                near = math.hypot(q[0] - old[0], q[1] - old[1]) < .10 and abs(q[2] - old[2]) < .5
                self.pose, self.err = (q if e < lim and near else None), e
            elif self.n % 6 == 0:                   # 엉뚱한 곳에 맞춰져 있지 않은지 다시 찾아 비교
                q, e = self._search(img)
                if e < self.err - .03 and math.hypot(q[0] - self.pose[0], q[1] - self.pose[1]) > .05:
                    self.pose, self.guess = None, q
            if self.pose is not None:
                x, y, th = self.pose
                on = any(self._dist(self.normal, c) < ON_PATH for c in self._to_mat(seen))
                self.prior += on
                if GATE_X[0] < x < (GATE_FAR if on else GATE_X[1]) and y > GATE_Y and abs(th) < (GATE_TH if x < .38 else .8) and self.err < lim:
                    return self._start_look(now)
                if x > GATE_FAR:
                    self.pose = None
        elif self.n % 4 == 0 and now > self.hold:
            self._acquire(img, lim)
        if self.near_n >= 3:                        # 콘을 치우면 다시 출발
            if self.near_try < 2 and self.stopped:      # 멈춘 화면으로 갈림길 앞인지 다시 찾는다
                self.near_try += 1
                q, e = self._search(img, self.near_cand, 5)
                self.log("[갈림길] 콘 앞에서 다시 찾음 (%.2f, %.2f, %.2f) 오차 %.3f" % (q[0], q[1], q[2], e))
                if e < GATE_ERR2 and GATE_X[0] - .02 < q[0] < GATE_FAR and q[1] > GATE_Y and abs(q[2]) < .8:
                    self.pose, self.err = q, e
                    return self._start_look(now)
                self.near_why = " (갈림길 앞이 아니라서 사선으로 갈 수 없음, 콘을 치우면 출발)"
            self.cmd, self.stopped = (0., 0.), True
            return 0., 0., "정지", "바로 앞에 콘" + self.near_why
        self.stopped = False
        return None

    def _start_look(self, now):
        self.log("[갈림길] 도착 (%.2f, %.2f) 오차 %.3f, 콘 확인" % (self.pose[0], self.pose[1], self.err))
        self.mode, self.t_look, self.votes, self.sure, self.cmd = "look", now, [], [], (0., 0.)
        self.checked, self.ask_scan, self.scanned = False, False, False
        self.cones, self.near_n, self.look_msg = [], 0, "갈림길 확인 중"
        return 0., 0., "정지", "갈림길 확인 중"

    def _look(self, img, now, dt, speed):
        self.cmd = (0., 0.)
        wait = (0., 0., "정지", self.look_msg)
        if self.ask_scan:                           # 집기 코드가 카메라를 돌리는 중
            return wait
        if now - self.t_look < .3:                  # 차체가 멈추고 화면이 따라올 때까지
            return wait
        if not self._track(img, 0.):
            if now - self.t_look > 5:               # 위치를 잃음: 처음부터 다시 찾기
                self.mode, self.pose = "road", None
            return wait
        if not self.votes and not self.checked:
            self.checked = True
            if not self._really_here(img):
                self.log("[갈림길] 다른 곳이라 계속 주행")
                self.mode, self.pose, self.hold, self.prior = "road", None, now + 6., 0
                self.near_why = " (갈림길을 알아보지 못해 사선으로 갈 수 없음, 콘을 치우거나 노란 칸 앞에 다시 놓아 주세요)"
                return None
        cs = self._to_mat(self._see(img, LOOK_TH))
        self.votes.append(cs)
        self.sure.append([c for c, r in zip(cs, self.raw[1]) if r[2] > .30])      # 사선이 막혔다고 할 때는 뚜렷한 콘만
        if len(self.votes) < LOOK_N or now - self.t_look < LOOK_SEC:
            return wait
        n = len(self.votes)
        hits = sum(any(self._dist(self.normal, c) < ON_PATH for c in v) for v in self.votes)
        nb = hits * 2 >= n or (hits > 0 and self.prior >= 3)      # 다가오면서 이미 여러 번 본 콘이면 한 장만으로도 인정
        db = sum(any(self._dist(self.diag, c) < min(ON_PATH, self._dist(self.normal, c)) for c in v) for v in self.sure) * 2 >= n
        self.cones = cs
        self.votes, self.sure, self.t_look = [], [], now - .3
        P = self.path
        x, y = [float(t) for t in self.pose[:2]]
        i = int(((P[:, 0] - x) ** 2 + (P[:, 1] - y) ** 2).argmin())
        if nb and self.want_here is not None and not self.scanned:
            self.ask_scan = True
            return wait
        if nb and self.want_here is not None and self.want_here(self.pose):
            self.pick_first, self.look_msg = True, "사선으로 가기 전에 가까운 것부터"
            return 0., 0., "정지", self.look_msg
        near = self._thing_on(P[i:][P[i:, 1] > .42]) if nb and not db else None      # 본선에 합류하는 곳부터는 평소 달리는 길이라 보지 않는다. 멀리서 본 자리는 10cm 까지 틀린다
        if near is not None:
            if self.look_msg[:12] != "정상 경로에 콘, 사선":
                self.log("[갈림길] 사선을 막는 물건: 매트 %.2f, %.2f" % near)
            self.look_msg = "정상 경로에 콘, 사선 옆에 큐브나 수거함 (치워 주세요)"
            return 0., 0., "정지", self.look_msg
        if nb and db:
            if self.look_msg[:3] != "두 길":              # 처음 한 번만 자리를 남긴다
                self.log("[갈림길] 두 길 모두 콘: 내 자리 (%.2f, %.2f, %.0f도) 오차 %.3f, 콘 %s" % (self.pose[0], self.pose[1], math.degrees(self.pose[2]), self.err, ["%.2f,%.2f" % tuple(c) for c in cs]))
            q, e = self._search(img, self.near_cand, 5)      # 자리를 조금 잘못 알면 정상 경로의 콘이 사선 위로 보인다: 다시 찾아본다
            if e < self.err - .01 and math.hypot(q[0] - x, q[1] - y) > .02:
                self.log("[갈림길] 자리를 고침 (%.2f, %.2f, %.0f도) 오차 %.3f" % (q[0], q[1], math.degrees(q[2]), e))
                self.pose, self.err = q, e
                return wait
            self.look_msg = "두 길 모두 콘 (치워 주세요)"
            return 0., 0., "정지", self.look_msg
        self.log("[갈림길] 정상 경로 콘 %s -> %s" % ("있음" if nb else "없음", "사선 경로" if nb else "정상 경로"))
        self.tell("정상 경로에 트래픽콘이 있어서 사선 길로 우회하기로 결정" if nb else "정상 경로에 트래픽콘이 없어서 그대로 주행하기로 결정")
        self.passed, self.run, self.prior = True, 0., 0
        if nb:
            self.mode, self.t_ok, self.steer, self.bias, self.hit = "diag", now, 0., 0., 0
            self.took += 1
            self.back_until = now + BACK_SEC + 1.5 * (self.pose[0] - BACK_X) / (V_K * max(.1, min(speed, DIAG_SPEED))) if self.pose[0] > BACK_X + .01 else 0.
            return 0., 0., "사선 경로", "주행 중"
        self.mode, self.pose = "road", None
        return None

    def _diag(self, img, now, dt, speed):
        np = self.np
        speed = min(speed, DIAG_SPEED)
        ok = self._track(img, dt)
        if not ok or self.n % 6 == 0:               # 흰 바탕에서 이어 맞추기가 제자리에 머무는 일이 있어 주기적으로 다시 찾는다
            ok = self._find_on_diag(img, not ok) or ok
        if ok:
            self.t_ok = now
        elif now - self.t_ok > LOST_SEC:
            if self.pose[1] < .40:                  # 이미 본선 위: 도로 모델에게 맡긴다
                self.log("[갈림길] 모서리에서 위치를 잃음 -> 도로 모델")
                self.mode, self.pose, self.run = "road", None, 0.
                return None
            self.cmd = (0., 0.)
            return 0., 0., "정지", "사선에서 위치를 잃음 (손으로 옮겨 주세요)"
        cx, cy, th = [float(v) for v in self.pose]
        x, y = cx - CAM_FWD * math.cos(th), cy - CAM_FWD * math.sin(th)
        if now < self.back_until:
            if cx > BACK_X:
                self.cmd = (-V_K * speed, 0.)
                return -speed, -speed, "사선 경로", "주행 중"
            self.back_until = 0.
        P = self.path
        i = int(((P[:, 0] - x) ** 2 + (P[:, 1] - y) ** 2).argmin())
        d = np.hypot(P[:, 0] - x, P[:, 1] - y)
        far = np.where((np.arange(len(P)) > i) & (d > LOOK_AHEAD))[0]
        j = int(far[0]) if len(far) else len(P) - 1
        t = P[min(i + 2, len(P) - 1)] - P[max(i - 2, 0)]
        head = _wrap(th - math.atan2(t[1], t[0]))
        cte = (-(x - P[i, 0]) * t[1] + (y - P[i, 1]) * t[0]) / math.hypot(t[0], t[1])   # + = 오른쪽
        if (x < .74 and y < .25 and abs(cte) < .03 and abs(head) < .2) or i > len(P) - 60:
            self.log("[갈림길] 본선 합류")
            self.tell("사선 길을 지나 원래 경로로 돌아옴")
            self.mode, self.pose, self.run = "road", None, 0.
            return None
        # 사선 위의 콘: 정지
        ahead = [c for c in self._to_mat(self._see(img))
                 if self._dist(P[i:], c) < .08 and self._dist(self.diag, c) < ON_PATH and
                 0 < (c[0] - cx) * math.cos(th) + (c[1] - cy) * math.sin(th) < .25]
        self.hit = min(self.hit + 1, 4) if ahead else max(self.hit - 1, 0)
        if self.hit >= 3:
            self.cmd = (0., 0.)
            return 0., 0., "정지", "사선 위에 콘"
        a = _wrap(math.atan2(P[j, 1] - y, P[j, 0] - x) - th)
        k = 2 * math.sin(a) / max(float(d[j]), .05) if abs(a) < 1.57 else math.copysign(2 / .05, a)
        if abs(cte) < .04 and abs(head) < .3:       # 좌우 바퀴 차이는 달리면서 맞춘다
            self.bias = max(-.04, min(.04, self.bias - .10 * cte * dt * speed / .18))
        lim = STEER_MAX * speed
        if abs(a) > .35:                            # 크게 꺾을 때는 천천히 가며 더 급하게 돈다
            speed *= .7
        want = max(-lim, min(lim, V_K * speed * k / K_TURN + self.bias))
        self.steer += .5 * (want - self.steer)
        self.cmd = (V_K * speed, K_TURN * (self.steer - self.bias))
        return speed + self.steer, speed - self.steer, "사선 경로", "주행 중"
