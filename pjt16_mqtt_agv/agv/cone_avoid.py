# -*- coding: utf-8 -*-
"""실물 크기에 맞춘 트래픽콘 회피 (JETANK 실물용, Python 3.6 / numpy 1.19 / torch 1.7)

  1. Localizer : 카메라 화면을 매트 도면과 맞춰 JETANK 가 매트 어디에 있는지 계산
  2. ConeFinder: 작은 신경망으로 콘 받침 위치를 찾아 매트 좌표로 바꿈
  3. Planner   : 선에서 옆으로 얼마나 비킬지 후보를 차체 크기 그대로 미리 달려 보고(가상 주행) 고름
  4. ConeDriver: 위 셋을 묶어 바퀴 출력을 냄. 자리를 못 찾거나 위치를 잃으면 정지

좌표: 매트 한 변 = 1 (실물 약 1 m), x 오른쪽, y 아래, 각도는 시계 방향이 +.
차체 폭 0.185 인데 샛길은 본선에서 0.07~0.10 만 떨어져 있어, 샛길 선을 따라가면 콘에 닿는다.
그래서 샛길 선은 쓰지 않고 차체 폭만큼 선 옆으로 비켜 간다. 값은 실물 사진과 주행 기록으로 구했다.
"""
import math
import time

CAM_FWD = 0.085                # 실제로 도는 중심 -> 카메라
FRONT = CAM_FWD + 0.08         # 도는 중심 -> 집게 끝
TRACK = CAM_FWD - 0.02         # 도는 중심 -> 바퀴 앞끝
REAR = 0.22 - CAM_FWD          # 도는 중심 -> 차체 뒤끝
HALF_W = 0.0925                # 차체 반폭
GRIP_W = 0.062                 # 집게 반폭
CONE_R = 0.018                 # 콘 받침 반폭
CONE_MARGIN = 0.022            # 콘과 남겨 둘 간격
K_W, V_K = 1.5, 0.15           # 회전(rad/s) = K_W * 조향, 전진(매트/s) = V_K * 속도
LOOK = 0.12                    # 앞을 보는 거리
IN_MAX, OUT_MAX = 0.26, 0.18   # 안쪽(왼쪽) / 바깥쪽(오른쪽)으로 비킬 수 있는 최대 거리
LOST_ERR = 0.45                # 화면과 도면이 이보다 안 맞으면 위치를 모르는 것으로 봄
LOST_STOP_SEC = 0.5
DOUBT_ERR = 0.36               # 이보다 크면 근처를 다시 찾아 더 맞는 위치가 있는지 확인
MIN_MAT = 0.45                 # 화면에 매트가 이만큼은 보여야 처음 위치를 정함
CONE_TH = 0.35
PLAN_AT = 0.45                 # 콘이 이 거리(코스를 따라) 안에 들어오면 비키기 시작
MAX_BACK = 3                   # 물러나기 최대 횟수
CONE_TOP = 56                  # 신경망 입력에서 잘라 내는 윗부분


def _np():
    import numpy
    return numpy


def cam_rays(cam, u, v):
    """화면 좌표 -> 카메라 바로 아래 바닥에서 (앞, 오른쪽) 거리"""
    np = _np()
    fx, fy, cx, cy, p, r, h, k = cam
    a = (u - cx) / fx
    b = (v - cy) / fy
    q = np.sqrt(a * a + b * b + 1e-9)
    th = q * (1 + k * q * q)
    X = np.sin(th) * a / q
    Y = np.sin(th) * b / q
    Z = np.cos(th)
    X, Y = X * math.cos(r) - Y * math.sin(r), X * math.sin(r) + Y * math.cos(r)
    d = Y * math.cos(p) + Z * math.sin(p)
    f = Z * math.cos(p) - Y * math.sin(p)
    ok = d > .08
    d = np.maximum(d, .08)
    return h * f / d, h * X / d, ok


class Localizer(object):
    def __init__(self, tex, cam, loop):
        import cv2
        np = _np()
        self.cv2, self.np = cv2, np
        R = self.R = tex.shape[0]
        self.pad = R // 2
        n = self.n = R + 2 * self.pad
        t = np.full((n, n, 3), (112, 112, 114), np.uint8)
        t[self.pad:self.pad + R, self.pad:self.pad + R] = tex
        self.maps = []
        for s in (3.0, 1.2):
            m = cv2.GaussianBlur(t, (0, 0), s).astype(np.float32) / 255
            g = m.mean(2, keepdims=True)
            m = np.concatenate([(m - g) * 2, g], 2)
            self.maps.append((m, cv2.Sobel(m, cv2.CV_32F, 1, 0, ksize=3) / 8 * R,
                              cv2.Sobel(m, cv2.CV_32F, 0, 1, ksize=3) / 8 * R))
        v, u = np.mgrid[84:212:7, 4:222:7]
        u, v = u.ravel(), v.ravel()
        f, r, ok = cam_rays(cam, u.astype(float), v.astype(float))
        ok &= f < .75
        self.u, self.v = u[ok], v[ok]
        self.f, self.r = f[ok].astype(np.float32), r[ok].astype(np.float32)
        d = np.gradient(loop, axis=0)
        th = np.arctan2(d[:, 1], d[:, 0])
        c = []
        for i in range(0, len(loop), max(1, len(loop) // 80)):
            for o in (-.14, -.08, -.03, .03, .08):
                for dt in np.linspace(-.75, .75, 9):
                    c.append((loop[i, 0] - o * math.sin(th[i]), loop[i, 1] + o * math.cos(th[i]), th[i] + dt))
        self.cand = np.array(c, np.float32)

    def observe(self, img):
        np = self.np
        o = self.cv2.blur(img, (5, 5))[self.v, self.u].astype(np.float32) / 255
        w = np.percentile(o, 85, axis=0)
        o = np.minimum(o / np.maximum(w, .15) * .96, 1.2)
        g = o.mean(1, keepdims=True)
        return np.concatenate([(o - g) * 2, g], 1)

    def _px(self, p, sub=slice(None)):
        np = self.np
        c, s = np.cos(p[..., 2:3]), np.sin(p[..., 2:3])
        f, r = self.f[sub], self.r[sub]
        x = p[..., 0:1] + f * c - r * s
        y = p[..., 1:2] + f * s + r * c
        return (x, y, np.clip((x * self.R + self.pad).astype(np.int32), 0, self.n - 1),
                np.clip((y * self.R + self.pad).astype(np.int32), 0, self.n - 1))

    def on_mat(self, p):
        """화면에 보이는 바닥 중 매트가 차지하는 비율"""
        x, y, _, _ = self._px(self.np.asarray(p, float))
        return float(((x > 0) & (x < 1) & (y > 0) & (y < 1)).mean())

    def search(self, o, around=None):
        """어디 있는지 모를 때 코스 전체(around 를 주면 그 근처)에서 찾기"""
        np = self.np
        cand = self.cand
        if around is not None:
            a = (cand[:, 2] - around[2] + np.pi) % (2 * np.pi) - np.pi
            k = (np.hypot(cand[:, 0] - around[0], cand[:, 1] - around[1]) < .4) & (np.abs(a) < 1.9)
            cand = cand[k]
        m, sub, e = self.maps[0][0], slice(None, None, 3), []
        for k in range(0, len(cand), 400):
            _, _, ix, iy = self._px(cand[k:k + 400], sub)
            e.append(np.minimum(((m[iy, ix] - o[None, sub]) ** 2).sum(2), .3).mean(1))
        e = np.concatenate(e)
        return min((self.refine(cand[j], o, 12) for j in np.argsort(e)[:6]), key=lambda z: z[1])

    def refine(self, p, o, it=6):
        np = self.np
        p = np.array(p, np.float64)
        for m, gx, gy in self.maps:
            for _ in range(it):
                x, y, ix, iy = self._px(p)
                d = m[iy, ix] - o
                w = 1 / (1 + (d * d).sum(1) / .03) ** 2
                GX, GY = gx[iy, ix], gy[iy, ix]
                J = np.stack([GX, GY, GX * (-(y - p[1]))[:, None] + GY * (x - p[0])[:, None]], 2).reshape(-1, 3)
                Jw = J * np.repeat(w, 4)[:, None]
                st = np.linalg.solve(Jw.T.dot(J) + np.diag([.5, .5, .05]), Jw.T.dot(d.ravel()))
                st = np.clip(st, -.04, .04)
                p -= st
                if np.abs(st).max() < 2e-4:
                    break
        _, _, ix, iy = self._px(p)
        e = ((self.maps[1][0][iy, ix] - o) ** 2).sum(1)
        return p, float((e / (e + .05)).mean())


def body_gap(cx, cy, th, px, py):
    """차체(앞쪽 집게는 폭이 좁음)와 콘 중심 사이 거리"""
    np = _np()
    dx, dy = px - cx, py - cy
    c, s = np.cos(th), np.sin(th)
    x = dx * c + dy * s
    y = np.abs(-dx * s + dy * c)
    a = np.hypot(np.maximum(np.maximum(-REAR - x, x - TRACK), 0), np.maximum(y - HALF_W, 0))
    b = np.hypot(np.maximum(np.maximum(TRACK - x, x - FRONT), 0), np.maximum(y - GRIP_W, 0))
    return np.minimum(a, b)


class Planner(object):
    def __init__(self, loop):
        np = self.np = _np()
        d = np.hypot(*np.diff(np.vstack([loop, loop[:1]]), axis=0).T)
        loop, d = loop[d > 1e-6], d[d > 1e-6]
        c = np.r_[0, np.cumsum(d)]
        self.L = float(c[-1])
        n = self.n = int(self.L / .01)
        self.ds = self.L / n
        s = np.linspace(0, self.L, n, endpoint=False)
        q = np.vstack([loop, loop[:1]])
        P = np.c_[np.interp(s, c, q[:, 0]), np.interp(s, c, q[:, 1])]
        k = np.hanning(9)
        k /= k.sum()
        P = np.stack([np.convolve(np.r_[P[-4:, i], P[:, i], P[:4, i]], k, 'valid') for i in (0, 1)], 1)
        T = np.roll(P, -1, 0) - np.roll(P, 1, 0)
        T /= np.hypot(*T.T)[:, None]
        self.P = P
        self.N = np.c_[-T[:, 1], T[:, 0]]            # 진행 방향의 오른쪽 = 코스 바깥쪽
        self.TH = np.arctan2(T[:, 1], T[:, 0])
        self.cur = None                               # 지금 비켜 가는 경로

    def wrap(self, a):
        return (a + self.L / 2) % self.L - self.L / 2

    def near(self, x, y):
        np = self.np
        i = ((self.P[:, 0] - np.asarray(x)[..., None]) ** 2 + (self.P[:, 1] - np.asarray(y)[..., None]) ** 2).argmin(-1)
        return i, (x - self.P[i, 0]) * self.N[i, 0] + (y - self.P[i, 1]) * self.N[i, 1]

    def _e(self, x):
        x = self.np.clip(x, 0, 1)
        return x * x * (3 - 2 * x)

    def offset(self, i, pr):
        """pr: s0,d0,t,ramp,s1,t2,s2. s0 에서 d0 -> t, s1 부터 t2, s2 부터 0(선)"""
        np = self.np
        s0, d0, t, rp, s1, t2, s2 = pr
        x = self.wrap(i * self.ds - s0)
        x = np.where(x < -.3, x + self.L, x)
        a, b = (s1 - s0) % self.L, (s2 - s0) % self.L
        return d0 + (t - d0) * self._e(x / rp) + (t2 - t) * self._e((x - a) / .22) - t2 * self._e((x - b) / .22)

    def steer(self, x, y, th, speed, bias, pr):
        np = self.np
        i, d = self.near(x, y)
        j = (i + int(round(LOOK / self.ds))) % self.n
        off, oj = (0., 0.) if pr is None else (self.offset(i, pr), self.offset(j, pr))
        gx = self.P[j, 0] + self.N[j, 0] * oj - x
        gy = self.P[j, 1] + self.N[j, 1] * oj - y
        L = np.maximum(np.hypot(gx, gy), .05)
        a = (np.arctan2(gy, gx) - th + np.pi) % (2 * np.pi) - np.pi
        k = np.where(np.abs(a) < 1.57, 2 * np.sin(a) / L, np.sign(a) * 2 / L)
        lim = .95 * speed
        return np.clip(V_K * speed * k / K_W + bias, -lim, lim), i, d - off

    def rollout(self, x, y, th, cones, pr, dist):
        """후보마다 끝까지 미리 달려 보고 콘과의 최소 간격을 구한다"""
        np = self.np
        n, st, sp = len(pr[2]), .025, .18
        X, Y, H, g, o = np.full(n, x), np.full(n, y), np.full(n, th), np.full(n, 9.), np.zeros(n)
        for _ in range(int(dist / st)):
            s = self.steer(X, Y, H, sp, 0., pr)[0]
            H = H + K_W * s * st / (V_K * sp)
            X = X + st * np.cos(H)
            Y = Y + st * np.sin(H)
            g = np.minimum(g, body_gap(X[:, None], Y[:, None], H[:, None], cones[None, :, 0], cones[None, :, 1]).min(1))
            fx, fy = X + .28 * np.cos(H), Y + .28 * np.sin(H)     # 카메라가 보는 곳이 매트를 벗어나면 위치를 잃는다
            o = np.maximum(o, np.maximum(np.abs(fx - .5), np.abs(fy - .5)) - .5)
        self.out = o
        return g

    def choose(self, x, y, th, cones):
        """갈 수 있으면 True (경로는 self.cur), 물러나야 하면 False"""
        np = self.np
        x, y, th = float(x), float(y), float(th)
        i, d = self.near(x, y)
        s = float(i * self.ds)
        C = []
        for p in cones:
            k, dc = self.near(p[0], p[1])
            r = float(self.wrap(k * self.ds - s))
            if -.25 < r < .70 and abs(dc) < .5:
                C.append((r, p[0], p[1]))
        if not C or min(c[0] if c[0] > 0 else 0 for c in C) > PLAN_AT:
            self.cur = None
            return True
        C.sort()
        last = C[0][0]
        for c in C:
            if c[0] - last < .55:
                last = c[0]
        A = np.array([c[1:] for c in C])
        g0 = float(body_gap(x, y, th, A[:, 0], A[:, 1]).min())
        need = max(CONE_R + .004, min(CONE_R + CONE_MARGIN, g0 - .004))   # 이미 콘 옆이면 더 가까워지지만 않게
        dist = min(max(last, 0) + .45, 1.2)
        if self.cur is not None:                       # 지금 경로가 아직 안전하면 유지
            pr = tuple(np.array([v]) for v in self.cur)
            if self.rollout(x, y, th, A, pr, dist)[0] > min(need, CONE_R + .6 * CONE_MARGIN):
                return True
        T = [0.] + [v for z in np.arange(.02, IN_MAX + .001, .02) for v in (-z, z) if v <= OUT_MAX]
        Rm = (.10, .18, .28)
        e = (s + last + REAR + .04) % self.L
        t = np.array([v for v in T for _ in Rm])
        rp = np.array([q for _ in T for q in Rm])
        n = len(t)
        d0 = float(np.clip(d, -.2, .2))
        e1, t2 = np.full(n, e), t.copy()
        mid = [(a[0] + b[0]) / 2 for a, b in zip(C, C[1:]) if b[0] - a[0] > .12 and b[0] <= last + 1e-6 and b[0] > .05]
        if mid:                                        # 콘이 여러 개면 사이에서 이동량을 바꾸는 후보도 본다
            Z = np.arange(-.24, .17, .04)
            Q = [(a, b, m) for m in mid[:2] for a in Z for b in Z if abs(a - b) > .05]
            t = np.r_[t, [a for a, _, _ in Q]]
            t2 = np.r_[t2, [b for _, b, _ in Q]]
            rp = np.r_[rp, np.full(len(Q), .18)]
            e1 = np.r_[e1, [(s + max(m - .06, 0.)) % self.L for _, _, m in Q]]
            n = len(t)
        g = self.rollout(x, y, th, A, (np.full(n, s), np.full(n, d0), t, rp, e1, t2, np.full(n, e)), dist)
        w1, w2 = [np.abs(q) * np.where(q > 0, 1.25, 1.) for q in (t, t2)]
        cost = .5 * (w1 + w2) + .15 * np.abs(t2 - t) - .05 * rp - .8 * np.minimum(g - CONE_R - CONE_MARGIN, .015)
        cost += 1.5 * np.maximum(self.out - .06, 0)
        cost[g < need] = 9
        k = int(cost.argmin())
        if cost[k] >= 9:
            return False
        self.cur = (s, d0, float(t[k]), float(rp[k]), float(e1[k]), float(t2[k]), e)
        return True

    def back_turn(self, x, y, th):
        """물러날 때의 회전 속도: 코스 방향으로 차체를 맞춘다"""
        a = (self.TH[int(self.near(x, y)[0])] - th + math.pi) % (2 * math.pi) - math.pi
        return max(-.25, min(.25, a))


class ConeFinder(object):
    def __init__(self, path, dev, half):
        import torch
        import torch.nn as nn

        def b(i, o, st=1, d=1):
            return nn.Sequential(nn.Conv2d(i, o, 3, st, d, d, bias=False), nn.BatchNorm2d(o), nn.ReLU(True))
        c = 16
        net = nn.Sequential(b(3, 16, 2), b(16, c, 1), b(c, c * 2, 2), b(c * 2, c * 2), b(c * 2, c * 2, 1, 2),
                            b(c * 2, c * 2, 1, 4), b(c * 2, c * 2, 1, 8), b(c * 2, c * 2, 1, 1), nn.Conv2d(c * 2, 1, 1))
        sd = torch.load(path, map_location="cpu")
        net.load_state_dict({k[2:]: v for k, v in sd.items()})     # 'f.0.0.weight' -> '0.0.weight'
        self.net = net.to(dev).eval()
        if half:
            self.net = self.net.half()
        self.torch, self.dev, self.half = torch, dev, half

    def __call__(self, img, th=CONE_TH):
        import cv2
        np = _np()
        t = self.torch.from_numpy(np.ascontiguousarray(img[CONE_TOP:])).to(self.dev).permute(2, 0, 1)[None]
        t = (t.half() if self.half else t.float()) / 255 - .45
        with self.torch.no_grad():
            z = self.torch.sigmoid(self.net(t))[0, 0].float().cpu().numpy()
        m = cv2.dilate(z, np.ones((5, 5), np.uint8))
        out = []
        for y, x in zip(*np.where((z == m) & (z > th))):
            y0, y1, x0, x1 = max(0, y - 1), min(z.shape[0], y + 2), max(0, x - 1), min(z.shape[1], x + 2)
            w = z[y0:y1, x0:x1]
            yy, xx = np.mgrid[y0:y1, x0:x1]
            out.append((((w * xx).sum() / w.sum() + .5) * 4 - .5,
                        ((w * yy).sum() / w.sum() + .5) * 4 - .5 + CONE_TOP, float(z[y, x])))
        return out


def np_dist(a, b):
    return math.hypot(a[0] - b[0], a[1] - b[1])


class ConeDriver(object):
    """step(img, now, speed) -> (left, right, route, state)"""

    def __init__(self, map_npz, cone_pth, dev, half, log=print):
        np = self.np = _np()
        z = np.load(map_npz)
        self.cam = [float(v) for v in z["cam"]]
        self.loc = Localizer(z["tex"], self.cam, z["loop"])
        self.pl = Planner(z["loop"])
        self.find = ConeFinder(cone_pth, dev, half)
        self.log = log
        self.reset()

    def reset(self):
        self.pose, self.err, self.t_ok, self.t_last = None, 1., 0., None
        self.cones = []              # [x, y, 본 횟수, 연속으로 안 보인 횟수]
        self.steer, self.bias, self.cmd = 0., 0., (0., 0.)
        self.back, self.n_back, self.back_s, self.blocked = 0., 0, None, False
        self.need_plan, self.n, self.pl.cur = True, 0, None
        self.off, self.doubt, self.guess = 0., 0, None

    # ---- 위치
    def _locate(self, img, dt):
        o = self.loc.observe(img)
        if self.pose is not None:
            v, w = self.cmd                                   # 직전 바퀴 출력으로 움직인 만큼 먼저 옮긴다
            p = self.pose.copy()
            th = p[2]
            p[2] += w * dt
            p[0] += v * dt * math.cos(th) - CAM_FWD * w * dt * math.sin(th)
            p[1] += v * dt * math.sin(th) + CAM_FWD * w * dt * math.cos(th)
            q, e = self.loc.refine(p, o)
            if e < LOST_ERR and math.hypot(q[0] - p[0], q[1] - p[1]) < .06 and abs(q[2] - p[2]) < .35:
                self.pose, self.err = q, e
                self.doubt = self.doubt + 1 if e > DOUBT_ERR else 0
                if self.doubt >= 6:                           # 엉뚱한 곳에 맞춰졌을 수 있음
                    self.doubt = -12
                    q2, e2 = self.loc.search(o, q)
                    if e2 < e - .05 and self.loc.on_mat(q2) > MIN_MAT:
                        self.log("[콘] 위치 바로잡음 (%.2f, %.2f) -> (%.2f, %.2f)" % (q[0], q[1], q2[0], q2[1]))
                        self.pose, self.err, self.cones, self.need_plan = q2, e2, [], True
                return True
            self.err = e
            return False
        q, e = self.loc.search(o)
        self.err = e
        if e < LOST_ERR - .05 and self.loc.on_mat(q) > MIN_MAT:
            if self.guess is not None and np_dist(q, self.guess) < .03:   # 두 번 연속 같은 곳이어야 믿는다
                self.pose, self.guess, self.doubt = q, None, 0
                return True
            self.guess = q
        else:
            self.guess = None
        return False

    # ---- 콘
    def _update_cones(self, img):
        np = self.np
        x, y, th = self.pose
        c, s = math.cos(th), math.sin(th)
        seen = []
        for u, v, p in self.find(img):
            f, r, ok = cam_rays(self.cam, np.array([u]), np.array([v]))
            f, r = float(f[0]), float(r[0])
            if not ok[0] or f > .60:
                continue
            X, Y = x + f * c - r * s, y + f * s + r * c
            if -.02 < X < 1.02 and -.02 < Y < 1.02:           # 매트 밖의 콘은 무시
                seen.append((X, Y, f))
        hit = set()
        for X, Y, f in seen:
            j = min(range(len(self.cones)), key=lambda j: math.hypot(self.cones[j][0] - X, self.cones[j][1] - Y)) if self.cones else None
            if j is not None and math.hypot(self.cones[j][0] - X, self.cones[j][1] - Y) < .06:
                k = self.cones[j]
                a = .5 if f < .3 else .25
                nx, ny = k[0] + a * (X - k[0]), k[1] + a * (Y - k[1])
                k[0], k[1], k[2], k[3] = nx, ny, k[2] + 1, 0
                hit.add(j)
                if k[2] == 2:
                    self.need_plan = True
                    self.log("[콘] 발견: 매트 (%.2f, %.2f)" % (nx, ny))
            else:
                self.cones.append([X, Y, 1, 0])
                hit.add(len(self.cones) - 1)
        for j, k in enumerate(self.cones):
            if j in hit:
                continue
            dx, dy = k[0] - x, k[1] - y
            f, r = dx * c + dy * s, -dx * s + dy * c
            if .08 < f < .30 and abs(r) < .02 + .8 * f:        # 보여야 할 자리인데 안 보임
                k[3] += 1
            elif k[2] < 2:
                k[3] += 1
        keep = [k for k in self.cones if k[3] < (3 if k[2] < 2 else 8)]
        if len(keep) != len(self.cones):
            self.need_plan = True
        self.cones = keep

    def known(self):
        return [(k[0], k[1]) for k in self.cones if k[2] >= 2]

    # ---- 한 프레임
    def step(self, img, now, speed):
        np = self.np
        dt = 0. if self.t_last is None else min(now - self.t_last, .5)
        self.t_last = now
        if self._locate(img, dt):
            self.t_ok = now
        elif now - self.t_ok > LOST_STOP_SEC:
            self.pose, self.cmd, self.steer = None, (0., 0.), 0.
            return 0., 0., "정지", "위치 찾는 중"
        if self.pose is None:
            self.cmd = (0., 0.)
            return 0., 0., "정지", "위치 찾는 중"
        self._update_cones(img)
        th = self.pose[2]
        x, y = self.pose[0] - CAM_FWD * math.cos(th), self.pose[1] - CAM_FWD * math.sin(th)
        self.n += 1
        known = self.known()
        if self.back <= 0 and (self.need_plan or (known and self.n % 6 == 0)):
            self.need_plan = False
            if self.pl.choose(x, y, th, known):
                self.blocked = False
            else:
                self.pl.cur = None
                i = float(self.pl.near(x, y)[0] * self.pl.ds)
                if self.back_s is not None and abs(self.pl.wrap(i - self.back_s)) > .25:
                    self.n_back = 0
                self.back_s = i
                if self.n_back >= MAX_BACK:
                    self.blocked = True
                else:
                    self.n_back += 1
                    self.back = .05
        if self.blocked:                                      # 콘을 치우면 다시 출발
            self.need_plan = self.n % 6 == 0
            self.cmd, self.steer = (0., 0.), 0.
            return 0., 0., "정지", "비켜 갈 자리 없음 (콘을 옮겨 주세요)"
        if self.back > 0:
            w = self.pl.back_turn(x, y, th)
            s = max(-.5 * speed, min(.5 * speed, w / K_W))
            self.back -= V_K * speed * dt
            if self.back <= 0:
                self.need_plan = True
            self.cmd, self.steer = (-V_K * speed, K_W * s), 0.
            return -speed + s, -speed - s, "물러나는 중", "주행 중"
        s, i, cte = self.pl.steer(x, y, th, speed, self.bias, self.pl.cur)
        cte = float(cte)
        if abs(cte) < .04:                                    # 좌우 바퀴 차이는 달리면서 스스로 맞춘다
            self.bias = max(-.04, min(.04, self.bias - .10 * cte * dt * speed / .18))
        self.steer += .5 * (float(s) - self.steer)
        self.cmd = (V_K * speed, K_W * (self.steer - self.bias))
        self.off = float(self.pl.offset(i, self.pl.cur)) if self.pl.cur is not None else 0.
        route = "본선" if abs(self.off) < .02 else ("콘 회피(왼쪽)" if self.off < 0 else "콘 회피(오른쪽)")
        l, r = speed + self.steer, speed - self.steer
        return max(0., min(1., l)), max(0., min(1., r)), route, "주행 중"
