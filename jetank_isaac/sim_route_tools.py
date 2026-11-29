"""갈림길이 있는 경로 그래프 + 트래픽콘 회피용 라벨 도구.

매트(시계 방향 주행)의 갈림 3곳:
  red   (위)       J_top_in → 본선(위 직선)  / 아래로 파인 길(top_dip)        → J_top_out
  blue  (오른쪽 아래) J_right → 본선(아래 직선) / 위로 볼록한 X 선(bottom_x 윗부분) → X
  green (왼쪽 아래)  X       → 본선(아래 직선) / 아래로 볼록한 X 선(bottom_x 아랫부분) → J_left
갈림에서 '왼쪽(L)' = 진행 방향 기준 왼쪽 가지, '오른쪽(R)' = 오른쪽 가지.
  red:  L = 본선, R = 파인 길      blue: L = 본선, R = 윗 볼록     green: L = 아랫 볼록, R = 본선
모델은 두 가지 조향(L 헤드, R 헤드)을 내고, 콘 판단(L 길 막힘, R 길 막힘)으로 헤드를 고른다.
좌우 반전 증강 = L/R 맞바꿈 (거울상에서는 왼쪽 가지가 오른쪽 가지가 됨).
"""
import json
import math

import numpy as np

# 도면 좌표 (0..1000, y 아래)
J_TOP_IN, J_TOP_OUT = (395, 145), (615, 145)
J_RIGHT, X_CROSS, J_LEFT = (805, 808), (523, 841), (232, 832)


def _resample(pts, step):
    pts = np.asarray(pts, float)
    seg = np.diff(pts, axis=0)
    L = np.linalg.norm(seg, axis=1)
    s = np.concatenate([[0], np.cumsum(L)])
    n = max(2, int(round(s[-1] / step)) + 1)
    ss = np.linspace(0, s[-1], n)
    return np.stack([np.interp(ss, s, pts[:, 0]), np.interp(ss, s, pts[:, 1])], 1)


def _cut(poly, a, b):
    """poly(도면 좌표 목록) 에서 a 에 가장 가까운 점부터 b 에 가장 가까운 점까지 (a, b 는 끝점으로 덧붙임)."""
    p = np.asarray(poly, float)
    ia = int(np.argmin(np.sum((p - a) ** 2, 1)))
    ib = int(np.argmin(np.sum((p - b) ** 2, 1)))
    if ia <= ib:
        mid = p[ia:ib + 1]
    else:  # 루프를 한 바퀴 넘어감
        mid = np.concatenate([p[ia:], p[1:ib + 1]])
    inner = mid[1:-1] if len(mid) > 2 else np.zeros((0, 2))
    return np.concatenate([np.array([a], float), inner, np.array([b], float)])


class RouteGraph:
    """세그먼트(방향 있음, 월드 좌표 폴리라인) + 갈림 규칙."""

    def __init__(self, layout_json, mat_size, step=0.005):
        lay = json.load(open(layout_json, encoding='utf-8'))
        loop = [tuple(p) for p in lay['paths']['loop']]
        dip = lay['paths']['top_dip']
        bx = lay['paths']['bottom_x']  # 왼쪽(J_LEFT) → 오른쪽(J_RIGHT) 순서
        # bottom_x 를 X 교차점에서 나눔 (주행 방향 = 오른쪽 → 왼쪽 이라 뒤집음)
        bxa = np.asarray(bx, float)
        ix = int(np.argmin(np.sum((bxa - X_CROSS) ** 2, 1)))
        upper = np.concatenate([[X_CROSS], bxa[ix + 1:]])[::-1]          # J_RIGHT → X (윗 볼록)
        lower = np.concatenate([bxa[:ix], [X_CROSS]])[::-1]               # X → J_LEFT (아랫 볼록)
        main = loop
        segs_px = {
            'S1': _cut(main, J_LEFT, J_TOP_IN),       # 왼쪽 세로 → 위 왼쪽
            'S2L': _cut(main, J_TOP_IN, J_TOP_OUT),   # red 본선
            'S2R': np.concatenate([[J_TOP_IN], np.asarray(dip, float)[1:-1], [J_TOP_OUT]]),  # red 파인 길
            'S3': _cut(main, J_TOP_OUT, J_RIGHT),     # 오른쪽 세로
            'S4L': _cut(main, J_RIGHT, X_CROSS),      # blue 본선
            'S4R': upper,                             # blue 윗 볼록
            'S5R': _cut(main, X_CROSS, J_LEFT),       # green 본선
            'S5L': lower,                             # green 아랫 볼록
        }
        self.mat = mat_size
        self.segs = {k: _resample(self.to_world(v), step) for k, v in segs_px.items()}
        self.step = step
        # 다음 세그먼트: (L 선택, R 선택)
        self.next = {'S1': ('S2L', 'S2R'), 'S2L': ('S3', 'S3'), 'S2R': ('S3', 'S3'), 'S3': ('S4L', 'S4R'),
                     'S4L': ('S5L', 'S5R'), 'S4R': ('S5L', 'S5R'), 'S5L': ('S1', 'S1'), 'S5R': ('S1', 'S1')}
        self.fork_of = {'S2L': 'red', 'S2R': 'red', 'S4L': 'blue', 'S4R': 'blue', 'S5L': 'green', 'S5R': 'green'}
        self.all_pts = np.concatenate(list(self.segs.values()))

    def to_world(self, px):
        px = np.asarray(px, float)
        return np.stack([(px[:, 0] / 1000.0 - 0.5) * self.mat, (0.5 - px[:, 1] / 1000.0) * self.mat], 1)

    def nearest_line_dist(self, xy):
        return float(np.sqrt(np.min(np.sum((self.all_pts - np.asarray(xy)[:2]) ** 2, 1))))

    def locate(self, xy, prev=None, head=None):
        """(seg, idx). prev=(seg, idx) 가 있으면 그 세그먼트와 다음 세그먼트들 근처에서만 찾음 (교차점 혼동 방지).
        갈림 직후 두 가지가 아직 붙어 있을 때는 head 쪽 가지를 1.5 cm 더 가깝게 쳐 준다."""
        xy = np.asarray(xy, float)[:2]
        cands = list(self.segs) if prev is None else [prev[0]] + list(dict.fromkeys(self.next[prev[0]]))
        pref = None
        if prev is not None and head in ('L', 'R'):
            pref = self.next[prev[0]][0 if head == 'L' else 1]
        best = None
        for k in cands:
            d = np.sqrt(np.sum((self.segs[k] - xy) ** 2, 1))
            if prev is not None and k == prev[0]:
                d[:max(0, prev[1] - 10)] = 1e9  # 뒤로는 안 감
            if pref is not None and k in self.next[prev[0]] and k != pref and k != prev[0]:
                d = d + 0.015
            i = int(np.argmin(d))
            if best is None or d[i] < best[2] - 1e-9:
                best = (k, i, d[i])
        # 현재 세그먼트 끝에 거의 다 왔고 다음 세그먼트가 비슷하게 가까우면 넘어감
        return best[0], best[1]

    def ahead(self, seg, idx, dist, head):
        """seg/idx 에서 dist 만큼 앞의 점. 갈림에서는 head('L'|'R') 가지로."""
        n = int(round(dist / self.step))
        while True:
            p = self.segs[seg]
            if idx + n < len(p):
                return p[idx + n], seg
            n -= (len(p) - 1 - idx)
            seg = self.next[seg][0 if head == 'L' else 1]
            idx = 0

    def route_points(self, seg, idx, head, d0, d1, step=0.01):
        return np.array([self.ahead(seg, idx, d, head)[0] for d in np.arange(d0, d1, step)])

    def signed_cte(self, seg, idx, xy):
        p = self.segs[seg]
        i = min(max(idx, 1), len(p) - 2)
        t = p[i + 1] - p[i - 1]
        t = t / (np.linalg.norm(t) + 1e-9)
        r = np.asarray(xy)[:2] - p[idx]
        return float(t[0] * r[1] - t[1] * r[0])

    def cone_spot(self, branch_seg, frac=0.5):
        """가지 세그먼트에서 콘 놓을 위치 (가지 길이의 frac 지점)."""
        p = self.segs[branch_seg]
        return p[int(frac * (len(p) - 1))]

    def blocked(self, seg, idx, head, cones, d0=0.03, d1=0.45, radius=0.045):
        """head 경로로 d0~d1 앞까지 가는 동안 콘이 경로에서 radius 안에 있으면 True."""
        if not cones:
            return False
        pts = self.route_points(seg, idx, head, d0, d1)
        for c in cones:
            if np.min(np.sum((pts - np.asarray(c)[:2]) ** 2, 1)) < radius * radius:
                return True
        return False
