# -*- coding: utf-8 -*-
"""집을 물체(빨강/초록/파랑 큐브) 찾기 + 바닥 위치 계산 (JETANK 실물용, Python 3.6)

224x224 카메라 화면(BGR) -> HSV 색 덩어리 -> 카메라 보정값(카메라 서보 -30도)으로 바닥 좌표.
좌표: 팔 회전축(서보 1번) 기준 앞 x, 왼쪽 y, 단위 m. 매트 한 변 = 1 m 로 본다.
주행 코드와 따로 쓰는 모듈이라 모터와 서보는 건드리지 않는다.
"""
import math

# fx, fy, cx, cy, 숙임각, 기울기, 높이(m), 왜곡. 주행용 보정값(work_cone_1222/cal.json)은 큐브를 4.8cm 가깝게 봐서,
# 2026-12-22 실물 사진 2장과 매트 칸으로 다시 맞춤 (work_pick_1222/cam_check.py, tip_fit.py). 주행 코드는 그대로 둔다
CAM = (106.5507, 143.298, 104.0711, 103.1564, 0.451, 0.012, 0.099, 0.01498)
AXIS_TO_CAM = 0.089      # 팔 회전축 -> 카메라 렌즈
SIZE_MIN, SIZE_MAX = 0.012, 0.06   # 물체로 볼 폭 (m). 매트 색 칸은 이보다 크다
MIN_AREA = 25
BIN_H = 0.04             # 수거함 높이 (출력물 치수 88x88x40 mm)
BIN_MIN, BIN_MAX = 0.055, 0.15      # 수거함으로 볼 폭 (m)
RING_WHITE = 0.70        # 물체 둘레가 이만큼은 흰 바닥이어야 함 (매트 색 칸은 검은 선이나 같은 색과 붙어 있음)
RING_DARK = 0.06         # 둘레에 검은 선이 이보다 많으면 매트 색 칸으로 봄
NEAR = 0.24              # 팔 축에서 이 안이면 크기만으로 큐브로 봄
MAX_DIST = 0.30          # 카메라에서 이보다 멀면 무시
BIN_DIST = 0.38          # 수거함은 커서 더 멀리서도 알아본다
# 색: (H 범위들, 최소 S, 최소 V)
COLORS = {
    "red": (((0, 5), (170, 180)), 110, 60),
    "green": (((45, 85),), 52, 50),
    "blue": (((98, 128),), 110, 50),
}
# 이 카메라는 화면 왼쪽이 노랗게, 오른쪽이 흐리게 나온다: 같은 초록 큐브가 왼쪽 끝에서 H 40~43, 가운데 52~54, 오른쪽 끝에서 S 35~44 (12-23 실물)
GREEN_S = 40             # 초록 큐브의 최소 S. 그늘진 옆면과 집게 그림자가 진 윗면은 흐려서, 52 로 보면 모양이 깨짐 (12-23 10:53 실물)
EDGE_H, EDGE_S = 8, 12   # 초록의 H 아래 끝을 왼쪽 끝에서, 최소 S 를 오른쪽 끝에서 이만큼 낮춘다


def flat_bright(bgr, hsv):
    """밝고 무늬 없는 곳 (흰 매트와 색 칸. 카펫은 무늬가 있어서 빠진다)"""
    import cv2
    import numpy as np
    g = cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY).astype(np.float32)
    return (hsv[..., 2] > 130) & (cv2.blur(g * g, (5, 5)) - cv2.blur(g, (5, 5)) ** 2 < 25)


def balance(bgr):
    """카메라의 자동 색 맞춤이 가끔 화면 전체를 푸르게 만든다 (12-23 13:46, 14:13 실물: 흰 매트의 S 가 15 -> 65).
    흰 매트가 푸르게 보일 때만 매트가 회색이 되도록 되돌린다. 평소 화면은 그대로 둔다"""
    import cv2
    import numpy as np
    b = bgr[bgr.shape[0] // 3:]
    h = cv2.cvtColor(b, cv2.COLOR_BGR2HSV)
    ok = flat_bright(b, h)
    tint = ok & (h[..., 0] >= 95) & (h[..., 0] <= 125) & (h[..., 1] >= 35) & (h[..., 1] < 95)
    if tint.mean() < 0.08 or tint.sum() < 2 * (ok & (h[..., 1] < 35)).sum():
        return bgr
    w = np.median(b[tint], 0)
    return np.clip(bgr * (w.mean() / w), 0, 255).astype(np.uint8)


def ground(u, v, h=0.0, cam=CAM):
    """화면 좌표 -> 높이 h 평면에서 카메라 기준 (앞, 오른쪽) m"""
    import numpy as np
    fx, fy, cx, cy, p, r, ch, k = cam
    a, b = (u - cx) / fx, (v - cy) / fy
    q = np.sqrt(a * a + b * b + 1e-9)
    th = q * (1 + k * q * q)
    x, y, z = np.sin(th) * a / q, np.sin(th) * b / q, np.cos(th)
    x, y = x * math.cos(r) - y * math.sin(r), x * math.sin(r) + y * math.cos(r)
    down = y * math.cos(p) + z * math.sin(p)
    fwd = z * math.cos(p) - y * math.sin(p)
    down = np.where(down > 0.08, down, np.nan)
    return (ch - h) * fwd / down, (ch - h) * x / down


def find(bgr, size=0.03, yaw=0.0, colors=COLORS, kind="cube", near=NEAR, far=None):
    """물체 목록 [{color, x, y, r, width, box, ok, why, part}], ok 인 것 먼저, 가까운 순.
    size: 물체 한 변(m), yaw: 팔 회전각(rad, 왼쪽 +), near: 이 거리 안에서는 둘레를 안 봄, kind: "cube" 또는 "bin"(수거함: 더 크고 둘레는 안 봄),
    far: 카메라에서 이 거리까지 봄(m). part: 수거함이 화면 왼쪽이나 오른쪽 끝에 잘려 보임(자리는 어림)"""
    import cv2
    import numpy as np
    bgr = balance(bgr)
    hh, ww = bgr.shape[:2]
    hsv = cv2.cvtColor(cv2.GaussianBlur(bgr, (3, 3), 0), cv2.COLOR_BGR2HSV)
    H, S, V = hsv[..., 0], hsv[..., 1], hsv[..., 2]
    white = (S < 60) & (V > 110)
    dark = V < 95
    out = []
    for name, (hr, smin, vmin) in colors.items():
        m = np.zeros((hh, ww), bool)
        if name == "green" and kind == "cube":        # 수거함까지 넓히면 바깥의 인조잔디를 수거함으로 본다
            c = np.linspace(-1.0, 1.0, ww)
            hr = ((hr[0][0] - EDGE_H * np.clip(-1.6 * c, 0, 1), hr[0][1]),)
            smin = GREEN_S - EDGE_S * np.clip(1.6 * c, 0, 1)
        for lo, hi in hr:
            m |= (H >= lo) & (H <= hi)
        m &= (S >= smin) & (V >= (35 if kind == "bin" else vmin))      # 수거함 안쪽은 그늘져 어둡다
        m = cv2.morphologyEx(m.astype(np.uint8), cv2.MORPH_CLOSE, np.ones((3, 3), np.uint8))
        n, lab, st, _ = cv2.connectedComponentsWithStats(m, connectivity=8)
        for i in range(1, n):
            x, y, w, h, area = [int(t) for t in st[i]]
            if area < MIN_AREA:
                continue
            vs, us = np.nonzero(lab[y:y + h, x:x + w] == i)
            f, r = ground(us + x + 0.0, vs + y + 0.0, BIN_H / 2 if kind == "bin" else size / 2)
            good = np.isfinite(f)
            why = ""
            if good.mean() < 0.9:
                continue                      # 바닥이 아닌 먼 배경
            f, r = f[good], r[good]
            cf, cr = float(np.median(f)), float(np.median(r))
            d = math.hypot(cf, cr)
            t = -f * cr / d + r * cf / d      # 시선에 수직인 방향의 폭
            width = float(np.percentile(t, 98) - np.percentile(t, 2))
            if x <= 1 or x + w >= ww - 1 or (y + h >= hh - 1 and kind != "bin"):   # 가까운 수거함은 아래가 조금 잘려도 됨
                why = "화면 끝에 걸림"
            elif d > (far or (BIN_DIST if kind == "bin" else MAX_DIST)):
                why = "너무 멂"
            elif kind == "bin":
                why = "" if BIN_MIN <= width <= BIN_MAX else "크기가 다름"
            elif not SIZE_MIN <= width <= SIZE_MAX:
                why = "크기가 다름"
            elif area < 0.55 * w * h:
                why = "모양이 다름"
            elif d + AXIS_TO_CAM < near and 0.7 * size < width < 1.5 * size:
                why = ""                      # 손닿는 거리에서 크기가 딱 맞으면 둘레는 안 봄 (팔 그림자, 카펫)
            else:
                blob = (lab == i).astype(np.uint8)
                ring = (cv2.dilate(blob, np.ones((9, 9), np.uint8)) - cv2.dilate(blob, np.ones((5, 5), np.uint8))) > 0
                if (white & ring).sum() < RING_WHITE * ring.sum():
                    why = "둘레가 흰 바닥이 아님"
                elif (dark & ring).sum() > RING_DARK * ring.sum():
                    why = "검은 선에 붙음"
            part = kind == "bin" and (x <= 1 or x + w >= ww - 1) and area >= 300 and 0.035 <= width <= BIN_MAX and d <= 0.32
            ax, ay = AXIS_TO_CAM + cf, -cr
            c, s = math.cos(yaw), math.sin(yaw)
            X, Y = c * ax - s * ay, s * ax + c * ay
            out.append(dict(color=name, x=X, y=Y, r=math.hypot(X, Y), width=width, area=area,
                            box=(x, y, w, h), ok=not why, why=why, part=part))
    out.sort(key=lambda o: (not o["ok"], o["r"]))
    return out


def project(f, r, z, cam=CAM):
    """ground 의 반대: 카메라 기준 앞 f, 오른쪽 r, 바닥에서 높이 z (m) -> 화면 좌표"""
    import numpy as np
    fx, fy, cx, cy, p, ro, ch, k = cam
    dn = ch - z
    y, zc = dn * math.cos(p) - f * math.sin(p), f * math.cos(p) + dn * math.sin(p)
    x, y = r * math.cos(ro) + y * math.sin(ro), -r * math.sin(ro) + y * math.cos(ro)
    n = np.hypot(x, y) + 1e-9
    th = np.arctan2(n, zc)
    q = th
    for _ in range(4):
        q = th / (1 + k * q * q)
    return cx + fx * q * x / n, cy + fy * q * y / n


SIDE_S = 24              # 각도를 잴 때 초록 큐브의 최소 S
FIT_MIN = 0.77           # 큐브 모형과 화면이 이만큼은 겹쳐야 돌아간 각도를 믿는다


def cube_turn(bgr, o, size=0.03):
    """큐브가 팔 방향에서 얼마나 돌아가 있는지 (도, -45~45, 오른쪽 +). 0 이면 면을 마주 봄. 모르면 None
    정육면체 모형을 화면에 겹쳐 가장 잘 맞는 자리와 각도를 찾는다. 카메라가 큐브 쪽을 볼 때 쓴다"""
    import cv2
    import numpy as np
    x, y, w, h = o["box"]
    k, x0, y0, bgr = 3, max(0, x - 6), max(0, y - 6), balance(bgr)
    hsv = cv2.cvtColor(cv2.resize(bgr[y0:y + h + 6, x0:x + w + 6], None, fx=k, fy=k, interpolation=cv2.INTER_CUBIC), cv2.COLOR_BGR2HSV)
    hr, sm, _ = COLORS[o["color"]]
    m = np.zeros(hsv.shape[:2], bool)
    for lo, hi in hr:
        m |= (hsv[..., 0] >= lo - (8 if o["color"] == "green" else 3)) & (hsv[..., 0] <= hi + 3)
    if o["color"] == "green":
        sm = SIDE_S + 10                                   # 그늘진 옆면까지 넣어야 모형과 맞는다. 바닥 그림자는 보랏빛이라 안 섞인다
    m = cv2.morphologyEx((m & (hsv[..., 1] >= sm - 10) & (hsv[..., 2] >= 35)).astype(np.uint8), cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
    n, lab, st, cen = cv2.connectedComponentsWithStats(m)
    if n < 2:
        return None
    i = 1 + int(st[1:, 4].argmax())
    m = (lab == i).astype(np.uint8)
    area = int(m.sum())
    e = np.array([(a, b, c) for a in (-0.5, 0.5) for b in (-0.5, 0.5) for c in (0.0, 1.0)]) * size

    def fit(q):
        c, s = math.cos(q[2]), math.sin(q[2])
        u, v = project(q[0] + e[:, 0] * c - e[:, 1] * s, q[1] + e[:, 0] * s + e[:, 1] * c, e[:, 2])
        p = np.stack([(u - x0 + 0.5) * k - 0.5, (v - y0 + 0.5) * k - 0.5], 1).astype(np.float32)
        t = np.zeros_like(m)
        cv2.fillConvexPoly(t, np.round(cv2.convexHull(p) * 16).astype(np.int32), 1, cv2.LINE_AA, 4)
        both = int((t & m).sum())
        return both / float(int(t.sum()) + area - both)

    def climb(q, best, moves, step, last):
        while step > last:
            up = False
            for d in moves:
                t = [q[j] + step * d[j] for j in range(3)]
                b = fit(t)
                if b > best:
                    q, best, up = t, b, True
            if not up:
                step /= 2.0
        return q, best

    f0, r0 = [float(t) for t in ground(x0 + (cen[i][0] + 0.5) / k - 0.5, y0 + (cen[i][1] + 0.5) / k - 0.5, size / 2)]
    if not (np.isfinite(f0) and np.isfinite(r0)):
        return None
    go = ((1, 0, 0), (-1, 0, 0), (0, 1, 0), (0, -1, 0))
    top = None
    for deg in range(0, 90, 10):
        q = [f0 + 0.003, r0, math.radians(deg)]
        t = climb(q, fit(q), go, 0.008, 0.0015)
        if top is None or t[1] > top[1]:
            top = t
    q, best = climb(top[0], top[1], ((0, 0, 1), (0, 0, -1), (0.025, 0, 0), (-0.025, 0, 0), (0, 0.025, 0), (0, -0.025, 0)), 0.09, 0.015)
    if best < FIT_MIN:
        return None
    return (math.degrees(q[2] - math.atan2(q[1], q[0] + AXIS_TO_CAM)) + 45.0) % 90.0 - 45.0


def mat_share(bgr):
    """화면 아래 절반에서 흰 매트(밝고 무늬 없는 곳)의 비율. 실물: 선을 잘 따라갈 때 0.15 이상, 매트를 벗어나면 0.12 이하"""
    import cv2
    b = balance(bgr)[bgr.shape[0] // 2:]
    h = cv2.cvtColor(b, cv2.COLOR_BGR2HSV)
    return float(((h[..., 1] < 60) & flat_bright(b, h)).mean())


def held_pixels(bgr, color):
    """카메라 0도, 집게가 높이 13cm 쯤일 때 집게 사이에 보이는 큐브 색 화소 수 (실물: 들고 있으면 1600 이상, 빈손이면 0)"""
    import cv2
    hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)[10:140, 75:150]
    H, S, V = hsv[..., 0], hsv[..., 1], hsv[..., 2]
    m = False
    for lo, hi in COLORS[color][0]:
        m = m | ((H >= lo - 3) & (H <= hi + 3))
    return int((m & (S >= 50) & (V >= 30)).sum())


def draw(bgr, objs, scale=3):
    """확인용 그림 (영문 표기: OpenCV 는 한글을 못 그림)"""
    import cv2
    im = cv2.resize(bgr, None, fx=scale, fy=scale, interpolation=cv2.INTER_CUBIC)
    for o in objs:
        x, y, w, h = [t * scale for t in o["box"]]
        c = (0, 255, 0) if o["ok"] else (150, 150, 150)
        cv2.rectangle(im, (x, y), (x + w, y + h), c, 2)
        if o["ok"]:
            t = "%s %.1fcm L%+.1f" % (o["color"], o["x"] * 100, o["y"] * 100)
            cv2.putText(im, t, (max(0, x - 20), max(14, y - 6)), cv2.FONT_HERSHEY_SIMPLEX, 0.55, c, 2)
    return im
