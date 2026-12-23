"""선 검출과 조향을 나눈 도로 주행 (조명·그림자에 강하게).

  1단계 LineSegNet  : 어안 영상(224x224 BGR) -> 선 마스크 (112x112, 선일 확률)
  2단계 MaskSteerNet: 선 마스크 -> 조향점 (x, y)  (기존 모델과 같은 라벨·같은 LiveDemo 조향식)

조향 모델은 마스크만 보므로 조명·색·그림자는 1단계에서만 다루면 된다.
시뮬에서는 매트 도면(텍스처)과 카메라 자세를 알기 때문에, 정답 선 마스크를 픽셀 단위로 자동 생성한다 (MaskRenderer).
"""
import math

import cv2
import numpy as np
import torch
import torch.nn as nn
import torch.nn.functional as F
import torchvision

MASK = 112


# ---------------------------------------------------------------- 정답 마스크 (시뮬 전용)
class MaskRenderer:
    """카메라 자세 -> 정답 선 마스크. 어안 픽셀마다 광선을 매트 평면과 교차시켜 텍스처의 선 픽셀인지 본다."""

    def __init__(self, maps, pin_w, pin_h, hfov, mat_png, mat_size, out=MASK, z0=0.0008):
        mx, my = maps
        H, W = mx.shape
        ys = ((np.arange(out) + 0.5) * H / out).astype(int)
        xs = ((np.arange(out) + 0.5) * W / out).astype(int)
        mx, my = mx[np.ix_(ys, xs)], my[np.ix_(ys, xs)]
        f = (pin_w / 2.0) / math.tan(hfov / 2.0)
        d = np.stack([(mx + 0.5 - pin_w / 2.0) / f, -(my + 0.5 - pin_h / 2.0) / f, -np.ones_like(mx)], -1)
        self.d = d.reshape(-1, 3)
        self.out, self.z0, self.size = out, z0, mat_size
        tex = cv2.imread(mat_png)
        tex = cv2.resize(tex, (1024, 1024), interpolation=cv2.INTER_AREA)
        hsv = cv2.cvtColor(tex, cv2.COLOR_BGR2HSV)
        self.line = ((hsv[..., 2] < 110) & (hsv[..., 1] < 90)).astype(np.uint8)  # 검은 선 (색판 제외)
        self.T = self.line.shape[0]

    @staticmethod
    def quat_to_R(q):
        w, x, y, z = map(float, q)
        return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
                         [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
                         [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])

    def render(self, cam_pos, cam_quat_usd):
        R = self.quat_to_R(cam_quat_usd)
        dw = self.d @ R.T
        c = np.asarray(cam_pos, float)
        dz = dw[:, 2]
        t = np.where(dz < -1e-6, (self.z0 - c[2]) / np.minimum(dz, -1e-6), -1.0)
        px, py = c[0] + t * dw[:, 0], c[1] + t * dw[:, 1]
        h = self.size / 2.0
        u, v = (px + h) / self.size, (py + h) / self.size  # 텍스처 uv (USD: v=0 이 이미지 아래)
        ok = (t > 0) & (u >= 0) & (u < 1) & (v >= 0) & (v < 1)
        col = np.clip((u * self.T).astype(int), 0, self.T - 1)
        row = np.clip(((1 - v) * self.T).astype(int), 0, self.T - 1)
        m = np.where(ok, self.line[row, col], 0)
        return (m.reshape(self.out, self.out) * 255).astype(np.uint8)


# ---------------------------------------------------------------- 모델
class LineSegNet(nn.Module):
    """ResNet18 인코더(ImageNet 사전학습) + 가벼운 U-Net 디코더 -> 112x112 선 로짓."""

    def __init__(self, pretrained=True):
        super().__init__()
        r = torchvision.models.resnet18(weights='DEFAULT' if pretrained else None)
        self.stem = nn.Sequential(r.conv1, r.bn1, r.relu)          # 112
        self.pool, self.l1, self.l2, self.l3 = r.maxpool, r.layer1, r.layer2, r.layer3  # 56, 28, 14

        def cbr(i, o):
            return nn.Sequential(nn.Conv2d(i, o, 3, padding=1, bias=False), nn.BatchNorm2d(o), nn.ReLU(inplace=True))
        self.d3 = cbr(256 + 128, 128)
        self.d2 = cbr(128 + 64, 64)
        self.d1 = cbr(64 + 64, 32)
        self.head = nn.Conv2d(32, 1, 1)

    def forward(self, x):
        s = self.stem(x)
        a = self.l1(self.pool(s))
        b = self.l2(a)
        c = self.l3(b)
        y = self.d3(torch.cat([F.interpolate(c, size=b.shape[-2:], mode='bilinear', align_corners=False), b], 1))
        y = self.d2(torch.cat([F.interpolate(y, size=a.shape[-2:], mode='bilinear', align_corners=False), a], 1))
        y = self.d1(torch.cat([F.interpolate(y, size=s.shape[-2:], mode='bilinear', align_corners=False), s], 1))
        return self.head(y)


class MaskSteerNet(nn.Module):
    """선 마스크(1x112x112) -> 조향점 (x, y). 작은 CNN (Jetson Nano 에서도 가벼움)."""

    def __init__(self, nout=2):
        super().__init__()
        self.nout = nout  # 2 = 조향점 (x, y), 1 = 조향 각도 (LiveDemo 의 angle, rad)

        def cbr(i, o, s):
            return nn.Sequential(nn.Conv2d(i, o, 3, s, 1, bias=False), nn.BatchNorm2d(o), nn.ReLU(inplace=True))
        self.f = nn.Sequential(cbr(1, 16, 2), cbr(16, 32, 2), cbr(32, 32, 1), cbr(32, 64, 2), cbr(64, 64, 1),
                               cbr(64, 128, 2), cbr(128, 128, 2))   # 112 -> 4
        self.fc = nn.Sequential(nn.Flatten(), nn.Linear(128 * 4 * 4, 128), nn.ReLU(inplace=True), nn.Linear(128, nout))

    def forward(self, m):
        return self.fc(self.f(m))


MEAN = (0.485, 0.456, 0.406)
STD = (0.229, 0.224, 0.225)


def to_input(bgr_u8, dev):
    """BGR uint8 (N,224,224,3) or (224,224,3) -> 정규화 텐서 (기존 RoadFollower 와 같은 규약: BGR 그대로)."""
    t = torch.as_tensor(np.ascontiguousarray(bgr_u8), device=dev)
    if t.dim() == 3:
        t = t[None]
    t = t.permute(0, 3, 1, 2).float() / 255.0
    m = torch.tensor(MEAN, device=dev)[:, None, None]
    s = torch.tensor(STD, device=dev)[:, None, None]
    return (t - m) / s


# ---------------------------------------------------------------- 주행
class LineMaskFollower:
    """RoadFollower 와 같은 step() 인터페이스. 2단계 모델로 (x, y) 를 낸 뒤 LiveDemo 조향식."""

    def __init__(self, seg_path, steer_path, speed_gain=0.2, steering_gain=0.2, steering_dgain=0.0, steering_bias=0.0):
        self.device = torch.device('cuda' if torch.cuda.is_available() else 'cpu')
        self.seg = LineSegNet(pretrained=False).to(self.device).eval()
        self.seg.load_state_dict(torch.load(seg_path, map_location='cpu', weights_only=True))
        sd = torch.load(steer_path, map_location='cpu', weights_only=True)
        nout = sd['fc.3.weight'].shape[0]
        self.steer = MaskSteerNet(nout).to(self.device).eval()
        self.steer.load_state_dict(sd)
        self.speed_gain, self.steering_gain = speed_gain, steering_gain
        self.steering_dgain, self.steering_bias = steering_dgain, steering_bias
        self.angle_last = 0.0
        self.last_mask = None

    cc_filter = False

    @staticmethod
    def keep_track_line(prob):
        """화면 아래쪽에 닿는 선 덩어리만 남김 (로봇 팔 그림자 등 떠 있는 조각 제거)."""
        m = (prob > 0.5).astype(np.uint8)
        n, lab, st, _ = cv2.connectedComponentsWithStats(m, connectivity=8)
        H = m.shape[0]
        keep = [k for k in range(1, n) if st[k, cv2.CC_STAT_TOP] + st[k, cv2.CC_STAT_HEIGHT] >= H - 20
                and st[k, cv2.CC_STAT_AREA] >= 30]
        if not keep and n > 1:
            keep = [1 + int(np.argmax(st[1:, cv2.CC_STAT_AREA]))]
        return prob * np.isin(lab, keep)

    @torch.no_grad()
    def predict_xy(self, bgr):
        p = torch.sigmoid(self.seg(to_input(bgr, self.device)))
        if self.cc_filter:
            pf = self.keep_track_line(p[0, 0].cpu().numpy())
            p = torch.from_numpy(pf.astype(np.float32)).to(self.device)[None, None]
        self.last_mask = (p[0, 0].cpu().numpy() * 255).astype(np.uint8)
        xy = self.steer(p).cpu().numpy().flatten()
        return (float(xy[0]), 0.0) if self.steer.nout == 1 else (float(xy[0]), float(xy[1]))

    def step(self, bgr):
        x, y_raw = self.predict_xy(bgr)
        if self.steer.nout == 1:  # 각도를 직접 예측: x 자리에 각도가 들어 있음
            angle = x
            x, y_raw = math.tan(max(-1.3, min(1.3, angle))) * 0.1, 0.3  # 기록용 겨냥점 (y=0.3 기준)
        else:
            angle = math.atan2(x, (0.5 - y_raw) / 2.0)
        pid = angle * self.steering_gain + (angle - self.angle_last) * self.steering_dgain
        self.angle_last = angle
        steering = pid + self.steering_bias
        left = max(min(self.speed_gain + steering, 1.0), 0.0)
        right = max(min(self.speed_gain - steering, 1.0), 0.0)
        return x, y_raw, left, right


# ---------------------------------------------------------------- 규칙 조향 (OpenCV)
class MaskRuleSteer:
    """선 마스크 -> 겨냥점 (x, y). 학습 없이 규칙으로:
    1) 화면 아래에서 시작하는 선 덩어리 중 직전에 따라가던 위치에 가장 가까운 것만 남김 (그림자 조각·다른 선 무시)
    2) 아래에서 위로 한 줄씩 올라가며, 직전 줄의 선 중심과 가장 가까운 '선 조각' 을 이어 따라감 (합류·갈림에서 지금 선 유지)
    3) 목표 높이(row_target) 까지 올라간 점, 선이 옆으로 빠져나가면 마지막으로 따라간 점을 겨냥점으로."""

    def __init__(self, row_target=0.0, min_area=25, max_jump=10):
        self.row_target, self.min_area, self.max_jump = row_target, min_area, max_jump
        self.track_x = MASK / 2.0  # 맨 아래 줄에서 따라가던 선의 x (픽셀)
        self.prev = {}             # 직전 프레임의 줄별 선 위치

    def __call__(self, prob):
        m = (prob > 0.5).astype(np.uint8)
        H, W = m.shape
        n, lab, st, _ = cv2.connectedComponentsWithStats(m, connectivity=8)
        best, bd = 0, 1e9
        for k in range(1, n):
            if st[k, cv2.CC_STAT_AREA] < self.min_area or st[k, cv2.CC_STAT_TOP] + st[k, cv2.CC_STAT_HEIGHT] < H - 12:
                continue  # 화면 아래쪽에 닿지 않는 조각은 지금 선이 아님
            ys, xs = np.nonzero(lab[H - 12:] == k)
            if len(xs) == 0:
                continue
            d = abs(xs.mean() - self.track_x)
            if d < bd:
                best, bd = k, d
        if best == 0:
            return None
        comp = lab == best
        cx, pts, width = None, [], 6.0
        stop = int((self.row_target + 1) / 2 * H)
        for r in range(H - 1, stop - 1, -1):
            row = np.nonzero(comp[r])[0]
            if len(row) == 0:
                if cx is not None:
                    break
                continue
            runs = np.split(row, np.nonzero(np.diff(row) > 1)[0] + 1)  # 한 줄 안의 선 조각들
            cents = [rr.mean() for rr in runs]
            if cx is None:
                c = min(cents, key=lambda v: abs(v - self.track_x))
            else:
                # 진행 방향(최근 몇 줄의 기울기)으로 다음 위치를 예측해서, 그 예측에 가까운 조각을 따라감
                slope = (pts[-1][0] - pts[-6][0]) / 5.0 if len(pts) >= 6 else 0.0
                pred = cx + slope
                if r in self.prev:  # 직전 프레임에서 이 높이의 선 위치 (프레임 간 이동은 작으므로 가장 믿을 만함)
                    pred = 0.3 * pred + 0.7 * self.prev[r]
                hit = [rr for rr in runs if rr[0] - 1 <= pred <= rr[-1] + 1]
                if hit and len(hit[0]) > 2.0 * max(width, 3):
                    c = pred  # X자 교차·합류로 조각이 넓어짐: 지금 방향 그대로 통과
                else:
                    c = min(cents, key=lambda v: abs(v - pred))
                if abs(c - cx) > self.max_jump:  # 끊김: 더 이상 이어지지 않음
                    # 선이 옆으로 누운 구간: 같은 줄에서 직전 중심과 이어진 조각의 끝(진행 방향)을 겨냥
                    break
            run_c = min(runs, key=lambda rr: abs(rr.mean() - c))
            if c != cx or cx is None:
                width = 0.8 * width + 0.2 * len(run_c) if pts else len(run_c)
            cx = c
            pts.append((cx, r))
            if r >= H - 3:
                self.track_x = cx
        if not pts:
            return None
        self.prev = {r: x for x, r in pts}
        # 선이 옆으로 빠져나가는 급커브: 마지막 줄의 조각 끝을 겨냥 (가로로 누운 선의 진행 방향)
        lx, ly = pts[-1]
        row = np.nonzero(comp[int(ly)])[0]
        runs = np.split(row, np.nonzero(np.diff(row) > 1)[0] + 1)
        run = min(runs, key=lambda rr: abs(rr.mean() - lx))
        if len(run) > 12:  # 가로로 긴 조각 = 선이 옆으로 꺾임 → 꺾이는 쪽 끝
            lx = run[-1] if run.mean() >= pts[max(0, len(pts) - 8)][0] else run[0]
        return 2.0 * (lx + 0.5) / W - 1.0, 2.0 * (ly + 0.5) / H - 1.0


class LineRuleFollower(LineMaskFollower):
    """1단계 선 검출(학습) + 2단계 규칙 조향."""

    def __init__(self, seg_path, speed_gain=0.2, steering_gain=0.2, steering_dgain=0.0, steering_bias=0.0, **kw):
        self.device = torch.device('cuda' if torch.cuda.is_available() else 'cpu')
        self.seg = LineSegNet(pretrained=False).to(self.device).eval()
        self.seg.load_state_dict(torch.load(seg_path, map_location='cpu', weights_only=True))
        self.rule = MaskRuleSteer(**kw)
        self.speed_gain, self.steering_gain = speed_gain, steering_gain
        self.steering_dgain, self.steering_bias = steering_dgain, steering_bias
        self.angle_last = 0.0
        self.last_mask = None
        self.last_xy = (0.0, 0.0)

        class _N:
            nout = 2
        self.steer = _N()

    @torch.no_grad()
    def predict_xy(self, bgr):
        p = torch.sigmoid(self.seg(to_input(bgr, self.device)))[0, 0].cpu().numpy()
        xy = self.rule(p)
        if xy is not None:
            self.last_xy = (xy[0], min(xy[1], 0.3))  # y>0.5 면 조향식 분모가 음수 → 0.3 이하로
        vis = cv2.cvtColor((p * 255).astype(np.uint8), cv2.COLOR_GRAY2BGR)
        u, v = int((self.last_xy[0] + 1) / 2 * MASK), int((self.last_xy[1] + 1) / 2 * MASK)
        cv2.circle(vis, (u, v), 4, (0, 255, 0), -1)
        self.last_mask = vis
        return self.last_xy
