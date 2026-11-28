"""LiveDemo.ipynb 의 추론·조향 로직을 ROS 와 분리해서 옮긴 것 (노트북과 같은 계산)."""
import math
import numpy as np

try:  # torch 가 없어도 CvLineFollower 는 동작하도록
    import torch
    import torchvision
except ImportError:  # pragma: no cover
    torch = torchvision = None

MEAN = [0.485, 0.456, 0.406]
STD = [0.229, 0.224, 0.225]


def load_model(path, device=None, half=None):
    device = torch.device(device or ('cuda' if torch.cuda.is_available() else 'cpu'))
    try:
        model = torchvision.models.resnet18(weights=None)
    except TypeError:  # 오래된 torchvision
        model = torchvision.models.resnet18(pretrained=False)
    model.fc = torch.nn.Linear(512, 2)
    try:  # state_dict 만 들어 있으므로 weights_only (pickle 코드 실행 차단)
        state = torch.load(path, map_location='cpu', weights_only=True)
    except TypeError:  # torch < 1.13
        state = torch.load(path, map_location='cpu')
    model.load_state_dict(state)
    if half is None:
        half = device.type == 'cuda'
    model = model.to(device).eval()
    if half:
        model = model.half()
    dtype = torch.float16 if half else torch.float32
    mean = torch.tensor(MEAN, device=device, dtype=dtype)[:, None, None]
    std = torch.tensor(STD, device=device, dtype=dtype)[:, None, None]
    return model, device, dtype, mean, std


class RoadFollower:
    """image(BGR, 224x224 uint8) -> (x, y, left, right). 학습 때처럼 채널 순서는 BGR 그대로 넣는다."""

    def __init__(self, model_path, speed_gain=0.2, steering_gain=0.2, steering_dgain=0.0, steering_bias=0.0,
                 device=None):
        self.model, self.device, self.dtype, self.mean, self.std = load_model(model_path, device)
        self.speed_gain, self.steering_gain = speed_gain, steering_gain
        self.steering_dgain, self.steering_bias = steering_dgain, steering_bias
        self.angle_last = 0.0

    def predict_xy(self, bgr):
        with torch.no_grad():
            return self._predict(bgr)

    def _predict(self, bgr):
        t = torch.from_numpy(np.ascontiguousarray(bgr)).to(self.device)
        t = t.permute(2, 0, 1).to(self.dtype) / 255.0          # = transforms.functional.to_tensor
        t = (t - self.mean) / self.std
        xy = self.model(t[None]).float().cpu().numpy().flatten()
        return float(xy[0]), float(xy[1])

    def step(self, bgr):
        x, y_raw = self.predict_xy(bgr)
        y = (0.5 - y_raw) / 2.0
        angle = math.atan2(x, y)
        pid = angle * self.steering_gain + (angle - self.angle_last) * self.steering_dgain
        self.angle_last = angle
        steering = pid + self.steering_bias
        speed = self.speed_gain
        left = max(min(speed + steering, 1.0), 0.0)
        right = max(min(speed - steering, 1.0), 0.0)
        return x, y_raw, left, right


class CvLineFollower(RoadFollower):
    """.pth 가 없을 때 쓰는 대체: 아래쪽 영역의 검은 선 무게중심을 (x, y) 목표점으로 쓴다.
    출력 형식과 조향 계산은 RoadFollower 와 같아서 나중에 .pth 로 바꿔도 나머지는 그대로다."""

    def __init__(self, speed_gain=0.2, steering_gain=0.2, steering_dgain=0.0, steering_bias=0.0, device=None,
                 dark_thresh=70, roi_top=0.45):
        self.device = 'opencv'
        self.speed_gain, self.steering_gain = speed_gain, steering_gain
        self.steering_dgain, self.steering_bias = steering_dgain, steering_bias
        self.angle_last = 0.0
        self.dark_thresh, self.roi_top = dark_thresh, roi_top
        self.last_xy = (0.0, 0.0)

    def predict_xy(self, bgr):
        h, w = bgr.shape[:2]
        y0 = int(h * self.roi_top)
        roi = bgr[y0:, :, :].astype(np.float32)
        gray = roi.mean(axis=2)
        sat = roi.max(axis=2) - roi.min(axis=2)
        # 검은 선 = 어둡고 채도가 낮은 픽셀. 렌더러마다 밝기가 달라서(Isaac 은 선이 회색으로 보임)
        # 밝은 매트 밝기(중앙값)의 60% 와 dark_thresh 중 큰 값을 기준으로 쓰고, 색 스테이션(채도 높음)은 뺀다
        thr = max(self.dark_thresh, 0.6 * float(np.median(gray)))
        mask = (gray < thr) & (sat < 45)
        if mask.sum() < 20:
            return self.last_xy
        ys, xs = np.nonzero(mask)
        # 위쪽(먼 곳) 픽셀에 가중치를 더 줘서 모델처럼 앞쪽 목표점을 잡는다
        wgt = 1.0 + (mask.shape[0] - ys) / mask.shape[0]
        cx = float((xs * wgt).sum() / wgt.sum())
        cy = float((ys * wgt).sum() / wgt.sum()) + y0
        self.last_xy = ((cx - w / 2) / (w / 2), (cy - h / 2) / (h / 2))
        return self.last_xy


def motors_to_twist(left, right, max_wheel_speed=0.4, track_width=0.12):
    """JetBot Robot 의 좌/우 모터값(-1~1) -> (선속도 m/s, 각속도 rad/s)."""
    vl, vr = left * max_wheel_speed, right * max_wheel_speed
    return (vl + vr) / 2.0, (vr - vl) / track_width
