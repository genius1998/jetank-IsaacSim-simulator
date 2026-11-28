"""IMX219 160도 어안 근사: 대각 160도 4:3 핀홀 이미지 -> 등거리(equidistant) 어안 -> JetBot Camera 처럼 224x224 로 찌그러뜨림."""
import math
import numpy as np

try:
    import cv2
except ImportError:  # cv2 가 없으면 최근접 샘플링
    cv2 = None


def build_map(pin_w, pin_h, out_w=224, out_h=224, diag_fov_deg=160.0, sensor_aspect=(4, 3)):
    """출력 픽셀 -> 핀홀 픽셀 좌표 맵 (map_x, map_y). 핀홀은 diag_fov 와 같은 대각 화각이라고 가정."""
    half = math.radians(diag_fov_deg) / 2
    f_pin = (math.hypot(pin_w, pin_h) / 2) / math.tan(half)
    sw, sh = sensor_aspect
    f_fish = (math.hypot(sw, sh) / 2) / half  # 등거리 r = f * theta (센서 단위)
    u = (np.arange(out_w) + 0.5) / out_w * sw - sw / 2   # 센서 단위 (4:3 -> 정사각형으로 찌그러짐)
    v = (np.arange(out_h) + 0.5) / out_h * sh - sh / 2
    u, v = np.meshgrid(u, v)
    r = np.hypot(u, v)
    theta = np.minimum(r / f_fish, math.radians(89.0))
    s = np.where(r > 1e-9, f_pin * np.tan(theta) / np.maximum(r, 1e-9), 0.0)
    map_x = (u * s + pin_w / 2 - 0.5).astype(np.float32)
    map_y = (v * s + pin_h / 2 - 0.5).astype(np.float32)
    return map_x, map_y


def apply_map(img, maps):
    map_x, map_y = maps
    if cv2 is not None:
        return cv2.remap(img, map_x, map_y, cv2.INTER_LINEAR, borderMode=cv2.BORDER_REPLICATE)
    h, w = img.shape[:2]
    xi = np.clip(np.rint(map_x), 0, w - 1).astype(np.int32)
    yi = np.clip(np.rint(map_y), 0, h - 1).astype(np.int32)
    return img[yi, xi]
