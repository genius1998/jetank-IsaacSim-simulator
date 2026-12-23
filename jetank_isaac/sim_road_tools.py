"""도로 주행 학습 도구 (Isaac road 시나리오용).

- 매트 도면(mat_layout.json)의 바깥 루프 선을 월드 좌표 폴리라인으로 만든다 (도면 x→+X, 도면 위→+Y, 매트 중심 = 원점).
- 전문가 주행(pure pursuit): 선 위의 앞쪽 점을 따라가는 조향. 데이터 수집용.
- 라벨: 선 위 앞쪽 점을 로봇 카메라(800x600 핀홀 → 224x224 어안) 이미지로 투영한 (x, y) ∈ [-1, 1].
  실물 DataCollection 과 같은 규약 (x: 왼 -1 → 오른 +1, y: 위 -1 → 아래 +1).
- 평가: 로봇 위치와 선 사이 거리(cross-track error).
"""
import json
import math
import os

import numpy as np


class LoopPath:
    def __init__(self, layout_json, mat_size, step=0.005):
        lay = json.load(open(layout_json, encoding='utf-8'))
        pts = np.array(lay['paths']['loop'], float)  # 0..1000, 이미지 좌표 (y 아래)
        w = np.stack([(pts[:, 0] / 1000.0 - 0.5) * mat_size, (0.5 - pts[:, 1] / 1000.0) * mat_size], 1)
        # 일정 간격으로 다시 샘플 (닫힌 루프)
        seg = np.diff(w, axis=0)
        L = np.linalg.norm(seg, axis=1)
        s = np.concatenate([[0], np.cumsum(L)])
        n = int(s[-1] / step)
        ss = np.linspace(0, s[-1], n, endpoint=False)
        self.p = np.stack([np.interp(ss, s, w[:, 0]), np.interp(ss, s, w[:, 1])], 1)
        self.length = s[-1]
        self.step = s[-1] / n
        d = np.roll(self.p, -1, 0) - np.roll(self.p, 1, 0)
        self.tan = d / np.linalg.norm(d, axis=1, keepdims=True)

    def closest(self, xy, hint=None, window=60):
        """가장 가까운 점 인덱스와 부호 있는 거리 (+ = 진행 방향 왼쪽)."""
        xy = np.asarray(xy, float)[:2]
        if hint is None:
            idx = np.arange(len(self.p))
        else:
            idx = (hint + np.arange(-window, window + 1)) % len(self.p)
        d2 = np.sum((self.p[idx] - xy) ** 2, axis=1)
        i = int(idx[np.argmin(d2)])
        r = xy - self.p[i]
        t = self.tan[i]
        signed = t[0] * r[1] - t[1] * r[0]
        return i, float(signed)

    def ahead(self, i, dist):
        return self.p[(i + int(round(dist / self.step))) % len(self.p)]

    def pose_at(self, i):
        t = self.tan[i % len(self.p)]
        return self.p[i % len(self.p)], math.atan2(t[1], t[0])


def pure_pursuit(xy, yaw, target, v):
    dx, dy = target[0] - xy[0], target[1] - xy[1]
    lx = math.cos(yaw) * dx + math.sin(yaw) * dy
    ly = -math.sin(yaw) * dx + math.cos(yaw) * dy
    ld2 = lx * lx + ly * ly
    k = 2.0 * ly / max(ld2, 1e-6)
    return v, v * k


class FisheyeProjector:
    """월드 점 → 224x224 어안 픽셀. maps = build_map(PIN_W, PIN_H, 224, 224, 160)."""

    def __init__(self, maps, pin_w, pin_h, hfov):
        self.mx, self.my = maps
        self.f = (pin_w / 2.0) / math.tan(hfov / 2.0)
        self.cx, self.cy = pin_w / 2.0, pin_h / 2.0
        self.flat = np.stack([self.mx.reshape(-1), self.my.reshape(-1)], 1)
        self.H, self.W = self.mx.shape
        try:  # 역변환 검색을 KD-tree 로 (매번 5만 픽셀 전체 비교하던 것보다 수백 배 빠름)
            from scipy.spatial import cKDTree
            self.tree = cKDTree(self.flat)
        except ImportError:
            self.tree = None

    @staticmethod
    def quat_to_R(q):
        w, x, y, z = map(float, q)
        return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
                         [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
                         [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])

    def project(self, cam_pos, cam_quat_usd, pw):
        """cam_quat_usd: Camera.get_world_pose(camera_axes='usd') (w,x,y,z). 반환 (px, py) 또는 None."""
        R = self.quat_to_R(cam_quat_usd)
        pc = R.T @ (np.asarray(pw, float) - np.asarray(cam_pos, float))  # 카메라 좌표 (x 오른, y 위, -z 앞)
        if pc[2] > -1e-3:
            return None
        u = self.cx + self.f * pc[0] / -pc[2]
        v = self.cy - self.f * pc[1] / -pc[2]
        if self.tree is not None:
            dist, k = self.tree.query((u, v))
            k = int(k)
            if dist * dist > 4.0:  # 어안 화면 밖
                return None
        else:
            d2 = (self.flat[:, 0] - u) ** 2 + (self.flat[:, 1] - v) ** 2
            k = int(np.argmin(d2))
            if d2[k] > 4.0:
                return None
        return float(k % self.W) + 0.5, float(k // self.W) + 0.5

    def to_xy(self, px, py):
        return 2.0 * px / self.W - 1.0, 2.0 * py / self.H - 1.0
