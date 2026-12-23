"""실물 JETANK 에 가깝게: 제어 주기, 카메라→모터 지연, 모터 특성, 궤도 미끄러짐, 카메라 노이즈.

근거 (실물 코드·영상):
- 실물 LiveDemo: jetbot Camera() 콜백마다 추론 → 모터값 = clamp(speed ± steering, 0, 1) (후진 없음).
  jetbot Camera 기본 캡처 21 fps, Jetson Nano resnet18 fp16 추론 + ipywidgets 갱신 → 지연 약 0.1~0.15 s (추정).
- 실물 영상: speed gain 0.15 에서 46 초에 약 3/4 바퀴 (루프 약 3.7 m) → 약 0.067 m/s → 모터 1.0 ≈ 0.45 m/s.
- gamepadCtrl 예제: "기어 모터는 낮은 PWM 구간에서 못 돈다 (moveStartTor 0.15)", jetank_control.py: |값| < 0.06 은 0.
  → 데드밴드: 모터값 0.08 이하는 안 돎, 그 위는 선형 (추정).
- 궤도(스키드 스티어)는 제자리 회전 시 미끄러져서 기하 바퀴 간격(0.12 m)보다 덜 돈다 → 회전 효율 0.75 (추정).
- 좌우 모터 편차 ±3% (일반적인 DC 기어모터 편차, 추정), 모터 응답 1차 지연 0.12 s (추정).
- 카메라: IMX219 자동 노출·노이즈 → 밝기 ±12%, 가우시안 노이즈 σ=4, 가벼운 블러 (추정).
"""
import collections
import math

import numpy as np


class RealProfile:
    def __init__(self, a, rng):
        self.a, self.rng = a, rng
        self.ctrl_dt = 1.0 / a.real_hz
        self.t_next = 0.0
        self.buf = collections.deque()   # (t, frame) 지연 버퍼
        self.cmd = (0.0, 0.0)            # 마지막 모터값 (left, right)
        self.vl = self.vr = 0.0          # 실제 바퀴 속도 (1차 지연)
        self.asym = 1.0 + rng.uniform(-a.real_asym, a.real_asym)  # 오른쪽 모터 배율
        self.bright = 1.0
        # 실측 기준점: 모터값 0.15 → real_v015 m/s 가 되도록 최대 속도를 맞춤 (데드밴드 반영)
        d = a.real_deadband
        self.vmax = a.real_v015 * (1 - d) / max(0.15 - d, 1e-3)
        print(f'[real] ctrl {a.real_hz} Hz, latency {a.real_latency}s, deadband {d}, motor 1.0 = {self.vmax:.2f} m/s '
              f'(0.15 -> {a.real_v015} m/s), tau {a.real_tau}s, turn eff {a.real_turn_eff}, asym x{self.asym:.3f}, noise {a.real_noise}', flush=True)

    def frame(self, t, fish):
        """지금 렌더된 영상을 넣고, 지연된(그리고 노이즈 섞인) 영상을 꺼낸다. 아직 없으면 None."""
        self.buf.append((t, fish))
        out = None
        while self.buf and self.buf[0][0] <= t - self.a.real_latency + 1e-9:
            out = self.buf.popleft()[1]
        if out is None:
            return None
        if self.a.real_noise > 0:
            if self.rng.random() < 0.05:  # 자동 노출이 가끔 바뀜
                self.bright = 1.0 + self.rng.uniform(-0.12, 0.12)
            img = out.astype(np.float32) * self.bright + self.rng.normal(0, self.a.real_noise, out.shape)
            img = np.clip(img, 0, 255).astype(np.uint8)
            import cv2
            out = cv2.GaussianBlur(img, (3, 3), 0.6)
        return out

    def due(self, t):
        """제어 주기(실물 카메라 21 fps)가 됐는가."""
        if t + 1e-9 >= self.t_next:
            self.t_next = t + self.ctrl_dt
            return True
        return False

    def set_motors(self, left, right):
        self.cmd = (left, right)

    def twist(self, dt):
        """모터값 → 데드밴드·좌우 편차 → 1차 지연 → 궤도 미끄러짐 → (v, w)."""
        a = self.a

        def motor(u):
            if abs(u) <= a.real_deadband:
                return 0.0
            return math.copysign((abs(u) - a.real_deadband) / (1 - a.real_deadband), u) * self.vmax
        tl, tr = motor(self.cmd[0]), motor(self.cmd[1]) * self.asym
        k = 1.0 - math.exp(-dt / max(a.real_tau, 1e-3))
        self.vl += (tl - self.vl) * k
        self.vr += (tr - self.vr) * k
        v = (self.vl + self.vr) / 2.0
        w = (self.vr - self.vl) / 0.12 * a.real_turn_eff
        return v, w
