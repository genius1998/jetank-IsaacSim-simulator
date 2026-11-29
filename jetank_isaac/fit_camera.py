"""실물 사진과 화각·카메라 각도 맞추기 (오프라인).

--dump_pin 으로 저장한 시뮬 원본 핀홀 프레임(800x600, 수평 155도)을
대각 화각 F, 추가 아래 기울기 dt 의 등거리 어안 224x224 로 다시 만들어 실물 사진 옆에 놓는다.
카메라를 돌리는 것은 핀홀 영상에서 정확히 재현된다 (높이만 못 바꿈).

python fit_camera.py <pin_dump 폴더> <실물 폴더> <출력.jpg> [F 목록] [dt 목록(deg)]
"""
import glob
import math
import os
import sys

import cv2
import numpy as np

PIN_W, PIN_H, HFOV = 800, 600, 2.7077


def build_map2(fov_deg, dtilt_deg=0.0, out=224):
    half = math.radians(fov_deg) / 2
    f_fish = (math.hypot(4, 3) / 2) / half
    u = (np.arange(out) + 0.5) / out * 4 - 2
    v = (np.arange(out) + 0.5) / out * 3 - 1.5
    u, v = np.meshgrid(u, v)
    r = np.hypot(u, v)
    th = r / f_fish
    ph = np.arctan2(v, u)
    # 광선 (x 오른쪽, y 아래, z 앞)
    x, y, z = np.sin(th) * np.cos(ph), np.sin(th) * np.sin(ph), np.cos(th)
    a = math.radians(dtilt_deg)  # + 면 카메라가 더 아래를 봄 → 같은 픽셀이 원본에선 더 아래(y+)
    y2 = y * math.cos(a) + z * math.sin(a)
    z2 = -y * math.sin(a) + z * math.cos(a)
    fp = (PIN_W / 2) / math.tan(HFOV / 2)
    zz = np.maximum(z2, 1e-3)
    mx = (x / zz * fp + PIN_W / 2 - 0.5).astype(np.float32)
    my = (y2 / zz * fp + PIN_H / 2 - 0.5).astype(np.float32)
    bad = (z2 < 0.05) | (mx < 0) | (mx > PIN_W - 1) | (my < 0) | (my > PIN_H - 1)
    mx[bad] = -1
    my[bad] = -1
    return mx, my


def main():
    pin_dir, real_dir, out = sys.argv[1:4]
    Fs = [float(s) for s in (sys.argv[4] if len(sys.argv) > 4 else '110,130,160').split(',')]
    dts = [float(s) for s in (sys.argv[5] if len(sys.argv) > 5 else '0,10,20').split(',')]
    pins = sorted(glob.glob(os.path.join(pin_dir, 'pin_*.png')))
    # 직선 구간(로봇이 선 위 정렬) 위주로 몇 장
    pick = [pins[i] for i in np.linspace(0, len(pins) - 1, 4).astype(int)]
    reals = sorted(glob.glob(os.path.join(real_dir, 'xy_*.jpg')))
    rs = [r for r in reals if abs(int(os.path.basename(r)[3:6]) - 50) < 8][:4]
    rows = [np.hstack([cv2.resize(cv2.imread(r), (224, 224)) for r in rs])]
    cv2.putText(rows[0], 'REAL', (5, 20), 0, 0.6, (0, 0, 255), 2)
    for F in Fs:
        for dt in dts:
            mp = build_map2(F, dt)
            row = np.hstack([cv2.remap(cv2.imread(p), mp[0], mp[1], cv2.INTER_LINEAR,
                                       borderMode=cv2.BORDER_CONSTANT) for p in pick])
            cv2.putText(row, f'F{F:.0f} dt{dt:+.0f}', (5, 20), 0, 0.6, (0, 0, 255), 2)
            rows.append(row)
    cv2.imwrite(out, np.vstack(rows))


if __name__ == '__main__':
    main()
