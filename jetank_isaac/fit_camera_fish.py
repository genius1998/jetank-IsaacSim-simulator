"""fit_camera.py 와 같지만, 원본 핀홀 대신 이미 모은 160도 어안 시뮬 이미지에서 다시 만든다
(GPU 를 더 쓰지 않고 화각·기울기 후보를 비교). 160도 안쪽의 화각은 잘라내기와 같아서 정확하다.

python fit_camera_fish.py <시뮬 xy_*.jpg 폴더> <실물 폴더> <출력.jpg> [F 목록] [dt 목록]
"""
import glob, math, os, sys
import cv2
import numpy as np


def ray_grid(fov_deg, out=224):
    half = math.radians(fov_deg) / 2
    f = (math.hypot(4, 3) / 2) / half
    u = (np.arange(out) + 0.5) / out * 4 - 2
    v = (np.arange(out) + 0.5) / out * 3 - 1.5
    u, v = np.meshgrid(u, v)
    th = np.hypot(u, v) / f
    ph = np.arctan2(v, u)
    return np.sin(th) * np.cos(ph), np.sin(th) * np.sin(ph), np.cos(th)


def build_refish(fov_deg, dtilt_deg, src_fov=160.0, out=224):
    x, y, z = ray_grid(fov_deg, out)
    a = math.radians(dtilt_deg)
    y2 = y * math.cos(a) + z * math.sin(a)
    z2 = -y * math.sin(a) + z * math.cos(a)
    th = np.arccos(np.clip(z2, -1, 1))
    ph = np.arctan2(y2, x)
    f = (math.hypot(4, 3) / 2) / (math.radians(src_fov) / 2)
    r = f * th
    mx = ((r * np.cos(ph) + 2) / 4 * out - 0.5).astype(np.float32)
    my = ((r * np.sin(ph) + 1.5) / 3 * out - 0.5).astype(np.float32)
    return mx, my


def straight(files, tol=6):
    return [f for f in files if abs(int(os.path.basename(f)[3:6]) - 50) < tol]


def main():
    sim_dir, real_dir, out = sys.argv[1:4]
    Fs = [float(s) for s in (sys.argv[4] if len(sys.argv) > 4 else '110,130,160').split(',')]
    dts = [float(s) for s in (sys.argv[5] if len(sys.argv) > 5 else '0,10').split(',')]
    sims = straight(sorted(glob.glob(os.path.join(sim_dir, 'xy_*.jpg'))))
    sims = [sims[i] for i in np.linspace(0, len(sims) - 1, 4).astype(int)]
    reals = straight(sorted(glob.glob(os.path.join(real_dir, 'xy_*.jpg'))))[:4]
    rows = [np.hstack([cv2.resize(cv2.imread(r), (224, 224)) for r in reals])]
    cv2.putText(rows[0], 'REAL', (5, 20), 0, 0.6, (0, 0, 255), 2)
    for F in Fs:
        for dt in dts:
            mp = build_refish(F, dt)
            row = np.hstack([cv2.remap(cv2.imread(p), mp[0], mp[1], cv2.INTER_LINEAR) for p in sims])
            cv2.putText(row, f'F{F:.0f} dt{dt:+.0f}', (5, 20), 0, 0.6, (0, 0, 255), 2)
            rows.append(row)
    cv2.imwrite(out, np.vstack(rows))


if __name__ == '__main__':
    main()
