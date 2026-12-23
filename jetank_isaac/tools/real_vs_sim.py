import glob, random, sys, os
import cv2, numpy as np
real_dir, sim_dir, out = sys.argv[1], sys.argv[2], sys.argv[3]
random.seed(0)
R = sorted(glob.glob(os.path.join(real_dir, 'xy_*.jpg')))
S = sorted(glob.glob(os.path.join(sim_dir, 'xy_*.jpg')))
def stats(files):
    a = []
    for f in files:
        im = cv2.imread(f)
        hsv = cv2.cvtColor(im, cv2.COLOR_BGR2HSV)
        g = cv2.cvtColor(im, cv2.COLOR_BGR2GRAY)
        lap = cv2.Laplacian(g, cv2.CV_64F).var()
        # 원 바깥(어안 테두리) 밝기, 위쪽 1/4 (배경/하늘), 아래 중앙 (매트)
        top = g[:56].mean(); mid = g[100:200, 60:164].mean()
        dark = (g < 80).mean()
        a.append([*im.reshape(-1, 3).mean(0), hsv[..., 1].mean(), g.mean(), g.std(), lap, top, mid, dark])
    a = np.array(a)
    return a.mean(0), a.std(0)
names = ['B', 'G', 'R', 'sat', 'bright', 'contrast', 'sharp(lapvar)', 'top', 'mat', 'dark_frac']
rm, rs = stats(R); sm, ss = stats(random.sample(S, min(400, len(S))))
for n, a, b, c, d in zip(names, rm, rs, sm, ss):
    print(f'{n:14s} real {a:8.2f} ±{b:6.2f} | sim {c:8.2f} ±{d:6.2f}')
pick_r = random.sample(R, 6); pick_s = random.sample(S, 6)
row = lambda fs: np.hstack([cv2.resize(cv2.imread(f), (224, 224)) for f in fs])
grid = np.vstack([row(pick_r), row(pick_s)])
cv2.putText(grid, 'REAL (JETANK camera)', (5, 18), 0, 0.55, (0, 0, 255), 2)
cv2.putText(grid, 'SIM (Isaac)', (5, 242), 0, 0.55, (0, 0, 255), 2)
cv2.imwrite(out, grid)
