"""선 검출 / 마스크 조향 모델 학습 (sim_linemask.py).

  python train_linemask.py --target seg   --data D1 D2 ... --out models/lineseg.pth
  python train_linemask.py --target steer --data D1 D2 ... --out models/masksteer.pth [--seg models/lineseg.pth]

데이터: road 수집(--save_mask 1) 결과. xy_XXX_YYY_uuid.jpg (조향점 라벨) + 같은 이름 _m.png (정답 선 마스크 112x112).
seg  : 조명·색·그림자를 크게 흔든 영상 -> 정답 마스크 (BCE + Dice). 조명에 강해지는 핵심은 여기.
steer: 마스크 -> 조향점. 정답 마스크를 일부러 망가뜨리거나(굵기·구멍·잡티), --seg 를 주면 실제 검출 결과도 섞어서 학습.
"""
import argparse
import glob
import os
import random
import time

import cv2
import numpy as np
import torch
import torch.nn.functional as F

from sim_linemask import MASK, LineSegNet, MaskSteerNet, to_input

ap = argparse.ArgumentParser()
ap.add_argument('--target', choices=['seg', 'steer', 'angle'], required=True)
ap.add_argument('--approx_y', type=float, default=-9, help='angle: 각도 기록 없는 데이터 중 y<=값 인 장면은 x,y 에서 각도 역산해 사용 (-9 = 안 씀)')
ap.add_argument('--turn_weight', type=float, default=4.0, help='angle: 크게 꺾는 장면 가중 (1 + w*|angle|)')
ap.add_argument('--data', nargs='+', required=True)
ap.add_argument('--out', required=True)
ap.add_argument('--epochs', type=int, default=12)
ap.add_argument('--batch', type=int, default=32)
ap.add_argument('--seg', default='', help='steer: 검출 모델 출력도 학습 입력으로 섞음 (실제 주행과 같은 입력)')
ap.add_argument('--init', default='')
ap.add_argument('--max_y', type=float, default=1.0, help='라벨 y 가 이보다 큰 장면 제외 (옛 데이터의 y>0.5 는 조향 방향이 뒤집힌 라벨)')
args = ap.parse_args()
random.seed(0); np.random.seed(0); torch.manual_seed(0)
dev = torch.device('cuda' if torch.cuda.is_available() else 'cpu')

files = [f for d in args.data for f in glob.glob(os.path.join(d, 'xy_*.jpg')) if os.path.exists(f[:-4] + '_m.png')]
files = [f for f in files if (int(os.path.basename(f)[7:10]) - 50) / 50.0 <= args.max_y]
ANG = {}
if args.target == 'angle':  # angles.csv (반올림 없는 조향 각도) 가 있는 데이터만
    for d in args.data:
        p_ = os.path.join(d, 'angles.csv')
        if os.path.exists(p_):
            for line in open(p_, encoding='utf-8'):
                n_, a_ = line.strip().split(',')[:2]
                ANG[os.path.join(d, n_)] = float(a_)
    if args.approx_y > -1:  # 각도 기록이 없는 옛 데이터: 목표점이 위쪽(y 작음)이라 반올림 오차가 작은 장면만 x, y 에서 각도 역산
        import math
        for f in files:
            if f not in ANG:
                b = os.path.basename(f)
                x_, y_ = (int(b[3:6]) - 50) / 50.0, (int(b[7:10]) - 50) / 50.0
                if y_ <= args.approx_y:
                    ANG[f] = math.atan2(x_, (0.5 - y_) / 2.0)
    files = [f for f in files if f in ANG]
random.shuffle(files)
print(f'{args.target}: {len(files)} images', flush=True)
imgs = np.stack([cv2.resize(cv2.imread(f), (224, 224)) for f in files])
masks = np.stack([cv2.imread(f[:-4] + '_m.png', 0) for f in files]).astype(np.float32)[:, None] / 255.0
if args.target == 'angle':
    lab = np.array([[ANG[f]] for f in files], np.float32)
else:
    lab = np.array([[(int(os.path.basename(f)[3:6]) - 50) / 50.0, (int(os.path.basename(f)[7:10]) - 50) / 50.0] for f in files], np.float32)
n_test = max(1, len(files) // 10)
tr_idx, te_idx = np.arange(n_test, len(files)), np.arange(n_test)


def light_aug(x):
    """x: (B,3,H,W) 0..1 BGR. 어두움~밝음, 감마, 색온도, 대비, 그림자 띠, 흐림, 노이즈."""
    b = x.shape[0]
    x = x ** torch.exp(torch.empty(b, 1, 1, 1, device=dev).uniform_(-0.7, 0.7))            # 감마 0.5~2
    x = x * torch.exp(torch.empty(b, 1, 1, 1, device=dev).uniform_(np.log(0.2), np.log(1.6)))  # 밝기 0.2~1.6
    x = x * torch.empty(b, 3, 1, 1, device=dev).uniform_(0.6, 1.4)                         # 색 틀어짐
    m = x.mean(dim=(1, 2, 3), keepdim=True)
    x = (x - m) * torch.empty(b, 1, 1, 1, device=dev).uniform_(0.5, 1.5) + m               # 대비
    # 그림자: 임의 방향의 반평면/띠를 0.3~0.8 배로 어둡게 (절반 확률)
    H, W = x.shape[-2:]
    yy, xx = torch.meshgrid(torch.linspace(-1, 1, H, device=dev), torch.linspace(-1, 1, W, device=dev), indexing='ij')
    th = torch.rand(b, device=dev) * 2 * np.pi
    off = torch.empty(b, device=dev).uniform_(-0.8, 0.8)
    wid = torch.empty(b, device=dev).uniform_(0.15, 2.0)
    s = xx[None] * torch.cos(th)[:, None, None] + yy[None] * torch.sin(th)[:, None, None] - off[:, None, None]
    band = ((s > 0) & (s < wid[:, None, None])).float()
    k = torch.empty(b, 1, 1, device=dev).uniform_(0.3, 0.8)
    use = (torch.rand(b, 1, 1, device=dev) < 0.5).float()
    x = x * (1 - use * band * (1 - k))[:, None]
    if random.random() < 0.3:
        x = F.avg_pool2d(x, 3, 1, 1)
    x = x + torch.randn_like(x) * torch.empty(b, 1, 1, 1, device=dev).uniform_(0, 0.05)
    return x.clamp(0, 1)


def mask_aug(m):
    """정답 마스크 망가뜨리기: 굵기 변화, 구멍, 잡티, 흐림 (검출 오차 흉내)."""
    b = m.shape[0]
    r = random.random()
    if r < 0.25:
        m = F.max_pool2d(m, 3, 1, 1)                         # 굵게
    elif r < 0.5:
        m = -F.max_pool2d(-m, 3, 1, 1)                       # 가늘게
    holes = (F.interpolate(torch.rand(b, 1, 14, 14, device=dev), size=m.shape[-2:]) < 0.1).float()
    m = m * (1 - holes * (torch.rand(b, 1, 1, 1, device=dev) < 0.5).float())
    spk = (F.interpolate(torch.rand(b, 1, 28, 28, device=dev), size=m.shape[-2:]) < 0.02).float()
    m = torch.maximum(m, spk * (torch.rand(b, 1, 1, 1, device=dev) < 0.5).float())
    m = F.avg_pool2d(m, 3, 1, 1) * 0.5 + m * 0.5
    return m.clamp(0, 1)


def get(idx, train):
    x = torch.from_numpy(imgs[idx]).to(dev).permute(0, 3, 1, 2).float() / 255.0
    m = torch.from_numpy(masks[idx]).to(dev)
    y = torch.from_numpy(lab[idx]).to(dev).clone()
    if train:
        flip = torch.rand(len(idx), device=dev) < 0.5
        x[flip], m[flip] = x[flip].flip(-1), m[flip].flip(-1)
        y[flip, 0] = -y[flip, 0]
    return x, m, y


MEAN = torch.tensor([0.485, 0.456, 0.406], device=dev)[:, None, None]
STD = torch.tensor([0.229, 0.224, 0.225], device=dev)[:, None, None]
seg_fixed = None
if args.target == 'seg':
    model = LineSegNet().to(dev)
else:
    model = MaskSteerNet(1 if args.target == 'angle' else 2).to(dev)
    if args.seg:
        seg_fixed = LineSegNet(pretrained=False).to(dev).eval()
        seg_fixed.load_state_dict(torch.load(args.seg, map_location='cpu', weights_only=True))
if args.init:
    model.load_state_dict(torch.load(args.init, map_location='cpu', weights_only=True))
lr = 3e-4 if args.init else 1e-3
opt = torch.optim.Adam(model.parameters(), lr=lr)
steps = args.epochs * ((len(tr_idx) + args.batch - 1) // args.batch)
sched = torch.optim.lr_scheduler.OneCycleLR(opt, max_lr=lr, total_steps=steps, pct_start=0.15)


scaler = torch.amp.GradScaler('cuda', enabled=dev.type == 'cuda')


def seg_loss(logit, m):
    bce = F.binary_cross_entropy_with_logits(logit, m, pos_weight=torch.tensor(4.0, device=dev))
    p = torch.sigmoid(logit)
    dice = 1 - (2 * (p * m).sum((1, 2, 3)) + 1) / (p.sum((1, 2, 3)) + m.sum((1, 2, 3)) + 1)
    return bce + dice.mean()


def evaluate():
    model.eval(); tot = 0.0; inter = uni = 0.0
    with torch.no_grad():
        for i in range(0, len(te_idx), 64):
            x, m, y = get(te_idx[i:i + 64], False)
            if args.target == 'seg':
                lo = model((light_aug(x) - MEAN) / STD)   # 검증도 조명을 흔든 영상으로 (조명 강건성 확인)
                tot += seg_loss(lo, m).item() * len(x)
                p = (torch.sigmoid(lo) > 0.5).float()
                inter += (p * m).sum().item(); uni += ((p + m) > 0).float().sum().item()
            else:
                tot += F.mse_loss(model(m), y).item() * len(x)  # angle 도 같은 MSE (가중 없이) 로 비교
    model.train()
    return tot / len(te_idx), (inter / max(uni, 1) if args.target == 'seg' else None)


best, t0 = 1e9, time.time()
for ep in range(args.epochs):
    perm = np.random.permutation(tr_idx)
    for i in range(0, len(perm), args.batch):
        x, m, y = get(perm[i:i + args.batch], True)
        if args.target == 'seg':
            with torch.autocast('cuda', dtype=torch.float16, enabled=dev.type == 'cuda'):  # 혼합 정밀도: 노트북 GPU 에서 약 2배 빠름
                lo = model((light_aug(x) - MEAN) / STD)
            loss = seg_loss(lo.float(), m)
        else:
            inp = mask_aug(m)
            if seg_fixed is not None and random.random() < 0.5:
                with torch.no_grad():
                    inp = torch.sigmoid(seg_fixed((light_aug(x) - MEAN) / STD))
            if args.target == 'angle':  # 크게 꺾어야 하는 장면에서 틀리면 벌점을 더
                wt = 1.0 + args.turn_weight * y.abs()
                loss = (wt * (model(inp) - y) ** 2).mean()
            else:
                loss = F.mse_loss(model(inp), y)
        opt.zero_grad(); scaler.scale(loss).backward(); scaler.step(opt); scaler.update(); sched.step()
    te, iou = evaluate()
    msg = f'epoch {ep + 1}/{args.epochs} test {te:.5f}' + (f' IoU {iou:.3f}' if iou is not None else '') + f' ({time.time() - t0:.0f}s)'
    if te < best:
        best = te
        torch.save(model.state_dict(), args.out)
        msg += ' saved'
    print(msg, flush=True)
print('best', best, flush=True)
