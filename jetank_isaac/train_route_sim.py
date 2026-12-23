"""갈림길 + 트래픽콘 회피 모델 학습.

  python train_route_sim.py --data DIR [DIR ...] --out models/route.pth --epochs 20 [--init old.pth]

데이터: DIR/labels.csv (name, xL, yL, xR, yR, bL, bR, ...) + DIR/<name>.jpg (224x224 BGR 어안)
모델: resnet18(ImageNet) fc=Linear(512, 6) → [xL, yL, xR, yR, blockL_logit, blockR_logit]
손실: MSE(조향 4개) + 0.05 * BCE(막힘 2개)  (조향 MSE 가 ~1e-3 수준이라 BCE 가중치를 낮춤)
증강: 밝기/대비/색/노이즈 + 좌우 반전 (반전하면 왼쪽 가지 ↔ 오른쪽 가지: L/R 라벨을 맞바꾸고 x 부호 반전)
"""
import argparse
import csv
import os
import random
import time

import cv2
import numpy as np
import torch
import torch.nn.functional as F
import torchvision

ap = argparse.ArgumentParser()
ap.add_argument('--data', nargs='+', required=True)
ap.add_argument('--out', required=True)
ap.add_argument('--epochs', type=int, default=20)
ap.add_argument('--batch', type=int, default=32)
ap.add_argument('--init', default='')
ap.add_argument('--bce_w', type=float, default=0.05)
ap.add_argument('--seed', type=int, default=0)
ap.add_argument('--limit', type=int, default=0)
ap.add_argument('--pos_weight', type=float, default=1.0)
ap.add_argument('--heads', choices=['lr', 'ms'], default='lr')
ap.add_argument('--cone', type=int, default=0, help='1 = 콘 위치(보임, u, v) 출력 3개 추가 (총 9)')
args = ap.parse_args()
random.seed(args.seed); np.random.seed(args.seed); torch.manual_seed(args.seed)
dev = torch.device('cuda' if torch.cuda.is_available() else 'cpu')

rows = []
for d in args.data:
    with open(os.path.join(d, 'labels.csv'), encoding='utf-8') as f:
        for r in csv.DictReader(f):
            p = os.path.join(d, r['name'])
            if os.path.exists(p):
                cone = [float(r['cvis']), float(r['cu']), float(r['cv'])] if 'cvis' in r and r['cvis'] != '' else [0.0, 0.0, 0.0]
                rows.append((p, [float(r[k]) for k in ('xL', 'yL', 'xR', 'yR')], [float(r['bL']), float(r['bR'])], cone))
random.shuffle(rows)
if args.limit:
    rows = rows[:args.limit]
print(f'{len(rows)} images, blocked L {sum(r[2][0] for r in rows):.0f} R {sum(r[2][1] for r in rows):.0f}, device {dev}', flush=True)
imgs = np.stack([cv2.resize(cv2.imread(r[0]), (224, 224)) for r in rows])
xy = np.array([r[1] for r in rows], np.float32)
blk = np.array([r[2] for r in rows], np.float32)
cone = np.array([r[3] for r in rows], np.float32)
NOUT = 9 if args.cone else 6
print(f'cone visible in {int(cone[:, 0].sum())} images', flush=True)
n_test = max(1, len(rows) // 10)
MEAN = torch.tensor([0.485, 0.456, 0.406], device=dev)[:, None, None]
STD = torch.tensor([0.229, 0.224, 0.225], device=dev)[:, None, None]


def batch(idx, train):
    x = torch.from_numpy(imgs[idx]).to(dev).permute(0, 3, 1, 2).float() / 255.0
    y = torch.from_numpy(xy[idx]).to(dev).clone()
    b = torch.from_numpy(blk[idx]).to(dev).clone()
    c = torch.from_numpy(cone[idx]).to(dev).clone()
    if train:
        n = x.shape[0]
        x = x * (0.7 + 0.6 * torch.rand(n, 1, 1, 1, device=dev))
        m = x.mean(dim=(1, 2, 3), keepdim=True)
        x = (x - m) * (0.7 + 0.6 * torch.rand(n, 1, 1, 1, device=dev)) + m
        x = x * (0.9 + 0.2 * torch.rand(n, 3, 1, 1, device=dev))
        x = x + 0.02 * torch.randn_like(x)
        fl = torch.rand(n, device=dev) < 0.5
        x[fl] = x[fl].flip(-1)
        yf = y[fl]
        if args.heads == 'ms':  # 본선/샛길은 거울상에서도 그대로 (x 만 반전)
            y[fl] = torch.stack([-yf[:, 0], yf[:, 1], -yf[:, 2], yf[:, 3]], 1)
        else:
            y[fl] = torch.stack([-yf[:, 2], yf[:, 3], -yf[:, 0], yf[:, 1]], 1)  # L↔R 교환 + x 반전
            b[fl] = b[fl].flip(-1)
        c[fl, 1] = -c[fl, 1]
        x = x.clamp(0, 1)
    return (x - MEAN) / STD, y, b, c


def loss_fn(o, y, b, c, reduction='mean'):
    l = F.mse_loss(o[:, :4], y, reduction=reduction)
    l = l + args.bce_w * F.binary_cross_entropy_with_logits(o[:, 4:6], b, reduction=reduction,
                                                            pos_weight=torch.full((2,), args.pos_weight, device=dev))
    if NOUT == 9:  # 콘 보임 + 화면 좌표 (보일 때만)
        l = l + 0.2 * F.binary_cross_entropy_with_logits(o[:, 6], c[:, 0], reduction=reduction)
        m = c[:, 0:1]
        l = l + ((o[:, 7:9] - c[:, 1:3]) ** 2 * m).sum() / max(1.0, float(m.sum())) / 2
    return l


model = torchvision.models.resnet18(weights='DEFAULT')
model.fc = torch.nn.Linear(512, NOUT)
if args.init:
    sd = torch.load(args.init, map_location='cpu', weights_only=True)
    if sd['fc.weight'].shape[0] != NOUT:  # 6 출력 모델에서 9 출력으로: 몸통만 가져옴
        sd = {k: v for k, v in sd.items() if not k.startswith('fc.')}
    model.load_state_dict(sd, strict=False)
model = model.to(dev)
lr = 3e-4 if args.init else 1e-3
opt = torch.optim.Adam(model.parameters(), lr=lr)
steps = args.epochs * ((len(rows) - n_test + args.batch - 1) // args.batch)
sched = torch.optim.lr_scheduler.OneCycleLR(opt, max_lr=lr, total_steps=steps, pct_start=0.15)
tr_idx, te_idx = np.arange(n_test, len(rows)), np.arange(n_test)
best, stale = 1e9, 0
t0 = time.time()
for ep in range(args.epochs):
    model.train()
    np.random.shuffle(tr_idx)
    for k in range(0, len(tr_idx), args.batch):
        x, y, b, c = batch(tr_idx[k:k + args.batch], True)
        loss = loss_fn(model(x), y, b, c)
        opt.zero_grad(); loss.backward(); opt.step(); sched.step()
    model.eval()
    se, ce, acc, n, tot, cvacc, cuverr, ncv = 0.0, 0.0, 0.0, 0, 0.0, 0.0, 0.0, 0
    with torch.no_grad():
        for k in range(0, len(te_idx), 64):
            x, y, b, c = batch(te_idx[k:k + 64], False)
            o = model(x)
            tot += float(loss_fn(o, y, b, c)) * len(x)
            se += float(F.mse_loss(o[:, :4], y, reduction='sum')) / 4
            ce += float(F.binary_cross_entropy_with_logits(o[:, 4:6], b, reduction='sum')) / 2
            acc += float(((o[:, 4:6] > 0).float() == b).float().sum()) / 2
            if NOUT == 9:
                cvacc += float(((o[:, 6] > 0).float() == c[:, 0]).float().sum())
                m = c[:, 0] > 0.5
                cuverr += float((o[m, 7:9] - c[m, 1:3]).abs().sum()) / 2
                ncv += int(m.sum())
            n += len(x)
    se, ce, acc = se / n, ce / n, acc / n
    score = tot / n
    if NOUT == 9:
        print(f'   cone visible acc {cvacc / n:.3f}, cone uv mean abs err {cuverr / max(1, ncv):.3f}', flush=True)
    stale = 0 if score < best * 0.97 else stale + 1
    if score < best:
        best = score
        torch.save(model.state_dict(), args.out)
    print(f'epoch {ep + 1}/{args.epochs} steer_mse {se:.5f} block_bce {ce:.4f} block_acc {acc:.3f} ({time.time() - t0:.0f}s)', flush=True)
    if ep >= max(6, args.epochs // 2) and stale >= 4:
        print('early stop', flush=True)
        break
print('saved', args.out, flush=True)
