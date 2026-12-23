"""분리형 모델 학습 (사용자 제안 구조).

  side  : 샛길 주행 모델 (resnet18, 출력 2 = 샛길 조향 (x, y)). labels.csv 의 R 열(heads ms 수집 = 샛길)
  block : 충돌 감지 모델 (resnet18, 출력 1 = 직진 경로 앞에 콘이 있나). labels.csv 의 bL 열 (ms = 본선 막힘)
직진 모델은 기존 도로 주행 모델(best_steering_model_xy_sim3.pth)을 그대로 쓴다.

  python train_split.py --target side  --data D1 D2 ... --out models/side.pth
  python train_split.py --target block --data D1 D2 ... --out models/block.pth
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
ap.add_argument('--target', choices=['side', 'main', 'block'], required=True)
ap.add_argument('--data', nargs='+', required=True)
ap.add_argument('--out', required=True)
ap.add_argument('--epochs', type=int, default=15)
ap.add_argument('--batch', type=int, default=32)
ap.add_argument('--init', default='')
ap.add_argument('--block_col', default='bNear', help='block 정답 열: bNear = 갈림 입구 12cm 전부터 막힘 (사용자 기준)')
ap.add_argument('--side_weight', type=float, default=3.0, help='side: 샛길과 본선 조향이 다른 장면(갈림·샛길 안) 가중')
args = ap.parse_args()
random.seed(0); np.random.seed(0); torch.manual_seed(0)
dev = torch.device('cuda' if torch.cuda.is_available() else 'cpu')
SIDE_SEGS = {'S2R', 'S4R', 'S5L'}

rows = []
for d in args.data:
    for r in csv.DictReader(open(os.path.join(d, 'labels.csv'), encoding='utf-8')):
        p = os.path.join(d, r['name'])
        if not os.path.exists(p):
            continue
        if args.target in ('side', 'main'):
            c = 'R' if args.target == 'side' else 'L'  # heads ms 수집: L 열 = 본선(직진), R 열 = 샛길
            lab = [float(r['x' + c]), float(r['y' + c])]
            # side: 갈림·샛길 장면 가중 / main: 샛길 위에서 본선으로 돌아오는 장면(샛길 구간) 가중
            diff = abs(float(r['xR']) - float(r['xL'])) > 0.03 or r['seg'] in SIDE_SEGS
            rows.append((p, lab, args.side_weight if diff else 1.0))
        else:
            if args.block_col not in r or r[args.block_col] in ('', None):
                continue
            rows.append((p, [float(r[args.block_col])], 1.0))
random.shuffle(rows)
print(f'{args.target}: {len(rows)} images, weighted {sum(1 for r in rows if r[2] > 1)}, '
      f'positives {sum(r[1][0] for r in rows) if args.target == "block" else "-"}', flush=True)
imgs = np.stack([cv2.resize(cv2.imread(r[0]), (224, 224)) for r in rows])
lab = np.array([r[1] for r in rows], np.float32)
wts = np.array([r[2] for r in rows], np.float32)
n_test = max(1, len(rows) // 10)
MEAN = torch.tensor([0.485, 0.456, 0.406], device=dev)[:, None, None]
STD = torch.tensor([0.229, 0.224, 0.225], device=dev)[:, None, None]
NOUT = 2 if args.target in ('side', 'main') else 1
if args.target == 'block':
    pos = float(lab.sum()); pw = torch.tensor([(len(lab) - pos) / max(1.0, pos)], device=dev).clamp(max=10)
    print('pos_weight', float(pw), flush=True)


def batch(idx, train):
    x = torch.from_numpy(imgs[idx]).to(dev).permute(0, 3, 1, 2).float() / 255.0
    y = torch.from_numpy(lab[idx]).to(dev).clone()
    w = torch.from_numpy(wts[idx]).to(dev)
    if train:
        n = x.shape[0]
        x = x * (0.7 + 0.6 * torch.rand(n, 1, 1, 1, device=dev))
        m = x.mean(dim=(1, 2, 3), keepdim=True)
        x = (x - m) * (0.7 + 0.6 * torch.rand(n, 1, 1, 1, device=dev)) + m
        x = x * (0.9 + 0.2 * torch.rand(n, 3, 1, 1, device=dev))
        x = x + 0.02 * torch.randn_like(x)
        fl = torch.rand(n, device=dev) < 0.5
        x[fl] = x[fl].flip(-1)
        if NOUT == 2:
            y[fl, 0] = -y[fl, 0]
        x = x.clamp(0, 1)
    return (x - MEAN) / STD, y, w


def loss_fn(o, y, w):
    if NOUT == 2:
        return ((o - y) ** 2).mean(1).mul(w).sum() / w.sum()
    return F.binary_cross_entropy_with_logits(o[:, 0], y[:, 0], pos_weight=pw)


model = torchvision.models.resnet18(weights='DEFAULT')
model.fc = torch.nn.Linear(512, NOUT)
if args.init:
    sd = torch.load(args.init, map_location='cpu', weights_only=True)
    if sd['fc.weight'].shape[0] != NOUT:
        sd = {k: v for k, v in sd.items() if not k.startswith('fc.')}
    model.load_state_dict(sd, strict=False)
model = model.to(dev)
lr = 3e-4 if args.init else 1e-3
opt = torch.optim.Adam(model.parameters(), lr=lr)
steps = args.epochs * ((len(rows) - n_test + args.batch - 1) // args.batch)
sched = torch.optim.lr_scheduler.OneCycleLR(opt, max_lr=lr, total_steps=steps, pct_start=0.15)
tr, te = np.arange(n_test, len(rows)), np.arange(n_test)
best, stale, t0 = 1e9, 0, time.time()
for ep in range(args.epochs):
    model.train(); np.random.shuffle(tr)
    for k in range(0, len(tr), args.batch):
        x, y, w = batch(tr[k:k + args.batch], True)
        loss = loss_fn(model(x), y, w)
        opt.zero_grad(); loss.backward(); opt.step(); sched.step()
    model.eval(); tot, n, extra = 0.0, 0, [0, 0, 0, 0]
    with torch.no_grad():
        for k in range(0, len(te), 64):
            x, y, w = batch(te[k:k + 64], False)
            o = model(x)
            tot += float(loss_fn(o, y, w)) * len(x); n += len(x)
            if NOUT == 1:
                p = (o[:, 0] > 0).float(); t = y[:, 0]
                extra[0] += int(((p == 1) & (t == 1)).sum()); extra[1] += int(((p == 1) & (t == 0)).sum())
                extra[2] += int(((p == 0) & (t == 1)).sum()); extra[3] += int(((p == 0) & (t == 0)).sum())
    score = tot / n
    stale = 0 if score < best * 0.97 else stale + 1
    if score < best:
        best = score; torch.save(model.state_dict(), args.out)
    info = f' TP {extra[0]} FP {extra[1]} FN {extra[2]} TN {extra[3]}' if NOUT == 1 else ''
    print(f'epoch {ep + 1}/{args.epochs} test {score:.5f}{info} ({time.time() - t0:.0f}s)', flush=True)
    if ep >= max(6, args.epochs // 2) and stale >= 4:
        print('early stop', flush=True); break
print('saved', args.out, flush=True)
