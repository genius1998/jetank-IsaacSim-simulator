"""시뮬 전문가 데이터로 도로 주행 모델 학습 (teleop_train.py 와 같은 모델·라벨 규약, 더 빠른 설정).

  python train_road_sim.py --data DIR [DIR ...] --out models/best_steering_model_xy_sim.pth --epochs 25

- resnet18(ImageNet 사전학습) fc=Linear(512,2), MSE, 입력은 실물 노트북과 같게 BGR 그대로 ToTensor+Normalize
  (실물 학습 코드가 PIL RGB 로 읽지만 Camera 값은 BGR 이라, 추론 코드(RoadFollower)는 BGR 을 그대로 넣는다.
   여기서는 추론과 똑같이 cv2 로 읽은 BGR 배열을 그대로 쓴다.)
- 증강: 밝기/대비/색 흔들기, 좌우 반전(x 부호 반전), 약한 가우시안 노이즈.
- batch 32, Adam 1e-3 → cosine, 검증 10% 에서 최저 loss 저장.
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
import torchvision

ap = argparse.ArgumentParser()
ap.add_argument('--data', nargs='+', required=True)
ap.add_argument('--out', required=True)
ap.add_argument('--epochs', type=int, default=25)
ap.add_argument('--batch', type=int, default=32)
ap.add_argument('--seed', type=int, default=0)
ap.add_argument('--limit', type=int, default=0, help='임의로 고른 N 장만 사용 (데이터 양 실험)')
ap.add_argument('--init', default='', help='이어서 학습할 .pth')
args = ap.parse_args()
random.seed(args.seed); np.random.seed(args.seed); torch.manual_seed(args.seed)
dev = torch.device('cuda' if torch.cuda.is_available() else 'cpu')

files = sorted(f for d in args.data for f in glob.glob(os.path.join(d, 'xy_*.jpg')))
random.shuffle(files)
if args.limit:
    files = files[:args.limit]
print(f'{len(files)} images, device {dev}', flush=True)
imgs = np.stack([cv2.resize(cv2.imread(f), (224, 224)) for f in files])  # BGR uint8
lab = np.array([[(int(os.path.basename(f)[3:6]) - 50) / 50.0, (int(os.path.basename(f)[7:10]) - 50) / 50.0] for f in files], np.float32)
n_test = max(1, len(files) // 10)
MEAN = torch.tensor([0.485, 0.456, 0.406], device=dev)[:, None, None]
STD = torch.tensor([0.229, 0.224, 0.225], device=dev)[:, None, None]


def batch(idx, train):
    x = torch.from_numpy(imgs[idx]).to(dev).permute(0, 3, 1, 2).float() / 255.0
    y = torch.from_numpy(lab[idx]).to(dev).clone()
    if train:
        b = x.shape[0]
        x = x * (0.7 + 0.6 * torch.rand(b, 1, 1, 1, device=dev))                       # 밝기
        m = x.mean(dim=(1, 2, 3), keepdim=True)
        x = (x - m) * (0.7 + 0.6 * torch.rand(b, 1, 1, 1, device=dev)) + m              # 대비
        x = x * (0.9 + 0.2 * torch.rand(b, 3, 1, 1, device=dev))                       # 색
        x = x + 0.02 * torch.randn_like(x)                                             # 노이즈
        flip = torch.rand(b, device=dev) < 0.5
        x[flip] = x[flip].flip(-1)
        y[flip, 0] = -y[flip, 0]
        x = x.clamp(0, 1)
    return (x - MEAN) / STD, y


model = torchvision.models.resnet18(weights='DEFAULT')
model.fc = torch.nn.Linear(512, 2)
if args.init:  # 이전 모델에서 이어서 학습 (DAgger 데이터 추가 등)
    model.load_state_dict(torch.load(args.init, map_location='cpu', weights_only=True))
model = model.to(dev)
lr = 3e-4 if args.init else 1e-3
opt = torch.optim.Adam(model.parameters(), lr=lr)
steps = args.epochs * ((len(files) - n_test + args.batch - 1) // args.batch)
sched = torch.optim.lr_scheduler.OneCycleLR(opt, max_lr=lr, total_steps=steps, pct_start=0.15)
tr_idx, te_idx = np.arange(n_test, len(files)), np.arange(n_test)
best = 1e9
t0 = time.time()
for ep in range(args.epochs):
    model.train()
    np.random.shuffle(tr_idx)
    tl = 0.0
    for k in range(0, len(tr_idx), args.batch):
        x, y = batch(tr_idx[k:k + args.batch], True)
        loss = F.mse_loss(model(x), y)
        opt.zero_grad(); loss.backward(); opt.step(); sched.step()
        tl += float(loss) * len(x)
    model.eval()
    te = 0.0
    with torch.no_grad():
        for k in range(0, len(te_idx), 64):
            x, y = batch(te_idx[k:k + 64], False)
            te += float(F.mse_loss(model(x), y, reduction='sum')) / 2
    tl /= len(tr_idx); te /= len(te_idx)
    if te < best * 0.97:
        stale = 0
    else:
        stale = locals().get('stale', 0) + 1
    if te < best:
        best = te
        torch.save(model.state_dict(), args.out)
    print(f'epoch {ep + 1}/{args.epochs} train {tl:.5f} test {te:.5f} best {best:.5f} ({time.time() - t0:.0f}s)', flush=True)
    if ep >= max(8, args.epochs // 2) and stale >= 4:  # 4번 연속 의미 있게 안 좋아지면 조기 종료 (1차 학습은 12회쯤부터 정체)
        print('early stop', flush=True)
        break
print('saved', args.out, flush=True)
