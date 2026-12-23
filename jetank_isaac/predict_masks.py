"""학습된 선 검출 모델로 기존 데이터(카메라 자세가 없어 정답 마스크를 못 만든 것)에 마스크를 붙인다.
  python predict_masks.py --seg lineseg.pth DIR [DIR ...]   -> 각 xy_*.jpg 옆에 _m.png (이미 있으면 건너뜀)
기존 기본 조명 데이터는 흰 매트 위 검은 선이라 검출이 아주 정확하므로, 조향 모델 학습 데이터로 쓸 수 있다.
"""
import argparse
import glob
import os

import cv2
import numpy as np
import torch

from sim_linemask import LineSegNet, to_input

ap = argparse.ArgumentParser()
ap.add_argument('--seg', required=True)
ap.add_argument('dirs', nargs='+')
a = ap.parse_args()
dev = torch.device('cuda' if torch.cuda.is_available() else 'cpu')
net = LineSegNet(pretrained=False).to(dev).eval()
net.load_state_dict(torch.load(a.seg, map_location='cpu', weights_only=True))
n = 0
for d in a.dirs:
    fs = [f for f in glob.glob(os.path.join(d, 'xy_*.jpg')) if not os.path.exists(f[:-4] + '_m.png')]
    for i in range(0, len(fs), 64):
        chunk = fs[i:i + 64]
        x = np.stack([cv2.resize(cv2.imread(f), (224, 224)) for f in chunk])
        with torch.no_grad():
            p = torch.sigmoid(net(to_input(x, dev)))[:, 0].cpu().numpy()
        for f, m in zip(chunk, p):
            cv2.imwrite(f[:-4] + '_m.png', ((m > 0.5) * 255).astype(np.uint8))
            n += 1
print('predicted masks', n)
