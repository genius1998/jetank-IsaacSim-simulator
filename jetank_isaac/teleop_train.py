"""JETANK 학습 (실물 노트북 train_model 과 같은 방식). 웹 UI 가 별도 프로세스로 실행한다.

road      : datasets/dataset_xy_test/xy_XXX_YYY_uuid.jpg  -> resnet18(pretrained) fc=Linear(512,2), MSE,
            Adam, batch 8, test 10%, ColorJitter + 좌우반전(x 부호 반전), 최저 test loss 를 best_steering_model_xy.pth 로 저장
collision : datasets/dataset/{blocked,free}  -> alexnet(pretrained) classifier[6]=Linear(4096,2),
            SGD lr 0.001 momentum 0.9, batch 8, test 50장, 최고 정확도를 best_model.pth 로 저장
진행 상황은 --status 파일(JSON)에 기록, --stop 파일이 생기면 멈춘다.
  python teleop_train.py --kind road --data <datasets> --out <models> --epochs 70 --status s.json --stop stop.flag
"""
import argparse
import glob
import json
import os
import random
import time

import torch
import torch.nn.functional as F
import torchvision
import torchvision.transforms as T
from PIL import Image

ap = argparse.ArgumentParser()
ap.add_argument('--kind', choices=['road', 'collision'], required=True)
ap.add_argument('--data', required=True)
ap.add_argument('--out', required=True)
ap.add_argument('--epochs', type=int, default=0)
ap.add_argument('--status', required=True)
ap.add_argument('--stop', required=True)
args = ap.parse_args()

dev = torch.device('cuda' if torch.cuda.is_available() else 'cpu')
st = {'state': 'starting', 'kind': args.kind, 'epoch': 0, 'epochs': 0, 'device': str(dev),
      'history': [], 'started': time.time(), 'msg': ''}


def save_status(**kw):
    st.update(kw)
    tmp = args.status + '.tmp'
    with open(tmp, 'w', encoding='utf-8') as f:
        json.dump(st, f, ensure_ascii=False)
    os.replace(tmp, args.status)


def stopped():
    return os.path.exists(args.stop)


MEAN, STD = [0.485, 0.456, 0.406], [0.229, 0.224, 0.225]


class XYDataset(torch.utils.data.Dataset):
    """실물 노트북의 XYDataset 과 같음: 파일명에서 x=(XXX-50)/50, y=(YYY-50)/50."""

    def __init__(self, files, random_hflips=False):
        self.files, self.random_hflips = files, random_hflips
        self.color_jitter = T.ColorJitter(0.3, 0.3, 0.3, 0.3)

    def __len__(self):
        return len(self.files)

    def __getitem__(self, i):
        p = self.files[i]
        b = os.path.basename(p)
        x = (float(int(b[3:6])) - 50.0) / 50.0
        y = (float(int(b[7:10])) - 50.0) / 50.0
        img = Image.open(p).convert('RGB')
        if self.random_hflips and random.random() > 0.5:
            img = img.transpose(Image.FLIP_LEFT_RIGHT)
            x = -x
        img = self.color_jitter(img)
        img = T.functional.resize(img, (224, 224))
        t = T.functional.to_tensor(img)
        t = T.functional.normalize(t, MEAN, STD)
        return t, torch.tensor([x, y]).float()


def pretrained(fn):
    try:
        return fn(weights='DEFAULT')
    except TypeError:  # 옛 torchvision
        return fn(pretrained=True)


def train_road():
    files = sorted(glob.glob(os.path.join(args.data, 'dataset_xy_test', 'xy_*.jpg')))
    if len(files) < 10:
        raise RuntimeError(f'도로 이미지가 {len(files)}장뿐입니다 (최소 10장)')
    random.shuffle(files)
    n_test = max(1, int(0.1 * len(files)))
    train_ds = XYDataset(files[n_test:], random_hflips=True)
    test_ds = XYDataset(files[:n_test], random_hflips=False)
    tl = torch.utils.data.DataLoader(train_ds, batch_size=8, shuffle=True, num_workers=0)
    vl = torch.utils.data.DataLoader(test_ds, batch_size=8, shuffle=False, num_workers=0)
    save_status(state='loading model', msg='resnet18 사전학습 가중치 준비 중 (처음 한 번 다운로드)')
    model = pretrained(torchvision.models.resnet18)
    model.fc = torch.nn.Linear(512, 2)
    model = model.to(dev)
    opt = torch.optim.Adam(model.parameters())
    epochs = args.epochs or 70
    best = 1e9
    out = os.path.join(args.out, 'best_steering_model_xy.pth')
    for ep in range(epochs):
        model.train()
        tr = 0.0
        for k, (im, lab) in enumerate(tl):
            if stopped():
                return save_status(state='stopped', msg='중지됨')
            im, lab = im.to(dev), lab.to(dev)
            opt.zero_grad()
            loss = F.mse_loss(model(im), lab)
            loss.backward()
            opt.step()
            tr += float(loss)
            save_status(state='training', epoch=ep + 1, epochs=epochs, batch=k + 1, batches=len(tl))
        tr /= max(1, len(tl))
        model.eval()
        te = 0.0
        with torch.no_grad():
            for im, lab in vl:
                te += float(F.mse_loss(model(im.to(dev)), lab.to(dev)))
        te /= max(1, len(vl))
        if te < best:
            torch.save(model.state_dict(), out)
            best = te
        st['history'].append({'epoch': ep + 1, 'train_loss': round(tr, 5), 'test_loss': round(te, 5)})
        save_status(best=round(best, 5), out=out, n_train=len(train_ds), n_test=len(test_ds))
    save_status(state='done', msg=f'완료: {out} (최저 test loss {best:.4f})')


def train_collision():
    root = os.path.join(args.data, 'dataset')
    n = {c: len(glob.glob(os.path.join(root, c, '*.jpg'))) for c in ('blocked', 'free')}
    if min(n.values()) < 5:
        raise RuntimeError(f'막힘 {n["blocked"]}장 / 열림 {n["free"]}장: 각각 최소 5장')
    ds = torchvision.datasets.ImageFolder(root, T.Compose([
        T.ColorJitter(0.1, 0.1, 0.1, 0.1), T.Resize((224, 224)), T.ToTensor(), T.Normalize(MEAN, STD)]))
    n_test = min(50, max(2, len(ds) // 5))
    train_ds, test_ds = torch.utils.data.random_split(ds, [len(ds) - n_test, n_test])
    tl = torch.utils.data.DataLoader(train_ds, batch_size=8, shuffle=True, num_workers=0)
    vl = torch.utils.data.DataLoader(test_ds, batch_size=8, shuffle=True, num_workers=0)
    save_status(state='loading model', msg='alexnet 사전학습 가중치 준비 중 (처음 한 번 다운로드)', classes=ds.classes)
    model = pretrained(torchvision.models.alexnet)
    model.classifier[6] = torch.nn.Linear(model.classifier[6].in_features, 2)
    model = model.to(dev)
    opt = torch.optim.SGD(model.parameters(), lr=0.001, momentum=0.9)
    epochs = args.epochs or 30
    best = 0.0
    out = os.path.join(args.out, 'best_model.pth')
    for ep in range(epochs):
        model.train()
        tr = 0.0
        for k, (im, lab) in enumerate(tl):
            if stopped():
                return save_status(state='stopped', msg='중지됨')
            im, lab = im.to(dev), lab.to(dev)
            opt.zero_grad()
            loss = F.cross_entropy(model(im), lab)
            loss.backward()
            opt.step()
            tr += float(loss)
            save_status(state='training', epoch=ep + 1, epochs=epochs, batch=k + 1, batches=len(tl))
        model.eval()
        err = 0
        with torch.no_grad():
            for im, lab in vl:
                err += int((model(im.to(dev)).argmax(1) != lab.to(dev)).sum())
        acc = 1.0 - err / len(test_ds)
        if acc > best:
            torch.save(model.state_dict(), out)
            best = acc
        st['history'].append({'epoch': ep + 1, 'train_loss': round(tr / max(1, len(tl)), 5), 'test_acc': round(acc, 4)})
        save_status(best=round(best, 4), out=out, n_train=len(train_ds), n_test=len(test_ds))
    save_status(state='done', msg=f'완료: {out} (최고 정확도 {best:.3f}), 클래스 순서 {ds.classes}')


if __name__ == '__main__':
    os.makedirs(args.out, exist_ok=True)
    save_status(state='starting')
    try:
        train_road() if args.kind == 'road' else train_collision()
    except Exception as e:  # noqa
        save_status(state='error', msg=f'{type(e).__name__}: {e}')
        raise
