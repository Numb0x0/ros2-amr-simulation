#!/usr/bin/env python3
"""Fine-tune a small pretrained network (EfficientNet-Lite0) for waste material.

    python3 train.py --out runs/both --photos dataset-resized --sim sim_pictures \\
                     --weights efficientnet_lite0.pth

photos  TrashNet, folder with one sub-folder per class; split.json says what is for training
sim     folder with train_*.npz and val.npz from src/amr_demo/scripts/waste_studio.py
Leave one of them out to train on the other alone.

Classes: paper, cardboard, plastic, metal, glass, trash (other). The robot merges paper and
cardboard into one compartment, see STREAM. About 45 minutes on two CPU cores, no GPU.
"""
import argparse
import glob
import json
import math
import os
import time

import cv2
import numpy as np
import timm
import torch
import torch.nn.functional as F

CLASSES = ['paper', 'cardboard', 'plastic', 'metal', 'glass', 'trash']
STREAM = np.array([0, 0, 1, 2, 3, 4])            # paper+cardboard, plastic, metal, glass, other
STREAMS = ['paper', 'plastic', 'metal', 'glass', 'other']
MEAN = np.array([0.485, 0.456, 0.406], np.float32) * 255
STD = np.array([0.229, 0.224, 0.225], np.float32) * 255
HERE = os.path.dirname(os.path.abspath(__file__))
SIZE = 224


def load_photos(root, want):
    """Photos of one part ('train', 'val' or 'test'): ([picture], class numbers, names)."""
    s = json.load(open(os.path.join(HERE, 'split.json')))
    names = [n for n, p in sorted(s['part'].items()) if p == want]
    x = [cv2.resize(cv2.imread(f'{root}/{s["class"][n]}/{n}'), (341, 256), interpolation=cv2.INTER_AREA)
         for n in names]
    return x, np.array([CLASSES.index(s['class'][n]) for n in names]), names


def load_sim(paths):
    """Pictures from waste_studio.py: ([S x S x 4, BGR + mask], class numbers)."""
    X, Y = [], []
    mat = {'paper': 0, 'cardboard': 1, 'plastic': 2, 'metal': 3, 'glass': 4, 'other': 5}
    for p in paths:
        z = np.load(p)
        ims = []
        for name, flag in (('img', 1), ('msk', 0)):
            e, b = np.concatenate([[0], z[name + '_end']]), z[name]
            ims.append([cv2.imdecode(b[i:j], flag) for i, j in zip(e[:-1], e[1:])])
        X += [np.dstack([a, m]) for a, m in zip(*ims)]
        Y += [mat[m] for m in z['material']]
    return X, np.array(Y)


PLAIN = np.array([222, 224, 226], np.float32)


def flatten(im, bg=PLAIN):
    """Cut-out object on a plain background (what the robot sends to the network)."""
    a = im[:, :, 3:].astype(np.float32) / 255
    return (im[:, :, :3] * a + bg * (1 - a)).astype(np.uint8)


def augment(im, rng, real=True):
    """Random view of one picture: any rotation (the robot comes from any side), zoom, mirror,
    light, white balance, and above all a random *resolution*, because a 5 cm item is only 20 to
    110 pixels wide in the wrist camera."""
    if im.shape[2] == 4:                    # simulated: mostly cut out, sometimes on its floor
        u = rng.random()
        im = im[:, :, :3] if u < 0.25 else flatten(
            im, PLAIN + rng.uniform(-14, 14) if u < 0.80 else rng.uniform(90, 255, 3))
    h, w = im.shape[:2]
    side = min(h, w)
    zoom = rng.uniform(0.70, 1.35) if real else rng.uniform(0.80, 1.20)
    s = SIZE / (side * zoom)
    a = rng.uniform(-math.pi, math.pi)
    fx = -1.0 if rng.random() < 0.5 else 1.0
    cx = w / 2 + rng.uniform(-0.12, 0.12) * side
    cy = h / 2 + rng.uniform(-0.12, 0.12) * side
    c, sn = math.cos(a) * s, math.sin(a) * s
    m = np.array([[c * fx, -sn, 0], [sn * fx, c, 0]], np.float32)
    m[:, 2] = SIZE / 2 - m[:, :2] @ np.array([cx, cy], np.float32)
    x = cv2.warpAffine(im, m, (SIZE, SIZE), flags=cv2.INTER_AREA if s < 1 else cv2.INTER_LINEAR,
                       borderMode=cv2.BORDER_REPLICATE)
    if rng.random() < 0.7:                                   # few pixels on the object
        r = int(np.exp(rng.uniform(math.log(36), math.log(SIZE))))
        x = cv2.resize(cv2.resize(x, (r, r), interpolation=cv2.INTER_AREA), (SIZE, SIZE),
                       interpolation=cv2.INTER_LINEAR if rng.random() < 0.7 else cv2.INTER_CUBIC)
    if rng.random() < 0.25:
        x = cv2.GaussianBlur(x, (0, 0), rng.uniform(0.5, 1.6))
    if rng.random() < 0.5:                                   # saturation
        hsv = cv2.cvtColor(x, cv2.COLOR_BGR2HSV)
        lut = np.clip(np.arange(256) * rng.uniform(0.5, 1.6), 0, 255).astype(np.uint8)
        hsv[:, :, 1] = lut[hsv[:, :, 1]]
        x = cv2.cvtColor(hsv, cv2.COLOR_HSV2BGR)
    gam, gain, off = rng.uniform(0.7, 1.4), rng.uniform(0.65, 1.3), rng.uniform(-20, 20)
    wb = rng.uniform(0.88, 1.12, 3)
    base = np.arange(256) / 255.0
    lut = np.stack([np.clip(255 * gain * wb[k] * base ** gam + off, 0, 255)
                    for k in range(3)], 1).astype(np.uint8)
    x = cv2.LUT(x, lut.reshape(256, 1, 3))
    if rng.random() < 0.3:
        x = cv2.add(x, cv2.randn(np.zeros_like(x, np.int16), 0, rng.uniform(2, 9)), dtype=cv2.CV_8U)
    return x


def centre(im, px=None):
    """Test view: centre square; px = resolution of the square before scaling up."""
    h, w = im.shape[:2]
    s = min(h, w)
    x = im[(h - s) // 2:(h - s) // 2 + s, (w - s) // 2:(w - s) // 2 + s]
    if px:
        x = cv2.resize(x, (px, px), interpolation=cv2.INTER_AREA)
    return cv2.resize(x, (SIZE, SIZE), interpolation=cv2.INTER_AREA if x.shape[0] > SIZE
                      else cv2.INTER_LINEAR)


def batch(xs):
    x = np.stack([cv2.cvtColor(v, cv2.COLOR_BGR2RGB) for v in xs]).astype(np.float32)
    return torch.from_numpy(((x - MEAN) / STD).transpose(0, 3, 1, 2).copy())


def predict(model, ims, px=None, bs=16):
    model.eval()
    out = []
    with torch.inference_mode():
        for k in range(0, len(ims), bs):
            out.append(model(batch([centre(i, px) for i in ims[k:k + bs]])))
    return torch.cat(out).numpy()


def scores(logit, y):
    p = np.exp(logit - logit.max(1, keepdims=True))
    p /= p.sum(1, keepdims=True)
    q = np.stack([p[:, STREAM == k].sum(1) for k in range(5)], 1)
    ys = STREAM[y]
    r = {'six_class': float((p.argmax(1) == y).mean()), 'stream5': float((q.argmax(1) == ys).mean())}
    k = ys < 4
    r['stream4'] = float((q[k, :4].argmax(1) == ys[k]).mean()) if k.any() else None
    return r


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--out', required=True)
    ap.add_argument('--photos', default='', help='TrashNet folder dataset-resized')
    ap.add_argument('--sim', default='', help='folder with train_*.npz and val.npz')
    ap.add_argument('--weights', required=True, help='pretrained efficientnet_lite0 (timm)')
    ap.add_argument('--epochs', type=int, default=14)
    ap.add_argument('--bs', type=int, default=32)
    ap.add_argument('--lr', type=float, default=4e-4)
    ap.add_argument('--seed', type=int, default=0)
    ap.add_argument('--threads', type=int, default=2)
    a = ap.parse_args()
    os.makedirs(a.out, exist_ok=True)
    torch.set_num_threads(a.threads)
    cv2.setNumThreads(1)
    torch.manual_seed(a.seed)
    rng = np.random.default_rng(a.seed)
    X, Y, isreal, val = [], [], [], {}
    if a.photos:
        x, y, _ = load_photos(a.photos, 'train')
        X += x
        Y += list(y)
        isreal += [True] * len(x)
        val['photos'] = load_photos(a.photos, 'val')[:2]
    if a.sim:
        xs, ys = load_sim(sorted(glob.glob(a.sim + '/train_*.npz')))
        X += xs
        Y += list(ys)
        isreal += [False] * len(xs)
        xv, yv = load_sim([a.sim + '/val.npz'])
        val['sim'] = ([flatten(i) for i in xv], yv)
    Y, isreal = np.array(Y), np.array(isreal)
    print('training pictures', len(Y), np.bincount(Y, minlength=6), 'photos', int(isreal.sum()))
    # every epoch: the same number of pictures per domain, classes balanced by square root
    w = np.zeros(len(Y))
    for dom in (True, False):
        k = isreal == dom
        if k.any():
            n = np.bincount(Y[k], minlength=6).astype(float)
            w[k] = 1.0 / np.sqrt(n[Y[k]])
            w[k] /= w[k].sum()
    w /= w.sum()
    n_ep = int(isreal.sum()) if isreal.any() else len(Y)
    if isreal.any() and (~isreal).any():
        n_ep = 2 * int(isreal.sum())
    model = timm.create_model('efficientnet_lite0', pretrained=False, drop_rate=0.2, drop_path_rate=0.1)
    model.load_state_dict(torch.load(a.weights, weights_only=True))
    model.reset_classifier(6)
    model = model.to(memory_format=torch.channels_last)
    head = [p for n, p in model.named_parameters() if 'classifier' in n]
    body = [p for n, p in model.named_parameters() if 'classifier' not in n]
    opt = torch.optim.AdamW([{'params': body, 'lr': a.lr}, {'params': head, 'lr': 5 * a.lr}],
                            weight_decay=0.02)
    steps = a.epochs * (n_ep // a.bs)
    sched = torch.optim.lr_scheduler.OneCycleLR(opt, [a.lr, 5 * a.lr], total_steps=steps,
                                                pct_start=0.15)
    ema = {k: v.clone() for k, v in model.state_dict().items()}
    best, log = -1.0, []
    for ep in range(a.epochs):
        t = time.time()
        model.train()
        idx = rng.choice(len(Y), n_ep, p=w)
        tot = 0.0
        for k in range(n_ep // a.bs):
            j = idx[k * a.bs:(k + 1) * a.bs]
            x = batch([augment(X[i], rng, isreal[i]) for i in j]).to(memory_format=torch.channels_last)
            loss = F.cross_entropy(model(x), torch.from_numpy(Y[j]), label_smoothing=0.05)
            opt.zero_grad(set_to_none=True)
            loss.backward()
            torch.nn.utils.clip_grad_norm_(model.parameters(), 2.0)
            opt.step()
            sched.step()
            tot += loss.item()
            dec = min(0.995, (1 + len(log) * (n_ep // a.bs) + k) / (10 + len(log) * (n_ep // a.bs) + k))
            with torch.no_grad():
                for q, v in model.state_dict().items():
                    if v.dtype.is_floating_point:
                        ema[q].mul_(dec).add_(v, alpha=1 - dec)
                    else:
                        ema[q].copy_(v)
        live = {q: v.clone() for q, v in model.state_dict().items()}
        model.load_state_dict(ema)
        r = {k: scores(predict(model, v[0]), v[1]) for k, v in val.items()}
        m = float(np.mean([r[k]['stream5'] for k in r]))
        if m >= best:
            best = m
            torch.save({'state': {k: v.clone() for k, v in ema.items()},
                        'epoch': ep, 'val': r}, f'{a.out}/best.pt')
        model.load_state_dict(live)
        log.append({'epoch': ep, 'loss': tot / (n_ep // a.bs), 'val': r, 's': round(time.time() - t)})
        print(ep, f'loss {log[-1]["loss"]:.3f}', {k: {q: round(z, 3) for q, z in v.items()} for k, v in r.items()},
              f'{log[-1]["s"]} s', flush=True)
        json.dump(log, open(f'{a.out}/log.json', 'w'))
    print('best validation', best)


if __name__ == '__main__':
    main()
