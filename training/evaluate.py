#!/usr/bin/env python3
"""Test a trained network on photos and simulated items it has never seen.

    python3 evaluate.py runs/both --photos dataset-resized --sim sim_pictures

Prints and stores (eval.json): the temperature that makes "80 % sure" mean 80 % (chosen on the
validation pictures), confusion tables, what the threshold "not sure" costs and saves, accuracy
against picture size, and what a second and third look at the same object bring.
"""
import argparse
import json
import os

import numpy as np
import timm
import torch

from train import CLASSES, STREAM, STREAMS, flatten, load_photos, load_sim, predict


def load(run):
    m = timm.create_model('efficientnet_lite0', pretrained=False, num_classes=len(CLASSES))
    m.load_state_dict(torch.load(os.path.join(run, 'best.pt'), weights_only=True)['state'])
    return m.eval()


def soft(logit, T=1.0):
    """(six classes, five groups) probabilities."""
    p = np.exp((logit - logit.max(1, keepdims=True)) / T)
    p /= p.sum(1, keepdims=True)
    return p, np.stack([p[:, STREAM == k].sum(1) for k in range(5)], 1)


def calibration_error(q, y, bins=10):
    c, ok, e = q.max(1), q.argmax(1) == y, 0.0
    for a in np.linspace(0, 1, bins, endpoint=False):
        k = (c > a) & (c <= a + 1 / bins)
        e += k.mean() * abs(ok[k].mean() - c[k].mean()) if k.any() else 0
    return float(e)


def report(name, q, y):
    ok, w = q.argmax(1) == y, y < 4
    four = float((q[w][:, :4].argmax(1) == y[w]).mean())
    print(f'\n{name}: {len(y)} pictures, five groups {100 * ok.mean():.1f} %, four materials '
          f'{100 * four:.1f} %, calibration error {calibration_error(q, y):.3f}')
    C = np.zeros((5, 5), int)
    np.add.at(C, (y, q.argmax(1)), 1)
    print('  true \\ says ' + ' '.join(f'{s:>8s}' for s in STREAMS))
    for s, row in zip(STREAMS, C):
        print(f'  {s:>11s} ' + ' '.join(f'{v:8d}' for v in row))
    risk = []
    for t in (0.0, 0.5, 0.6, 0.7, 0.8, 0.9, 0.95):
        a = q.max(1) >= t
        risk.append((t, float(a.mean()), float(1 - ok[a].mean())))
    print('  threshold: answered / wrong among them   '
          + '   '.join(f'{t:.2f}: {100 * a:.0f} / {100 * b:.1f} %' for t, a, b in risk))
    return {'n': len(y), 'five_groups': float(ok.mean()), 'four_materials': four, 'confusion': C.tolist(),
            'risk': risk}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('run')
    ap.add_argument('--photos', required=True)
    ap.add_argument('--sim', required=True)
    a = ap.parse_args()
    m, out = load(a.run), {}
    xv, yv, _ = load_photos(a.photos, 'val')
    sv, sy = load_sim([f'{a.sim}/val.npz'])
    Lp, Ls = predict(m, xv), predict(m, [flatten(i) for i in sv])
    del xv, sv

    def nll(L, y, T):
        return -np.log(np.clip(soft(L, T)[0][np.arange(len(y)), y], 1e-9, 1)).mean()
    Ts = np.arange(0.4, 3.01, 0.02)
    T = out['temperature'] = float(Ts[np.argmin([nll(Lp, yv, t) + nll(Ls, sy, t) for t in Ts])])
    print(f'temperature {T:.2f}; calibration error of the validation photos '
          f'{calibration_error(soft(Lp)[1], STREAM[yv]):.3f} -> '
          f'{calibration_error(soft(Lp, T)[1], STREAM[yv]):.3f}')
    x, y, _ = load_photos(a.photos, 'test')
    out['photos'] = report('unseen photos', soft(predict(m, x), T)[1], STREAM[y])
    z = np.load(f'{a.sim}/test_building.npz')
    s, ys = load_sim([f'{a.sim}/test_building.npz'])
    q = soft(predict(m, [flatten(i) for i in s]), T)[1]
    out['sim'] = report('unseen simulated items', q, STREAM[ys])
    print('\nphotos, four materials, against the resolution of the picture:')
    w, out['resolution'] = STREAM[y] < 4, []
    for px in (16, 24, 32, 40, 56, 80, 112, 160, 224):
        r = soft(predict(m, x, px=px), T)[1][w][:, :4].argmax(1) == STREAM[y][w]
        out['resolution'].append((px, float(r.mean())))
        print(f'  {px} px: {100 * r.mean():.1f} %', end='')
    print('\n\nseveral looks at the same simulated item (mean of the probabilities):')
    key = np.array([f'{f}{n}' for f, n in zip(z['family'], z['seed'])])
    rng, out['views'] = np.random.default_rng(0), []
    for n in (1, 2, 3):
        r = []
        for u in np.repeat(np.unique(key), 8):
            i = np.where(key == u)[0]
            p = q[rng.choice(i, min(n, len(i)), replace=False)].mean(0)
            r.append((p.argmax() == STREAM[ys[i[0]]], p.max() >= 0.8,
                      p.max() >= 0.8 and p.argmax() != STREAM[ys[i[0]]]))
        r = np.mean(r, 0)
        out['views'].append((n, *map(float, r)))
        print(f'  {n}: right {100 * r[0]:.1f} %, sure {100 * r[1]:.1f} %, sure but wrong {100 * r[2]:.2f} %')
    with open(os.path.join(a.run, 'eval.json'), 'w') as fh:
        json.dump(out, fh, indent=1)


if __name__ == '__main__':
    main()
