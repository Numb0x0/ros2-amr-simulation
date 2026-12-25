#!/usr/bin/env python3
"""Split TrashNet so that no object is in the training and the test set at the same time.

    python3 make_split.py dataset-resized efficientnet_lite0.pth split.json

TrashNet has many photos of the same bottle, jar or box from several sides, and some photos
twice. With a random split 24 % of the test photos showed an object from the training set
(accuracy on those: 97 %, on the others: 91 %). Here photos are compared with the features of
a pretrained network and with thumbnails; similar photos form a group, and whole groups go to
training, validation or test. The result used for the robot is split.json (seed 7).
"""
import collections
import glob
import json
import os
import re
import sys

import cv2
import numpy as np
import timm
import torch

CLASSES = ['paper', 'cardboard', 'plastic', 'metal', 'glass', 'trash']
# second copies of photos of glass bottles, filed under another material
MISLABELLED = {'plastic152.jpg', 'plastic332.jpg', 'metal91.jpg'}
SAME = 0.70                                 # cosine similarity of the features


def features(files, weights):
    m = timm.create_model('efficientnet_lite0', pretrained=False)
    m.load_state_dict(torch.load(weights, weights_only=True))
    m.reset_classifier(0)
    m.eval()
    mean, std = np.array([0.485, 0.456, 0.406]), np.array([0.229, 0.224, 0.225])
    out, thumbs = [], []
    with torch.inference_mode():
        for f in files:
            im = cv2.imread(f)
            thumbs.append(cv2.resize(im, (32, 24), interpolation=cv2.INTER_AREA).astype(np.float32))
            x = cv2.cvtColor(cv2.resize(im, (256, 192), interpolation=cv2.INTER_AREA), cv2.COLOR_BGR2RGB)
            x = ((x / 255.0 - mean) / std).transpose(2, 0, 1)[None].astype(np.float32)
            out.append(m(torch.from_numpy(x))[0].numpy())
    return np.array(out), np.array(thumbs)


def unit(a):
    a = a.reshape(len(a), -1)
    a = a - a.mean(1, keepdims=True)
    return a / np.linalg.norm(a, axis=1, keepdims=True)


def main():
    root, weights, out = sys.argv[1:4]
    files = []
    for c in CLASSES:
        files += sorted(glob.glob(f'{root}/{c}/*.jpg'), key=lambda f: int(re.findall(r'(\d+)\.jpg', f)[0]))
    name = [os.path.basename(f) for f in files]
    cls = np.array([os.path.basename(os.path.dirname(f)) for f in files])
    E, T = features(files, weights)
    E = E - E.mean(0)
    E /= np.linalg.norm(E, axis=1, keepdims=True)
    S, t = E @ E.T, unit(T)
    twin = np.maximum.reduce([t @ unit(v).T for v in (T, T[:, :, ::-1], T[:, ::-1], T[:, ::-1, ::-1])])
    near = ((S > SAME) | (twin > 0.95)) & (cls[:, None] == cls[None])
    group, n = -np.ones(len(files), int), 0
    for i in range(len(files)):                     # connected components
        if group[i] >= 0 or name[i] in MISLABELLED:
            continue
        todo, group[i] = [i], n
        while todo:
            for j in np.where(near[todo.pop()])[0]:
                if group[j] < 0 and name[j] not in MISLABELLED:
                    group[j] = n
                    todo.append(j)
        n += 1
    rng, part = np.random.default_rng(7), {}
    for c in np.unique(cls):
        gs = collections.defaultdict(list)
        for i in np.where((cls == c) & (group >= 0))[0]:
            gs[group[i]].append(i)
        order, total = list(gs), sum(map(len, gs.values()))
        rng.shuffle(order)
        cnt = collections.Counter()
        for k in sorted(order, key=lambda k: -len(gs[k]) if len(gs[k]) > 25 else 0):
            p = ('train' if len(gs[k]) > 25 else 'test' if cnt['test'] < 0.15 * total else
                 'val' if cnt['val'] < 0.15 * total else 'train')
            cnt[p] += len(gs[k])
            for i in gs[k]:
                part[name[i]] = p
        print(c, dict(cnt), 'groups', len(gs))
    json.dump({'part': part, 'class': {k: str(cls[name.index(k)]) for k in part}}, open(out, 'w'))


if __name__ == '__main__':
    main()
