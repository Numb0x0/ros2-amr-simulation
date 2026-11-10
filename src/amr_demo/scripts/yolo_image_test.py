#!/usr/bin/env python3
"""Run the hazard detector's YOLO model on image files (no ROS graph needed).
    python3 yolo_image_test.py <model.onnx> <image> [<image> ...]"""
import sys

import cv2
import numpy as np
import onnxruntime as ort

from amr_demo.hazard_detector import COCO, letterbox, yolo_decode

sess = ort.InferenceSession(sys.argv[1], providers=['CPUExecutionProvider'])
inp = sess.get_inputs()[0].name
for path in sys.argv[2:]:
    bgr = cv2.imread(path)
    if bgr is None:
        print(f'{path}: cannot read')
        continue
    img, s, left, top = letterbox(bgr)
    blob = img[:, :, ::-1].transpose(2, 0, 1)[None].astype(np.float32) / 255.0
    pred = sess.run(None, {inp: np.ascontiguousarray(blob)})[0]
    dets = yolo_decode(pred, s, left, top, 0.2, 0.5)
    print(f'{path} {bgr.shape[1]}x{bgr.shape[0]}:',
          ', '.join(f'{COCO[c]} {conf:.2f}' for c, conf, *_ in dets) or 'nothing')
