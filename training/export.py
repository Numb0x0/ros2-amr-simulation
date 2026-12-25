#!/usr/bin/env python3
"""Write the network for the robot: ONNX file and the settings that belong to it.

    python3 export.py runs/both ../src/amr_demo/models/waste_lite0.onnx

threshold 0.80: putting an item into the wrong compartment is counted as four times as bad as
leaving it on the floor. The expected cost of acting is then 4 (1 - p), of leaving 1 x p, and
acting is cheaper for p > 0.8.
"""
import json
import os
import sys

import numpy as np
import onnxruntime as ort
import torch

from evaluate import load
from train import CLASSES, SIZE, STREAM, STREAMS


def main():
    run, out = sys.argv[1:3]
    m = load(run)
    T = json.load(open(os.path.join(run, 'eval.json')))['temperature']
    torch.onnx.export(m, torch.randn(2, 3, SIZE, SIZE), out, input_names=['picture'], output_names=['score'],
                      dynamic_axes={'picture': {0: 'n'}, 'score': {0: 'n'}}, opset_version=17, dynamo=False)
    x = torch.randn(4, 3, SIZE, SIZE)
    with torch.inference_mode():
        a = m(x).numpy()
    b = ort.InferenceSession(out, providers=['CPUExecutionProvider']).run(None, {'picture': x.numpy()})[0]
    assert np.abs(a - b).max() < 1e-3, 'ONNX and PyTorch disagree'
    with open(out.replace('.onnx', '.json'), 'w') as fh:
        json.dump({'classes': CLASSES, 'stream': {c: STREAMS[STREAM[i]] for i, c in enumerate(CLASSES)},
                   'input_size': SIZE, 'mean': [0.485, 0.456, 0.406], 'std': [0.229, 0.224, 0.225],
                   'temperature': round(T, 2), 'threshold': 0.8, 'min_pixels': 40}, fh, indent=1)
    print(out, f'{os.path.getsize(out) / 1e6:.1f} MB, temperature {T:.2f}')


if __name__ == '__main__':
    main()
