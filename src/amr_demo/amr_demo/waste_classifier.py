"""What is it made of? Small neural network on a cut-out picture (no ROS).

EfficientNet-Lite0, pretrained on ImageNet, fine-tuned on real photos of waste (TrashNet) and on
simulated pictures (scripts/waste_studio.py), run with ONNX Runtime on the CPU. Lite0 has no
squeeze-and-excite blocks and uses ReLU6, so it can later be reduced to 8 bit for a small board.

The network has six outputs (paper, cardboard, plastic, metal, glass, trash). They are divided by
a temperature, so that "90 % sure" means right in about 90 of 100 cases, and paper and cardboard
are added up because they go into the same compartment. Classes, temperature and the threshold
below which the robot says "not sure" are stored in the .json file next to the model.
"""
import json
import os

import cv2
import numpy as np

STREAMS = ['paper', 'plastic', 'metal', 'glass', 'other']


class WasteClassifier:
    def __init__(self, path, threads=2):
        import onnxruntime as ort
        opts = ort.SessionOptions()
        opts.intra_op_num_threads = threads
        self.session = ort.InferenceSession(path, opts, providers=['CPUExecutionProvider'])
        self.input = self.session.get_inputs()[0].name
        with open(os.path.splitext(path)[0] + '.json') as fh:
            m = json.load(fh)
        self.classes, self.size = m['classes'], m['input_size']
        self.temperature, self.threshold = m['temperature'], m['threshold']
        self.min_pixels = m['min_pixels']
        self.mean = np.array(m['mean'], np.float32) * 255.0
        self.std = np.array(m['std'], np.float32) * 255.0
        self.sums = np.array([[1.0 if m['stream'][c] == s else 0.0 for c in self.classes]
                              for s in STREAMS], np.float32)

    def __call__(self, pictures):
        """[square BGR picture, any size] -> N x 5 probabilities in the order of STREAMS."""
        x = []
        for p in pictures:
            f = cv2.INTER_AREA if p.shape[0] > self.size else cv2.INTER_LINEAR
            q = cv2.cvtColor(cv2.resize(p, (self.size, self.size), interpolation=f),
                             cv2.COLOR_BGR2RGB)
            x.append(((q.astype(np.float32) - self.mean) / self.std).transpose(2, 0, 1))
        z = self.session.run(None, {self.input: np.stack(x)})[0] / self.temperature
        p = np.exp(z - z.max(1, keepdims=True))
        p /= p.sum(1, keepdims=True)
        return p @ self.sums.T


def fuse(views):
    """Combine several looks at one object. views: [[probabilities of the frames of one view]].

    Frames of one view are nearly the same picture and carry the same error, so they are only
    averaged. Different views count as separate witnesses, but not as fully independent ones:
    the average over the views is taken, not the product. Returns 5 probabilities."""
    v = [np.mean(np.asarray(f, float), axis=0) for f in views if len(f)]
    if not v:
        return np.full(len(STREAMS), 1.0 / len(STREAMS))
    return np.mean(v, axis=0)
