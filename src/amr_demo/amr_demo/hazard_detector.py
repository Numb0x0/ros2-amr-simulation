#!/usr/bin/env python3
"""Hazard (animal) detector on the wrist RGB-D camera: YOLOv8n (COCO) through ONNX Runtime.

Why a learned detector here: "dog", "cat", "horse" are appearance categories that colour
thresholds cannot separate, and a COCO-pretrained YOLO already knows them, so no dataset
or training is needed. It runs on the CPU (640x640, a few frames per second is enough for
a safety scan). The colour objects stay with classical vision (colour_object_detector).

Per frame (at most `max_rate_hz`):
  RGB -> letterbox 640 -> YOLOv8n -> NMS -> keep the classes listed in `hazard_classes`
  with confidence >= `min_confidence` -> range from the depth image (median inside the
  box) -> bearing and map position through the camera intrinsics and TF.

Publishes
  /safety/detections   std_msgs/String JSON  {stamp, frame_ok, detections:[{label,
                       confidence, range_m, bearing_deg, size_m:[w,h]|null,
                       map:[x,y]|null, box:[x,y,w,h]}]}
                       published for every processed frame (an empty list = nothing seen
                       in THIS frame; it does not mean the room is clear)
  /safety/debug_image  sensor_msgs/Image     boxes and labels
  /safety/looked       sensor_msgs/Image     reduced depth image of this frame, for
                       the map of the floor already seen (floor_watch.py)
Extending to other hazards: add COCO class names to `hazard_classes` (e.g. person) or
swap the model file for one trained on other classes; the message format stays the same.
"""
import json
import math
import os

import cv2
import message_filters
import numpy as np
import rclpy
from ament_index_python.packages import get_package_share_directory
from cv_bridge import CvBridge
from geometry_msgs.msg import PointStamped
from rclpy.duration import Duration
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import String
from tf2_ros import Buffer, TransformListener
import tf2_geometry_msgs

from amr_demo.floor_watch import LOOKED, looked_image

COCO = ['person', 'bicycle', 'car', 'motorcycle', 'airplane', 'bus', 'train', 'truck', 'boat',
        'traffic light', 'fire hydrant', 'stop sign', 'parking meter', 'bench', 'bird', 'cat',
        'dog', 'horse', 'sheep', 'cow', 'elephant', 'bear', 'zebra', 'giraffe', 'backpack',
        'umbrella', 'handbag', 'tie', 'suitcase', 'frisbee', 'skis', 'snowboard',
        'sports ball', 'kite', 'baseball bat', 'baseball glove', 'skateboard', 'surfboard',
        'tennis racket', 'bottle', 'wine glass', 'cup', 'fork', 'knife', 'spoon', 'bowl',
        'banana', 'apple', 'sandwich', 'orange', 'broccoli', 'carrot', 'hot dog', 'pizza',
        'donut', 'cake', 'chair', 'couch', 'potted plant', 'bed', 'dining table', 'toilet',
        'tv', 'laptop', 'mouse', 'remote', 'keyboard', 'cell phone', 'microwave', 'oven',
        'toaster', 'sink', 'refrigerator', 'book', 'clock', 'vase', 'scissors', 'teddy bear',
        'hair drier', 'toothbrush']
ANIMALS = ['bird', 'cat', 'dog', 'horse', 'sheep', 'cow', 'elephant', 'bear', 'zebra',
           'giraffe']


def letterbox(img, size=640):
    h, w = img.shape[:2]
    s = min(size / h, size / w)
    nh, nw = int(round(h * s)), int(round(w * s))
    out = np.full((size, size, 3), 114, np.uint8)
    top, left = (size - nh) // 2, (size - nw) // 2
    out[top:top + nh, left:left + nw] = cv2.resize(img, (nw, nh), interpolation=cv2.INTER_LINEAR)
    return out, s, left, top


def yolo_decode(pred, s, left, top, conf, iou):
    """YOLOv8 ONNX output (1, 4+nc, N) -> [(class_id, confidence, x, y, w, h)] in image px."""
    p = pred[0].T                                   # N x (4+nc)
    scores = p[:, 4:]
    cls = scores.argmax(1)
    c = scores[np.arange(len(cls)), cls]
    keep = c >= conf
    p, cls, c = p[keep], cls[keep], c[keep]
    if not len(p):
        return []
    x = (p[:, 0] - p[:, 2] / 2 - left) / s
    y = (p[:, 1] - p[:, 3] / 2 - top) / s
    w, h = p[:, 2] / s, p[:, 3] / s
    boxes = np.stack([x, y, w, h], 1)
    idx = cv2.dnn.NMSBoxes(boxes.tolist(), c.tolist(), conf, iou)
    idx = np.array(idx).reshape(-1) if len(idx) else []
    return [(int(cls[i]), float(c[i]), *[float(v) for v in boxes[i]]) for i in idx]


class HazardDetector(Node):
    def __init__(self):
        super().__init__('hazard_detector')
        default_model = os.path.join(get_package_share_directory('amr_demo'), 'models',
                                     'yolov8n.onnx')
        self.declare_parameter('model_path', default_model)
        self.declare_parameter('hazard_classes', ANIMALS)
        self.declare_parameter('min_confidence', 0.35)
        self.declare_parameter('iou', 0.5)
        self.declare_parameter('max_rate_hz', 3.0)
        self.declare_parameter('max_range_m', 6.0)
        self.bridge = CvBridge()
        self.tf = Buffer()
        self.tfl = TransformListener(self.tf, self)
        self.info = None
        self.last = 0.0
        self.session = None
        path = self.get_parameter('model_path').value
        try:
            import onnxruntime as ort
            opts = ort.SessionOptions()
            opts.intra_op_num_threads = 2
            self.session = ort.InferenceSession(path, opts, providers=['CPUExecutionProvider'])
            self.inp = self.session.get_inputs()[0].name
        except Exception as e:  # noqa: BLE001
            self.get_logger().error(f'cannot load the detection model {path}: {e}. '
                                    'Hazard detection is NOT running.')
        self.create_subscription(CameraInfo, '/camera/camera_info', self.on_info, 10)
        rgb = message_filters.Subscriber(self, Image, '/camera/image', qos_profile=1)
        depth = message_filters.Subscriber(self, Image, '/camera/depth_image', qos_profile=1)
        self.sync = message_filters.ApproximateTimeSynchronizer([rgb, depth], 2, 0.1)
        self.sync.registerCallback(self.on_frames)
        self.pub = self.create_publisher(String, '/safety/detections', 10)
        self.pub_dbg = self.create_publisher(Image, '/safety/debug_image', 2)
        self.pub_looked = self.create_publisher(Image, LOOKED['hazards'], 10)
        if self.session:
            self.get_logger().info(
                f'hazard_detector ready: {os.path.basename(path)}, classes '
                f'{list(self.get_parameter("hazard_classes").value)}')

    def on_info(self, msg):
        self.info = msg

    def on_frames(self, rgb_msg, depth_msg):
        if self.session is None or self.info is None:
            return
        now = self.get_clock().now().nanoseconds * 1e-9
        if now - self.last < 1.0 / self.get_parameter('max_rate_hz').value:
            return
        self.last = now
        bgr = self.bridge.imgmsg_to_cv2(rgb_msg, 'bgr8')
        depth = self.bridge.imgmsg_to_cv2(depth_msg, 'passthrough').astype(np.float32)
        img, s, left, top = letterbox(bgr)
        blob = img[:, :, ::-1].transpose(2, 0, 1)[None].astype(np.float32) / 255.0
        pred = self.session.run(None, {self.inp: np.ascontiguousarray(blob)})[0]
        wanted = set(self.get_parameter('hazard_classes').value)
        k = self.info.k
        dets = []
        dbg = bgr.copy()
        for cid, conf, x, y, w, h in yolo_decode(pred, s, left, top,
                                                 self.get_parameter('min_confidence').value,
                                                 self.get_parameter('iou').value):
            label = COCO[cid] if cid < len(COCO) else str(cid)
            if label not in wanted:
                continue
            x0, y0 = max(0, int(x)), max(0, int(y))
            x1, y1 = min(bgr.shape[1], int(x + w)), min(bgr.shape[0], int(y + h))
            if x1 <= x0 or y1 <= y0:
                continue
            # range: median depth of the central part of the box (the edges are background)
            cx0, cx1 = x0 + (x1 - x0) // 4, x1 - (x1 - x0) // 4
            cy0, cy1 = y0 + (y1 - y0) // 4, y1 - (y1 - y0) // 4
            patch = depth[cy0:max(cy1, cy0 + 1), cx0:max(cx1, cx0 + 1)]
            vals = patch[np.isfinite(patch) & (patch > 0.05)]
            rng = float(np.median(vals)) if vals.size else None
            u, v = (x0 + x1) / 2.0, (y0 + y1) / 2.0
            d = {'label': label, 'confidence': round(conf, 2), 'range_m': None,
                 'bearing_deg': round(-math.degrees(math.atan2(u - k[2], k[0])), 1),
                 'map': None, 'box': [x0, y0, x1 - x0, y1 - y0],
                 'size_m': rng and [round((x1 - x0) * rng / k[0], 2),
                                    round((y1 - y0) * rng / k[4], 2)]}
            if rng is not None and rng < self.get_parameter('max_range_m').value:
                q = PointStamped()
                q.header = rgb_msg.header
                q.point.x, q.point.y, q.point.z = (u - k[2]) * rng / k[0], \
                    (v - k[5]) * rng / k[4], rng
                try:
                    t = self.tf.lookup_transform('base_footprint', q.header.frame_id, Time(),
                                                 timeout=Duration(seconds=0.05))
                    b = tf2_geometry_msgs.do_transform_point(q, t)
                    d['range_m'] = round(math.hypot(b.point.x, b.point.y), 2)
                    d['bearing_deg'] = round(math.degrees(math.atan2(b.point.y, b.point.x)), 1)
                    t = self.tf.lookup_transform('map', q.header.frame_id, Time(),
                                                 timeout=Duration(seconds=0.05))
                    m = tf2_geometry_msgs.do_transform_point(q, t)
                    d['map'] = [round(m.point.x, 2), round(m.point.y, 2)]
                except Exception:  # noqa: BLE001
                    d['range_m'] = round(rng, 2)
            dets.append(d)
            cv2.rectangle(dbg, (x0, y0), (x1, y1), (0, 0, 255), 2)
            cv2.putText(dbg, f'{label} {conf:.2f}', (x0, max(12, y0 - 4)),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 0, 255), 1)
        self.pub.publish(String(data=json.dumps({
            'stamp': rgb_msg.header.stamp.sec + rgb_msg.header.stamp.nanosec * 1e-9,
            'detections': dets})))
        if self.pub_looked.get_subscription_count():
            self.pub_looked.publish(looked_image(depth, depth_msg.header))
        out = self.bridge.cv2_to_imgmsg(dbg, 'bgr8')
        out.header = rgb_msg.header
        self.pub_dbg.publish(out)


def main():
    rclpy.init()
    n = HazardDetector()
    # TF must not wait behind image processing: with a single-threaded executor the TF
    # buffer of this node ran seconds late, so a fresh image was combined with an old arm
    # pose (grasp refinement overshot by the size of the last arm move, 2026-11-10)
    ex = MultiThreadedExecutor(num_threads=3)
    ex.add_node(n)
    try:
        ex.spin()
    except KeyboardInterrupt:
        pass
    n.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
