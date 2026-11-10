#!/usr/bin/env python3
"""Human-robot interaction with the DESKTOP webcam (runs on macOS, NOT in the container).

Why it runs on the Mac: Docker Desktop for macOS cannot pass the webcam into the ROS
container. This script uses the camera locally and sends only small JSON events
(gesture names, "face present", the enrolled user's name) to the robot over a local TCP
connection. No image and no face data ever leaves this computer: frames are processed in
memory, enrolled face crops are stored only in hri/face_data/ (git-ignored).

    cd ~/ayush_workspace/hri
    python3 -m venv .venv && source .venv/bin/activate && pip install -r requirements.txt
    python3 hri_webcam.py                     # gestures + face presence
    python3 hri_webcam.py --enroll Ayush      # save 30 face samples of the person in view
    python3 hri_webcam.py --speak             # also speak the robot's replies (macOS say)

Gestures (hri/gesture_logic.py; mapping to robot actions: src/amr_demo/config/hri.yaml)
    fist -> emergency stop     open palm -> pause/hold     victory -> acknowledge
    waving palm -> greeting    index finger circle -> rotate in place
This is a different camera from the simulated one on the robot arm: that one looks at the
robot's world, this one looks at you.
"""
import argparse
import json
import os
import socket
import subprocess
import threading
import time

import cv2
import mediapipe as mp
import numpy as np

from gesture_logic import GestureTracker

HERE = os.path.dirname(os.path.abspath(__file__))
FACE_DIR = os.path.join(HERE, 'face_data')


class Link:
    """TCP server the robot-side bridge (amr_demo hri_bridge) connects to. JSON lines."""

    def __init__(self, bind, port, speak):
        self.speak, self.conn, self.lock = speak, None, threading.Lock()
        self.srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        self.srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.srv.bind((bind, port))
        self.srv.listen(1)
        self.last_say = ''
        threading.Thread(target=self._accept, daemon=True).start()

    def _accept(self):
        while True:
            conn, addr = self.srv.accept()
            print(f'[link] robot bridge connected from {addr[0]}')
            with self.lock:
                self.conn = conn
            buf = b''
            try:
                while True:
                    data = conn.recv(4096)
                    if not data:
                        break
                    buf += data
                    while b'\n' in buf:
                        line, buf = buf.split(b'\n', 1)
                        self._on_line(line)
            except OSError:
                pass
            print('[link] robot bridge disconnected')
            with self.lock:
                self.conn = None

    def _on_line(self, line):
        try:
            msg = json.loads(line)
        except ValueError:
            return
        if msg.get('say'):
            self.last_say = msg['say']
            print(f'Robot: {msg["say"]}')
            if self.speak:
                subprocess.Popen(['say', msg['say']])

    def send(self, **event):
        event['t'] = time.time()
        with self.lock:
            if self.conn is None:
                return False
            try:
                self.conn.sendall((json.dumps(event) + '\n').encode())
                return True
            except OSError:
                self.conn = None
                return False


class FaceId:
    """Local face recognition: OpenCV LBPH on face crops enrolled on this computer."""

    def __init__(self, threshold):
        self.threshold, self.names, self.model = threshold, [], None
        if not hasattr(cv2, 'face'):
            print('[face] opencv-contrib-python is not installed: detection only')
            return
        samples, labels = [], []
        if os.path.isdir(FACE_DIR):
            for name in sorted(os.listdir(FACE_DIR)):
                d = os.path.join(FACE_DIR, name)
                if not os.path.isdir(d):
                    continue
                for f in os.listdir(d):
                    img = cv2.imread(os.path.join(d, f), cv2.IMREAD_GRAYSCALE)
                    if img is not None:
                        samples.append(cv2.resize(img, (120, 120)))
                        labels.append(len(self.names))
                self.names.append(name)
        if samples:
            self.model = cv2.face.LBPHFaceRecognizer_create()
            self.model.train(samples, np.array(labels))
            print(f'[face] enrolled users: {self.names} ({len(samples)} samples)')
        else:
            print('[face] nobody enrolled yet (run with --enroll <name>)')

    def identify(self, gray_crop):
        if self.model is None:
            return None, None
        label, dist = self.model.predict(cv2.resize(gray_crop, (120, 120)))
        return (self.names[label], dist) if dist < self.threshold else (None, dist)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--camera', type=int, default=0)
    ap.add_argument('--port', type=int, default=8765)
    ap.add_argument('--bind', default='127.0.0.1',
                    help='address to listen on (Docker Desktop reaches 127.0.0.1 through '
                         'host.docker.internal; use 0.0.0.0 only if that fails)')
    ap.add_argument('--enroll', metavar='NAME', help='save face samples for NAME and exit')
    ap.add_argument('--speak', action='store_true', help='speak robot replies with macOS say')
    ap.add_argument('--min-hand-confidence', type=float, default=0.7)
    ap.add_argument('--face-threshold', type=float, default=70.0,
                    help='LBPH distance below which a face counts as the enrolled user')
    ap.add_argument('--no-window', action='store_true')
    a = ap.parse_args()

    cap = cv2.VideoCapture(a.camera)
    if not cap.isOpened():
        raise SystemExit('cannot open the webcam (macOS: System Settings > Privacy & '
                         'Security > Camera > allow Terminal / your IDE)')
    hands = mp.solutions.hands.Hands(max_num_hands=1, model_complexity=0,
                                     min_detection_confidence=a.min_hand_confidence,
                                     min_tracking_confidence=0.6)
    faces = mp.solutions.face_detection.FaceDetection(model_selection=0,
                                                      min_detection_confidence=0.6)
    link = None if a.enroll else Link(a.bind, a.port, a.speak)
    face_id = FaceId(a.face_threshold)
    tracker = GestureTracker()
    enrolled, present, present_since, absent_since = 0, False, None, None
    greeted = None
    last_label = ''
    if a.enroll:
        os.makedirs(os.path.join(FACE_DIR, a.enroll), exist_ok=True)
        print(f'Enrolling "{a.enroll}": look at the camera, move your head slightly...')
    else:
        print(f'Listening for the robot bridge on {a.bind}:{a.port}. Press q in the window '
              'to quit.')
    while True:
        ok, frame = cap.read()
        if not ok:
            time.sleep(0.05)
            continue
        frame = cv2.flip(frame, 1)                       # mirror view
        rgb = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
        h, w = frame.shape[:2]
        now = time.monotonic()

        # ---- face: presence, optional recognition
        fr = faces.process(rgb)
        name = None
        if fr.detections:
            bb = fr.detections[0].location_data.relative_bounding_box
            x0, y0 = max(0, int(bb.xmin * w)), max(0, int(bb.ymin * h))
            x1, y1 = min(w, int((bb.xmin + bb.width) * w)), min(h, int((bb.ymin + bb.height) * h))
            if x1 - x0 > 40 and y1 - y0 > 40:
                gray = cv2.cvtColor(frame[y0:y1, x0:x1], cv2.COLOR_BGR2GRAY)
                if a.enroll:
                    if enrolled % 3 == 0:
                        cv2.imwrite(os.path.join(FACE_DIR, a.enroll, f'{enrolled // 3:03d}.png'),
                                    cv2.resize(gray, (120, 120)))
                    enrolled += 1
                    if enrolled >= 90:
                        print(f'saved 30 samples to hri/face_data/{a.enroll}/ (local only)')
                        break
                else:
                    name, _ = face_id.identify(gray)
                cv2.rectangle(frame, (x0, y0), (x1, y1), (0, 200, 0), 2)
                cv2.putText(frame, name or 'face', (x0, y0 - 6), cv2.FONT_HERSHEY_SIMPLEX, 0.6,
                            (0, 200, 0), 2)
            present_since = present_since or now
            absent_since = None
            if link and not present and now - present_since > 0.7:
                present = True
                link.send(type='face', event='present')
            if link and present and name and name != greeted:
                greeted = name
                link.send(type='face', event='recognized', name=name)
        else:
            present_since = None
            absent_since = absent_since or now
            if link and present and now - absent_since > 3.0:
                present, greeted = False, None
                link.send(type='face', event='absent')

        # ---- hand gestures
        if not a.enroll:
            hr = hands.process(rgb)
            lm = None
            if hr.multi_hand_landmarks and \
                    hr.multi_handedness[0].classification[0].score >= a.min_hand_confidence:
                pts = hr.multi_hand_landmarks[0].landmark
                lm = [(p.x, p.y) for p in pts]
                mp.solutions.drawing_utils.draw_landmarks(
                    frame, hr.multi_hand_landmarks[0], mp.solutions.hands.HAND_CONNECTIONS)
            g = tracker.update(lm)
            if g:
                last_label = g
                sent = link.send(type='gesture', name=g,
                                 confidence=round(hr.multi_handedness[0].classification[0].score, 2))
                print(f'gesture: {g}' + ('' if sent else '  (robot bridge not connected)'))
            cv2.putText(frame, f'gesture: {last_label}', (10, 28), cv2.FONT_HERSHEY_SIMPLEX, 0.8,
                        (0, 0, 255) if last_label == 'fist' else (255, 255, 255), 2)
            if link and link.last_say:
                cv2.putText(frame, link.last_say[:70], (10, h - 14), cv2.FONT_HERSHEY_SIMPLEX,
                            0.55, (255, 255, 0), 2)
        if not a.no_window:
            cv2.imshow('HRI webcam (q = quit)', frame)
            if cv2.waitKey(1) & 0xFF == ord('q'):
                break
    cap.release()
    cv2.destroyAllWindows()


if __name__ == '__main__':
    main()
