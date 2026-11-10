#!/usr/bin/env python3
"""Stand-in for hri/hri_webcam.py for tests inside the container: a TCP server that sends
scripted events to hri_bridge (run the bridge with -p host:=127.0.0.1).
    python3 fake_hri_events.py <delay_s>:<gesture|face:event[:name]> ...
e.g. python3 fake_hri_events.py 5:wave 20:fist"""
import json
import socket
import sys
import time

srv = socket.socket()
srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
srv.bind(('127.0.0.1', 8765))
srv.listen(1)
conn, _ = srv.accept()
conn.settimeout(0.2)
print('bridge connected', flush=True)
import os
while os.environ.get('HRI_TRIGGER') and not os.path.exists(os.environ['HRI_TRIGGER']):
    time.sleep(0.2)          # delays count from the moment the trigger file appears
t0 = time.time()
for item in sys.argv[1:]:
    delay, what = item.split(':', 1)
    time.sleep(max(0.0, float(delay) - (time.time() - t0)))
    if what.startswith('face:'):
        p = what.split(':')
        ev = {'type': 'face', 'event': p[1], 'name': p[2] if len(p) > 2 else None}
    else:
        ev = {'type': 'gesture', 'name': what, 'confidence': 0.95}
    conn.sendall((json.dumps(ev) + '\n').encode())
    print(f't+{time.time() - t0:.0f}s sent {ev}', flush=True)
    try:
        time.sleep(0.5)
        print('  reply:', conn.recv(4096).decode().strip(), flush=True)
    except OSError:
        pass
time.sleep(1)
