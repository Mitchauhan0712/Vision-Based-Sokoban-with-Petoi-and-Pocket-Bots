"""
pocket_record.py - films a Pocketbot run with the ceiling camera and measures from the marker how far the robot turns and drives.

  python pocket_record.py --robot 4 --seconds 75     start it, wait for "PRESS NOW", then press the button on the robot
Writes runs/pocket_<time>/raw.avi + times.csv; pocket_measure.py makes track.csv from them.
"""
import argparse, json, os, time
import cv2
import numpy as np
import track as T

ap = argparse.ArgumentParser()
ap.add_argument("--robot", type=int, default=4)
ap.add_argument("--seconds", type=float, default=75)
ap.add_argument("--camera", type=int, default=T.CAMERA_INDEX)
a = ap.parse_args()
with open("pocket_corners.json") as f:                 # full-picture pixels of the crossings (0,0), (4,0), (4,3), (0,3)
    corners = np.float32(json.load(f))
x0, y0 = np.maximum(corners.min(0) - 90, 0).astype(int)
x1, y1 = (corners.max(0) + 90).astype(int)
cap = cv2.VideoCapture(a.camera, cv2.CAP_DSHOW)
cap.set(cv2.CAP_PROP_FRAME_WIDTH, T.REQUEST_W)
cap.set(cv2.CAP_PROP_FRAME_HEIGHT, T.REQUEST_H)
t0 = time.time()
while time.time() - t0 < 4:                            # autofocus
    cap.read()
out = os.path.join("runs", "pocket_" + time.strftime("%Y%m%d_%H%M%S"))
os.makedirs(out)
raw, log = os.path.join(out, "raw.avi"), open(os.path.join(out, "times.csv"), "w", buffering=1)
vw, n, t0 = cv2.VideoWriter(raw, cv2.VideoWriter_fourcc(*"MJPG"), 30, (int(x1 - x0), int(y1 - y0))), 0, time.time()
json.dump([int(x0), int(y0)], open(os.path.join(out, "origin.json"), "w"))
print("PRESS NOW", flush=True)
try:                                                   # every picture is saved at once: stopping early loses nothing
    while time.time() - t0 < a.seconds and not os.path.exists("stop_recording"):
        ok, f = cap.read()
        if ok:
            vw.write(f[y0:y1, x0:x1])
            log.write(f"{time.time() - t0:.3f}\n")
            n += 1
finally:
    vw.release()
    log.close()
    cap.release()
print(f"{out}: {n} pictures in {time.time() - t0:.0f} s. Measure with:  python pocket_measure.py {out}")
