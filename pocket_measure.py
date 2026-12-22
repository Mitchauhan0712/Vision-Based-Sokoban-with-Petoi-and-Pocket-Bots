"""
pocket_measure.py - reads the marker in a recording of pocket_record.py:   python pocket_measure.py runs/pocket_... [--robot 4]
Writes track.csv: time, x, y in crossings from the bottom-left corner, heading in degrees (0 = east, 90 = north).
"""
import argparse, csv, json, math, os
import cv2
import numpy as np
import track as T

ap = argparse.ArgumentParser()
ap.add_argument("folder")
ap.add_argument("--robot", type=int, default=4)
a = ap.parse_args()
origin = np.array(json.load(open(os.path.join(a.folder, "origin.json"))))
M = cv2.getPerspectiveTransform(np.float32(json.load(open("pocket_corners.json"))), np.float32([[0, 0], [4, 0], [4, 3], [0, 3]]))
times = [float(q) for q in open(os.path.join(a.folder, "times.csv")).read().split()]
cap, det, rows, n = cv2.VideoCapture(os.path.join(a.folder, "raw.avi")), T.make_pocketbot_detector(), [], 0
for t in times:
    ok, f = cap.read()
    if not ok:
        break
    n += 1
    g = cv2.resize(cv2.cvtColor(f, cv2.COLOR_BGR2GRAY), None, fx=2, fy=2, interpolation=cv2.INTER_CUBIC)
    for m in T.find_aruco(g, det, 20):
        if m["id"] == a.robot:
            q = cv2.perspectiveTransform((m["corners"] / 2 + origin).astype(np.float32).reshape(-1, 1, 2), M).reshape(-1, 2)
            c, u = q.mean(0), q[0] + q[1] - q[2] - q[3]
            rows.append([round(t, 3), round(float(c[0]), 3), round(float(c[1]), 3), round(math.degrees(math.atan2(u[1], u[0])) % 360, 1)])
            break
with open(os.path.join(a.folder, "track.csv"), "w", newline="") as f:
    csv.writer(f).writerows([["t", "x", "y", "heading"]] + rows)
print(f"{n} pictures, marker {a.robot} read in {len(rows)}")
