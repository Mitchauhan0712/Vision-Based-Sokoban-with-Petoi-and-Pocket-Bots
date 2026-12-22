"""
align_grid.py - fits the Petoi's grid to the black lines in a new photo (use it after the camera was moved a LITTLE).
  python align_grid.py            check only          python align_grid.py --save     also write calibration.json + roi.json
The old files are kept in calibration_backup/. If the camera moved a lot, use  python camera_setup.py  instead (it also measures where the lens is).
"""
import json, os, shutil, sys, time
import cv2
import numpy as np
import board_photo, track as T

s, f = board_photo.take(T.CAMERA_INDEX)
g = cv2.GaussianBlur(cv2.cvtColor(f, cv2.COLOR_BGR2GRAY), (5, 5), 0).astype(np.float32)
P = [(i + t, j) for j in range(4) for i in range(4) for t in np.linspace(.3, .7, 9)] + [(i, j + t) for i in range(5) for j in range(3) for t in np.linspace(.3, .7, 9)]
P = np.float32(P)                                          # points on the black dashes between the crossings
N = np.float32([(0, .22)] * (16 * 9) + [(.22, 0)] * (15 * 9))      # beside them it must be bright
G = np.float32([[0, 0], [4, 0], [4, 3], [0, 3]])


def score(c):
    M = cv2.getPerspectiveTransform(G, np.float32(c))
    def look(q):
        q = cv2.perspectiveTransform(q.reshape(-1, 1, 2), M).reshape(-1, 2)
        return cv2.remap(g, q[:, 0], q[:, 1], cv2.INTER_LINEAR).ravel()
    inside = (P + N)[:, 0] <= 4, (P + N)[:, 1] <= 3
    side = np.where((inside[0] & inside[1])[:, None], P + N, P - N).astype(np.float32)
    d = look(side) - look(P)
    return float(np.clip(d, 0, 90).mean()), d


with open("pocket_corners.json") as h:
    q = json.load(h)
c = np.float32([q[3], q[2], q[1], q[0]])                   # TL TR BR BL
best = max(((score(c + [dx, dy])[0], dx, dy) for dx in range(-30, 31, 3) for dy in range(-30, 31, 3)))
c = c + np.float32(best[1:])
for step in (4, 2, 1, .5, .25):
    for _ in range(12):
        old = score(c)[0]
        for k in range(8):
            for sg in (step, -step):
                t = c.copy(); t[k // 2, k % 2] += sg
                if score(t)[0] > score(c)[0]: c = t
        if score(c)[0] - old < 1e-3: break
v, d = score(c)
good = float((d > 40).mean())
print("corners TL TR BR BL:", c.round(1).tolist(), f"| {100 * good:.0f} % of the {len(P)} test points lie on black lines")
cal = T.Calibration.from_corners(c, 9.0)
roi = [int(k) for k in T.auto_roi(cal, f.shape)]
# the floor ends at the white skirting board: below it the glass mirrors robots and cylinders. Cut the picture there.
b0 = int(max(c[2, 1], c[3, 1]) + 45)
row = np.median(g[:, int(c[3, 0]):int(c[2, 0])], axis=1)
wall = next((r for r in range(b0, len(row) - 12) if row[r:r + 12].min() > 130), None)
if wall and wall > roi[1] + 200:
    roi[3] = min(roi[3], wall - roi[1])
view = f.copy(); T.draw_lattice(view, cal, [0, 0], 1.0); x, y, w, hh = roi
cv2.imwrite("grid_check.jpg", view[y:y + hh, x:x + w])
if good < .85:
    sys.exit("NOT GOOD ENOUGH: nothing saved. Is the field empty and in the picture? Otherwise press c in manual.py and click the corners.")
if "--save" in sys.argv:
    b = os.path.join("calibration_backup", time.strftime("%Y%m%d_%H%M%S")); os.makedirs(b)
    for n in ("calibration.json", "roi.json", "pocket_corners.json"):
        if os.path.exists(n): shutil.copy2(n, b)
    json.dump(c[::-1].tolist(), open("pocket_corners.json", "w")); json.dump(roi, open(T.ROI_FILE, "w")); cal.save()
    print("saved. Old files:", b)
