"""
board_photo.py - a SHARP photo of the board for the Pocketbot program, from the camera of the Petoi.

  python board_photo.py               camera 0, cut to the Petoi's field   ->  board.jpg  (and the whole picture: board_full.jpg)
  python board_photo.py --pick        draw a box around the field with the mouse, then press Enter
  python board_photo.py --camera 1    another camera

It uses the same camera settings as the Petoi program, waits until the autofocus is ready, and enlarges the field 2 x.
Close the Petoi program first: only one program can use the camera.
"""
import argparse
import json
import os
import sys
import time

import cv2
import numpy as np

import track as T

HERE = os.path.dirname(os.path.abspath(__file__))
MARGIN = 1.1                     # cells of floor around the grid
SCALE = 2.0
SHARP = 300                      # a blurred picture has less than 20, a sharp one about 2000


def sharpness(img):
    return float(cv2.Laplacian(cv2.cvtColor(img, cv2.COLOR_BGR2GRAY), cv2.CV_64F).var())


def petoi_field(shape):
    """The rectangle around the grid from the Petoi's calibration: x, y, w, h (None without calibration)."""
    newer = os.path.join(HERE, "pocket_corners.json")            # corners measured for the Pocketbot runs, if newer than the calibration
    old = os.path.join(HERE, T.CALIB_FILE)
    if os.path.exists(newer) and (not os.path.exists(old) or os.path.getmtime(newer) > os.path.getmtime(old)):
        with open(newer) as f:
            c = np.float32(json.load(f))
        cell = (c[:, 0].max() - c[:, 0].min()) / T.GRID_COLS
        x0, y0 = np.maximum(c.min(0) - MARGIN * cell, 0).astype(int)
        x1, y1 = np.minimum(c.max(0) + MARGIN * cell, [shape[1], shape[0]]).astype(int)
        return int(x0), int(y0), int(x1 - x0), int(y1 - y0)
    cal = T.Calibration.load(old)
    if not cal.ok:
        return None
    m, c = MARGIN, cal.cell_cm or 1.0
    q = np.float32([[-m, -m], [T.GRID_COLS + m, -m], [T.GRID_COLS + m, T.GRID_ROWS + m], [-m, T.GRID_ROWS + m]]) * c
    p = cv2.perspectiveTransform(q.reshape(-1, 1, 2), np.linalg.inv(cal.H)).reshape(-1, 2)
    x0, y0 = np.maximum(p.min(0), 0).astype(int)
    x1, y1 = np.minimum(p.max(0), [shape[1], shape[0]]).astype(int)
    return (int(x0), int(y0), int(x1 - x0), int(y1 - y0)) if x1 - x0 > 50 and y1 - y0 > 50 else None


def take(camera, seconds=12.0):
    """Wait until the picture is sharp and does not get sharper any more; return the sharpest of the last frames."""
    cap = cv2.VideoCapture(camera, cv2.CAP_DSHOW)
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, T.REQUEST_W)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, T.REQUEST_H)
    t0, last, best = time.time(), [], None
    try:
        while time.time() - t0 < seconds:
            ok, f = cap.read()
            if not ok:
                if time.time() - t0 > 5 and best is None:
                    break
                continue
            s = sharpness(f)
            last = (last + [s])[-20:]
            if time.time() - t0 > 3.0:                          # the autofocus needs about 3 seconds
                if best is None or s > best[0]:
                    best = (s, f.copy())
                if len(last) == 20 and min(last) > SHARP and max(last) < 1.15 * min(last):
                    break
    finally:
        cap.release()
    if best is None:
        sys.exit(f"camera {camera} gives no picture. Is it plugged in? Is the Petoi program still open?")
    return best


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--camera", type=int, default=T.CAMERA_INDEX)
    ap.add_argument("--pick", action="store_true")
    ap.add_argument("--out", default=os.path.join(HERE, "board.jpg"))
    a = ap.parse_args()
    print("waiting for the autofocus ...")
    s, full = take(a.camera)
    root, ext = os.path.splitext(a.out)
    cv2.imwrite(root + "_full" + ext, full, [cv2.IMWRITE_JPEG_QUALITY, 97])
    box = None if a.pick else petoi_field(full.shape)
    if a.pick:
        fit = min(1.0, 1400 / full.shape[1], 780 / full.shape[0])
        r = cv2.selectROI("draw a box around the field, then Enter", cv2.resize(full, None, fx=fit, fy=fit), showCrosshair=False)
        cv2.destroyAllWindows()
        box = tuple(int(v / fit) for v in r) if r[2] > 10 and r[3] > 10 else None
    if box is None:
        print("no field chosen: the whole picture is used")
        box = (0, 0, full.shape[1], full.shape[0])
    x, y, w, h = box
    view = cv2.resize(full[y:y + h, x:x + w], None, fx=SCALE, fy=SCALE, interpolation=cv2.INTER_CUBIC)
    cv2.imwrite(a.out, view, [cv2.IMWRITE_JPEG_QUALITY, 97])
    print(f"{a.out}   {view.shape[1]} x {view.shape[0]} px, sharpness {s:.0f} ({'good' if s > SHARP else 'BLURRED: clean the lens, add light, try again'})")
    found = [m["id"] for m in T.find_aruco(cv2.cvtColor(view, cv2.COLOR_BGR2GRAY), T.make_pocketbot_detector(), 20) if m["id"] in T.POCKETBOT_IDS]
    print("Pocketbot markers in the photo: " + (", ".join(map(str, sorted(found))) if found else
          "NONE. Put the numbered marker on every Pocketbot, arrow to its front"))


if __name__ == "__main__":
    main()
