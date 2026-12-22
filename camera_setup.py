"""
camera_setup.py - use this whenever the CAMERA was moved: aim it, click four corners, done.

  python camera_setup.py

 1. AIM     live picture. Tilt the camera until the field lies inside the green frame. Then press SPACE.
 2. CLICK   the four corner crossings of the field: top left, top right, bottom right, bottom left (Backspace = undo).
 3. The program fits the grid to the black lines, measures from the leaning blue cylinders where the lens is, and shows the result.
    ENTER = save      r = click again      q = quit without saving

Have 3 or more BLUE CYLINDERS standing in the picture (on the field or beside it), otherwise the lens position cannot be measured.
Close manual.py / track.py first. The old settings are kept in calibration_backup/.
"""
import json
import os
import shutil
import sys
import time

import cv2
import numpy as np

import track as T

CELL_CM = 9.0
WANT_ABOVE, WANT_BELOW = 2.5, 1.0                          # squares of floor the picture should show above / below the field
G4 = np.float32([[0, 0], [4, 0], [4, 3], [0, 3]])          # TL TR BR BL
_t = np.linspace(.3, .7, 9)
ON = np.float32([(i + t, j) for j in range(4) for i in range(4) for t in _t] + [(i, j + t) for i in range(5) for j in range(3) for t in _t])
OFF = np.float32([(0, .22)] * (16 * 9) + [(.22, 0)] * (15 * 9))
_in = ((ON + OFF)[:, 0] <= 4) & ((ON + OFF)[:, 1] <= 3)
SIDE = np.where(_in[:, None], ON + OFF, ON - OFF).astype(np.float32)


def grey(img):
    return cv2.GaussianBlur(cv2.cvtColor(img, cv2.COLOR_BGR2GRAY), (5, 5), 0).astype(np.float32)


def score(g, c):
    """How well do the black dashes of the print lie under this grid? (mean contrast, share of the test points on black)"""
    M = cv2.getPerspectiveTransform(G4, np.float32(c))

    def look(q):
        q = cv2.perspectiveTransform(q.reshape(-1, 1, 2), M).reshape(-1, 2)
        return cv2.remap(g, q[:, 0], q[:, 1], cv2.INTER_LINEAR).ravel()
    d = look(SIDE) - look(ON)
    return float(np.clip(d, 0, 90).mean()), float((d > 40).mean())


def fit_grid(img, c, reach=15):
    """c: roughly the four corner crossings (TL TR BR BL). -> (corners, share on black)"""
    g, c = grey(img), np.float32(c)
    _, dx, dy = max((score(g, c + np.float32([dx, dy]))[0], dx, dy) for dx in range(-reach, reach + 1, 3) for dy in range(-reach, reach + 1, 3))
    c = c + np.float32([dx, dy])
    for step in (4, 2, 1, .5, .25):
        for _ in range(12):
            old = score(g, c)[0]
            for k in range(8):
                for s in (step, -step):
                    t = c.copy()
                    t[k // 2, k % 2] += s
                    if score(g, t)[0] > score(g, c)[0]:
                        c = t
            if score(g, c)[0] - old < 1e-3:
                break
    return c, score(g, c)[1]


def lens_point(img, bottom):
    """The floor point under the lens, from the directions in which the standing blue cylinders lean. -> ((x, y) or None, remark)"""
    h = cv2.cvtColor(img, cv2.COLOR_BGR2HSV)
    m = cv2.morphologyEx(cv2.inRange(h, (95, 60, 90), (130, 255, 255)), cv2.MORPH_OPEN, np.ones((5, 5), np.uint8))
    rows = []
    for c in cv2.findContours(m, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)[0]:
        a = cv2.contourArea(c)
        if not 350 < a < 4000 or a / cv2.contourArea(cv2.convexHull(c)) < .88:
            continue
        k = cv2.moments(c)
        x, y = k["m10"] / a, k["m01"] / a
        w, v = np.linalg.eigh(np.array([[k["mu20"], k["mu11"]], [k["mu11"], k["mu02"]]]) / a)
        e = (w[1] / max(w[0], 1e-6)) ** .5
        if y < bottom and e > 1.06:                        # below that line: mirror images in the glass
            rows.append((x, y, -v[1, 1], v[0, 1], min(e - 1, 1)))
    if len(rows) < 3:
        return None, f"only {len(rows)} leaning blue cylinders seen, 3 are needed"

    def solve(rs):
        p = np.array([img.shape[1] / 2, img.shape[0] / 2])
        for _ in range(4):
            S, b = np.zeros((2, 2)), np.zeros(2)
            for x, y, nx, ny, e in rs:
                n = np.array([nx, ny])
                q = e ** 2 / max(((x - p[0]) ** 2 + (y - p[1]) ** 2), 900.0)
                S, b = S + q * np.outer(n, n), b + q * n * (n @ [x, y])
            if np.linalg.cond(S) > 1e5:
                return None
            p = np.linalg.solve(S, b)
        return p
    p, others = solve(rows), [solve(rows[:i] + rows[i + 1:]) for i in range(len(rows))]
    if p is None or any(o is None for o in others):
        return None, "the cylinders stand too much in one line: spread them out"
    spread = max(float(np.linalg.norm(o - p)) for o in others)
    if spread > 120:
        return None, f"the cylinders do not agree ({spread:.0f} px): put them straight and spread them out"
    return [round(float(v)) for v in p], f"{len(rows)} cylinders agree within {spread:.0f} px"


def lens_from_before(cal):
    """Tilting the camera hardly moves the lens: the floor point under it stays the same place on the FIELD. Old point -> new picture."""
    try:
        old, p = T.Calibration.load(), json.load(open(T.CAMERA_FILE))["ground_px"]
        q = cv2.perspectiveTransform(np.float32([[old.to_cm([p])[0] / old.cell_cm * cal.cell_cm]]), np.linalg.inv(cal.H))[0][0]
        return [round(float(v)) for v in q]
    except (OSError, KeyError, TypeError, ValueError):
        return None


def crop(img, cal, c):
    """The part of the picture the Petoi program uses: without the mirror images below the white skirting board."""
    roi = [int(v) for v in T.auto_roi(cal, img.shape)]
    g, b0 = grey(img), int(max(c[2][1], c[3][1]) + 45)
    row = np.median(g[:, int(c[3][0]):int(c[2][0])], axis=1)
    wall = next((r for r in range(b0, len(row) - 12) if row[r:r + 12].min() > 130), None)
    if wall and wall > roi[1] + 200:
        roi[3] = min(roi[3], wall - roi[1])
    return roi


def save(c, roi, cal, lens):
    b = os.path.join("calibration_backup", time.strftime("%Y%m%d_%H%M%S"))
    os.makedirs(b)
    for n in ("calibration.json", "roi.json", "pocket_corners.json", "camera.json"):
        if os.path.exists(n):
            shutil.copy2(n, b)
    json.dump(np.float32(c)[::-1].tolist(), open("pocket_corners.json", "w"))
    json.dump(roi, open(T.ROI_FILE, "w"))
    cal.save()
    if lens is not None:
        d = json.load(open(T.CAMERA_FILE)) if os.path.exists(T.CAMERA_FILE) else {}
        d["ground_px"], d["ground_note"] = lens, time.strftime("measured by camera_setup.py on %d %b %Y %H:%M from the leaning cylinders")
        json.dump(d, open(T.CAMERA_FILE, "w"), indent=1)
    return b


def label(img, *lines):
    for i, s in enumerate(lines):
        for col, w in (((0, 0, 0), 7), ((0, 255, 255), 2)):
            cv2.putText(img, s, (20, 45 + 38 * i), cv2.FONT_HERSHEY_SIMPLEX, 1.0, col, w, cv2.LINE_AA)


def main():
    cap = cv2.VideoCapture(T.CAMERA_INDEX, cv2.CAP_DSHOW)
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, T.REQUEST_W)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, T.REQUEST_H)
    win, pts, scale = "camera setup", [], 0.7
    cv2.namedWindow(win, cv2.WINDOW_AUTOSIZE)

    def show(im):
        cv2.imshow(win, cv2.resize(im, None, fx=scale, fy=scale, interpolation=cv2.INTER_AREA))
        return cv2.waitKey(20) & 0xFF
    cv2.setMouseCallback(win, lambda e, x, y, *_: pts.append((x / scale, y / scale)) if e == cv2.EVENT_LBUTTONDOWN and len(pts) < 4 else None)
    img, fails = None, 0
    while True:                                            # 1. aim
        ok, f = cap.read()
        if not ok:
            fails += 1
            if fails > 100:
                sys.exit("The camera gives no picture. Close manual.py / track.py and check the cable.")
            continue
        img, v = f, f.copy()
        x0, y0, x1, y1 = 725, 270, 1285, 690               # the field is about 390 x 300 px + paper: room above, the wall stays below
        cv2.rectangle(v, (x0, y0), (x1, y1), (0, 220, 0), 4)
        label(v, "1. Tilt the camera until the FIELD lies inside the green frame.", "Then let go, wait 3 seconds and press SPACE.   q = quit")
        pts.clear()
        k = show(v)
        if k in (ord("q"), 27):
            return
        if k == 32:
            break
    while True:                                            # 2. click, 3. fit
        t0 = time.time()
        while time.time() - t0 < 1.0:
            ok, f = cap.read()
            img = f if ok else img
        pts.clear()
        while len(pts) < 4:
            v = img.copy()
            for p in pts:
                cv2.circle(v, (int(p[0]), int(p[1])), 8, (0, 0, 255), 3)
            label(v, f"2. Click the corner crossing {('TOP LEFT', 'TOP RIGHT', 'BOTTOM RIGHT', 'BOTTOM LEFT')[min(3, len(pts))]}", "Backspace = undo   q = quit")
            k = show(v)
            if k == 8 and pts:
                pts.pop()
            if k in (ord("q"), 27):
                return
        c, good = fit_grid(img, pts)
        cal = T.Calibration.from_corners(c, CELL_CM)
        roi = crop(img, cal, c)
        lens, remark = lens_point(img, roi[1] + roi[3])
        before = lens_from_before(cal)
        if lens is None and before is not None:
            lens, remark = before, "taken from the last setup (" + remark + ")"
        elif lens is not None and before is not None and np.hypot(lens[0] - before[0], lens[1] - before[1]) > 150:
            remark += " - but far from the last setup: was the camera also moved sideways?"
        cell = float(np.linalg.norm(c[3] - c[0])) / 3
        above, below = float(min(c[0][1], c[1][1])) / cell, (roi[1] + roi[3] - float(max(c[2][1], c[3][1]))) / cell
        print(f"grid: {100 * good:.0f} % of the test points on black lines | floor visible above {above:.1f}, below {below:.1f} squares | lens: {lens} ({remark})")
        v = img.copy()
        T.draw_lattice(v, cal, [0, 0], 1.0)
        cv2.rectangle(v, (roi[0], roi[1]), (roi[0] + roi[2], roi[1] + roi[3]), (255, 200, 0), 3)
        if lens:
            cv2.drawMarker(v, tuple(lens), (255, 0, 255), cv2.MARKER_CROSS, 50, 4)
        ok_grid = good >= .80
        label(v, "3. " + ("GRID OK" if ok_grid else "GRID NOT OK: press r and click again") + f" ({100 * good:.0f} %)",
              f"free floor above the field: {above:.1f} squares" + ("" if above >= WANT_ABOVE else f"  (better {WANT_ABOVE}: q and tilt more)"),
              "lens: " + (remark if lens else "NOT MEASURED - " + remark),
              ("ENTER = save   " if ok_grid else "") + "r = click again   q = quit")
        while True:
            k = show(v)
            if k in (ord("q"), 27):
                return
            if k == ord("r"):
                break
            if k in (13, 10) and ok_grid:
                print("saved. Old settings:", save(c, roi, cal, lens))
                if lens is None:
                    print("WARNING: the lens position is still the OLD one. Put 3 blue cylinders up, spread out, and run this again before gripping.")
                return


if __name__ == "__main__":
    if {"-h", "--help"} & set(sys.argv):
        sys.exit(__doc__)
    main()
    cv2.destroyAllWindows()
