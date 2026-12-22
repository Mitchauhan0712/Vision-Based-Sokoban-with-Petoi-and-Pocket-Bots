"""
track.py - find the robot and the objects with the PROFESSOR'S markers, no printing needed.

What it finds
  * PETOI      : the ArUco marker on its back (DICT_ARUCO_ORIGINAL, ID 150)  -> position + heading
  * OBJ-1, ... : the professor's coarse markers on the cylinders/cubes (thick black square
                 frame with one white square inside). These are NOT readable as ArUco,
                 so they are found by their SHAPE (position only, no ID).
  * POCKETBOTS : the ArUco markers 1-8 of the Pocketbot team (DICT_4X4_50, Sokoban_markers_A4.pdf) -> number + position + heading
  * DISC       : the blue disc (optional, found by colour + roundness)

The grid is found AUTOMATICALLY (nothing to click, nothing to measure): positions are in GRID CELLS,
origin = top-left corner of the grid, x to the right, y downwards (the grid is 4 x 3 cells).
The heading is in degrees: 0 = pointing right (+x), 90 = pointing down (+y).
If you know the real size of one cell, set CELL_CM below and positions will be in centimetres instead.

Keys (click the video window first)
  a   find the grid again automatically (done by itself on the first start)
  c   (manual alternative) click the 4 outer corners of the grid and type the size of ONE cell in cm
  o   ZOOM OUT: crop = the whole grid + a wide margin of floor around it (more area, zoom is set automatically)
  +/- zoom        r  choose the table crop by hand        g  show/hide the red grid dots
  s  save a picture        Esc  quit

Use it from other code:   tracker = WorkspaceTracker();  state = tracker.update(view, to_orig)
"""
import itertools
import json
import math
import os

import cv2
import numpy as np

# ------------------------------------------------------------------ settings you may change
CAMERA_INDEX = 0                 # camera 0
REQUEST_W, REQUEST_H = 1920, 1080
ROI_FILE, CALIB_FILE = "roi.json", "calibration.json"

ARUCO_DICT = "DICT_ARUCO_ORIGINAL"
PETOI_ARUCO_ID = 150             # the marker the professor put on the Petoi
MIN_ARUCO_SIDE = 45              # px (in the zoomed view); smaller detections are false hits
PETOI_FRONT_OFFSET_DEG = 90      # marker "up" rotated by this = the robot's front (gripper side)

POCKETBOT_DICT, POCKETBOT_IDS = "DICT_4X4_50", range(1, 9)     # the numbered markers on the Pocketbots; the arrow on them = robot front
MARKER_FILE = "marker.json"       # written by identify_marker.py: which marker is on the robot and where its claw points
GRID_COLS, GRID_ROWS = 4, 3      # your grid has 4 columns x 3 rows of cells
CELL_CM = None                   # real size of one cell in cm if you know it; None = positions are in GRID CELLS
FRAME_MIN_SIDE, FRAME_MAX_SIDE = 40, 260   # px (zoomed view) of the professor's cylinder markers
DETECT_BLUE_DISC = True
TARGET_CELL_PX = 120             # the program zooms so that ONE grid cell is about this many pixels in the picture
ROI_MARGIN_CELLS = 3.5           # key o: crop = the grid plus this many cells of floor on every side


if os.path.exists(MARKER_FILE):                   # the marker on the robot was changed: use what identify_marker.py found
    try:
        _m = json.load(open(MARKER_FILE))
        ARUCO_DICT = _m.get("dict", ARUCO_DICT)
        PETOI_ARUCO_ID = int(_m.get("id", PETOI_ARUCO_ID))
        PETOI_FRONT_OFFSET_DEG = float(_m.get("front_offset_deg", PETOI_FRONT_OFFSET_DEG))
    except Exception as _e:
        print("marker.json could not be read:", _e)


# ------------------------------------------------------------------ detectors
def make_aruco_detector():
    p = cv2.aruco.DetectorParameters()
    p.minMarkerPerimeterRate = 0.02
    p.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
    d = cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, ARUCO_DICT))
    return cv2.aruco.ArucoDetector(d, p)


def find_aruco(gray, detector, min_side=None):
    """All ArUco markers that are big enough: list of dict(id, corners, centre, side)."""
    corners, ids, _ = detector.detectMarkers(gray)
    out = []
    if ids is None:
        return out
    for c, i in zip(corners, ids.flatten()):
        q = c.reshape(4, 2)
        side = float(np.linalg.norm(q[0] - q[1]))
        if side >= (MIN_ARUCO_SIDE if min_side is None else min_side):
            out.append(dict(id=int(i), corners=q, centre=q.mean(axis=0), side=side))
    return out


def claw_direction(bgr, centre, cell_px):
    """Where does the yellow arm point, seen from the marker? Degrees in the picture (0 = right, 90 = down) or None if it is not clear.
    Only the arm reaches 1.15 - 1.8 cells from the marker; legs and body do not. Checked on 204 pictures of 18 - 21 Dec: 170 clear ones,
    all within 15 degrees of the real direction."""
    r = int(1.9 * cell_px)
    x0, y0 = max(0, int(centre[0]) - r), max(0, int(centre[1]) - r)
    part = bgr[y0:int(centre[1]) + r, x0:int(centre[0]) + r]
    if part.size == 0:
        return None
    h = cv2.cvtColor(part, cv2.COLOR_BGR2HSV)
    ys, xs = np.nonzero(cv2.inRange(h, (10, 110, 90), (27, 255, 255)))
    dx, dy = xs + x0 - centre[0], ys + y0 - centre[1]
    d = np.hypot(dx, dy)
    k = (d > 1.15 * cell_px) & (d < 1.8 * cell_px)
    if k.sum() < 0.008 * cell_px ** 2:
        return None
    ux, uy = float((dx[k] / d[k]).mean()), float((dy[k] / d[k]).mean())
    return math.degrees(math.atan2(uy, ux)) if math.hypot(ux, uy) >= 0.85 else None


def make_pocketbot_detector():
    p = cv2.aruco.DetectorParameters()
    p.minMarkerPerimeterRate = 0.02
    p.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
    p.errorCorrectionRate = 0.0                    # 4x4 codes are short: accept only perfect ones, so nothing else becomes a Pocketbot
    return cv2.aruco.ArucoDetector(cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, POCKETBOT_DICT)), p)


def find_frame_markers(bgr, exclude_boxes=(), min_side=None, max_side=None, block=51):
    """The professor's coarse markers: a dark SQUARE frame that contains exactly ONE bright square."""
    lo = FRAME_MIN_SIDE if min_side is None else min_side
    hi = FRAME_MAX_SIDE if max_side is None else max_side
    gray = cv2.GaussianBlur(cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY), (5, 5), 0)
    bw = cv2.adaptiveThreshold(gray, 255, cv2.ADAPTIVE_THRESH_GAUSSIAN_C, cv2.THRESH_BINARY_INV, block, 12)
    bw = cv2.morphologyEx(bw, cv2.MORPH_CLOSE, np.ones((3, 3), np.uint8))
    cnts, hier = cv2.findContours(bw, cv2.RETR_TREE, cv2.CHAIN_APPROX_SIMPLE)
    if hier is None:
        return []
    hier = hier[0]
    found = []
    for i, c in enumerate(cnts):
        area = cv2.contourArea(c)
        if area < (lo ** 2) * 0.6 or area > hi ** 2:
            continue
        ap = cv2.approxPolyDP(c, 0.06 * cv2.arcLength(c, True), True)
        if len(ap) != 4 or not cv2.isContourConvex(ap):
            continue
        (cx, cy), (w, h), _ = cv2.minAreaRect(c)
        if min(w, h) < 1 or max(w, h) / min(w, h) > 1.35 or area / (w * h) < 0.80:
            continue
        side = (w + h) / 2.0
        if not (lo <= side <= hi):
            continue
        holes = [j for j in range(len(cnts)) if hier[j][3] == i and cv2.contourArea(cnts[j]) > 0.08 * area]
        if len(holes) != 1:
            continue
        ratio = cv2.contourArea(cnts[holes[0]]) / area
        if not (0.10 < ratio < 0.55):
            continue
        if any(abs(cx - bx) < bs and abs(cy - by) < bs for bx, by, bs in exclude_boxes):
            continue
        found.append(dict(centre=np.array([cx, cy]), side=side, quad=ap.reshape(4, 2).astype(np.float32)))
    found.sort(key=lambda d: -d["side"])
    keep = []
    for d in found:       # drop nested duplicates
        if all(np.linalg.norm(d["centre"] - k["centre"]) > 0.5 * k["side"] for k in keep):
            keep.append(d)
    return keep


def find_blue_blobs(bgr, exclude_boxes=(), area_range=(800, 20000)):
    """Blue things of ANY shape (a cylinder lying on its side, or one half covered by the claw is not round)."""
    hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
    mask = cv2.inRange(hsv, (95, 60, 90), (130, 255, 255))
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((5, 5), np.uint8))
    cnts, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    out = []
    for c in cnts:
        area = cv2.contourArea(c)
        if area < 0.5 * area_range[0] or area > area_range[1] * 1.5:
            continue
        m = cv2.moments(c)
        if m["m00"] == 0:
            continue
        x, y = m["m10"] / m["m00"], m["m01"] / m["m00"]
        if any(abs(x - bx) < bs and abs(y - by) < bs for bx, by, bs in exclude_boxes):
            continue
        out.append(dict(centre=np.array([x, y]), area=float(area)))
    return out


def find_blue_discs(bgr, exclude_boxes=(), area_range=(800, 20000)):
    hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
    mask = cv2.inRange(hsv, (95, 60, 90), (130, 255, 255))
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((5, 5), np.uint8))
    cnts, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    out = []
    for c in cnts:
        area = cv2.contourArea(c)
        per = cv2.arcLength(c, True)
        if area < area_range[0] or area > area_range[1] or per == 0:
            continue
        if 4 * math.pi * area / per ** 2 < 0.70:          # must be round (the Petoi's blue parts score ~0.5)
            hull = cv2.convexHull(c)                       # a jagged edge lowers that value: then the outline must be clearly round and full
            ha, hp = cv2.contourArea(hull), cv2.arcLength(hull, True)
            if ha <= 0 or hp <= 0 or 4 * math.pi * ha / hp ** 2 < 0.90 or area / ha < 0.90:
                continue
        (x, y), r = cv2.minEnclosingCircle(c)
        if any(abs(x - bx) < bs and abs(y - by) < bs for bx, by, bs in exclude_boxes):
            continue
        out.append(dict(centre=np.array([x, y]), radius=float(r)))
    return out


# ------------------------------------------------------------------ automatic grid finder
def _grid_marks(bgr):
    gray = cv2.GaussianBlur(cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY), (5, 5), 0)
    otsu, _ = cv2.threshold(gray, 0, 255, cv2.THRESH_BINARY + cv2.THRESH_OTSU)
    lmax = cv2.dilate(gray, np.ones((25, 25), np.uint8))
    dark = ((gray < 0.62 * otsu) & (lmax > 0.95 * otsu)).astype(np.uint8)       # black AND next to white paper
    dark = cv2.morphologyEx(dark, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
    n, lab, stats, cent = cv2.connectedComponentsWithStats(dark)
    out = []
    for i in range(1, n):
        x, y, w, h, a = stats[i]
        if a < 80 or not (14 <= max(w, h) <= 140) or max(w, h) > 2.4 * min(w, h):
            continue
        m = (lab[y:y + h, x:x + w] == i).astype(float)
        hh, ww = h // 2, w // 2
        q = [m[:hh, :ww].mean(), m[:hh, ww:].mean(), m[hh:, :ww].mean(), m[hh:, ww:].mean()]   # TL TR BL BR
        out.append(dict(x=x, y=y, w=w, h=h, a=int(a), c=cent[i], q=q, size=max(w, h)))
    return out


LAST_FIND = {}                       # what the last grid search saw (for the diagnostic in parallax_check / the error message)


def _find_grid_once(bgr, cols, rows):
    """(tuned for a picture about 1000 px wide) Find the printed grid automatically. The 4 corner marks are L-shaped (one empty quarter), the inner
    nodes are crosses. Returns dict(H (pixels -> cell units), corners, n_cross, rms) or None."""
    marks = _grid_marks(bgr)
    # corner class by which quarter is empty: empty BR -> TL corner, empty BL -> TR, empty TR -> BL, empty TL -> BR
    cls_of_empty = {3: 0, 2: 1, 0: 2, 1: 3}      # empty quarter BR->TL corner, BL->TR, TL->BR, TR->BL   (order TL TR BR BL)
    cand = {0: [], 1: [], 2: [], 3: []}
    for m in marks:
        if not (16 <= m["size"] <= 90) or max(m["w"], m["h"]) > 1.5 * min(m["w"], m["h"]):
            continue
        empty = [k for k in range(4) if m["q"][k] < 0.06]
        if len(empty) == 1 and all(m["q"][k] > 0.2 for k in range(4) if k != empty[0]):
            cand[cls_of_empty[empty[0]]].append(m)
    LAST_FIND.update(marks=len(marks), corners={k: len(v) for k, v in cand.items()})
    if any(len(v) == 0 for v in cand.values()):
        return None

    def node_centre(m, k):                                   # outer vertex of the L + half the arm thickness
        s = (m["w"] + m["h"]) / 2.0
        t = s - np.sqrt(max(s * s - m["a"], 0.0))
        x0, y0, x1, y1 = m["x"], m["y"], m["x"] + m["w"], m["y"] + m["h"]
        return np.array([[x0 + t / 2, y0 + t / 2], [x1 - t / 2, y0 + t / 2],
                         [x1 - t / 2, y1 - t / 2], [x0 + t / 2, y1 - t / 2]][k])         # TL TR BR BL

    dst4 = np.float32([[0, 0], [cols, 0], [cols, rows], [0, rows]])
    LAST_FIND["crosses"] = len([m for m in marks if 26 <= m["size"] <= 120 and max(m["w"], m["h"]) <= 1.25 * min(m["w"], m["h"])
                                and all(0.28 < v < 0.65 for v in m["q"])])
    crosses = [m for m in marks if 26 <= m["size"] <= 120 and max(m["w"], m["h"]) <= 1.25 * min(m["w"], m["h"])
               and all(0.28 < v < 0.65 for v in m["q"])]
    inner = [(i, j) for i in range(1, cols) for j in range(1, rows)]
    best = None
    for combo in itertools.product(*[cand[k][:4] for k in range(4)]):
        src4 = np.float32([node_centre(m, k) for k, m in enumerate(combo)])
        if not cv2.isContourConvex(src4.reshape(-1, 1, 2)):
            continue
        sizes = [m["size"] for m in combo]
        if max(sizes) > 1.35 * min(sizes):
            continue
        H = cv2.getPerspectiveTransform(src4, dst4)
        Hi = np.linalg.inv(H)
        # independent check: the inner crosses must sit where the lattice says
        src, dst, errs = list(src4), list(dst4), []
        for (i, j) in inner:
            p = cv2.perspectiveTransform(np.float32([[[i, j]]]), Hi)[0, 0]
            if crosses:
                dd = [np.linalg.norm(m["c"] - p) for m in crosses]
                k = int(np.argmin(dd))
                if dd[k] < 0.15 * np.linalg.norm(src4[1] - src4[0]) / cols:
                    errs.append(dd[k]); src.append(crosses[k]["c"]); dst.append(np.array([i, j], np.float32))
        n_cross = len(errs)
        area = cv2.contourArea(src4)
        score = n_cross * 1e7 + area
        if best is None or score > best["score"]:
            best = dict(score=score, src=np.array(src, np.float32), dst=np.array(dst, np.float32), n_cross=n_cross, corners=src4)
    if best is None or best["n_cross"] < 4:
        return None
    H, _ = cv2.findHomography(best["src"], best["dst"], 0)                 # refine with all matched nodes
    proj = cv2.perspectiveTransform(best["src"].reshape(-1, 1, 2), H).reshape(-1, 2)
    rms = float(np.sqrt(np.mean(np.sum((proj - best["dst"]) ** 2, 1))))     # in CELLS
    return dict(H=H, corners=best["corners"], n_cross=best["n_cross"], rms_cells=rms)


def find_grid(bgr, cols=GRID_COLS, rows=GRID_ROWS):
    """Same as above but works at any zoom: tries a few picture scales and uses the first that finds the grid.
    Returns dict(H = picture pixels -> grid cells, corners, n_cross, rms_cells) or None."""
    h0, w0 = bgr.shape[:2]
    for sc in (1.0, 0.5, 0.75, 1.5, 2.0, 2.5, 0.35, 0.25):
        if w0 * h0 * sc * sc > 11e6:                   # never blow a picture up beyond ~11 megapixels (memory, speed)
            continue
        im = bgr if sc == 1.0 else cv2.resize(bgr, None, fx=sc, fy=sc,
                                              interpolation=cv2.INTER_AREA if sc < 1 else cv2.INTER_CUBIC)
        r = _find_grid_once(im, cols, rows)
        if r is not None:
            r["H"] = r["H"] @ np.diag([sc, sc, 1.0])
            r["corners"] = r["corners"] / sc
            return r
    return None


# ------------------------------------------------------------------ calibration (pixels -> cm)
class Calibration:
    """Homography from ORIGINAL camera pixels to table centimetres (independent of crop/zoom)."""

    def __init__(self, H=None, cell_cm=None, unit="cm"):
        self.H, self.cell_cm, self.unit = H, cell_cm, unit

    @property
    def ok(self):
        return self.H is not None

    @staticmethod
    def from_corners(corners_px, cell_cm, cols=GRID_COLS, rows=GRID_ROWS):
        src = np.array(corners_px, np.float32)                                   # TL, TR, BR, BL in the picture
        w, h = cols * cell_cm, rows * cell_cm
        dst = np.array([[0, 0], [w, 0], [w, h], [0, h]], np.float32)
        return Calibration(cv2.getPerspectiveTransform(src, dst), cell_cm)

    def to_cm(self, pts_px):
        pts = np.array(pts_px, np.float32).reshape(-1, 1, 2)
        return cv2.perspectiveTransform(pts, self.H).reshape(-1, 2)

    def save(self, path=CALIB_FILE):
        json.dump(dict(H=self.H.tolist(), cell_cm=self.cell_cm, unit=self.unit), open(path, "w"))

    @staticmethod
    def load(path=CALIB_FILE):
        if os.path.exists(path):
            d = json.load(open(path))
            return Calibration(np.array(d["H"], np.float64), d.get("cell_cm"), d.get("unit", "cm"))
        return Calibration()


def calibrate_from_clicks(corners_view, to_orig, cell_cm=None, cols=GRID_COLS, rows=GRID_ROWS):
    """The 4 OUTER corners of the printed grid (order TL TR BR BL; fit_clicked_corners puts them in that order)."""
    pts = np.array([to_orig(np.array([c]))[0] for c in corners_view], np.float32)
    cal = Calibration.from_corners(pts, cell_cm if cell_cm else 1.0, cols=cols, rows=rows)
    cal.unit = "cm" if cell_cm else "cells"
    return cal


def auto_calibrate(read_view, roi, zoom, tries=40, need=8, cell_cm=None):
    """Find the grid in several live frames and build the pixels -> table mapping. read_view() returns the
    cropped + zoomed picture. Returns a Calibration (units: grid cells, or cm if cell_cm is given) or None."""
    lattice = np.array([[i, j] for i in range(GRID_COLS + 1) for j in range(GRID_ROWS + 1)], np.float32)
    found = []
    for _ in range(tries):
        g = find_grid(read_view())
        if g is not None:
            px = cv2.perspectiveTransform(lattice.reshape(-1, 1, 2), np.linalg.inv(g["H"])).reshape(-1, 2)
            found.append(px)
    if len(found) < need:
        print(f"auto-calibration: grid found in only {len(found)}/{tries} frames")
        return None
    arr = np.array(found)
    med = np.median(arr, axis=0)
    spread = float(np.max(np.linalg.norm(arr - med, axis=2)))
    if spread > 8:
        print(f"auto-calibration: grid position not stable (moves {spread:.0f}px) - is the camera or the paper moving?")
        return None
    orig = (med / zoom + np.array(roi[:2], np.float64)).astype(np.float32)
    H, _ = cv2.findHomography(orig, lattice, 0)
    if cell_cm:
        H = np.diag([cell_cm, cell_cm, 1.0]) @ H
    unit = "cm" if cell_cm else "cells"
    cal = Calibration(H, cell_cm or 1.0, unit)
    cal.save()
    print(f"auto-calibration OK ({len(found)}/{tries} frames, jitter {spread:.1f}px): positions are in {unit}, "
          f"grid = {GRID_COLS} x {GRID_ROWS} cells, saved to {CALIB_FILE}")
    return cal


def orig_cell_px(calib):
    """How many ORIGINAL camera pixels is one grid cell (measured in the middle of the grid)."""
    u = calib.cell_cm or 1.0
    pts = np.array([[GRID_COLS / 2 * u, GRID_ROWS / 2 * u], [(GRID_COLS / 2 + 1) * u, GRID_ROWS / 2 * u]], np.float32)
    o = cv2.perspectiveTransform(pts.reshape(-1, 1, 2), np.linalg.inv(calib.H)).reshape(-1, 2)
    return float(np.linalg.norm(o[1] - o[0]))


def auto_zoom(calib, target=None):
    """Zoom factor that makes one grid cell about TARGET_CELL_PX pixels in the working picture."""
    return float(np.clip((target or TARGET_CELL_PX) / max(orig_cell_px(calib), 1e-6), 0.4, 3.0))


def auto_roi(calib, frame_shape, margin=None):
    """Crop box = the whole grid plus `margin` cells of floor on every side (clipped to the camera picture)."""
    m = ROI_MARGIN_CELLS if margin is None else margin
    u = calib.cell_cm or 1.0
    pts = np.array([[-m * u, -m * u], [(GRID_COLS + m) * u, -m * u], [(GRID_COLS + m) * u, (GRID_ROWS + m) * u],
                    [-m * u, (GRID_ROWS + m) * u]], np.float32)
    o = cv2.perspectiveTransform(pts.reshape(-1, 1, 2), np.linalg.inv(calib.H)).reshape(-1, 2)
    h, w = frame_shape[:2]
    x0, y0 = max(0, int(np.floor(o[:, 0].min()))), max(0, int(np.floor(o[:, 1].min())))
    x1, y1 = min(w, int(np.ceil(o[:, 0].max()))), min(h, int(np.ceil(o[:, 1].max())))
    return [x0, y0, x1 - x0, y1 - y0]


# ------------------------------------------------------------------ tracker

# ------------------------------------------------------------------ parallax (idea from Bhargav's vision_sokoban, made self-calibrating)
CAMERA_FILE = "camera.json"


class Parallax:
    """Things that sit ABOVE the table (the Petoi's marker, a lifted cylinder) are seen shifted AWAY from the point under the lens:
        P_apparent = G + (P_floor - G) * H / (H - h)        (G = floor point under the lens, H = lens height, h = object height)
    and they look bigger than a flat object of the same size: apparent / true = H / (H - h). So h/H can be measured WITHOUT knowing H:
        k = h / H = 1 - (true size / cell size) / (apparent size in cells)
    camera.json  (all in cm, measured with a ruler):
        {"real_cell_cm": 7.5, "marker_side_cm": 4.0, "disc_diameter_cm": 3.8}
          real_cell_cm     distance between two grid line centres
          marker_side_cm   side of the BLACK square of the Petoi's ArUco marker
          disc_diameter_cm diameter of the cylinder's blue top
    Without the file nothing changes (k = 0)."""

    def __init__(self, path=CAMERA_FILE):
        s = {}
        try:
            if os.path.exists(path):
                s = json.load(open(path))
        except ValueError:
            s = {}
        self.cell_cm = s.get("real_cell_cm")
        self.marker_cm = s.get("marker_side_cm")
        self.disc_cm = s.get("disc_diameter_cm")
        self.ground_px = s.get("ground_px")       # the floor point under the lens in the full picture; None = the picture centre (camera looks straight down)
        # "marker_k": the marker's height / camera height, measured once from what the robots did: 15 put-downs of 3 robots (18 - 19 Dec) all
        # agree (2.07 ahead, 0.0 sideways) with 0.10, and the marker looks 5.55 cm wide instead of 5.0 cm, which is the same 10 %
        self.fixed = s.get("marker_k")
        self.enabled = bool(self.fixed) or bool(self.cell_cm and (self.marker_cm or self.disc_cm))
        self.k_marker, self.k_disc = float(self.fixed or 0.0), 0.0
        self._nm = self._nd = 0
        self.record = False                       # parallax_check.py switches this on: remember the apparent sizes although nothing is corrected
        self.last_marker_cells = self.last_disc_cells = None

    def k_from_size(self, true_cm, apparent_cells):
        if not (true_cm and self.cell_cm and apparent_cells and apparent_cells > 1e-6):
            return None
        return float(np.clip(1.0 - (true_cm / self.cell_cm) / apparent_cells, -0.05, 0.35))

    @staticmethod
    def _ema(old, new, n):
        a = max(0.04, 1.0 / (n + 1))                       # quick at the start, then slow and steady
        return old + a * (new - old)

    def feed_marker(self, apparent_cells):
        self.last_marker_cells = apparent_cells
        if self.fixed:
            return
        k = self.k_from_size(self.marker_cm, apparent_cells) if self.enabled else None
        if k is not None:
            self.k_marker = self._ema(self.k_marker, k, self._nm)
            self._nm += 1

    def feed_discs(self, apparent_cells_list):
        if apparent_cells_list:
            self.last_disc_cells = float(np.median(apparent_cells_list))
        if not (self.enabled and self.disc_cm and apparent_cells_list):
            return
        k = self.k_from_size(self.disc_cm, float(np.median(apparent_cells_list)))
        if k is not None:
            self.k_disc = self._ema(self.k_disc, k, self._nd)
            self._nd += 1

    @staticmethod
    def floor(p_table, ground, k):
        """Where the object REALLY is on the floor (table units), from where the camera sees it."""
        if ground is None or not k:
            return np.asarray(p_table, float)
        return np.asarray(ground, float) + (np.asarray(p_table, float) - np.asarray(ground, float)) * (1.0 - k)


class WorkspaceTracker:
    def __init__(self, calib=None):
        self.detector = make_aruco_detector()
        self.pocket_detector = make_pocketbot_detector()
        self.front_votes, self.front_fix = [], 0     # the marker is sometimes put on turned by 90 / 180 deg: the arm shows the real front
        self.calib = calib or Calibration.load()
        self._petoi_last = None            # last known Petoi position in the view: nothing there can be a cylinder marker
        self.parallax = Parallax()         # off unless camera.json exists
        self.frame_size = None             # (width, height) of the ORIGINAL camera picture; set by CameraVision: the lens is above its centre

    def update(self, view_bgr, to_orig):
        """view_bgr: the cropped+zoomed picture. to_orig(points_in_view)->points in original camera pixels.
        Returns a dict with 'petoi', 'objects', 'discs', 'other_aruco' (positions in cm if calibrated)."""
        gray = cv2.cvtColor(view_bgr, cv2.COLOR_BGR2GRAY)
        H_, W_ = view_bgr.shape[:2]

        # how many view pixels is one grid cell? (so sizes can be judged relative to the grid, at any zoom)
        cell_px = None
        if self.calib.ok:
            c0 = np.array([W_ / 2.0, H_ / 2.0])
            tab = self.calib.to_cm(to_orig(np.array([c0, c0 + [100.0, 0.0]])))
            d = float(np.linalg.norm(tab[1] - tab[0]))
            if d > 1e-9:
                cell_px = 100.0 * (self.calib.cell_cm or 1.0) / d

        need = max(18.0, 0.25 * cell_px) if cell_px else None
        arucos = find_aruco(gray, self.detector, min_side=need)
        # the marker can be missed at one picture size and be read easily at another (21 Dec: missed at zoom 1.27): try smaller and larger
        for sc in (0.79, 0.65, 1.5):
            if any(a["id"] == PETOI_ARUCO_ID for a in arucos):
                break
            g2 = cv2.resize(gray, None, fx=sc, fy=sc, interpolation=cv2.INTER_AREA if sc < 1 else cv2.INTER_CUBIC)
            for a in find_aruco(g2, self.detector, min_side=need * sc if need else MIN_ARUCO_SIDE * sc):
                if a["id"] == PETOI_ARUCO_ID:
                    arucos.append(dict(id=a["id"], corners=a["corners"] / sc, centre=a["centre"] / sc, side=a["side"] / sc))
                    break
        # all black / all white squares: an empty field of the grid was read as "marker 0"
        arucos = [a for a in arucos if a["id"] == PETOI_ARUCO_ID or not (ARUCO_DICT == "DICT_ARUCO_ORIGINAL" and a["id"] in (0, 1023))]
        boxes = [(a["centre"][0], a["centre"][1], a["side"]) for a in arucos]

        state = dict(petoi=None, objects=[], discs=[], blobs=[], other_aruco=[], pocketbots=[], cell_px=cell_px, view_size=(W_, H_))
        # the numbered Pocketbots. Their real marker is 0.33 cell wide
        lo, hi = (0.18 * cell_px, 0.55 * cell_px) if cell_px else (18.0, 400.0)
        for a in find_aruco(gray, self.pocket_detector, min_side=lo):
            if a["id"] not in POCKETBOT_IDS or a["side"] > hi or (ARUCO_DICT == POCKETBOT_DICT and a["id"] == PETOI_ARUCO_ID):
                continue
            q = a["corners"]
            pose = self._pose(a["centre"], (q[0] + q[1]) / 2, to_orig, a["side"])                 # the top edge of the marker = the front
            state["pocketbots"].append(dict(id=a["id"], quad=q.astype(np.float32), **pose))
        pbox = [(b["view_xy"][0], b["view_xy"][1], 0.9 * b["side"]) for b in state["pocketbots"]]
        arucos = [a for a in arucos if a["id"] == PETOI_ARUCO_ID or
                  not any(abs(a["centre"][0] - x) < s and abs(a["centre"][1] - y) < s for x, y, s in pbox)]
        par = self.parallax
        ground = None
        if par.enabled and self.calib.ok and self.frame_size:
            ground = self.calib.to_cm([par.ground_px or [self.frame_size[0] / 2.0, self.frame_size[1] / 2.0]])[0]          # the floor point under the lens
        upc = (self.calib.cell_cm or 1.0)                                                                 # table units per grid cell
        for a in arucos:
            if a["id"] == PETOI_ARUCO_ID:
                q = a["corners"]
                up = (q[0] + q[1]) / 2 - (q[2] + q[3]) / 2                        # marker "up" in the view
                claw = claw_direction(view_bgr, a["centre"], cell_px) if cell_px else None
                if claw is not None:
                    off = (claw - math.degrees(math.atan2(up[1], up[0])) - PETOI_FRONT_OFFSET_DEG) % 360.0
                    quarter = int(round(off / 90.0)) % 4 * 90
                    if abs((off - quarter + 180.0) % 360.0 - 180.0) <= 30.0:
                        self.front_votes = (self.front_votes + [quarter])[-15:]
                        if self.front_votes.count(quarter) >= 12 and quarter != self.front_fix:
                            self.front_fix = quarter
                            print(f"NOTE: the marker on the Petoi is turned by {quarter} degrees. The claw shows the real front: corrected."
                                  if quarter else "NOTE: the marker on the Petoi points at the claw again.")
                ang = math.radians(PETOI_FRONT_OFFSET_DEG + self.front_fix)
                front = np.array([up[0] * math.cos(ang) - up[1] * math.sin(ang),
                                  up[0] * math.sin(ang) + up[1] * math.cos(ang)])
                p0 = a["centre"]
                p1 = p0 + front / (np.linalg.norm(front) + 1e-9) * (0.22 * cell_px if cell_px else 40)
                state["petoi"] = self._pose(p0, p1, to_orig, a["side"])
                if (par.enabled or par.record) and self.calib.ok:
                    q_t = self.calib.to_cm(to_orig(a["corners"]))                                          # the marker's corners on the table plane
                    par.feed_marker(float(np.mean([np.linalg.norm(q_t[i] - q_t[(i + 1) % 4]) for i in range(4)])) / upc)
                    if par.enabled:
                        state["petoi"]["xy"] = par.floor(state["petoi"]["xy"], ground, par.k_marker)     # heading is not affected (uniform scaling)
                self._petoi_last = p0
            else:
                state["other_aruco"].append(dict(id=a["id"], xy=self._xy(a["centre"], to_orig), view_xy=a["centre"]))

        # the robot's own marker must never be taken for a cylinder: keep its last known place excluded,
        # and only accept frame markers of the size the cylinder markers really have (about 0.35 cell wide)
        skip = list(boxes) + pbox                         # a numbered Pocketbot is not a second, unknown object
        if self._petoi_last is not None:
            skip.append((self._petoi_last[0], self._petoi_last[1], 0.85 * cell_px if cell_px else 90.0))
        lo, hi = (max(20.0, 0.22 * cell_px), 0.50 * cell_px) if cell_px else (None, None)
        blk = int(min(101, max(21, 0.28 * cell_px))) | 1 if cell_px else 51
        objs = find_frame_markers(view_bgr, exclude_boxes=skip, min_side=lo, max_side=hi, block=blk)
        objs.sort(key=lambda d: d["centre"][0])                                    # OBJ-1 = leftmost
        for k, d in enumerate(objs, 1):
            state["objects"].append(dict(name=f"OBJ-{k}", xy=self._xy(d["centre"], to_orig),
                                         view_xy=d["centre"], quad=d["quad"], side=d["side"]))
        if DETECT_BLUE_DISC:
            found = find_blue_discs(view_bgr, exclude_boxes=skip,
                                    area_range=(0.03 * cell_px ** 2, 0.45 * cell_px ** 2) if cell_px else (800, 20000))
            apparent = []
            if (par.enabled or par.record) and self.calib.ok and cell_px:
                for d in found:                                                                           # apparent diameter in grid cells
                    e = self.calib.to_cm(to_orig(np.array([d["centre"] - [d["radius"], 0.0], d["centre"] + [d["radius"], 0.0]])))
                    apparent.append(float(np.linalg.norm(e[1] - e[0])) / upc)
                # a cylinder standing on the table: all look equally big. A LIFTED one (carried by the claw) looks bigger.
                floor_sizes = [a_ for a_ in apparent if a_ <= 1.12 * min(apparent)] if apparent else []
                par.feed_discs(floor_sizes)
            for k, d in enumerate(found, 1):
                xy = self._xy(d["centre"], to_orig)
                if apparent and par.enabled:
                    k_i = par.k_disc
                    if apparent[k - 1] > 1.12 * min(apparent):                                           # lifted: its own, larger shift
                        k_i = par.k_from_size(par.disc_cm, apparent[k - 1]) or par.k_disc
                    xy = par.floor(xy, ground, k_i)
                state["discs"].append(dict(name=f"DISC-{k}", xy=xy, view_xy=d["centre"], radius=d["radius"]))
            rng = (0.03 * cell_px ** 2, 0.45 * cell_px ** 2) if cell_px else (800, 20000)
            for d in find_blue_blobs(view_bgr, exclude_boxes=skip, area_range=rng):          # blue shapes that are NOT a round disc
                if all(np.linalg.norm(d["centre"] - np.array(x["view_xy"])) > 0.25 * (cell_px or 100.0) for x in state["discs"]):
                    state["blobs"].append(dict(xy=self._xy(d["centre"], to_orig), view_xy=d["centre"], area=d["area"]))
        state["parallax"] = dict(enabled=par.enabled, k_marker=par.k_marker, k_disc=par.k_disc, ground=None if ground is None else ground.tolist())
        return state

    def _xy(self, view_pt, to_orig):
        o = to_orig(np.array([view_pt]))[0]
        return self.calib.to_cm([o])[0] if self.calib.ok else o                    # cm if calibrated, else px

    def _pose(self, p0_view, p1_view, to_orig, side):
        o = to_orig(np.array([p0_view, p1_view]))
        pts = self.calib.to_cm(o) if self.calib.ok else o
        d = pts[1] - pts[0]
        return dict(xy=pts[0], heading_deg=math.degrees(math.atan2(d[1], d[0])) % 360,
                    view_xy=p0_view, view_front=p1_view, side=side)


# ------------------------------------------------------------------ drawing + main loop
def draw(view, state, unit="px", labels=True):
    if unit is True:
        unit = "cm"
    elif unit is False or unit is None:
        unit = "px"
    p = state["petoi"]
    if p is not None:
        a, b = tuple(p["view_xy"].astype(int)), tuple(p["view_front"].astype(int))
        cv2.arrowedLine(view, a, b, (0, 255, 0), 3, tipLength=0.35)
        cv2.circle(view, a, 6, (0, 255, 0), -1)
        cv2.putText(view, f"PETOI ({p['xy'][0]:.1f}, {p['xy'][1]:.1f}){unit} head {p['heading_deg']:.0f}deg",
                    (a[0] + 12, a[1] - 12), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 2)
    for o in state["objects"]:
        cv2.polylines(view, [o["quad"].astype(np.int32)], True, (255, 0, 255), 3)
        c = tuple(o["view_xy"].astype(int))
        if labels:
            cv2.putText(view, f"{o['name']} ({o['xy'][0]:.1f}, {o['xy'][1]:.1f}){unit}", (c[0] - 60, c[1] - 50),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 0, 255), 2)
    for d in state["discs"]:
        c = tuple(d["view_xy"].astype(int))
        cv2.circle(view, c, int(d["radius"]), (255, 200, 0), 3)
        if labels:
            cv2.putText(view, f"{d['name']} ({d['xy'][0]:.1f}, {d['xy'][1]:.1f}){unit}", (c[0] - 60, c[1] - int(d["radius"]) - 10),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 200, 0), 2)
    for b in state.get("pocketbots", []) if labels else []:
        c, f = tuple(b["view_xy"].astype(int)), tuple((2 * b["view_front"] - b["view_xy"]).astype(int))
        cv2.arrowedLine(view, c, f, (255, 0, 255), 3, tipLength=0.4)
        cv2.putText(view, f"POCKETBOT {b['id']} ({b['xy'][0]:.1f}, {b['xy'][1]:.1f}){unit} head {b['heading_deg']:.0f}deg", (c[0] - 60, c[1] - 50),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 0, 255), 2)
    for a in state["other_aruco"]:
        c = tuple(a["view_xy"].astype(int))
        if labels:
            cv2.putText(view, f"ArUco {a['id']}", (c[0], c[1]), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 200, 255), 2)


def draw_lattice(view, calib, roi, zoom):
    """Small red circles on the 5 x 4 grid nodes, as the calibration thinks they are (check they sit on the black marks)."""
    u = calib.cell_cm or 1.0
    pts = np.array([[i * u, j * u] for i in range(GRID_COLS + 1) for j in range(GRID_ROWS + 1)], np.float32)
    orig = cv2.perspectiveTransform(pts.reshape(-1, 1, 2), np.linalg.inv(calib.H)).reshape(-1, 2)
    for p in (orig - np.array(roi[:2])) * zoom:
        cv2.circle(view, (int(p[0]), int(p[1])), 6, (0, 0, 255), 2)


def choose_roi(frame):
    r = [int(v) for v in cv2.selectROI("drag a box around the table area, press ENTER", frame)]
    cv2.destroyWindow("drag a box around the table area, press ENTER")
    if r[2] > 0 and r[3] > 0:
        json.dump(r, open(ROI_FILE, "w"))
        return r
    return [0, 0, frame.shape[1], frame.shape[0]]



def fit_clicked_corners(view_bgr, pts_view, cols=GRID_COLS, rows=GRID_ROWS):
    """The 4 clicked corners may start at any corner and run either way round, and a 4x3 grid turned 90 degrees looks exactly like
    a 3x4 one. So try every start corner and both cell counts, lay the lattice on the picture and COUNT HOW MANY NODES LAND ON A
    REAL BLACK MARK of the grid; the shape of the rectangle only breaks ties.
    Returns (corners as TL TR BR BL of the grid frame, cols, rows, shape error, all tried)."""
    pts = [np.asarray(q, np.float64) for q in pts_view]
    c = np.mean(pts, axis=0)
    ang = sorted(range(4), key=lambda k: math.atan2(pts[k][1] - c[1], pts[k][0] - c[0]))
    ring = [pts[k] for k in ang]                                            # clockwise in picture coordinates (y points down)
    marks = np.array([m["c"] for m in _grid_marks(view_bgr)]) if view_bgr is not None else np.empty((0, 2))
    best, tried = None, []
    for shift in range(4):
        order = [ring[(k + shift) % 4] for k in range(4)]
        l1 = np.linalg.norm(order[1] - order[0])
        l2 = np.linalg.norm(order[2] - order[1])
        if min(l1, l2) < 1e-6:
            continue
        for cc, rr in {(cols, rows), (rows, cols)}:
            shape = abs(math.log((l1 / l2) / (cc / rr)))                     # 0 = the rectangle has exactly this shape
            hits, cell_px = 0, l1 / max(cc, 1)
            if len(marks) and cell_px > 1e-6:
                H = cv2.getPerspectiveTransform(np.float32(order), np.float32([[0, 0], [cc, 0], [cc, rr], [0, rr]]))
                lat = np.float32([[i, j] for i in range(cc + 1) for j in range(rr + 1)])
                px = cv2.perspectiveTransform(lat.reshape(-1, 1, 2), np.linalg.inv(H)).reshape(-1, 2)
                hits = int(sum(np.min(np.linalg.norm(marks - p, axis=1)) < 0.22 * cell_px for p in px))
            tie = float(np.linalg.norm(order[0])) * 1e-9                     # prefer the corner nearest the top-left as the origin
            # seen slightly from the side, the grid fits a little better one way round: ignore such small differences (0.1), so that the
            # origin is always the corner nearest the top-left and the grid never ends up turned by 180 degrees
            score = (-hits, int(shape / 0.1) + tie)
            tried.append((cc, rr, shift, hits, round(shape, 3)))
            if best is None or score < best[3]:
                best = (order, cc, rr, score)
    if best is None:
        return pts, cols, rows, 9.9, tried
    o = best[0]
    err = abs(math.log((np.linalg.norm(o[1] - o[0]) / np.linalg.norm(o[2] - o[1])) / (best[1] / best[2])))
    return o, best[1], best[2], round(err, 3), tried


def refine_on_marks(view_bgr, corners, cols, rows, cell_cm=None):
    """Clicks are never exact. Lay the lattice over the picture, snap every node to the nearest REAL black mark of the grid and
    fit again. Returns (corners, how many nodes matched, error in cells before, error after)."""
    marks = [m["c"] for m in _grid_marks(view_bgr)]
    src4 = np.float32(corners)
    dst4 = np.float32([[0, 0], [cols, 0], [cols, rows], [0, rows]])
    H = cv2.getPerspectiveTransform(src4, dst4)
    lat = np.float32([[i, j] for i in range(cols + 1) for j in range(rows + 1)])
    cell_px = np.linalg.norm(src4[1] - src4[0]) / max(cols, 1)
    if not marks or cell_px < 1e-6:
        return corners, 0, None, None
    M = np.array(marks)
    px = cv2.perspectiveTransform(lat.reshape(-1, 1, 2), np.linalg.inv(H)).reshape(-1, 2)
    d0 = float(np.mean([np.min(np.linalg.norm(M - p, axis=1)) for p in px])) / cell_px
    src, dst = [], []
    for p, q in zip(px, lat):
        k = int(np.argmin(np.linalg.norm(M - p, axis=1)))
        if np.linalg.norm(M[k] - p) < 0.35 * cell_px:
            src.append(M[k]); dst.append(q)
    if len(src) < 6:
        return corners, len(src), d0, None
    H2, _ = cv2.findHomography(np.float32(src), np.float32(dst), 0)
    px2 = cv2.perspectiveTransform(lat.reshape(-1, 1, 2), np.linalg.inv(H2)).reshape(-1, 2)
    d1 = float(np.mean([np.min(np.linalg.norm(M - p, axis=1)) for p in px2])) / cell_px
    if d1 > d0:
        return corners, len(src), d0, d1
    new4 = cv2.perspectiveTransform(dst4.reshape(-1, 1, 2), np.linalg.inv(H2)).reshape(-1, 2)
    moved = float(np.max(np.linalg.norm(new4 - src4, axis=1))) / cell_px
    if moved > 0.45:            # it locked onto the WRONG marks and shifted the whole lattice by about a cell: keep the clicks
        return corners, -int(len(src)), d0, None
    return [tuple(map(float, q)) for q in new4], len(src), d0, d1


def check_coverage(view_bgr, corners, cols, rows):
    """Do the clicked corners cover the WHOLE grid? A missed row or column shows up as a LINE of real black marks just outside the
    lattice (single stray marks - the robot, a cable - are ignored). Returns (text or None, marks found on that line)."""
    marks = [m["c"] for m in _grid_marks(view_bgr)]
    if len(marks) < 6:
        return None, 0
    H = cv2.getPerspectiveTransform(np.float32(corners), np.float32([[0, 0], [cols, 0], [cols, rows], [0, rows]]))
    g = cv2.perspectiveTransform(np.array(marks, np.float32).reshape(-1, 1, 2), H).reshape(-1, 2)
    tol = 0.22

    def on_line(fixed_axis, value, lo, hi):
        """How many marks sit on the line  axis = value,  between lo and hi (in cells)?"""
        n = 0
        for q in g:
            u, v = (q[0], q[1]) if fixed_axis == 0 else (q[1], q[0])
            if abs(u - value) < tol and lo - tol <= v <= hi + tol and abs(v - round(v)) < tol:
                n += 1
        return n
    sides = (("to the LEFT", on_line(0, -1.0, 0, rows)), ("to the RIGHT", on_line(0, cols + 1.0, 0, rows)),
             ("ABOVE", on_line(1, -1.0, 0, cols)), ("BELOW", on_line(1, rows + 1.0, 0, cols)))
    bad = [(name, n) for name, n in sides if n >= 3]                      # a whole row / column of nodes, not one stray mark
    if not bad:
        return None, 0
    txt = " and ".join(f"{n} more crossings {name}" for name, n in bad)
    return (f"the grid continues outside your clicked rectangle ({txt}): you missed a row or a column. "
            f"Press c again and click the OUTERMOST crossings of the black grid."), max(n for _, n in bad)


def lattice_report(view_bgr, calib, roi, zoom):
    """How many of the (cols+1)x(rows+1) crossings really sit on a black mark? One line of text for the console."""
    marks = [m["c"] for m in _grid_marks(view_bgr)]
    u = calib.cell_cm or 1.0
    n_nodes = (GRID_COLS + 1) * (GRID_ROWS + 1)
    if len(marks) < 6:
        return f"lattice check: not enough grid marks visible ({len(marks)})"
    pts = np.array([[i * u, j * u] for i in range(GRID_COLS + 1) for j in range(GRID_ROWS + 1)], np.float32)
    orig = cv2.perspectiveTransform(pts.reshape(-1, 1, 2), np.linalg.inv(calib.H)).reshape(-1, 2)
    px = (orig - np.array(roi[:2])) * zoom
    cell_px = orig_cell_px(calib) * zoom
    M = np.array(marks)
    hits = int(sum(np.min(np.linalg.norm(M - p, axis=1)) < 0.22 * cell_px for p in px))
    txt = f"lattice check: {hits} of the {n_nodes} crossings ({GRID_COLS + 1} x {GRID_ROWS + 1}) sit on a real black mark"
    if hits >= 0.8 * n_nodes:
        return txt + "  -> GOOD"
    return (txt + f"  -> WRONG. Press g and count the red dots: there must be {GRID_COLS + 1} across and {GRID_ROWS + 1} down. "
                  f"Press a (automatic) or c again and click the OUTERMOST crossings of the black grid.")


def calibrate(get_view, roi, zoom, fit, win="track"):
    """Click the 4 outer grid corners IN THE TRACK WINDOW (no second window), then type the cell size."""
    pts = []

    def on_click(event, x, y, flags, param):
        if event == cv2.EVENT_LBUTTONDOWN and len(pts) < 4:
            pts.append((x / max(fit, 1e-6), y / max(fit, 1e-6)))
        elif event == cv2.EVENT_RBUTTONDOWN and pts:
            pts.pop()

    cv2.setMouseCallback(win, on_click)
    names = ["TOP-LEFT", "TOP-RIGHT", "BOTTOM-RIGHT", "BOTTOM-LEFT"]
    print("Click the 4 outer corners of YOUR grid in the track window: top-left, top-right, bottom-right, bottom-left. "
          "(right-click = undo, Esc = cancel)")
    while len(pts) < 4:
        view = get_view()
        for k, q in enumerate(pts):
            cv2.circle(view, (int(q[0]), int(q[1])), 7, (0, 0, 255), 2)
            cv2.putText(view, str(k + 1), (int(q[0]) + 9, int(q[1]) - 9), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 0, 255), 2)
        if len(pts) > 1:
            cv2.polylines(view, [np.array(pts, np.int32).reshape(-1, 1, 2)], False, (0, 0, 255), 2)
        cv2.putText(view, f"CLICK the {names[len(pts)]} corner of the grid ({len(pts)}/4)   right-click = undo   Esc = cancel",
                    (10, 25), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 0, 255), 2)
        shown = cv2.resize(view, None, fx=fit, fy=fit, interpolation=cv2.INTER_AREA) if fit < 1.0 else view
        cv2.imshow(win, shown)
        if cv2.waitKey(20) & 0xFF == 27:
            cv2.setMouseCallback(win, lambda *a: None)
            return None
    cv2.setMouseCallback(win, lambda *a: None)
    try:
        cell_cm = float(input("Real size of ONE grid cell in cm (measure with a ruler): ").strip())
    except ValueError:
        print("Not a number - calibration cancelled.")
        return None
    order, cc, rr, err, tried = fit_clicked_corners(get_view(), pts)        # click order / 90 deg rotation is sorted out here
    if (cc, rr) != (GRID_COLS, GRID_ROWS):
        print(f"your grid is {cc} x {rr} cells, not {GRID_COLS} x {GRID_ROWS}: using {cc} x {rr}. "
              f"Set GRID_COLS, GRID_ROWS in track.py to {cc}, {rr} so every program uses it.")
    if [tuple(np.round(q, 1)) for q in order] != [tuple(np.round(np.asarray(q, float), 1)) for q in pts]:
        print("the clicked corners were rotated into the right order automatically")
    print(f"the clicked rectangle fits {cc} x {rr} square cells with a shape error of {err:.2f}" +
          ("  <-- large: did you click the 4 corners of the grid, and is it really that many cells?" if err > 0.12 else "  (good)"))
    view_now = get_view()
    order2, nmatch, d0, d1 = refine_on_marks(view_now, order, cc, rr, cell_cm)
    if d0 is not None:
        if d1 is not None and d1 <= d0:
            print(f"your clicks were off by {d0:.2f} cell on average; corrected to {d1:.2f} using {nmatch} real marks of the grid")
            order = order2
        else:
            print(f"WARNING: the lattice misses the grid's black marks by {d0:.2f} cell"
                  + (" and snapping would have shifted it a whole cell, so your clicks were kept as they are."
                     if nmatch < 0 else f" and could not be corrected ({nmatch} marks matched). Click the OUTER CROSSINGS "
                                        f"of the black grid, not the corners of the paper."))
    msg, out = check_coverage(view_now, order, cc, rr)
    if msg:
        print("WARNING: " + msg)
    orig = [(roi[0] + x / zoom, roi[1] + y / zoom) for x, y in order]
    cal = Calibration.from_corners(orig, cell_cm, cols=cc, rows=rr)
    cal.save()
    print(f"Calibrated: grid = {cc * cell_cm:.1f} x {rr * cell_cm:.1f} cm, saved to {CALIB_FILE}. "
          f"Press g to check the red dots sit on the black marks, then o to set the crop.")
    return cal


def main():
    import sys
    idx = int(sys.argv[sys.argv.index("--camera") + 1]) if "--camera" in sys.argv else CAMERA_INDEX
    cap = cv2.VideoCapture(idx, cv2.CAP_DSHOW)       # on Linux/Mac: cv2.VideoCapture(idx)
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, REQUEST_W)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, REQUEST_H)
    import time as _t
    frame, t0 = None, _t.time()
    while _t.time() - t0 < 2.0:                      # warm-up: the first frames are dark / blurry while the camera adjusts
        ok, f = cap.read()
        if ok:
            frame = f
    if frame is None:
        raise SystemExit(f"Cannot read camera {idx}. Try  python track.py --camera 0  (or 2).")
    print(f"camera gives {frame.shape[1]}x{frame.shape[0]} pixels")
    roi = json.load(open(ROI_FILE)) if os.path.exists(ROI_FILE) else choose_roi(frame)

    tracker = WorkspaceTracker()
    zoom, shots, frames, show_lattice = (auto_zoom(tracker.calib) if tracker.calib.ok else 1.0), 0, 0, True

    def read_view():
        ok_, fr = cap.read()
        x_, y_, w_, h_ = roi
        return cv2.resize(fr[y_:y_ + h_, x_:x_ + w_], None, fx=zoom, fy=zoom, interpolation=cv2.INTER_CUBIC)

    if not tracker.calib.ok:
        print("No calibration yet -> finding the grid automatically (keep the camera and the paper still)...")
        cal = auto_calibrate(read_view, roi, zoom, cell_cm=CELL_CM)
        if cal is not None:
            tracker.calib = cal
            zoom = auto_zoom(cal)
            print(lattice_report(read_view(), cal, roi, zoom))
            print(f"working zoom set automatically to x{zoom:.2f} (one grid cell = about {TARGET_CELL_PX} px in the picture)")
        else:
            d = LAST_FIND
            print(f"Could not find the grid automatically. What the search saw: {d.get('marks', 0)} black marks, corner marks "
                  f"{d.get('corners', {})} (it needs at least one of each of the 4 kinds: 0 = that corner is covered / outside / unreadable), "
                  f"{d.get('crosses', 0)} crosses.\n"
                  "  press  r  choose the crop again, then  a  to retry the automatic search\n"
                  "  press  c  CALIBRATE BY HAND: click the 4 outer corners of the grid, then type the cell size in cm (yours is 9)")
    cv2.namedWindow("track", cv2.WINDOW_AUTOSIZE)
    while True:
        ok, frame = cap.read()
        if not ok:
            break
        x, y, w, h = roi
        view = cv2.resize(frame[y:y + h, x:x + w], None, fx=zoom, fy=zoom, interpolation=cv2.INTER_CUBIC)
        to_orig = lambda pts, x=x, y=y, z=zoom: np.asarray(pts, np.float64) / z + np.array([x, y])
        state = tracker.update(view, to_orig)
        raw = view.copy()
        draw(view, state, tracker.calib.unit if tracker.calib.ok else "px")
        if tracker.calib.ok and show_lattice:
            draw_lattice(view, tracker.calib, roi, zoom)

        status = (f"PETOI {'found' if state['petoi'] else 'NOT found'} | objects {len(state['objects'])} | "
                  f"discs {len(state['discs'])} | "
                  + ("calibrated (" + tracker.calib.unit + ")" if tracker.calib.ok
                     else "NOT calibrated (px) - press a (automatic) or c (click the 4 grid corners)"))
        cv2.putText(view, status, (10, 25), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 255), 2)
        fit = min(1.0, 1500 / view.shape[1], 820 / view.shape[0])
        shown = cv2.resize(view, None, fx=fit, fy=fit, interpolation=cv2.INTER_AREA) if fit < 1.0 else view
        cv2.imshow("track", shown)

        frames += 1
        if frames % 15 == 0 and state["petoi"]:
            p = state["petoi"]
            print(f"PETOI x={p['xy'][0]:.1f} y={p['xy'][1]:.1f} heading={p['heading_deg']:.0f}  "
                  + "  ".join(f"{o['name']}=({o['xy'][0]:.1f},{o['xy'][1]:.1f})" for o in state["objects"]))

        key = cv2.waitKey(1) & 0xFF
        if key == 27:
            break
        elif key in (ord("+"), ord("=")):
            zoom = min(5.0, zoom + 0.25)
        elif key in (ord("-"), ord("_")):
            zoom = max(1.0, zoom - 0.25)
        elif key == ord("r"):
            roi = choose_roi(frame)
            if not tracker.calib.ok:
                print("new crop -> trying the automatic grid search again (only YOUR grid should be in the box)")
                cal = auto_calibrate(read_view, roi, zoom, cell_cm=CELL_CM)
                if cal is not None:
                    tracker.calib = cal
                    zoom = auto_zoom(cal)
                else:
                    d = LAST_FIND
                    print(f"still not found: {d.get('marks', 0)} black marks, corner marks {d.get('corners', {})}, "
                          f"{d.get('crosses', 0)} crosses. Press c and click the 4 corners.")
        elif key == ord("o"):
            if tracker.calib.ok:
                roi = auto_roi(tracker.calib, frame.shape)
                json.dump(roi, open(ROI_FILE, "w"))
                zoom = auto_zoom(tracker.calib)
                print(f"crop = the grid + {ROI_MARGIN_CELLS} cells of floor on every side: {roi}, zoom x{zoom:.2f}")
            else:
                print("The grid is not calibrated yet - press a first.")
        elif key == ord("a"):
            cal = auto_calibrate(read_view, roi, zoom, cell_cm=CELL_CM)
            if cal is not None:
                tracker.calib = cal
                zoom = auto_zoom(cal)
                print(lattice_report(read_view(), cal, roi, zoom))
            else:
                d = LAST_FIND
                print(f"not found: {d.get('marks', 0)} black marks, corner marks {d.get('corners', {})}, {d.get('crosses', 0)} crosses. "
                      f"Press c to click the 4 corners by hand.")
        elif key == ord("g"):
            show_lattice = not show_lattice
        elif key == ord("c"):
            cal = calibrate(lambda: read_view(), roi, zoom, fit)
            if cal is not None:
                tracker.calib = cal
                zoom = auto_zoom(cal)
                print(lattice_report(read_view(), cal, roi, zoom))
        elif key == ord("s"):
            shots += 1
            cv2.imwrite(f"track_{shots}.png", view)
            print(f"saved track_{shots}.png")
    cap.release()
    cv2.destroyAllWindows()


if __name__ == "__main__":
    main()