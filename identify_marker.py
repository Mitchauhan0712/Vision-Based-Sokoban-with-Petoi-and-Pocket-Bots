"""
identify_marker.py - find out WHICH marker is on the Petoi and WHICH WAY ITS CLAW POINTS.   (no robot movement, no serial port)

Use it when the marker on the robot was changed or glued on differently. It tries all common ArUco / AprilTag families.

  python identify_marker.py

1. Put the robot on the table, standing still, fully inside the picture, marker visible and flat.
2. The window lists the markers it reads (family, ID, size). The one on the robot is the big one that stays stable.
   Press  n  to switch between candidates if there are several.
3. CLICK on the claw tip (the point between the jaws, in front of the robot). That tells the program where the claw points.
4. Press  s  to save marker.json. Esc quits.
After that  track.py  and  pickplace.py  look for THIS marker (they print "looking for the Petoi marker: ...").
"""
import json
import math
import time
from collections import Counter, deque

import cv2
import numpy as np

import track as T
from pickplace import CameraVision, wrap

FAMILIES = ["DICT_ARUCO_ORIGINAL",
            "DICT_4X4_50", "DICT_4X4_100", "DICT_4X4_250", "DICT_4X4_1000",
            "DICT_5X5_50", "DICT_5X5_100", "DICT_5X5_250", "DICT_5X5_1000",
            "DICT_6X6_50", "DICT_6X6_100", "DICT_6X6_250", "DICT_6X6_1000",
            "DICT_7X7_50", "DICT_7X7_100", "DICT_7X7_250", "DICT_7X7_1000",
            "DICT_APRILTAG_16h5", "DICT_APRILTAG_25h9", "DICT_APRILTAG_36h10", "DICT_APRILTAG_36h11", "DICT_ARUCO_MIP_36h12"]


def make_detectors():
    params = cv2.aruco.DetectorParameters()
    params.minMarkerPerimeterRate = 0.02
    out = []
    for name in FAMILIES:
        if hasattr(cv2.aruco, name):
            out.append((name, cv2.aruco.ArucoDetector(cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, name)), params)))
    return out


def up_angle(q):
    """Direction (degrees, image convention: 0 = right, 90 = down) of the marker's own 'up' side."""
    up = (q[0] + q[1]) / 2 - (q[2] + q[3]) / 2
    return math.degrees(math.atan2(up[1], up[0]))


def front_offset(q, centre, click):
    """Angle to rotate the marker's 'up' to the claw direction (from the marker centre towards the click)."""
    claw = math.degrees(math.atan2(click[1] - centre[1], click[0] - centre[0]))
    off = (claw - up_angle(q)) % 360.0
    for snap in (0.0, 90.0, 180.0, 270.0, 360.0):               # a marker is normally glued square to the robot
        if abs(off - snap) <= 8.0:
            return snap % 360.0, True
    return off, False


def main():
    vis = CameraVision()
    detectors = make_detectors()
    cell_px = None
    hist = deque(maxlen=12)
    last = {}                                                      # (family, id) -> latest corners, side
    chosen = {"i": 0}
    click = {}
    state = {"offset": None, "snapped": False}
    msg = {"text": "", "until": 0}

    def on_click(event, x, y, flags, param):
        if event == cv2.EVENT_LBUTTONDOWN:
            click["pt"] = (x / click.get("fit", 1.0), y / click.get("fit", 1.0))

    cv2.namedWindow("identify marker", cv2.WINDOW_AUTOSIZE)
    cv2.setMouseCallback("identify marker", on_click)
    print(__doc__)
    while True:
        view = vis._view()
        gray = cv2.cvtColor(view, cv2.COLOR_BGR2GRAY)
        st = vis.tracker.update(view, vis._to_orig)               # only to know the size of a grid cell in the picture
        cell_px = st.get("cell_px") or 120.0
        found = []
        for name, det in detectors:
            corners, ids, _ = det.detectMarkers(gray)
            if ids is None:
                continue
            for c, i in zip(corners, ids.flatten()):
                q = c.reshape(4, 2)
                side = float(np.linalg.norm(q[0] - q[1]))
                if side >= 0.3 * cell_px:                         # smaller things are not the marker on the robot
                    found.append(((name, int(i)), side, q))
        hist.append({k for k, _, _ in found})
        for k, side, q in found:
            last[k] = (q, side)
        counts = Counter(k for h in hist for k in h)
        stable = sorted([(k, last[k][1]) for k, n in counts.items() if n >= max(3, len(hist) * 2 // 3)], key=lambda x: (-int(x[1] / 4), FAMILIES.index(x[0][0])))   # biggest first, then the smaller family

        for rank, (k, side) in enumerate(stable[:6]):
            q = last[k][0]
            colr = (0, 255, 255) if rank == chosen["i"] % max(1, len(stable)) else (160, 160, 160)
            cv2.polylines(view, [q.astype(np.int32)], True, colr, 3)
            cv2.putText(view, f"{rank + 1}", tuple(int(v) for v in q[0]), cv2.FONT_HERSHEY_SIMPLEX, 0.8, colr, 2)
        cand = stable[chosen["i"] % len(stable)][0] if stable else None

        if "pt" in click and cand is not None:
            q, _ = last[cand]
            centre = q.mean(axis=0)
            off, snapped = front_offset(q, centre, click.pop("pt"))
            state.update(offset=off, snapped=snapped)
            print(f"claw direction: marker 'up' + {off:.0f} deg" + (" (the marker is glued square to the robot)" if snapped else " (marker glued at an angle)"))
        click.pop("pt", None) if cand is None else None

        y = 25
        cv2.putText(view, "CLICK the claw tip | n = next candidate | s = save | Esc = quit", (10, y), cv2.FONT_HERSHEY_SIMPLEX, 0.65, (0, 255, 255), 2)
        for rank, (k, side) in enumerate(stable[:6]):
            y += 28
            colr = (0, 255, 255) if rank == chosen["i"] % max(1, len(stable)) else (200, 200, 200)
            cv2.putText(view, f"{rank + 1}: {k[0]}  ID {k[1]}  ({side / cell_px:.2f} cell wide)", (10, y), cv2.FONT_HERSHEY_SIMPLEX, 0.65, colr, 2)
        if not stable:
            cv2.putText(view, "no marker read yet - is the robot inside the picture, the marker flat, no glare?", (10, y + 30),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.65, (0, 0, 255), 2)
        if state["offset"] is not None and cand is not None:       # draw the claw direction as the program will understand it
            q, side = last[cand]
            centre = q.mean(axis=0)
            ang = math.radians(up_angle(q) + state["offset"])
            tip = centre + np.array([math.cos(ang), math.sin(ang)]) * 1.7 * cell_px
            cv2.arrowedLine(view, tuple(int(v) for v in centre), tuple(int(v) for v in tip), (0, 255, 0), 3, tipLength=0.15)
            cv2.putText(view, f"claw direction = marker up + {state['offset']:.0f} deg", (10, y + 30), cv2.FONT_HERSHEY_SIMPLEX, 0.65, (0, 255, 0), 2)
        if time.time() < msg["until"]:
            cv2.putText(view, msg["text"], (10, view.shape[0] - 20), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 0, 255), 2)
        fit = min(1.0, 1500 / view.shape[1], 820 / view.shape[0])
        click["fit"] = fit
        cv2.imshow("identify marker", cv2.resize(view, None, fx=fit, fy=fit, interpolation=cv2.INTER_AREA) if fit < 1.0 else view)
        k = cv2.waitKey(1) & 0xFF
        if k == 27:
            break
        if k == ord("n"):
            chosen["i"] += 1
        if k == ord("s"):
            if cand is None:
                msg.update(text="No marker selected yet.", until=time.time() + 4)
            elif state["offset"] is None:
                msg.update(text="First CLICK on the claw tip, so the program knows where the claw points.", until=time.time() + 5)
            else:
                data = dict(dict=cand[0], id=cand[1], front_offset_deg=round(state["offset"], 1))
                json.dump(data, open(T.MARKER_FILE, "w"))
                print("saved", T.MARKER_FILE, data)
                msg.update(text=f"saved {T.MARKER_FILE}: {cand[0]} ID {cand[1]}", until=time.time() + 4)
    vis.close()


if __name__ == "__main__":
    main()
