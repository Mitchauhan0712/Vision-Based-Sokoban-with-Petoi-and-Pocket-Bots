"""
calibrate_geometry.py - tell the program where the claw really holds things (no robot movement, no serial port).

  python calibrate_geometry.py

EASIEST WAY (recommended): put the robot next to the cylinder, claw OPEN, with the cylinder sitting exactly between the jaws as if it
were about to be gripped. Keep the robot still. Press  d  : the program takes the detected cylinder as the grip point.
(If the claw hides the cylinder from the camera, click between the jaws instead - see below.)

1. Put the Petoi on the table, standing still, with the claw OPEN the way it is when it grips.
2. Look at the picture and CLICK on the spot BETWEEN THE OPEN JAWS where the centre of the cylinder must be when it is held
   (that spot is on the robot, about 1 to 2 cells in front of the marker. Do NOT click the cylinder lying on the table). A cross appears. Move the robot: the cross must stay at the grip point.
3. Press  s  to save geometry.json (the mission loads it automatically). Esc quits, c clears.

GRIP TRIALS (the reliable way to find the grip point): put the cylinder somewhere in front of the claw, press  m  (the program
       measures where it is: ahead / sideways), run kpickF in petoi_console.py (another window), then press  1  if the cylinder was
       gripped or  0  if it was missed. Repeat 8 to 12 times with the cylinder at different distances. Press  g  : the program takes
       the successful trials as the grip point and the spread of the successes as the tolerance.
Keys:  d = take the detected cylinder as the GRIP point (where kpickF picks it up)
       p = take the detected cylinder as the PUT-DOWN point (where kputF leaves it: run kputF with the robot still, then press p)
It measures: reach = how far in front of the Petoi marker the grip point is (grid cells), claw_offset = how far to the side.
"""
import csv
import json
import math
import os
import time
from collections import deque

import cv2
import numpy as np

import track as T
from pickplace import CameraVision, wrap


REACH_RANGE = (0.8, 2.6)          # a claw holds things this far in front of the marker (cells); anything else is a wrong click
OFFSET_MAX = 0.8


def plausible(reach, offset):
    return REACH_RANGE[0] <= reach <= REACH_RANGE[1] and abs(offset) <= OFFSET_MAX


def measure_grip(p_cells, heading_deg, q_cells):
    """Grip point q seen from a robot at p heading (arrow = claw side): (reach ahead, sideways offset) in cells."""
    th = math.radians(heading_deg)
    u = np.array([math.cos(th), math.sin(th)])
    n = np.array([-u[1], u[0]])
    d = np.asarray(q_cells, float) - np.asarray(p_cells, float)
    return float(d @ u), float(d @ n)


def main():
    import sys
    vis = CameraVision(camera_index=int(sys.argv[sys.argv.index('--camera') + 1]) if '--camera' in sys.argv else None)
    c = vis.cell_cm
    poses = deque(maxlen=15)
    geom = {}
    click = {}
    try:
        old = json.load(open('geometry.json'))
        geom = {k: v for k, v in old.items()}
        print('loaded the existing geometry.json:', geom)
    except Exception:
        pass
    bad_msg, bad_until = "", 0
    use_disc = {"now": None}
    trials = []
    last_meas = {}
    if os.path.exists('grip_trials.csv'):
        try:
            trials = [(float(r['reach']), float(r['offset']), int(r['success'])) for r in csv.DictReader(open('grip_trials.csv'))]
            print(f'loaded {len(trials)} earlier grip trials from grip_trials.csv')
        except Exception:
            trials = []

    def on_click(event, x, y, flags, param):
        if event == cv2.EVENT_LBUTTONDOWN:
            click["view"] = (x / click.get("fit", 1.0), y / click.get("fit", 1.0))

    cv2.namedWindow("geometry", cv2.WINDOW_AUTOSIZE)
    cv2.setMouseCallback("geometry", on_click)
    print(__doc__)
    while True:
        view = vis._view()
        st = vis.tracker.update(view, vis._to_orig)
        T.draw(view, st, vis.tracker.calib.unit)
        pet = st["petoi"]
        if pet is not None:
            poses.append((np.array(pet["xy"], float) / c, pet["heading_deg"]))
        if "view" in click and poses:                                  # a click: measure with the averaged robot pose
            q_view = np.array(click.pop("view"))
            q_cells = vis.tracker.calib.to_cm(vis._to_orig([q_view]))[0] / c
            p = np.mean([x for x, _ in poses], axis=0)
            th = math.degrees(math.atan2(np.mean([math.sin(math.radians(h)) for _, h in poses]),
                                         np.mean([math.cos(math.radians(h)) for _, h in poses])))
            r_, o_ = measure_grip(p, th, q_cells)
            if plausible(r_, o_):
                geom.update(reach=round(r_, 3), claw_offset=round(o_, 3))
                bad_until = 0
                print(f"grip point: {geom['reach']:.2f} cells ahead of the marker, {geom['claw_offset']:+.2f} cells to the side")
            else:
                bad_msg = (f"NOT SAVED: that point is {r_:.1f} cells ahead and {o_:+.1f} to the side - too far for a claw. "
                           f"Click BETWEEN THE JAWS on the robot, not on the cylinder lying on the table.")
                bad_until = time.time() + 6
                print(bad_msg)
        if use_disc["now"]:
            mode, use_disc["now"] = use_disc["now"], None
            if not poses:
                bad_msg, bad_until = "The Petoi marker is not visible - cannot measure.", time.time() + 5
            elif not st["discs"]:
                bad_msg, bad_until = "No cylinder (blue disc) detected - it may be hidden by the claw: click between the jaws instead.", time.time() + 6
            else:
                p = np.mean([x for x, _ in poses], axis=0)
                th = math.degrees(math.atan2(np.mean([math.sin(math.radians(h)) for _, h in poses]),
                                             np.mean([math.cos(math.radians(h)) for _, h in poses])))
                cands = []
                for dsc in st["discs"]:
                    r_, o_ = measure_grip(p, th, np.array(dsc["xy"], float) / c)
                    cands.append((abs(r_ - 1.7), r_, o_))
                _, r_, o_ = min(cands)
                if plausible(r_, o_):
                    if mode == "put":
                        geom.update(put_reach=round(r_, 3), put_offset=round(o_, 3))
                    else:
                        geom.update(reach=round(r_, 3), claw_offset=round(o_, 3))
                    bad_until = 0
                    print(f"{'PUT-DOWN' if mode == 'put' else 'GRIP'} point from the cylinder: {r_:.2f} cells ahead of the marker, {o_:+.2f} cells to the side")
                else:
                    bad_msg = (f"NOT SAVED: the cylinder is {r_:.1f} cells ahead and {o_:+.1f} to the side - it is not between the jaws. "
                               f"Move the robot so the cylinder sits between the open jaws.")
                    bad_until = time.time() + 6
                    print(bad_msg)
        if pet is not None:                                            # draw the points following the robot
            p = np.array(pet["xy"], float) / c
            th = math.radians(pet["heading_deg"])
            u, n = np.array([math.cos(th), math.sin(th)]), np.array([-math.sin(th), math.cos(th)])
            for (kr, ko, colr, name, yy) in (("reach", "claw_offset", (0, 0, 255), "GRIP", 55), ("put_reach", "put_offset", (0, 160, 0), "PUT", 85)):
                if kr in geom:
                    g = p + geom[kr] * u + geom.get(ko, 0.0) * n
                    gv = vis.cm_to_view([g * c])[0]
                    cv2.drawMarker(view, (int(gv[0]), int(gv[1])), colr, cv2.MARKER_CROSS, 40, 3)
                    cv2.putText(view, f"{name} point: {geom[kr]:.2f} ahead, {geom.get(ko, 0.0):+.2f} sideways", (10, yy),
                                cv2.FONT_HERSHEY_SIMPLEX, 0.7, colr, 2)
        if time.time() < bad_until:
            cv2.putText(view, bad_msg[:95], (10, 115), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 0, 255), 2)
            cv2.putText(view, bad_msg[95:], (10, 145), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 0, 255), 2)
        cv2.putText(view, "d GRIP | p PUT | m measure + 1/0 trial result + g use trials | click | s save | c clear | Esc", (10, 25),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.65, (0, 255, 255), 2)
        fit = min(1.0, 1500 / view.shape[1], 820 / view.shape[0])
        click["fit"] = fit
        cv2.imshow("geometry", cv2.resize(view, None, fx=fit, fy=fit, interpolation=cv2.INTER_AREA) if fit < 1.0 else view)
        k = cv2.waitKey(1) & 0xFF
        if k == 27:
            break
        if k == ord("c"):
            geom = {}
        if k == ord("d"):
            use_disc["now"] = "grip"
        if k == ord("p"):
            use_disc["now"] = "put"
        if k == ord("m"):                                                # freeze where the cylinder is relative to the claw axis
            if poses and st["discs"]:
                p_ = np.mean([x for x, _ in poses], axis=0)
                th_ = math.degrees(math.atan2(np.mean([math.sin(math.radians(h)) for _, h in poses]), np.mean([math.cos(math.radians(h)) for _, h in poses])))
                best_ = min((measure_grip(p_, th_, np.array(dsc["xy"], float) / c) for dsc in st["discs"]), key=lambda ro: abs(ro[0] - 1.7))
                last_meas.update(reach=best_[0], offset=best_[1])
                print(f"measured: the cylinder is {best_[0]:.2f} ahead, {best_[1]:+.2f} sideways. Now run kpickF, then press 1 (gripped) or 0 (missed).")
            else:
                msg.update(text="Need the Petoi marker AND the cylinder in the picture to measure.", until=time.time() + 4)
        if k in (ord("1"), ord("0")) and last_meas:
            trials.append((last_meas["reach"], last_meas["offset"], 1 if k == ord("1") else 0))
            with open('grip_trials.csv', 'w', newline='') as f_:
                wr_ = csv.writer(f_); wr_.writerow(['reach', 'offset', 'success']); wr_.writerows(trials)
            ok_ = [x for x in trials if x[2]]
            print(f"trial {len(trials)}: ahead {last_meas['reach']:.2f}, sideways {last_meas['offset']:+.2f} -> {'GRIPPED' if k == ord('1') else 'missed'}   "
                  f"({len(ok_)} successes so far)")
            last_meas.clear()
        if k == ord("g"):
            ok_ = [x for x in trials if x[2]]
            if len(ok_) < 3:
                msg.update(text=f"Need at least 3 successful trials (have {len(ok_)}).", until=time.time() + 4)
            else:
                rs, os_ = np.array([x[0] for x in ok_]), np.array([x[1] for x in ok_])
                geom.update(reach=round(float(rs.mean()), 3), claw_offset=round(float(os_.mean()), 3),
                            reach_tol=round(float(max(0.05, rs.max() - rs.mean())), 3), reach_tol_back=round(float(max(0.05, rs.mean() - rs.min())), 3),
                            lat_tol=round(float(max(0.04, np.abs(os_ - os_.mean()).max())), 3))
                print(f"GRIP POINT from {len(ok_)} successful trials: reach {geom['reach']:.2f}, sideways {geom['claw_offset']:+.2f}; "
                      f"the cylinder was gripped from {rs.min():.2f} to {rs.max():.2f} ahead and {os_.min():+.2f} to {os_.max():+.2f} sideways "
                      f"-> tolerances +{geom['reach_tol']:.2f} / -{geom['reach_tol_back']:.2f}, sideways +-{geom['lat_tol']:.2f}. Press s to save.")
        if k == ord("s") and geom:
            json.dump(geom, open("geometry.json", "w"))
            print("saved geometry.json:", geom)
    vis.close()


if __name__ == "__main__":
    main()