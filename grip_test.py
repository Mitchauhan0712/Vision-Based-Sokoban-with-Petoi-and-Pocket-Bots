#!/usr/bin/env python3
"""
grip_test.py  -  FIRST CHECK: at what distance from the Petoi must the cylinder stand, so that the claw really GRIPS it
(and does not push it away)?

  python grip_test.py --port COM13

The Petoi STANDS STILL. You put the cylinder by hand on an orange CROSS that the program draws in front of the claw:
the cross is placed 2.14 (the distance that worked on your video), then CLOSER: 1.99 / 1.84 / 2.04 / 1.94 / 1.74 and 2.24 cells in front of the marker. For every distance:

   1. put the cylinder ON the cross (the window shows the real distance and sideways error, green = good enough)
   2. press SPACE  -> the Petoi runs the grip (the same commands manual.py uses)
   3. answer  y  (the cylinder is in the claw)  or  n  (it was missed / pushed away)
   4. the Petoi puts the cylinder down again; place it on the next cross (the program moves the cross by itself)

After the distances press  g  = RESULT (from which distance to which distance it gripped, the best distance, the sideways play)
and  s  = SAVE it as the grip point (geometry.json; the old one is kept as geometry_before_test.json). manual.py and
pickplace.py then stop the Petoi exactly there.

Keys:  SPACE grip   y / n answer   n/b next / previous distance   + / - distance 0.1 cell   [ / ] cross 0.1 cell sideways
       g result   s save   c clear all trials   q or Esc quit
Every trial is stored in grip_trials.csv (the same file calibrate_geometry.py uses).
"""
import argparse
import csv
import json
import math
import os
import time

import cv2
import numpy as np

from petoi_io import PetoiSerial
from pickplace import CameraVision, connect_robot

PLAN = [2.14, 1.99, 1.84, 2.04, 1.94, 1.74, 2.24]   # cylinder distance in front of the marker (grid cells): 2.14 = the distance that worked on the video, then around it
REACH_RANGE = (0.8, 2.6)


def frame_of(p):
    th = math.radians(p[2])
    u = np.array([math.cos(th), math.sin(th)])          # the claw direction
    v = np.array([-u[1], u[0]])                          # sideways (the robot's right, seen from above)
    return u, v


def measure(p, q):
    u, v = frame_of(p)
    d = np.asarray(q, float) - np.asarray(p[:2], float)
    return float(d @ u), float(d @ v)


def load_holds():
    if not os.path.exists("grip_holds.csv"):
        return []
    try:
        return [(float(r["reach"]), float(r["offset"])) for r in csv.DictReader(open("grip_holds.csv"))]
    except Exception:
        return []


def summarize(trials):
    """-> (geometry dict or None, text lines)"""
    ok = [(r, o) for r, o, s in trials if s]
    bad = [(r, o) for r, o, s in trials if not s]
    lines = []
    if not trials:
        return None, ["no trials yet"]
    lines.append("tried: " + "  ".join(f"{r:.2f}{'+' if s else 'x'}" for r, o, s in trials[-10:]) + "      (+ gripped, x missed)")
    if not ok:
        far = max(r for r, o, s in trials)
        near = min(r for r, o, s in trials)
        lines.append(f"NO grip worked between {near:.2f} and {far:.2f} cells. Try other distances (+ / -), check the cylinder is "
                     f"really in front of the claw, and test the skill with  python petoi_console.py  (type: close).")
        return None, lines
    rs, os_ = np.array([r for r, o in ok]), np.array([o for r, o in ok])
    geom = dict(reach=round(float(rs.mean()), 3), claw_offset=round(float(os_.mean()), 3),
                reach_tol=round(float(max(0.05, rs.max() - rs.mean())), 3),
                reach_tol_back=round(float(max(0.05, rs.mean() - rs.min())), 3),
                lat_tol=round(float(max(0.04, np.abs(os_ - os_.mean()).max())), 3))
    lines.append(f"RESULT: it gripped with the cylinder {rs.min():.2f} to {rs.max():.2f} cells in front of the marker "
                 f"({len(ok)} of {len(trials)} trials). BEST DISTANCE {geom['reach']:.2f}, sideways {geom['claw_offset']:+.2f}.")
    if bad:
        nearer = sorted(r for r, o in bad if r < rs.min())
        farther = sorted(r for r, o in bad if r > rs.max())
        if nearer:
            lines.append(f"too close (missed): {', '.join(f'{x:.2f}' for x in nearer)}")
        if farther:
            lines.append(f"too far (missed): {', '.join(f'{x:.2f}' for x in farther)}")
    holds = load_holds()
    if holds:
        hr, ho = np.array([h[0] for h in holds]), np.array([h[1] for h in holds])
        geom.update(hold_reach=round(float(hr.mean()), 3), hold_offset=round(float(ho.mean()), 3))
        lines.append(f"the carried cylinder hangs {geom['hold_reach']:.2f} cells in front of the marker, {geom['hold_offset']:+.2f} sideways "
                     f"({len(holds)} measurements)")
    if len(ok) < 3:
        lines.append(f"only {len(ok)} successful trial(s): repeat the best distance a few times to know how exact it must be")
    return geom, lines


def main():
    ap = argparse.ArgumentParser(description="guided check: at what distance does the claw grip the cylinder")
    ap.add_argument("--port", default=None)
    ap.add_argument("--dry-run", action="store_true", help="only print the robot commands")
    ap.add_argument("--camera", type=int, default=None, help="camera number (default: CAMERA_INDEX in track.py)")
    args = ap.parse_args()

    vision = CameraVision(camera_index=args.camera)
    robot = connect_robot(vision, args.port, dry_run=args.dry_run)
    c = vision.cell_cm
    trials = []
    if os.path.exists("grip_trials.csv"):
        try:
            trials = [(float(r["reach"]), float(r["offset"]), int(r["success"])) for r in csv.DictReader(open("grip_trials.csv"))]
            print(f"loaded {len(trials)} earlier trials from grip_trials.csv")
        except Exception:
            trials = []
    ui = {"idx": 0, "d": PLAN[0], "s": 0.0, "msg": "", "last": None, "result": []}

    def save_trials():
        with open("grip_trials.csv", "w", newline="") as f:
            wr = csv.writer(f)
            wr.writerow(["reach", "offset", "success"])
            wr.writerows(trials)

    def hook(view):
        h = view.shape[0]
        cv2.putText(view, "SPACE grip   n/b next/prev distance   + / - distance   [ ] sideways   g result   s save   c clear   q quit",
                    (10, h - 12), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1)
        y = h - 40
        for line in reversed(ui["result"][-4:]):
            cv2.putText(view, line[:150], (10, y), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 255, 255), 2)
            y -= 24
    vision.draw_hook = hook

    def ask(question, seconds=90):
        t0 = time.time()
        while time.time() - t0 < seconds and not vision._abort:
            vision.observe(1)
            vision.overlay(text=question + "    y = yes    n = no", banner=None)
            key = vision.pop_key()
            if key in (ord("y"), ord("Y")):
                return True
            if key in (ord("n"), ord("N")):
                return False
        return False

    def next_target(step):
        ui["idx"] = (ui["idx"] + step) % len(PLAN)
        ui["d"], ui["s"] = PLAN[ui["idx"]], 0.0

    print(__doc__)
    try:
        robot.stop()
        while not vision._abort:
            vision.reset_cancel()
            st = vision.observe(2)
            p = None
            if st["petoi"] is not None:
                xy = np.array(st["petoi"]["xy"]) / c
                p = (float(xy[0]), float(xy[1]), float(st["petoi"]["heading_deg"]))
            dets = [tuple(np.array(it["xy"]) / c) for it in st["discs"]] + [tuple(np.array(it["xy"]) / c) for it in st["objects"]]
            meas, target, good = None, None, False
            if p is not None:
                u, v = frame_of(p)
                target = tuple(np.array(p[:2]) + ui["d"] * u + ui["s"] * v)
                near = [q for q in dets if math.hypot(q[0] - target[0], q[1] - target[1]) < 1.0]
                if near:
                    q = min(near, key=lambda q: math.hypot(q[0] - target[0], q[1] - target[1]))
                    meas = measure(p, q)
                    ui["last"] = (time.time(), meas[0], meas[1])
                    good = abs(meas[0] - ui["d"]) <= 0.08 and abs(meas[1] - ui["s"]) <= 0.08
            n = len(trials) + 1
            if p is None:
                vision.overlay(text="the Petoi marker is not visible (the robot must stand inside the picture)", banner=False)
            elif meas is None:
                vision.overlay(goal=target, banner=None,
                               text=f"Trial {n}: put the cylinder ON THE CROSS ({ui['d']:.1f} cells in front of the marker). I do not see a cylinder there. {ui['msg']}")
            else:
                vision.overlay(goal=target, banner=True if good else None,
                               text=f"Trial {n}: cylinder is {meas[0]:.2f} ahead, {meas[1]:+.2f} sideways (cross: {ui['d']:.2f} / {ui['s']:+.2f}) -> "
                                    + ("press SPACE to grip" if good else "move it onto the cross") + f"  {ui['msg']}")
            key = vision.pop_key()
            while key is not None:
                if key == ord(" "):
                    if ui["last"] is None or time.time() - ui["last"][0] > 2.0:
                        ui["msg"] = "(no cylinder seen in the last 2 s - nothing was done)"
                    else:
                        _, r_, o_ = ui["last"]
                        ui["msg"] = ""
                        vision.overlay(text=f"gripping with the cylinder {r_:.2f} cells in front of the marker ... (the window freezes while the skill runs)", banner=None)
                        vision.observe(1)
                        if hasattr(robot, "arm_ready"):        # a claw left at m1 / m2 angles would touch the cylinder: fold it first
                            robot.arm_ready()
                        robot.grip_open()
                        vision.wait(0.5)
                        t_sent = time.time()
                        robot.grip_close()
                        if time.time() - t_sent < 8.0:                    # the skill takes several seconds: do NOT send anything before it ends
                            vision.overlay(text="kpickF is running ... (8 s)", banner=None)
                            vision.wait(8.0 - (time.time() - t_sent))
                        robot.arm_up()
                        vision.wait(0.5)
                        hold_meas = None                                  # a carried cylinder is visible from above: where does it hang?
                        st2 = vision.observe(3)
                        if st2["petoi"] is not None:
                            xy2 = np.array(st2["petoi"]["xy"]) / c
                            p2 = (float(xy2[0]), float(xy2[1]), float(st2["petoi"]["heading_deg"]))
                            u2, v2 = frame_of(p2)
                            exp = np.array(p2[:2]) + (r_ - 0.66) * u2 + o_ * v2
                            cand = [tuple(np.array(it["xy"]) / c) for it in st2["discs"] + st2["objects"]]
                            cand = [q for q in cand if math.hypot(q[0] - exp[0], q[1] - exp[1]) < 1.0]
                            if cand:
                                hold_meas = measure(p2, min(cand, key=lambda q: math.hypot(q[0] - exp[0], q[1] - exp[1])))
                        ok = ask(f"Did it GRIP the cylinder (cylinder was {r_:.2f} ahead, {o_:+.2f} sideways)?")
                        trials.append((round(r_, 3), round(o_, 3), 1 if ok else 0))
                        save_trials()
                        if ok and hold_meas is not None:
                            new_h = not os.path.exists("grip_holds.csv")
                            with open("grip_holds.csv", "a") as fh:
                                if new_h:
                                    fh.write("reach,offset\n")
                                fh.write(f"{hold_meas[0]:.3f},{hold_meas[1]:.3f}\n")
                            print(f"   carried cylinder seen {hold_meas[0]:.2f} ahead, {hold_meas[1]:+.2f} sideways")
                        print(f"trial {len(trials)}: {r_:.2f} ahead, {o_:+.2f} sideways -> {'GRIPPED' if ok else 'missed'}")
                        vision.overlay(text="letting go of the cylinder ...", banner=None)
                        vision.observe(1)
                        t_sent = time.time()
                        robot.arm_down()
                        if time.time() - t_sent < 8.0:
                            vision.wait(8.0 - (time.time() - t_sent))
                        ui["last"] = None
                        next_target(+1)
                        ui["msg"] = "Take the cylinder and put it on the next cross."
                        geom, lines = summarize(trials)
                        ui["result"] = lines
                elif key == ord("n"):
                    next_target(+1)
                elif key == ord("b"):
                    next_target(-1)
                elif key in (ord("+"), ord("=")):
                    ui["d"] = round(ui["d"] + 0.1, 2)
                elif key in (ord("-"), ord("_")):
                    ui["d"] = round(ui["d"] - 0.1, 2)
                elif key == ord("["):
                    ui["s"] = round(ui["s"] - 0.1, 2)
                elif key == ord("]"):
                    ui["s"] = round(ui["s"] + 0.1, 2)
                elif key == ord("c"):
                    trials.clear()
                    save_trials()
                    if os.path.exists("grip_holds.csv"):
                        os.remove("grip_holds.csv")
                    ui["result"], ui["msg"] = [], "all trials cleared"
                elif key in (ord("g"), ord("s")):
                    geom, lines = summarize(trials)
                    ui["result"] = lines
                    for ln in lines:
                        print(ln)
                    if key == ord("s"):
                        if geom is None or not (REACH_RANGE[0] <= geom["reach"] <= REACH_RANGE[1]):
                            ui["msg"] = "nothing saved: no usable result yet"
                        else:
                            try:
                                old = json.load(open("geometry.json")) if os.path.exists("geometry.json") else {}
                            except ValueError:
                                old = {}
                            if old:
                                with open("geometry_before_test.json", "w") as fb:
                                    fb.write(json.dumps(old, default=float))
                            old.update(geom)
                            with open("geometry.json", "w") as fg:
                                fg.write(json.dumps(old, default=float))
                            last = json.load(open("robots/last.json")).get("name") if os.path.exists("robots/last.json") else None
                            if last:                                         # manual.py keeps the values of every robot apart
                                mine = os.path.join("robots", last, "geometry.json")
                                own = json.load(open(mine)) if os.path.exists(mine) else {}
                                own.update(geom)
                                with open(mine, "w") as fo:
                                    fo.write(json.dumps(own, default=float))
                            print("SAVED geometry.json:", old)
                            ui["msg"] = f"SAVED: grip point {geom['reach']:.2f} cells in front of the marker"
                key = vision.pop_key()
    finally:
        try:
            robot.close()
        finally:
            vision.close()
        geom, lines = summarize(trials)
        for ln in lines:
            print(ln)


if __name__ == "__main__":
    main()