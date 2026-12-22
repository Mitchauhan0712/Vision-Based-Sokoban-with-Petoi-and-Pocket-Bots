"""
manual.py - the Petoi as a HELPER for the Pocketbots, controlled by you.

  python manual.py --port COM13

The idea: the Pocketbots push the cylinders along the grid lines. If one gets stuck, the Petoi
 1. picks up ONE cylinder you choose and carries it OUTSIDE THE BOX (to the side), so the Pocketbots can continue, and
 2. later puts it back on a place you choose.

HOW TO USE (video window) - every cylinder shows a NUMBER (#1, #2 ...)
  type the number, then ENTER      the Petoi walks to that cylinder, grips it, carries it outside the box and WAITS there holding it
  p, then LEFT CLICK on the table  the Petoi carries the cylinder there and puts it down (the click snaps to the nearest grid point)
  RIGHT CLICK                      choose the parking spot (outside the box) yourself; otherwise the nearest free side is used
  a, then LEFT CLICK               ADD a cylinder the camera does not find (it gets a number)
  d, then LEFT CLICK               DELETE a wrong cylinder (a false detection)
  Backspace / c                    erase the typed number / clear everything
  AUTOMATIC: in front of the cylinder the Petoi lines the claw up with it by itself (turns a little, steps back if too close), then grips.
  With  python manual.py --confirm  it STOPS after that and tells how far the cylinder is to the left / right of the claw:
     j / l  turn a little left / right      i / k  one step forward / back      SPACE  close the claw (grip) / open it (put down)
     + / -  the claw closes too near / too far: move the GRIP POINT 0.1 cell farther out / closer in (the robot walks there itself)
  Every grip that really worked TEACHES the program where the claw grips (saved in geometry.json; grip_attempts.csv has all tries).
  x                                stop the CURRENT task (the program keeps running)       q or Esc   stop everything and quit

IF THE CLAW PUSHES THE CYLINDER AWAY INSTEAD OF GRIPPING IT, go slower for the last step:
  python manual.py --port COM13 --slow            use the CRAWL gait (kcrF) near the cylinder instead of the walk, and stand still
                                                  1.2 s after every step (the walk keeps coasting after the stop command)
  python manual.py --port COM13 --slow --settle 2 even longer standing still
  python manual.py --port COM13 --slow kwkF --settle 2    keep the normal gait, only wait longer
  Try  python petoi_console.py --port COM13  and type  kcrF  first, to see that your robot really crawls forward with it.

COLLISIONS: by default the Petoi goes straight and does NOT look out for other cylinders or Pocketbots. Start with --avoid to plan
around them with the Petoi's real shape (routeplan.py): it only takes routes and approach lanes that body, arm and claw fit through,
and refuses with "no free route" if there is none.

MOVE LIST OF THE POCKETBOT PROGRAM: when the Pocketbots cannot solve the board alone, the program of the NTNU team writes a list of
cylinders for the Petoi (petoi_relocation.json).   python manual.py --port COM13 --moves     loads the newest list and shows it as arrows.
  m                                carry out the whole list. Before every move the camera checks that the cylinders and Pocketbots
                                   stand as in the list. After a stop press m again: it goes on with the next open move.
--moves switches --avoid on (the Pocketbots already stand on the grid); --no-avoid switches it off again.

POCKETBOTS WITH A NUMBER: the markers 1-8 of the Pocketbot team (Sokoban_markers_A4.pdf) are shown as P1, P2 ... with an arrow = front.
Older POCKETBOTS: the boxes with the square marker (black frame, white square inside) are shown as P1, P2 ... in magenta. They are never
taken for cylinders (cylinders = the blue discs). With --avoid the Petoi plans around them.

CYLINDERS ARE REMEMBERED: each one keeps its number. If the camera misses one for a moment it stays on the map as a grey "ghost"
(#3?) and can still be chosen. If a Pocketbot pushes it one step, the number follows it.
"""
import argparse
import json
import math
import os
import re
import threading
import time

import cv2
import numpy as np

import petoi_moves
import routeplan as R
import track as T
from pickplace import Abort, CameraVision, Config, Mission, Planner, bearing, clamp, connect_robot, dist, wrap


ROBOT_FILES = ("geometry.json", "grip_learned.json",
               "put_learned_mirror.json", "moves_learned.json")
# every robot has its own learned files: robots/<name>/
ROBOT = {"dir": None, "name": None}


def robot_path(path):
    return os.path.join(ROBOT["dir"], path) if ROBOT["dir"] and path in ROBOT_FILES else path


def use_robot(name=None, quiet=False):
    """Every robot has its own learned values in robots/<name>/. Without a name: the robot used last (NOT by COM port: on 19 Dec the same
    robot came on COM3 and then on COM4). While driving, recognise_robot() notices when it is another one."""
    known = robots()
    if name is None:
        if not known:
            name = "robot1"
        else:
            name = load_json(os.path.join(
                "robots", "last.json"), {}).get("name")
            name = name if name in known else known[0]
    name = re.sub(r"[^A-Za-z0-9_-]", "_", str(name))
    d = os.path.join("robots", name)
    if not os.path.isdir(d):
        os.makedirs(d)
        geo = {k: v for k, v in (load_json("geometry.json", {}) or {
        }).items() if not k.startswith("put_")}
        save_json(os.path.join(d, "geometry.json"), geo)
        print(f"NEW robot '{name}': it will learn its moves in the first runs")
    ROBOT["dir"], ROBOT["name"] = d, name
    save_json(os.path.join("robots", "last.json"), {"name": name})
    if not quiet:
        print(f"robot '{name}' (known: {', '.join(robots())}); if it is another one, the program notices it while driving, or start with --robot NAME")


def robots():
    return sorted(q for q in os.listdir("robots") if os.path.isdir(os.path.join("robots", q))) if os.path.isdir("robots") else []


def save_json(path, obj):
    """Write JSON safely: numpy numbers (float32 from the camera) are converted, and the file is only touched when the text is ready."""
    text = json.dumps(obj, default=float)
    with open(robot_path(path), "w") as f:
        f.write(text)


def load_json(path, default=None):
    try:
        with open(robot_path(path)) as f:
            return json.load(f)
    except (OSError, ValueError):
        # missing or damaged file
        return default


class CylinderTracks:
    """A memory of the cylinders on the table: stable numbers, ghosts when the camera misses one, following a pushed cylinder."""

    def __init__(self, match=0.5, moved=1.3, ttl=60.0, confirm=3):
        self.match, self.moved, self.ttl, self.confirm = match, moved, ttl, confirm
        self.tracks = []
        self.next_id = 1

    def _hit(self, t, xy, now):
        t["xy"] = (0.4 * t["xy"][0] + 0.6 * xy[0],
                   0.4 * t["xy"][1] + 0.6 * xy[1])
        t["last_seen"], t["hits"], t["seen_now"] = now, t["hits"] + 1, True

    def update(self, dets, now, blocked=None, keep=()):
        """dets: positions (grid cells) the camera sees NOW. blocked(q): a NEW cylinder may not appear there (the robot's own claw)."""
        for t in self.tracks:
            t["seen_now"] = False
        used_d, used_t = set(), set()
        pairs = sorted((dist(q, t["xy"]), i, ti) for i, q in enumerate(
            dets) for ti, t in enumerate(self.tracks))
        for d, i, ti in pairs:                                           # 1. the same cylinder as before
            if d > self.match:
                break
            if i in used_d or ti in used_t:
                continue
            self._hit(self.tracks[ti], dets[i], now)
            used_d.add(i)
            used_t.add(ti)
        for i, q in enumerate(dets):
            if i in used_d:
                continue
            cands = [(dist(q, t["xy"]), ti) for ti, t in enumerate(self.tracks)
                     if ti not in used_t and not t["seen_now"] and dist(q, t["xy"]) <= self.moved]
            # 2. a missing cylinder re-appears one step away: it was PUSHED
            if cands:
                _, ti = min(cands)
                self._hit(self.tracks[ti], q, now)
                used_d.add(i)
                used_t.add(ti)
            # 3. a new cylinder
            elif blocked is None or not blocked(q):
                self.tracks.append(
                    dict(id=self.next_id, xy=q, last_seen=now, hits=1, seen_now=True, manual=False))
                self.next_id += 1
        kept = []
        # forget: unconfirmed flickers quickly, confirmed ones after ttl
        for t in self.tracks:
            age = now - t["last_seen"]
            if t["manual"] or t["id"] in keep:
                kept.append(t)
            elif t["hits"] >= self.confirm and age <= self.ttl:
                kept.append(t)
            elif t["hits"] < self.confirm and age <= 2.0:
                kept.append(t)
        self.tracks = kept

    def confirmed(self):
        return [t for t in self.tracks if t["manual"] or t["hits"] >= self.confirm]

    def get(self, tid):
        return next((t for t in self.tracks if t["id"] == tid), None)

    def nearest(self, q, radius=0.8):
        c = [t for t in self.confirmed() if dist(t["xy"], q) <= radius]
        return min(c, key=lambda t: dist(t["xy"], q)) if c else None

    def add_manual(self, xy, now):
        t = dict(id=self.next_id, xy=tuple(xy), last_seen=now,
                 hits=99, seen_now=False, manual=True)
        self.next_id += 1
        self.tracks.append(t)
        return t

    def remove(self, tid):
        self.tracks = [t for t in self.tracks if t["id"] != tid]


class Blocked(Exception):
    """--avoid: the next step would touch something."""


class ManualMission(Mission):
    """The same robot skills as the autonomous mission, but the cylinder and the goal come from the operator
    and every other cylinder / Pocketbot is an obstacle."""

    def __init__(self, vision, robot, cfg=None, outdir=None):
        super().__init__(vision, robot, cfg, outdir)
        self.tracks = CylinderTracks()
        # POCKETBOTS = the boxes with the square marker (thick black frame, one white square with a notch). track.py finds those as
        # 'objects' (frame markers); they used to be counted as cylinders (#7 in the run of 19:53). Cylinders are the BLUE DISCS only.
        # stable names P1, P2 ... (they drive around)
        self.pbots = CylinderTracks(match=0.6, moved=2.0, ttl=20.0, confirm=3)
        # Pocketbots with a readable number: {number: dict(xy, heading, last_seen, seen_now)}
        self.numbered = {}
        self.sel_id = None           # the selected cylinder (a track number)
        self.goal_xy = None          # where it has to be put down (grid cells)
        # parking spot chosen by the operator (None = automatic)
        self.park_xy = None
        self.holding = False         # the Petoi is holding a cylinder
        # after the grip the selected cylinder is looked for next to the claw
        self.track_claw = False
        self.ignore_ids = set()      # ArUco IDs that are NOT Pocketbots
        self._pk_prev = None
        seen = load_json("moves_learned.json", {})
        self.odd_moves = {}
        # --avoid: what each move really did (measured by the camera while driving)
        self.seen = seen if isinstance(seen, dict) else {}
        self.moves, self.close_moves = R.learned(
            R.MOVES, self.seen), R.learned(R.CLOSE_MOVES, self.seen)
        # plan around other cylinders / Pocketbots (switched OFF for now: --avoid)
        self.avoid = False
        # stop in front of the cylinder / target and let the OPERATOR check the claw (main() switches it on)
        self.confirm = False
        self.put_skill = "mirror"
        # how far the last put-down ended from the clicked crossing (cells)
        self.last_place_err = None
        self.last_place_id = None
        self.last_place_target = None
        # "good enough": do not try again below this (the camera itself is +-0.09 cell)
        self.place_good = 0.12
        # after the put-down drive to the parking spot (then the camera sees the cylinder)
        self.park_after = True
        # how many short back steps after the put-down (0 = do not move at all)
        self.retreat_steps = 4
        # stop backing away as soon as the placed cylinder has moved this far (cells)
        self.retreat_tol = 0.15
        # "clear" = close the claw only when far from the cylinder, "retreat" = right after the back step(s)
        self.close_when = "clear"
        # commands sent AFTER backing away (close the claw only when the robot is clear of the cylinder)
        self.after_retreat = ""
        # commands sent AFTER the release and BEFORE backing away (lift the arm clear of the cylinder)     # the arm skill that puts the cylinder down (kputF = in front of the arm, kputD = under the arm: set down, not released in the air)
        self.after_put = ""
        # with the operator in the loop: after 2 failed tries get CLOSE and hand over instead of cycling for 30 s
        self.handover_ok = False

    # ---- the selected cylinder as a position (the setter accepts a position: it selects / creates the nearest track)
    @property
    def sel(self):
        t = self.tracks.get(self.sel_id) if self.sel_id is not None else None
        return None if t is None else tuple(t["xy"])

    @sel.setter
    def sel(self, xy):
        if xy is None:
            self.sel_id = None
            return
        t = self.tracks.nearest(
            xy, 0.8) or self.tracks.add_manual(xy, time.time())
        self.sel_id = t["id"]

    # ------------------------------------------------------------------ perception
    def in_robot_footprint(self, q, pet):
        """A new 'cylinder' on the Petoi itself (its claw, its marker) is not a cylinder."""
        th = math.radians(pet[2])
        dx, dy = q[0] - pet[0], q[1] - pet[1]
        along, lat = dx * \
            math.cos(th) + dy * math.sin(th), abs(-dx *
                                                  math.sin(th) + dy * math.cos(th))
        return -1.3 < along < self.cfg.reach + 0.7 and lat < 0.9

    def observe(self):
        if self.v.aborted():
            raise Abort()
        st = self.v.observe()
        c = self.v.cell_cm
        # cylinders: the blue discs
        dets = [tuple(np.array(it["xy"]) / c) for it in st["discs"]]
        # Pocketbots: the square frame markers
        pdets = [tuple(np.array(it["xy"]) / c) for it in st["objects"]]
        w = dict(petoi=None, edge=None, dets=dets)
        # blue shapes that are NOT round (fallen / half covered)
        w["blobs"] = [tuple(np.array(b["xy"]) / c)
                      for b in st.get("blobs", [])]
        if st["petoi"] is not None:
            xy = np.array(st["petoi"]["xy"]) / c
            w["petoi"] = (float(xy[0]), float(xy[1]),
                          float(st["petoi"]["heading_deg"]))
            vx, size, cpx = st["petoi"].get("view_xy"), st.get(
                "view_size"), st.get("cell_px")
            if vx is not None and size and cpx:
                w["edge"] = float(
                    min(vx[0], vx[1], size[0] - vx[0], size[1] - vx[1]) / cpx)
        pet = w["petoi"]
        free = dets
        if pet is not None and self.sel_id is not None and (self.holding or self.track_claw):
            # the cylinder in the claw IS the selected one: no other number may jump onto it (19 Dec: #5 took over the carried #2)
            hp = self.hold_point(w)
            near_hp = [q for q in dets if dist(q, hp) < 0.6]
            t = self.tracks.get(self.sel_id)
            if near_hp and t is not None:
                q = min(near_hp, key=lambda q: dist(q, hp))
                t["xy"], t["last_seen"], t["seen_now"] = q, time.time(), True
                free = [x for x in dets if x is not q]
        mine = self.tracks.get(self.sel_id) if len(free) != len(dets) else None
        if mine is not None:
            # already placed above: keep it out of the matching
            self.tracks.remove(mine["id"])
        self.tracks.update(free, time.time(), blocked=(lambda q: self.in_robot_footprint(q, pet)) if pet is not None else None,
                           keep={self.sel_id} if self.sel_id is not None else ())
        if mine is not None:
            self.tracks.tracks.append(mine)
        # visible AND remembered cylinders: all are obstacles
        w["cyls"] = [tuple(t["xy"]) for t in self.tracks.confirmed()]
        w["visible_cyls"] = [tuple(t["xy"])
                             for t in self.tracks.confirmed() if t["seen_now"]]
        self.pbots.update(pdets, time.time())
        now = time.time()
        for b in self.numbered.values():
            b["seen_now"] = False
        for b in st.get("pocketbots", []):
            self.numbered[b["id"]] = dict(xy=tuple(
                np.array(b["xy"]) / c), heading=float(b["heading_deg"]), last_seen=now, seen_now=True)
        self.numbered = {n: b for n, b in self.numbered.items(
        ) if now - b["last_seen"] <= 60.0}                      # hidden for a while (the arm above it): still an obstacle
        w["pocketbots"] = [(b["name"], b["xy"]) for b in self.all_pocketbots()]
        pockets = [tuple(np.array(a["xy"]) / c) for a in st["other_aruco"]
                   if a["id"] not in self.ignore_ids] if self.avoid else []
        if self.avoid:
            pockets += [xy for _, xy in w["pocketbots"]]
        w["pockets"] = pockets
        w["pocket"] = min(pockets, key=lambda q: dist(q, pet)) if (
            pockets and pet is not None) else None
        # is the nearest Pocketbot moving?
        if w["pocket"] is not None:
            # (with two of them the NEAREST one may change: not moving)
            if self._pk_prev and min(dist(a, w["pocket"]) for a in self._pk_prev) > 0.12:
                self.pocket_moving = 3
            else:
                self.pocket_moving = max(
                    0, getattr(self, "pocket_moving", 0) - 1)
        self._pk_prev = list(pockets)
        # the selected cylinder as the camera sees it NOW: at its place, or (after the grip) next to the claw
        obs, sel = None, self.sel
        if sel is not None:
            others = [tuple(t["xy"]) for t in self.tracks.confirmed(
                # the OTHER cylinders (other numbers)
            ) if t["id"] != self.sel_id]
            def is_other(q): return any(dist(q, o) < 0.35 for o in others)
            near = [q for q in dets if dist(q, sel) < 0.7 and not is_other(q)]
            if self.track_claw and pet is not None:
                near += [q for q in dets if dist(q, self.hold_point(w))
                         < 0.9 and not is_other(q)]
            if near:
                anchor = self.hold_point(w) if (
                    self.track_claw and pet is not None) else sel
                obs = min(near, key=lambda q: dist(q, anchor))
        w["movable_obs"] = obs
        w["movable_seen"] = obs is not None
        w["movable"] = obs if obs is not None else sel
        w["target"] = self.goal_xy
        self._w = w
        return w

    def all_pocketbots(self):
        """[dict(name, number or None, xy, heading or None, seen_now)]: the numbered ones, and boxes whose marker cannot be read."""
        out = [dict(name=f"P{n}", number=n, **b)
               for n, b in sorted(self.numbered.items())]
        for t in self.pbots.confirmed():
            if all(dist(t["xy"], b["xy"]) > 0.5 for b in self.numbered.values()):
                out.append(dict(name=("P?" if self.numbered else "P") + str(
                    t["id"]), number=None, xy=tuple(t["xy"]), heading=None, seen_now=t["seen_now"]))
        return out

    def carry_out(self, plan, retry=0, say=lambda text: None):
        """Do the open moves of a list from the Pocketbot program (petoi_moves.MoveList). The camera decides which move is next."""
        last = -1
        while True:
            if self.holding:
                return False, "the Petoi still holds a cylinder: put it down first (p + click), then press m again"
            try:
                for _ in range(5):
                    w = self.observe()
            except Abort:
                return False, "stopped by you"
            k, note = plan.progress(w["cyls"], [(b["number"], b["xy"]) for b in self.all_pocketbots()])
            if k is None:
                return False, "MOVE LIST: " + note
            if k == len(plan.moves):
                return True, "MOVE LIST DONE. Drive the Petoi off the grid and take a NEW photo in the Pocketbot program"
            if k <= last:
                return False, f"MOVE LIST: move {k + 1} did not change the board"
            if note:
                self.log("NOTE: " + note +
                         ": avoiding the place given in the list")
            for n, xy in plan.robots.items():                  # a robot the camera cannot read is still an obstacle (10 minutes)
                if n not in self.numbered:
                    self.numbered[n] = dict(xy=tuple(map(
                        float, xy)), heading=None, last_seen=time.time() + 600, seen_now=False)
            last, (src, dst) = k, plan.moves[k]
            for attempt in range(retry + 1):
                t = self.tracks.nearest(dst if attempt else src, 0.5)
                if t is None:
                    return False, f"MOVE LIST: no cylinder at {src}"
                self.sel_id = t["id"]
                say(f"move {k + 1} of {len(plan.moves)}: cylinder {t['id']} from {src} to {dst}")
                ok, why = self.pick_and_park()
                if ok:
                    self.goal_xy = tuple(float(v) for v in dst)
                    self.last_place_err = None
                    ok, why = self.place_at()
                    # measured and close enough for the Pocketbots, or measured and too far
                    off = self.last_place_err
                    if off is not None:
                        ok = off <= petoi_moves.PLACE_TOL
                    elif ok:                                   # the camera did not see it: never go on blindly
                        ok = False
                    if not ok and off is not None and off < 0.5 and attempt < retry:
                        self.log(f"{off:.2f} cell off: trying again")
                        continue
                break
            if not ok:
                return False, f"MOVE LIST stopped at move {k + 1}: {why}"

    def obstacles(self, w, include_movable, include_target=True, extra=0.0):
        """Every Pocketbot and every cylinder (seen or remembered) except the one we are dealing with."""
        cfg, out = self.cfg, []
        if not self.avoid:
            # no collision planning for now
            return out
        for q in w.get("pockets", []):
            out.append((q[0], q[1], cfg.pocketbot_radius +
                       cfg.robot_radius + cfg.safety + extra))
        held = self.hold_point(w) if (
            self.holding and w["petoi"] is not None) else None
        sel = self.sel
        for q in w.get("cyls", []):
            if sel is not None and dist(q, sel) < 0.5 and not include_movable:
                # the cylinder we want to pick up
                continue
            if held is not None and dist(q, held) < 0.8:
                continue                                              # the cylinder in the claw
            out.append((q[0], q[1], cfg.movable_radius +
                       cfg.robot_radius + cfg.safety + extra))
        return out

    # ------------------------------------------------------------------ --avoid: routes with the Petoi's real shape (routeplan.py)
    def route_obstacles(self, w, skip_sel=False, placed=None):
        """[(x, y, radius, margin, name)] of everything the Petoi must not touch. placed: the cylinder it has just put down."""
        out = [(q[0], q[1], R.BOT_R, R.MARGIN_BOT, "a Pocketbot")
               for q in w.get("pockets", [])]
        held = self.hold_point(w) if (
            self.holding and w["petoi"] is not None) else None
        for t in self.tracks.confirmed():
            q = tuple(t["xy"])
            if t["id"] == self.sel_id and (skip_sel or self.holding or placed is not None):
                continue
            if held is not None and dist(q, held) < 0.35:
                continue                                              # the cylinder in the claw
            out.append((q[0], q[1], R.CYL_R, R.MARGIN, f"cylinder #{t['id']}"))
        gone = getattr(self, "_without", None)
        if gone is not None:
            out = [o for o in out if o[4] != gone[4] or dist(o, gone) > 0.05]
        if placed is not None:
            out.append((placed[0], placed[1], R.CYL_R,
                       R.MARGIN, "the cylinder just put down"))
        return out

    def refresh_moves(self):
        """Use what was learned NOW (not only on the next route). True = something changed enough to plan again."""
        old = self.moves
        self.moves, self.close_moves = R.learned(
            R.MOVES, self.seen), R.learned(R.CLOSE_MOVES, self.seen)
        return any(abs(a[2] - b[2]) > 4.0 or abs(a[3] - b[3]) > 0.10 for a, b in zip(old.values(), self.moves.values()))

    def recognise_robot(self, name, close, got):
        """Which of the known robots moves like this? Compare every move with what each of them has learned."""
        if not ROBOT["dir"]:
            return False
        if getattr(self, "_fits", None) is None:
            self._fits = {}
            for r in robots():
                seen = self.seen if r == ROBOT["name"] else load_json(
                    os.path.join("robots", r, "moves_learned.json"), {}) or {}
                if len(seen) >= 5:
                    self._fits[r] = [0.0, R.learned(
                        R.MOVES, seen), R.learned(R.CLOSE_MOVES, seen)]
        for v in self._fits.values():
            v[0] = 0.9 * v[0] + R.misfit(v[2 if close else 1][name], got)
        mine = self._fits.get(ROBOT["name"])
        best = min(
            self._fits, key=lambda r: self._fits[r][0]) if self._fits else None
        if mine is None or best == ROBOT["name"] or mine[0] - self._fits[best][0] < 6.0:
            return False
        self.log(
            f"this robot moves like '{best}', not like '{ROBOT['name']}': using its learned values from now on")
        use_robot(best, quiet=True)
        self.seen, self.odd_moves = load_json(
            "moves_learned.json", {}) or {}, {}
        geo, cfg = load_json("geometry.json", {}) or {}, self.cfg
        cfg.reach, cfg.claw_offset = geo.get(
            "reach", cfg.reach), geo.get("claw_offset", cfg.claw_offset)
        if self.put_skill == "mirror" and "put_reach_mirror" in geo:
            cfg.put_reach, cfg.put_offset = geo["put_reach_mirror"], geo["put_offset_mirror"]
        self._fits = None
        return True

    def learn_move(self, name, before, after, table):
        """What did the last move really do? Every normal result is kept in moves_learned.json (the last 15 per command), so the plans use
        what THIS robot does. False = something unusual happened (caught, pushed, a lost command): not learned."""
        c, s = math.cos(math.radians(before[2])), math.sin(
            math.radians(before[2]))
        dx, dy = after[0] - before[0], after[1] - before[1]
        got = (wrap(after[2] - before[2]), dx * c + dy * s, -dx * s + dy * c)
        mv = table[name]
        # a straight step that turned: a foot caught, says nothing about the robot
        twisted = abs(mv[2]) < 8.0 and abs(got[0] - mv[2]) > 12.0
        if not self.holding and not twisted and self.recognise_robot(name, table is self.close_moves, got):
            return True
        key = f"{mv[0]} {mv[1]:.2f}"
        odd = self.odd_moves.setdefault(key, [])
        if not R.plausible(mv, got):
            if not twisted:
                odd.append([round(float(v), 3) for v in got])
            if not self.holding and not twisted and R.same_again(odd):
                self.log(
                    f"'{name}' does this every time ({got[0]:+.0f} deg, {got[1]:+.2f} cells): this robot moves differently -> learned")
                self.seen[key], self.odd_moves[key] = odd[-2:], []
                save_json("moves_learned.json", self.seen)
                return True
            self.log(f"UNUSUAL: '{name}' turned {got[0]:+.0f} deg and moved {got[1]:+.2f} / {got[2]:+.2f} cells (expected {mv[2]:+.0f} deg, "
                     f"{mv[3]:+.2f}): a foot caught (paper edge?), pushed, or a command was lost. Not learned")
            return False
        # (with a cylinder the gait is a little different)
        if not self.holding:
            self.odd_moves[key] = []
            self.seen[key] = (self.seen.get(key, []) +
                              [[round(float(v), 3) for v in got]])[-15:]
            try:
                save_json("moves_learned.json", self.seen)
            except OSError:
                pass
        return True

    def _solve(self, field, goals):
        """field.solve takes 1 - 3 s: do it in the background while the camera window stays alive."""
        box = {}
        th = threading.Thread(target=lambda: box.update(
            ok=field.solve(goals)), daemon=True)
        th.start()
        while th.is_alive():
            th.join(0.02)
            self.v.wait(0.02)
        return box.get("ok", False)

    def why_blocked(self, p, obs, box, goals_fn, w):
        """Find out what is in the way: leave out one thing at a time and see whether a route appears."""
        def left(o, b):
            f = R.MoveField(b, o, held=self.holding, moves=self.moves)
            return float(f.value(*p)) if self._solve(f, goals_fn(f.X, f.Y, f.H, w)) else 99.0
        near = sorted(obs, key=lambda o: dist(o, p))[:12]
        res = []
        for o in near:
            rest = [q for q in obs if q is not o]
            self._without = o
            try:
                res.append((left(rest, box), o))
            finally:
                self._without = None
        best = min(res, key=lambda r: r[0]) if res else (99.0, None)
        if best[0] < 28.0:
            return f"no free route; it would work without {best[1][4]} at ({best[1][0]:.1f},{best[1][1]:.1f})"
        if left(obs, (box[0] - 0.6, box[1] - 0.6, box[2] + 0.6, box[3] + 0.6)) < 28.0:
            return "no free route inside the camera picture (there is one just outside: the camera would have to see more floor)"
        return "no free route: too many things stand around it"

    def drive_route(self, goals_fn, label, placed=None):
        """Drive to the goal poses (goals_fn(x, y, heading, w) -> True / False, arrays). The table of routeplan.MoveField says for every
        pose which of the robot's real moves leaves the fewest moves to go. It is only computed again when something on the table moved."""
        cfg, lost, stuck, pstate = self.cfg, 0, 0, {}
        box = self.v.view_box()
        field, sig, last, used, budget = None, None, None, 0, None
        for _ in range(cfg.max_iters):
            w = self.observe()
            p = w["petoi"]
            if p is None:
                lost += 1
                self.stop()
                if lost == 3 and last is not None:                     # walked out of the picture: undo the last move
                    kind = "fwd" if last[0].startswith("back") else "back"
                    self.log(
                        f"the marker is not visible: undoing the last move ({last[0]}) to get back into the picture", w)
                    self.burst(kind, 0.8)
                    last = None
                elif lost >= 7:
                    return False, "Petoi marker lost"
                self.v.wait(0.3)
                continue
            lost = 0
            go, msg = self.pause_for_pocketbot(w, pstate)
            if go is None:
                last = None
                continue
            if go is False:
                return False, msg
            if last is not None:
                self.learn_move(last[0], last[1], p, self.moves)
                last = None
                if self.refresh_moves():
                    # the robot moves differently than planned: plan again with the truth
                    sig = None
            if bool(goals_fn(np.array([p[0]]), np.array([p[1]]), np.array([p[2]]), w)[0]):
                return True, "reached " + label + (f" after {used} moves" if used else ": nothing is in the way, going straight there")
            obs = self.route_obstacles(w, placed=placed)
            now = [(o[0], o[1], o[4]) for o in obs]
            moved = sig is None or len(sig) != len(now) or any(
                min(dist(a, b) for b in sig) > 0.12 for a in now)
            why = "no free route"
            if moved:
                field = R.MoveField(
                    box, obs, held=self.holding, moves=self.moves)
                if self._solve(field, goals_fn(field.X, field.Y, field.H, w)):
                    sig, budget = now, None
                else:
                    field, sig = None, None
            if field is not None:
                field.obs = obs
                name, left, hit = field.best(p)
                if used >= 6 and left <= 4.5 and bool(goals_fn(np.array([p[0]]), np.array([p[1]]), np.array([p[2]]), w, less=0.05)[0]):
                    # do not hop around for the last few millimetres
                    return True, f"reached {label} after {used} moves (a tight lane)"
                # (a pose that touches something costs 25 moves)
                if left >= (28.0 if used == 0 else 45.0):
                    why = "no free route"
                elif name is None:
                    why = f"every useful move would touch {hit[4]}"
                else:
                    if budget is None:
                        budget = used + max(20, int(2.5 * left) + 8)
                    if used >= budget:
                        return False, f"not getting closer to the {label}: {used} moves used and still about {left:.0f} to go"
                    used, stuck = used + 1, 0
                    pts = field.preview(p)
                    self.v.overlay(
                        path=pts, goal=pts[-1], text=f"{self.phase_name}: {label} - {name}, about {left:.0f} moves to go")
                    self.log(
                        f"route: {name} (about {left:.0f} moves to go)", w)
                    last = (name, p)
                    self.burst(self.moves[name][0], self.moves[name][1])
                    continue
            stuck += 1
            self.stop()
            # waiting only helps when something is moving
            tries = cfg.block_retries if getattr(
                self, "pocket_moving", 0) > 0 else 2
            self.log(f"{label}: {why} (wait {stuck}/{tries})", w)
            if stuck >= tries:
                if why == "no free route":
                    self.v.overlay(
                        text=f"{self.phase_name}: no free route - looking for what is in the way ...")
                    why = self.why_blocked(p, obs, box, goals_fn, w)
                return False, f"no collision-free path to {label}: {why}"
            self.v.wait(1.0)
            # look and compute again: something may have moved
            sig = None
        return False, f"gave up navigating to {label}"

    def route_to_object(self, key, strict=False):
        """Drive until the cylinder / target only needs a STRAIGHT walk on a free lane (often that is the case at once: an easy target)."""
        cfg = self.cfg
        self.settle(5)
        self.moves, self.close_moves = R.learned(
            R.MOVES, self.seen), R.learned(R.CLOSE_MOVES, self.seen)
        put = key != "movable"
        reach = cfg.put_reach if (
            put and cfg.put_reach is not None) else cfg.reach
        off = cfg.put_offset if (
            put and cfg.put_offset is not None) else cfg.claw_offset
        box = self.v.view_box()

        def goals(x, y, h, w, less=0.0):
            obj = w["target"] if put else w["movable"]
            return R.facing(x, y, h, obj, reach, off, self.route_obstacles(w, skip_sel=True), box,
                            # strict: after a blocked try, line up better
                            tol=8.0 if strict else 16.0, near=0.6 if strict else 0.1, less=less)
        return self.drive_route(goals, "target standoff" if put else "cylinder standoff")

    def route_to_park(self, w, placed=None):
        """Drive to the chosen parking spot, or to whichever spot beside the paper is easiest to reach."""
        cfg = self.cfg
        b = self.v.view_box()

        def goals(x, y, h, w, less=0.0):
            if self.park_xy is not None:
                return np.hypot(x - self.park_xy[0], y - self.park_xy[1]) <= 0.45
            # beside the paper ...
            out = (x <= -0.8) | (x >= cfg.cols +
                                 0.8) | (y <= -0.8) | (y >= cfg.rows + 0.8)
            ok = out & (x >= b[0]) & (x <= b[2]) & (y >= b[1]) & (y <= b[3])
            for ob in self.route_obstacles(w, placed=placed):
                # ... and not in anybody's way
                ok = ok & (R.clearance(x, y, np.radians(
                    h), ob, R.rects(True)) >= 0.25)
            return ok
        return self.drive_route(goals, "parking spot", placed=placed)

    def burst(self, kind, secs, slow=False, settle=None):
        total = self.cfg.settle_s if settle is None else settle
        super().burst(kind, secs, slow=slow, settle=min(0.25, total))
        # again: one lost stop command made the Petoi walk back 2 cells (20:56 run)
        self.stop()
        self.v.wait(max(0.0, total - 0.25))

    def _guarded(self, fn, key):
        """Run a part of the final approach; if a step would touch something, drive to another free lane and try again."""
        if not self.avoid or getattr(self, "_guard", False):
            return fn()
        for _ in range(3):
            self._guard = True
            try:
                return fn()
            except Blocked as e:
                hit = str(e)
            finally:
                self._guard = False
            self.log(f"{hit}: driving to a free lane again")
            ok, why = self.route_to_object(key, strict=True)
            if not ok:
                return False, why
        return False, f"the final approach does not work out: {hit}"

    def close_in(self, label, key):
        """--avoid: from a free lane to the grip / put-down point. Far away it walks; near the object it only makes SMALL corrections
        (crawl, tiny back step, small turns) until the claw is in the window, and never drives away again unless everything is blocked."""
        cfg, put = self.cfg, key != "movable"
        reach = cfg.put_reach if (
            put and cfg.put_reach is not None) else cfg.reach
        off = cfg.put_offset if (
            put and cfg.put_offset is not None) else cfg.claw_offset
        if put:
            ahead, half = (reach - 0.08, reach + 0.08), 0.10
        # the distances at which every grip held (grip_attempts.csv)
        elif abs(getattr(self, "_shift_used", 0.0)) < 0.01:
            ahead, half = (max(cfg.grip_min, reach - 0.08),
                           max(cfg.grip_min + 0.14, reach + 0.08)), 0.11
        # a retry at another distance after a failed grip
        else:
            ahead, half = (reach - 0.07, reach + 0.07), 0.11
        tag = (tuple(round(v, 3) for v in ahead + (off, half)),
               tuple(self.close_moves.values()))
        if getattr(self, "_close_tag", None) != tag:
            self._close, self._close_tag = R.CloseIn(
                ahead, (off - half, off + half), self.close_moves), tag
        table, lost, blocked = self._close, 0, 0
        # the crawl is the only small step forward this robot has
        cfg.slow_gait = cfg.slow_gait or "kcrF"

        def look():
            w = self.observe()
            if w["petoi"] is None:
                return w, None
            obj = w["target"] if put else self._grip_target(w)[0]
            if obj is None:
                return w, None
            p, dx, dy = w["petoi"], obj[0] - \
                w["petoi"][0], obj[1] - w["petoi"][1]
            c, s = math.cos(math.radians(p[2])), math.sin(math.radians(p[2]))
            return w, (dx * c + dy * s, -dx * s + dy * c)

        n, box, last = 0, self.v.view_box(0.5), None
        while n < 30:
            w, q1 = look()
            w2, q2 = look()
            if q2 is None:
                w2, q2 = w, q1
            if q2 is None:
                lost += 1
                self.stop()
                if lost >= 6:
                    if w2["petoi"] is None:
                        return False, "Petoi marker lost"
                    lying = w2.get("blobs", [])
                    return False, f"the {label} is not where the program thinks: put it back or add it again (a)." + (
                        f" A blue shape lies at ({lying[0][0]:.1f},{lying[0][1]:.1f}): probably the cylinder, fallen over." if lying else "")
                self.v.wait(0.3)
                continue
            lost = 0
            if last is not None:
                self.learn_move(last[0], last[1],
                                w2["petoi"], self.close_moves)
                last = None
                old = tuple(self.close_moves.values())
                self.refresh_moves()
                if max(abs(p_[2] - q_[2]) / 40.0 + abs(p_[3] - q_[3]) for p_, q_ in zip(old, self.close_moves.values())) > 0.12:
                    table = self._close = R.CloseIn(
                        ahead, (off - half, off + half), self.close_moves)
            a, s = q2 if q1 is None or math.hypot(
                q1[0] - q2[0], q1[1] - q2[1]) > 0.3 else (0.5 * (q1[0] + q2[0]), 0.5 * (q1[1] + q2[1]))
            where = f"{a:.2f} ahead (wanted {ahead[0]:.2f} - {ahead[1]:.2f}), {s - off:+.2f} sideways"
            if abs(math.degrees(math.atan2(s - off, max(a, 0.3)))) > 28.0 or a < 1.25:
                # twisted away (a foot caught): small moves cannot repair that
                raise Blocked(f"off the lane ({where})")
            still = getattr(self, "_close_ok", None) == getattr(
                self, "_moves", 0)      # accepted before and not moved since
            if table.ready(a, s) or (n >= 8 and table.ready(a, s, 0.05)) or (still and table.ready(a, s, 0.10)):
                self._close_ok = getattr(self, "_moves", 0)
                return True, f"claw lined up with the {label} after {n} small moves: {where}"
            p, obs, pick, hit = w2["petoi"], self.route_obstacles(
                w2, skip_sel=True), None, None
            best = table.ranked(a, s)
            # negative: already too close to the edge
            edge = min(p[0] - box[0], box[2] - p[0],
                       p[1] - box[1], box[3] - p[1])
            # a GOOD move with room to spare, then in a tight place, then a detour
            for margin, worse in ((0.05, 0.6), (0.0, 0.6), (0.0, 1.5)):
                for c, name in best[:9]:
                    if c > best[0][0] + worse:
                        break                                               # the remaining moves do not help
                    x, y, _ = R.after(p, *self.close_moves[name][2:5])
                    if min(x - box[0], box[2] - x, y - box[1], box[3] - y) < min(0.0, edge):
                        hit = hit or (
                            0, 0, 0, 0, "the edge of the camera picture")
                        continue
                    h = R.safe_move(
                        p, self.close_moves[name], obs, self.holding, margin=margin)
                    if h is None:
                        pick = (c, name)
                        break
                    hit = hit or h
                if pick is not None:
                    break
            if pick is None:
                if table.ready(a, s, 0.05):
                    self._close_ok = getattr(self, "_moves", 0)
                    return True, f"close enough, and {hit[4]} leaves no room for another correction: {where}"
                blocked += 1
                if blocked >= 3:
                    self.log(
                        f"{where}: every useful small move would touch {hit[4]}", w2)
                    raise Blocked(f"every small move would touch {hit[4]}")
                self.v.wait(0.4)
                continue
            blocked = 0
            c, name = pick
            cmd, secs = self.close_moves[name][:2]
            self.v.overlay(goal=w2["target"] if put else w2["movable"],
                           text=f"{self.phase_name}: {where} -> {name}")
            self.log(f"{where} -> {name} (about {c:.0f} moves to go)", w2)
            near = a < ahead[1] + 0.5
            last = (name, p)
            self.burst("fwd" if cmd == "slow" else cmd, secs, slow=(
                cmd == "slow"), settle=cfg.final_settle_s if near else None)
            n += 1
        return False, f"could not line the claw up with the {label} in 30 small moves"

    def approach_object(self, label, key):
        if self.avoid:
            return self._guarded(lambda: self.close_in(label, key), key)
        return self._guarded(lambda: super(ManualMission, self).approach_object(label, key), key)

    # ------------------------------------------------------------------ helpers
    def default_park(self, w):
        """A free spot at the SIDE of the table (outside the paper), on the side nearest to the Petoi."""
        cfg = self.cfg
        cands = []
        # prefer farther out, but take a closer spot if that is off-picture
        for m in (cfg.park_margin, 1.2, 0.8):
            cands += [(-m, y) for y in (cfg.rows / 2, 0.6, cfg.rows - 0.6)] + \
                [(cfg.cols + m, y)
                 for y in (cfg.rows / 2, 0.6, cfg.rows - 0.6)]
            cands += [(x, -m) for x in (cfg.cols / 2, 0.6, cfg.cols - 0.6)] + \
                [(x, cfg.rows + m)
                 for x in (cfg.cols / 2, 0.6, cfg.cols - 0.6)]
        pl = Planner(self.bounds(w), cfg.res)
        pl.build(self.obstacles(w, False), start=w["petoi"][:2])
        free = [q for q in cands if not pl.blocked(q)]
        # the camera MUST still see the robot there, or the marker is lost
        in_view = getattr(self.v, "in_view", None)
        inside = [q for q in free if in_view is None or in_view(q)]
        if not inside:
            if free:
                self.log(
                    "every parking spot beside the paper is outside the camera picture: parking at the nearest edge of the picture")
            return min(free, key=lambda q: dist(q, w["petoi"])) if free else None
        return min(inside, key=lambda q: dist(q, w["petoi"]))

    def settle(self, n=5):
        """Look a few times before planning: a cylinder needs three sightings to be remembered."""
        w = None
        for _ in range(n):
            w = self.observe()
            self.v.wait(0.1)
        return w

    def recover_marker(self, tries=6):
        """The Petoi walked out of the camera picture (usually at the parking spot): walk BACKWARDS (the way it came) until the
        marker is seen again, instead of stopping with the cylinder in the claw."""
        self.log(
            "the Petoi marker is not visible: backing up to get into the camera picture again")
        for k in range(tries):
            self.burst("back", 0.8)
            w = self.observe()
            if w["petoi"] is not None:
                self.log(
                    f"the marker is visible again after {k + 1} step(s) back")
                return w
        return None

    def back_out(self, w, obj, label):
        """The Petoi is closer to the object than the distance from which it may turn (the claw would swing into it): get out of the
        no-turn zone STRAIGHT, without turning. Backwards if the claw points at the object, forwards if it points away."""
        cfg = self.cfg
        ring = cfg.reach + cfg.near_zone + 0.2
        for k in range(8):
            p = w["petoi"]
            if p is None:
                # marker lost while backing out: the caller handles it
                return w
            d = dist(p, obj)
            if d >= ring:
                return w
            err = wrap(bearing(p, obj) - p[2])
            # the claw points at the object: back out; away from it: walk on
            kind = "back" if abs(err) <= 90 else "fwd"
            self.log(f"the Petoi is {d:.1f} cells from the {label}: too close to turn safely -> {'backing' if kind == 'back' else 'walking'} "
                     f"straight out ({k + 1})", w)
            self.burst(kind, 0.8)
            w = self.observe()
        return w

    def goto_standoff(self, goal_fn, include_movable, label, none_msg, obj_fn=None):
        """Walk to a standing point (goal_fn(w) chooses it). If the point turns out to be blocked (a cylinder was just recognised
        there), choose another one."""
        cfg, why = self.cfg, ""
        for attempt in range(3):
            w = self.settle(5 if attempt == 0 else 2)
            if w["petoi"] is None:
                return False, "the Petoi marker is not visible"
            if obj_fn is not None and obj_fn(w) is not None:
                # first: out of the no-turn zone, in a straight line
                w = self.back_out(w, obj_fn(w), label.replace(" standoff", ""))
                if w["petoi"] is None:
                    return False, "the Petoi marker is not visible"
            goal = goal_fn(w)
            if goal is None:
                return False, none_msg
            if dist(w["petoi"], goal) <= 1.0:
                self.log(
                    "the standing point is already close: straight to the final approach", w)
                return True, "close"
            ok, why = self.navigate(
                goal, cfg.approach_tol, include_movable=include_movable, label=label)
            if ok:
                return True, why
            if "no collision-free path" not in why:
                return False, why
            self.log(
                "the standing point is blocked now (another cylinder / Pocketbot) -> choosing another one", w)
        return False, why

    # ---- the operator looks at the claw before it closes / opens (a few tenths of a cell sideways = the claw pushes the cylinder away)
    def _clock(self):
        # the simulator has its own clock
        return self.v.t if hasattr(self.v, "t") else time.time()

    def _keys_flush(self):
        pop = getattr(self.v, "pop_key", None)
        while pop is not None and pop() is not None:
            pass

    # ---- the grip point is LEARNED from grips that really worked (the operator / the camera confirmed them)
    def pose_of(self, w, obj, key="movable"):
        """(along, side) of `obj` relative to where the program thinks the grip point is: along + = farther ahead,
        side + = to the robot's LEFT (seen from above)."""
        p = w["petoi"]
        cp = self.claw_point(w, key)
        th = math.radians(p[2])
        dx, dy = obj[0] - cp[0], obj[1] - cp[1]
        return dx * math.cos(th) + dy * math.sin(th), dx * math.sin(th) - dy * math.cos(th)

    def record_attempt(self, success, note):
        pose = getattr(self, "_pose", None)
        if pose is None:
            return
        along, side = pose
        new = not os.path.exists("grip_attempts.csv")
        with open("grip_attempts.csv", "a") as f:
            if new:
                f.write(
                    "time,cylinder,along,side,reach_used,offset_used,gripped,note\n")
            f.write(f"{time.strftime('%H:%M:%S')},{self.sel_id},{along:.3f},{side:.3f},{self.cfg.reach:.3f},{self.cfg.claw_offset:.3f},"
                    f"{int(bool(success))},\"{note[:90]}\"\n")
        if success:
            self.learn_grip(along, side)

    def learn_grip(self, along, side):
        """A grip that WORKED from this pose: the cylinder was `along` / `side` away from where the program thought the grip point was,
        so the real grip point is there. The mean of all verified grips becomes the new grip point (geometry.json)."""
        cfg = self.cfg
        if abs(along) > 0.25 or abs(side) > 0.20:
            self.log(f"the grip worked, but the cylinder was {along:+.2f} ahead / {side:+.2f} sideways of the expected grip point: "
                     f"too far off-centre to learn from")
            return
        reach_i = float(clamp(cfg.reach + float(along), 0.8, 2.6))
        off_i = float(clamp(cfg.claw_offset - float(side), -0.8, 0.8))
        rows = load_json("grip_learned.json")
        if not (isinstance(rows, list) and all(isinstance(r, list) and len(r) == 2 for r in rows)):
            rows = None
        if rows:
            mean_r, mean_o = float(np.mean([r[0] for r in rows])), float(
                np.mean([r[1] for r in rows]))
            if abs(mean_r - getattr(self, "_base_reach", cfg.reach)) > 0.03 or abs(mean_o - cfg.claw_offset) > 0.03:
                # geometry.json was EDITED BY HAND (or grip_test.py saved a new value): the new value wins
                rows = None
        # the first measurement (grip video / grip_test.py / your edit) counts as 2 earlier grips
        if not rows:
            rows = [[round(float(getattr(self, "_base_reach", cfg.reach)), 3), round(
                float(cfg.claw_offset), 3)]] * 2
        rows = (rows + [[round(reach_i, 3), round(off_i, 3)]])[-10:]
        save_json("grip_learned.json", rows)
        rs, os_ = np.array([r[0] for r in rows]), np.array(
            [r[1] for r in rows])
        cfg.reach, cfg.claw_offset = float(rs.mean()), float(os_.mean())
        geo = load_json("geometry.json", {})
        if not isinstance(geo, dict):
            geo = {}
        if geo and not os.path.exists("geometry_before_learning.json"):
            save_json("geometry_before_learning.json", geo)
        geo.update(reach=round(cfg.reach, 3), claw_offset=round(
            cfg.claw_offset, 3), calib_id=getattr(self, "_calib_id", None))
        # 3 real grips (+ the first measurement counted twice): enough to estimate how exact the claw must be
        if len(rows) >= 5:
            cfg.reach_tol = max(0.1, float(rs.max() - rs.mean()) + 0.03)
            cfg.reach_tol_back = max(0.1, float(rs.mean() - rs.min()) + 0.03)
            cfg.lat_tol = max(0.06, float(
                np.abs(os_ - os_.mean()).max()) + 0.02)
            geo.update(reach_tol=round(cfg.reach_tol, 3), reach_tol_back=round(
                cfg.reach_tol_back, 3), lat_tol=round(cfg.lat_tol, 3))
        save_json("geometry.json", geo)
        self._n_learned = getattr(self, "_n_learned", 0) + 1
        self.log(f"LEARNED the grip point from {len(rows) - 2} successful grip(s) + the first measurement: reach {cfg.reach:.2f}, sideways {cfg.claw_offset:+.2f} "
                 f"(saved in geometry.json)")

    def learn_put(self, pre_pose, landing, aim):
        """kputF drops the cylinder at a fixed place relative to the Petoi: (ahead, sideways) of the marker BEFORE the skill. The camera sees where
        it really landed, so that place is measured; the mean of the measurements (with the aimed value as the first one) becomes the put point."""
        cfg = self.cfg
        th = math.radians(pre_pose[2])
        u = (math.cos(th), math.sin(th))
        # the robot's right (same sign convention as claw_offset)
        v = (-math.sin(th), math.cos(th))
        d = (landing[0] - pre_pose[0], landing[1] - pre_pose[1])
        reach_i, off_i = d[0] * u[0] + d[1] * u[1], d[0] * v[0] + d[1] * v[1]
        if not (1.0 <= reach_i <= 2.8 and abs(off_i) <= 0.8):
            self.log(
                f"the landing ({reach_i:.2f} ahead, {off_i:+.2f} sideways) is not plausible for kputF: not learned")
            return
        skill = getattr(self, "put_skill", "kputF")
        # learned right after the skill (learn_mirror_put), not here after parking
        if skill == "mirror":
            self.log(
                f"after parking the cylinder lies {reach_i:.2f} ahead / {off_i:+.2f} sideways of the put-down pose")
            return
        f_rows = "put_learned.json" if skill == "kputF" else f"put_learned_{skill}.json"
        k_r, k_o = ("put_reach", "put_offset") if skill == "kputF" else (
            f"put_reach_{skill}", f"put_offset_{skill}")
        rows = load_json(f_rows)
        if not (isinstance(rows, list) and all(isinstance(r, list) and len(r) == 2 for r in rows)):
            rows = None
        if rows and (abs(rows[0][0] - aim[0]) > 0.5 or abs(rows[0][1] - aim[1]) > 0.5):
            rows = None
        if not rows:
            # the aimed value counts as the first measurement
            rows = [[round(float(aim[0]), 3), round(float(aim[1]), 3)]]
        rows = (
            rows + [[round(float(reach_i), 3), round(float(off_i), 3)]])[-8:]
        save_json(f_rows, rows)
        # the aimed value is only a guess: it weighs half a measurement
        wts = np.array([0.5] + [1.0] * (len(rows) - 1))
        rs, os_ = np.array([r[0] for r in rows]), np.array(
            [r[1] for r in rows])
        cfg.put_reach, cfg.put_offset = float(np.average(
            rs, weights=wts)), float(np.average(os_, weights=wts))
        geo = load_json("geometry.json", {})
        if not isinstance(geo, dict):
            geo = {}
        geo[k_r], geo[k_o] = round(cfg.put_reach, 3), round(cfg.put_offset, 3)
        save_json("geometry.json", geo)
        self.log(f"the cylinder landed {reach_i:.2f} ahead / {off_i:+.2f} sideways of the Petoi (aimed {aim[0]:.2f} / {aim[1]:+.2f}) -> "
                 f"LEARNED the put-down point of {skill}: {cfg.put_reach:.2f} ahead, {cfg.put_offset:+.2f} sideways (saved in geometry.json)")

    def learn_mirror_put(self, pre_pose, landing):
        """The mirror put-down (kpickF backwards) sets the cylinder down at a fixed place relative to the Petoi. Your first 3 runs
        (18 Dec, 19:37-19:44) put it ~0.25 cell FARTHER than the grip point. So learn where it really lands, measured right
        after the skill (before the robot moves and can push it), and stand that much farther back from the crossing next time.
        Mean of the last 10 landings -> geometry.json put_reach_mirror / put_offset_mirror."""
        cfg = self.cfg
        th = math.radians(pre_pose[2])
        # v = the robot's right (same sign as claw_offset)
        u, v = (math.cos(th), math.sin(th)), (-math.sin(th), math.cos(th))
        d = (landing[0] - pre_pose[0], landing[1] - pre_pose[1])
        reach_i, off_i = d[0] * u[0] + d[1] * u[1], d[0] * v[0] + d[1] * v[1]
        if abs(reach_i - cfg.reach) > 0.6 or abs(off_i - cfg.claw_offset) > 0.5:
            self.log(f"mirror put-down landed {reach_i:.2f} ahead / {off_i:+.2f} sideways: too far from the grip point to be a clean "
                     f"put-down (pushed?): not learned")
            return
        rows = load_json("put_learned_mirror.json")
        if not (isinstance(rows, list) and all(isinstance(r, list) and len(r) == 2 for r in rows)):
            rows = []
        rows = (
            rows + [[round(float(reach_i), 3), round(float(off_i), 3)]])[-10:]
        save_json("put_learned_mirror.json", rows)
        cfg.put_reach = float(np.mean([r[0] for r in rows]))
        cfg.put_offset = float(np.mean([r[1] for r in rows]))
        geo = load_json("geometry.json", {})
        if not isinstance(geo, dict):
            geo = {}
        geo["put_reach_mirror"], geo["put_offset_mirror"] = round(
            cfg.put_reach, 3), round(cfg.put_offset, 3)
        save_json("geometry.json", geo)
        self.log(f"mirror put-down landed {reach_i:.2f} ahead / {off_i:+.2f} sideways of the Petoi -> LEARNED put-down point "
                 f"{cfg.put_reach:.2f} / {cfg.put_offset:+.2f} from {len(rows)} landing(s) (geometry.json)")

    def _grip_target(self, w):
        """The cylinder as the camera sees it NOW; if the claw covers it: its last seen place; None = a ghost (missing for a long time)."""
        obj = w["movable_obs"]
        trk = self.tracks.get(self.sel_id) if self.sel_id is not None else None
        if obj is not None:
            return obj, ""
        if trk is None:
            return None, "?"
        age = time.time() - trk["last_seen"]
        if trk["manual"] or age <= 8.0:
            return tuple(trk["xy"]), "  (covered by the claw: last seen place)"
        return None, f"{age:.0f} s"

    # ---- AUTOMATIC claw alignment: the corrections the operator made by hand (j / l turn, k back) now happen by themselves
    def auto_align(self, kind):
        """Line the claw up with the cylinder (kind='grip') or the target (kind='put') and grip FROM WHERE IT STANDS.
        The robot does not crawl into the cylinder at the end: the grip point is already far enough that the claw tips
        (about 1.65 cells) are short of it, and every final step or shuffle pushes the cylinder away. So:
          - sideways error  -> turn on the spot (no forward / backward move),
          - distance error  -> at most `dist_fixes_max` corrections, then grip anyway and let the grip search do the rest.
        Returns (ok, message)."""
        cfg = self.cfg
        key = "movable" if kind == "grip" else "target"
        label = "cylinder" if kind == "grip" else "target"
        lat_ok = max(getattr(cfg, "lat_tol", 0.08), 0.10)
        walk_back = max(0.8 * cfg.walk_cells_per_s, 0.3)
        slow = bool(cfg.slow_gait)
        st = cfg.final_settle_s if slow else None
        dist_fixes, dist_fixes_max = 0, 2
        gain, last_side, turns = 1.0, None, 0

        def look():
            w = self.observe()
            if w["petoi"] is None:
                return None, None, None
            obj = self._grip_target(w)[0] if kind == "grip" else w["target"]
            if obj is None:
                return w, None, None
            a1, s1 = self.pose_of(w, obj, key)
            w2 = self.observe()
            obj2 = (self._grip_target(w2)[
                    0] if kind == "grip" else w2["target"]) if w2["petoi"] is not None else None
            if obj2 is not None:
                a2, s2 = self.pose_of(w2, obj2, key)
                # a big disagreement means one reading saw another object
                if abs(s2 - s1) < 0.8:
                    return w2, 0.5 * (a1 + a2), 0.5 * (s1 + s2)
            return w, a1, s1

        for it in range(16):
            w, along, side = look()
            if along is None:
                if w is None or w["petoi"] is None:
                    self.v.wait(0.3)
                    continue
                lying = w.get("blobs", [])
                where = f" A blue shape lies at ({lying[0][0]:.1f},{lying[0][1]:.1f}): probably the cylinder, fallen over." if lying else ""
                return False, f"the {label} is not where the program thinks: put it back or add it again (a).{where}"
            step = self.fwd_step_min()
            # cannot be finer than half of the smallest step
            hi = max(cfg.grip_along_hi, 0.5 * step)
            lo = cfg.grip_along_lo - 0.5 * step
            if kind == "grip" and abs(getattr(self, "_shift_used", 0.0)) < 0.01:
                # closer than that the grip is a coin toss (grip_attempts.csv)
                lo = min(max(lo, cfg.grip_min - cfg.reach), -0.02)
            self.v.overlay(goal=self.claw_point(w, key), banner=None,
                           text=f"{'GRIP' if kind == 'grip' else 'PUT'}: {side:+.2f} sideways, {along:+.2f} along (grip from here, no crawl)")
            if abs(side) <= lat_ok and lo <= along <= hi:
                return True, f"claw lined up with the {label}: {side:+.2f} sideways, {along:+.2f} along"
            # ---- sideways: turn on the spot. The claw tips are short of the cylinder here, so a turn does not sweep over it.
            if abs(side) > lat_ok:
                # only if the operator asked for extra room (--turn-safe)
                if cfg.turn_safe > 0 and along < cfg.turn_safe - 0.15:
                    need = cfg.turn_safe - along
                    self.log(
                        f"standing back {need:.2f} cell before turning (--turn-safe {cfg.turn_safe:.2f})", w)
                    self.burst("back", clamp(need / walk_back, max(cfg.burst_min, getattr(self, "back_min_t", cfg.burst_min)), 0.9),
                               slow=slow, settle=st)
                    continue
                if last_side is not None and abs(last_side) > 0.05 and getattr(self, "_turned_last", False):
                    done = (last_side - side) / last_side
                    gain = min(
                        gain * 1.7, 4.0) if done < 0.3 else (max(gain * 0.6, 0.4) if done > 1.6 else gain)
                    if done < 0 and abs(side) > abs(last_side):
                        # the turn made it worse (the gait drifts): do not keep trying
                        turns += 1
                last_side = side
                if turns >= 4 and abs(side) <= 2.0 * lat_ok:
                    return True, f"claw as well aligned as this robot can turn: {side:+.2f} sideways"
                deg = min(math.degrees(math.atan2(
                    abs(side), max(cfg.reach, 1.0))) * gain, 25.0)
                self.log(f"aiming: the {label} is {abs(side):.2f} cells to the {'LEFT' if side > 0 else 'RIGHT'} -> turning {deg:.0f} deg "
                         f"on the spot", w)
                self.turn_burst(-(1 if side > 0 else -1) * deg)
                self._turned_last = True
                turns += 1
                continue
            # ---- distance: only a few corrections, then grip anyway
            self._turned_last = False
            if dist_fixes >= dist_fixes_max:
                self.log(f"{along:+.2f} along is outside the window, but the robot cannot step finer than {step:.2f} cell: "
                         f"gripping from here (the grip search changes the distance if it misses)", w)
                return True, f"claw lined up as well as the steps allow: {side:+.2f} sideways, {along:+.2f} along"
            dist_fixes += 1
            self._use_slow = slow
            # too close: back off, this is the only time we move backwards
            if along < lo:
                self.log(
                    f"{-along:.2f} cells too close -> backing off once ({dist_fixes}/{dist_fixes_max})", w)
                self.burst("back", clamp((-along + 0.1) / walk_back, max(cfg.burst_min, getattr(self, "back_min_t", cfg.burst_min)), 0.9),
                           slow=slow, settle=st)
            else:                                                          # too far: let the approach take its one short step
                self.log(
                    f"{along:.2f} cells too far -> one step in ({dist_fixes}/{dist_fixes_max})", w)
                # approach_object accepts anything up to reach_tol beyond the grip point (learned: ~0.10). That is wider than this window
                # (hi ~0.09), so it returned at once and the step was never taken: the robot gripped from +0.09, where 2 of 3 grips in
                # grip_attempts.csv failed. Narrow its tolerance for this call so it really takes its one shortest step.
                saved_tol = cfg.reach_tol
                cfg.reach_tol = min(saved_tol, max(0.03, hi - 0.03))
                try:
                    ok, why = self.approach_object(label, key)
                finally:
                    cfg.reach_tol = saved_tol
                if not ok:
                    return False, why
        w, along, side = look()
        if side is not None and abs(side) <= max(0.25, 2.0 * lat_ok):
            return True, f"claw lined up as well as the robot can: {side:+.2f} sideways"
        return False, f"could not line the claw up with the {label}: still {side if side is not None else float('nan'):+.2f} sideways"

    def operator_gate(self, kind):
        """kind = 'grip' or 'put'. Shows how far the cylinder / target is to the left or right of the claw and lets the operator
        nudge the robot (j / l turn a little, i / k one step) and then press SPACE. x cancels the task. Returns when SPACE was pressed."""
        cfg = self.cfg
        pop = getattr(self.v, "pop_key", None)
        what = "GRIP" if kind == "grip" else "PUT DOWN"
        self._keys_flush()
        t0 = self._clock()
        while self._clock() - t0 < 300:
            # raises Abort when x / q was pressed
            w = self.observe()
            p = w["petoi"]
            if p is None:
                self.v.overlay(
                    text="the Petoi marker is not visible ...", banner=False)
                continue
            note = ""
            if kind == "grip":
                obj, note = self._grip_target(w)
                cp = self.claw_point(w)
            else:
                obj = w["target"]
                cp = self.claw_point(w, key="target")
            th = math.radians(p[2])
            if obj is None:
                self.v.overlay(goal=cp, banner=False,
                               text=f"!! cylinder {self.sel_id} has not been seen for {note}: it is not where the program thinks (grey ghost) - SPACE is "
                               f"blocked. x = cancel, then fix it (a = add, d = delete)")
                ok_pos, ready = False, False
            else:
                dx, dy = obj[0] - cp[0], obj[1] - cp[1]
                # + : the object is farther ahead than the claw point
                along = dx * math.cos(th) + dy * math.sin(th)
                # + : the object is to the robot's LEFT (seen from above)
                side = dx * math.sin(th) - dy * math.cos(th)
                # sideways tolerance of the jaws (learned by the grip trials)
                lat = getattr(cfg, "lat_tol", 0.10)
                ok_pos = abs(side) <= lat and abs(
                    along) <= max(cfg.reach_tol, 0.2)
                hint = []
                if abs(side) > min(0.05, lat / 2):
                    hint.append(
                        f"{abs(side):.2f} cell to the {'LEFT: press j' if side > 0 else 'RIGHT: press l'}")
                if abs(along) > 0.15:
                    hint.append(
                        f"{abs(along):.2f} {'farther: press i' if along > 0 else 'too close: press k'}")
                extra = f"   [grip point {cfg.reach:.2f}: + farther out, - closer in]" if kind == "grip" else ""
                self.v.overlay(goal=cp, banner=True if ok_pos else None,
                               text=f"{what}?  " + ("lined up - press SPACE" if ok_pos else "; ".join(hint) + "  (SPACE = go anyway)") + note + extra + "   x = cancel")
                ready = True
            key = pop() if pop is not None else None
            if key is None:
                self.v.wait(0.05)
                continue
            if key in (32, 13, 10, ord("g")) and ready:
                self.v.overlay(text=f"{what} ...", banner=None)
                return True
            if key == ord("j"):
                # visually counter-clockwise = the robot's left
                self.turn_burst(-6.0)
            elif key == ord("l"):
                self.turn_burst(6.0)
            elif key == ord("i"):
                self.burst("fwd", cfg.fwd_burst_min)
            elif key == ord("k"):
                # about 0.3 cell
                self.burst("back", 0.4)
            elif key in (ord("+"), ord("="), ord("-"), ord("_")) and kind == "grip":
                # the claw closes too near / too far: move the GRIP POINT 0.1 cell and let the robot walk to the new place by itself
                cfg.reach = clamp(
                    cfg.reach + (0.1 if key in (ord("+"), ord("=")) else -0.1), 0.8, 2.6)
                self.v.overlay(
                    text=f"grip point is now {cfg.reach:.2f} cells ahead of the marker: moving there ...", banner=None)
                ok, why = self.approach_object("cylinder", "movable")
                self.log(f"grip point changed by the operator: {why}")
        raise Abort()

    def ask_operator(self, question, seconds=60):
        """y / n question in the window. No answer = no."""
        pop = getattr(self.v, "pop_key", None)
        self._keys_flush()
        t0 = self._clock()
        while self._clock() - t0 < seconds:
            self.observe()
            self.v.overlay(text=question + "   y = yes   n = no", banner=None)
            key = pop() if pop is not None else None
            if key in (ord("y"), ord("Y")):
                return True
            if key in (ord("n"), ord("N")):
                return False
            self.v.wait(0.05)
        return False

    def run_sequence(self, text, label="sequence"):
        """Carry out "cmd;seconds;cmd;..." on the robot (a number = wait that many seconds)."""
        for part in [p.strip() for p in str(text).split(";") if p.strip()]:
            try:
                self.v.wait(float(part))
                continue
            except ValueError:
                pass
            self.log(f"{label}: sending {part!r}")
            self.r.send(part)
            self.v.wait(0.3)

    def run_put_skill(self):
        """Carry out the put-down. `self.put_skill` is either
             kputF / kputD / ...   one of Petoi's arm skills, or
             a SEQUENCE like  "m1 55;1.5;m2 -45;1.0"   : raw commands and waits in seconds, separated by ';'
        The sequence lets the arm be LOWERED first and the claw opened afterwards, so the cylinder is set down
        instead of dropped from the air (kputF lifts the arm and then opens, so the cylinder falls)."""
        cfg, skill = self.cfg, self.put_skill
        t_sent = time.time()
        # kpickF played backwards (petoi_io.MIRROR_PUT_ROWS)
        if skill == "mirror":
            from petoi_io import MIRROR_PUT_SECONDS
            self.log(
                "put-down: kpickF in reverse - bow, lower the arm, open the claw once, lift it out, close it high up")
            self.r.mirror_put()
            self.wait_skill(t_sent, MIRROR_PUT_SECONDS, "mirror put-down")
            return
        if ";" in skill or skill.lower().startswith("m"):
            self.run_sequence(skill, "put-down")
            return
        if skill == "kputF":
            # the command from petoi_io.py (your own settings)
            self.r.arm_down()
        else:
            self.r.send(skill)
        self.wait_skill(t_sent, cfg.put_skill_s, skill)

    def wait_skill(self, t_sent, minimum, name):
        """An arm skill (kpickF / kputF) takes several seconds. Any other command sent before it ends INTERRUPTS it (the claw is dragged
        along and can fling the cylinder away). petoi_io.py may wait only a short time, so the program itself waits until `minimum` seconds
        have passed since the skill was sent."""
        elapsed = time.time() - t_sent
        self.log(
            f"{name}: petoi_io waited {elapsed:.1f} s; the program waits until {minimum:.0f} s so that the skill is finished")
        if elapsed < minimum:
            self.v.wait(minimum - elapsed)

    def snap(self, name):
        try:
            self.v.snapshot(name)
        except Exception:
            pass

    def blob_near(self, w, point, radius=0.8):
        """A non-round blue shape (a cylinder half covered by the claw, or lying on its side) near `point`?"""
        b = [q for q in w.get("blobs", []) if dist(q, point) <= radius]
        return min(b, key=lambda q: dist(q, point)) if b else None

    def seen_recently(self, limit=8.0):
        """Was the selected cylinder really seen a moment ago (or added by the operator)? A cylinder that has been missing for a long
        time is a ghost: nothing is there, so nothing can be gripped."""
        t = self.tracks.get(self.sel_id) if self.sel_id is not None else None
        return t is not None and (t["manual"] or t["seen_now"] or time.time() - t["last_seen"] <= limit)

    def check_grip(self):
        held, note = super().check_grip()
        # only a cylinder seen RIGHT at the claw (<= 0.35 cell) while backing up teaches the program; a cylinder that was merely
        # pushed along in front of the claw can be 0.5 cell away and must not count
        mm = re.search(r"is (\d+\.\d+) cells from the claw", note)
        self._grip_verified = bool(held and (
            getattr(self, "_came_along", False) or (mm and float(mm.group(1)) <= 0.35)))
        if held and "hidden behind the claw" in note:
            w = self.observe()
            near = self.blob_near(w, self.hold_point(
                w)) if w["petoi"] is not None else None
            seen = [tuple(np.round(q, 2)) for q in w.get("dets", [])]
            self.log(f"check after the grip: round cylinders seen {seen}; blue shape near the claw: "
                     f"{None if near is None else tuple(np.round(near, 2))}; the carried cylinder should hang at "
                     f"{tuple(np.round(self.hold_point(w), 2)) if w['petoi'] is not None else None}", w)
            # a blue shape right at the claw: the cylinder, partly covered by the jaws
            if near is not None:
                return True, "a blue shape (the cylinder, partly covered by the claw) is right next to the claw: held"
            # nothing blue at the claw: the cylinder is NOT in the claw (knocked over / pushed away). "I cannot see it" is no proof of "held".
            if self.confirm:
                ok = self.ask_operator(
                    "The camera cannot see the cylinder at the claw. Is it in the claw?")
                # the operator looked: this grip counts
                self._grip_verified = ok
                return ok, "operator: the cylinder is " + ("in the claw" if ok else "NOT in the claw")
            return False, "no cylinder at the claw after the grip (it is not in the claw: knocked over or pushed away)"
        return held, note

    def done(self, ok, why):
        self.stop()
        self.log(("OK: " if ok else "STOPPED: ") + why)
        self.v.overlay(text=("OK: " if ok else "STOPPED: ") + why, banner=ok)
        self.v.snapshot("manual_" + self.phase_name)
        return ok, why

    # ------------------------------------------------------------------ task 1: pick the chosen cylinder and park it at the side
    def pick_and_park(self):
        cfg = self.cfg
        try:
            self.carrying = False
            self.track_claw = False
            self.track_movable = True
            w = self.observe()
            if w["petoi"] is None:
                return self.done(False, "the Petoi marker is not visible")
            if self.sel is None:
                return self.done(False, "no cylinder selected")
            # which way does the robot really face? The marker may be on turned (21 Dec: it walked sideways into a Pocketbot)
            votes = getattr(getattr(self.v, "tracker", None), "front_votes", None)
            for _ in range(6):
                if votes is None or len(self.v.tracker.front_votes) >= 12:
                    break
                w = self.observe()
            if votes is not None and len(self.v.tracker.front_votes) < 12:
                self.log("NOTE: the arm is not clearly visible: check that the green arrow points at the claw")
            self.phase("APPROACH")
            # the last put-down left the arm at its m1 / m2 angles: fold it before walking up
            self.ready_arm()
            if self.avoid:
                ok, why = self.route_to_object("movable")
            else:
                ok, why = self.goto_standoff(lambda w: self.standoff(w, self.sel, self.obstacles(w, False), cfg.movable_radius),
                                             include_movable=True, label="cylinder standoff", obj_fn=lambda w: self.sel,
                                             none_msg="no free place to stand next to this cylinder: the neighbouring cylinders / Pocketbots are too close "
                                                      "for the Petoi. Choose a cylinder nearer to the edge, or wait until the Pocketbots have moved.")
            if not ok:
                return self.done(False, why)
            self.phase("GRIP")
            held = False
            base_reach = cfg.reach
            # where the cylinder stood before the first try
            self._sel_origin = tuple(
                self.sel) if self.sel is not None else None
            # learn_grip compares with the UNSHIFTED grip point
            self._base_reach = base_reach
            for attempt in range(1, cfg.grip_attempts + 1):
                if not getattr(self, "_shift_queue", None):
                    # the search for the distance that grips: 0, -0.15, +0.12, -0.28
                    self._shift_queue = list(cfg.grip_retry_shifts)
                # a failed run CONTINUES the search in the next run
                self._shift_used = self._shift_queue.pop(0)
                cfg.reach = base_reach + self._shift_used
                self.log(
                    f"attempt {attempt}: grip point {cfg.reach:.2f} (the set value {base_reach:.2f} {self._shift_used:+.2f})")
                self.track_movable = True
                if attempt > 1:
                    self.ready_arm()
                self.r.grip_open()
                self.v.wait(1.0)
                ok, why = self.approach_object("cylinder", "movable")
                self.log(why)
                if not ok:
                    # nothing was tried at this distance: keep it for the next run
                    self._shift_queue.insert(0, self._shift_used)
                    cfg.reach = base_reach
                    return self.done(False, why)
                for _round in range(3):
                    moves_before = getattr(self, "_moves", 0)
                    ok, why = self.approach_object(
                        "cylinder", "movable") if self.avoid else self.auto_align("grip")
                    self.log(why)
                    if not ok:
                        break
                    # the robot must stand still before the skill starts
                    idle = time.time() - getattr(self, "_last_move_t", 0.0)
                    if idle < cfg.pre_grip_settle_s:
                        self.log(
                            f"standing still for {cfg.pre_grip_settle_s - idle:.1f} s before the grip ...")
                        self.v.wait(cfg.pre_grip_settle_s - idle)
                    # nothing had to be corrected any more: ready
                    if getattr(self, "_moves", 0) == moves_before:
                        break
                if not ok:
                    if not self.confirm:
                        return self.done(False, why)
                if self.confirm:
                    self.operator_gate("grip")
                self._seen_before_grip = self.seen_recently()
                w0 = self.observe()
                obj0, _ = self._grip_target(w0)
                self._pose = self.pose_of(w0, obj0) if (
                    obj0 is not None and w0["petoi"] is not None) else None
                self.track_claw = True
                self._sel_before = tuple(
                    self.sel) if self.sel is not None else None
                self.snap("PRE_GRIP")
                t_sent = time.time()
                self.r.grip_close()
                self.wait_skill(t_sent, cfg.grip_skill_s, "kpickF")
                self.snap("POST_SKILL")
                self.r.arm_up()
                self.v.wait(1.0)
                held, note = self.check_grip()
                self.log(f"grip attempt {attempt}/{cfg.grip_attempts}: {note}")
                n_learned = getattr(self, "_n_learned", 0)
                try:
                    self.record_attempt(held and getattr(
                        self, "_grip_verified", False), note)
                # learning is a bonus: an error here must never stop the mission
                except Exception as e:
                    self.log(f"(learning skipped: {type(e).__name__}: {e})")
                # nothing learned: the temporary shift of the grip point ends here
                if getattr(self, "_n_learned", 0) == n_learned:
                    cfg.reach = base_reach
                if held:
                    # this distance works: it is tried FIRST from now on
                    self._shift_queue = [
                        self._shift_used] + [s for s in cfg.grip_retry_shifts if abs(s - self._shift_used) > 0.01]
                    break
                self.track_claw = False
                t_sent = time.time()
                self.r.arm_down()
                self.wait_skill(t_sent, cfg.put_skill_s, "kputF")
                w = self.observe()
                if self._sel_origin is not None and self.sel is not None and dist(self.sel, self._sel_origin) > 1.2:
                    return self.done(False, f"the failed tries have pushed the cylinder {dist(self.sel, self._sel_origin):.1f} cells away from its place "
                                     f"(it lies near ({self.sel[0]:.1f},{self.sel[1]:.1f})): put it back and start again. Not chasing it any further.")
                if self._sel_before is not None and self.sel is not None and dist(self.sel, self._sel_before) > 0.8:
                    return self.done(False, f"the cylinder was pushed {dist(self.sel, self._sel_before):.1f} cells away (it lies near "
                                     f"({self.sel[0]:.1f},{self.sel[1]:.1f})): put it back and start again. Not trying again on its own.")
            if getattr(self, "_n_learned", 0) == 0 or not held:
                cfg.reach = base_reach if not held else cfg.reach
            if not held:
                self.track_claw = False
                w = self.observe()
                lying = [q for q in w.get(
                    "blobs", []) if self.sel is None or dist(q, self.sel) > 0.5]
                where = (f" A blue shape lies at ({lying[0][0]:.1f},{lying[0][1]:.1f}): the cylinder has probably fallen over - stand it up and try again."
                         if lying else "")
                return self.done(False, f"could not grip the cylinder in {cfg.grip_attempts} attempts (is it still where you clicked?).{where}")
            self.holding = self.carrying = True
            self.track_movable = False
            self.phase("PARK")
            why = ""
            for attempt in range(3):
                w = self.settle(3 if attempt == 0 else 1)
                if w["petoi"] is None:
                    w = self.recover_marker()
                    if w is None:
                        return self.done(False, "the Petoi walked out of the camera picture and did not come back (it still holds the cylinder): "
                                                "push it back into the picture, or choose a parking spot inside the picture with a right-click")
                if self.avoid:
                    ok, why = self.route_to_park(w)
                    if ok:
                        break
                    return self.done(False, why + "  (the Petoi still holds the cylinder)")
                park = self.park_xy or self.default_park(w)
                if park is None:
                    return self.done(False, "holding the cylinder, but no free parking spot at the side (right-click to choose one)")
                self.log(f"parking spot ({park[0]:.1f},{park[1]:.1f})")
                if dist(w["petoi"], park) <= 0.6:
                    break
                ok, why = self.navigate(
                    park, cfg.approach_tol, include_movable=False, label="parking spot")
                if ok:
                    break
                # walked out of the camera picture while parking
                if "marker" in why and ("lost" in why or "not visible" in why):
                    if self.recover_marker() is None:
                        return self.done(False, "the Petoi walked out of the camera picture and did not come back (it still holds the cylinder): "
                                                "push it back into the picture, or right-click a parking spot that stays in the picture")
                    # that spot is off-picture: let the program choose one
                    self.park_xy = None
                    self.log(
                        "that parking spot is outside the camera picture -> choosing one inside it")
                    continue
                if "no collision-free path" not in why or self.park_xy is not None:
                    return self.done(False, why + "  (the Petoi still holds the cylinder)")
            else:
                return self.done(False, why + "  (the Petoi still holds the cylinder)")
            return self.done(True, "PARKED outside the box, holding the cylinder. Press p, then click where it has to be put down.")
        except Abort:
            self.stop()
            return self.done(False, "stopped by you" + ("  (the Petoi may still hold the cylinder)" if self.holding else ""))

    # ------------------------------------------------------------------ task 2: carry the cylinder to the target and put it down
    def place_at(self):
        cfg = self.cfg
        try:
            if not self.holding:
                return self.done(False, "the Petoi is not holding a cylinder")
            if self.goal_xy is None:
                return self.done(False, "no target chosen: press p, then click on the table")
            self.phase("CARRY")
            if self.avoid:
                ok, why = self.route_to_object("target")
            else:
                ok, why = self.goto_standoff(lambda w: self.standoff(w, self.goal_xy, self.obstacles(w, False, include_target=False), cfg.target_radius),
                                             include_movable=False, label="target standoff", obj_fn=lambda w: self.goal_xy,
                                             none_msg="no free place to stand next to the target: the neighbouring cylinders / Pocketbots are too close")
            if not ok:
                return self.done(False, why + "  (the Petoi still holds the cylinder)")
            self.phase("PLACE")
            ok, why = self.approach_object("target", "target")
            self.log(why)
            if not ok:
                return self.done(False, why + "  (the Petoi still holds the cylinder)")
            ok, why = self.approach_object(
                "target", "target") if self.avoid else self.auto_align("put")
            self.log(why)
            if not ok and not self.confirm:
                return self.done(False, why + "  (the Petoi still holds the cylinder)")
            if self.confirm:
                self.operator_gate("put")
            self.holding = self.carrying = self.track_claw = False
            w_pre = self.observe()
            # where the Petoi stood when the cylinder was released
            pre_pose = w_pre["petoi"]
            aim = (cfg.put_reach if cfg.put_reach is not None else cfg.reach,
                   cfg.put_offset if cfg.put_offset is not None else cfg.claw_offset)
            self.snap("PRE_PUT")
            self.run_put_skill()
            self.snap("POST_PUT")
            self.r.grip_open()
            self.v.wait(0.5)
            if getattr(self, "after_put", ""):
                # kputD sets the cylinder down UNDER the arm: the arm must be lifted before the robot backs away,
                # otherwise it drags the cylinder along (your run of 18 Dec).
                self.log(
                    "lifting the arm clear of the cylinder before backing away")
                self.run_sequence(self.after_put, "after the put-down")
            self.phase("RETREAT")
            # stand still with the claw open: the cylinder settles
            self.v.wait(getattr(cfg, "put_settle_s", 1.5))
            tgt, moved_id = self.goal_xy, self.sel_id
            # where the cylinder lies NOW, before the robot moves
            w = self.observe()
            # it lies where the ARM put it, which is not always the clicked crossing: look there, not at the target,
            # otherwise a neighbouring cylinder is watched instead (run of 18 Dec: it watched one a whole cell away)
            ref = self.claw_point(
                w, "target") if w["petoi"] is not None else tgt
            others = [tuple(x["xy"])
                      for x in self.tracks.confirmed() if x["id"] != moved_id]
            cands = [q for q in w.get("dets", []) + w.get("blobs", [])
                     if dist(q, ref) < 0.8 and not any(dist(q, o) < 0.3 for o in others)]
            start = min(cands, key=lambda q: dist(q, ref)) if cands else None
            if start is not None:
                self.log(
                    f"the cylinder lies at ({start[0]:.2f},{start[1]:.2f}); watching it while backing away")
                if self.put_skill == "mirror" and pre_pose is not None:
                    try:
                        self.learn_mirror_put(pre_pose, start)
                    except Exception as e:                              # learning is a bonus: never stop the mission
                        self.log(
                            f"(put learning skipped: {type(e).__name__}: {e})")
            step_t = max(0.45, getattr(self, "back_min_t", cfg.burst_min))
            slow_back = bool(cfg.slow_gait)
            # short back steps; stop the moment the cylinder moves
            for k in range(max(0, self.retreat_steps)):
                self.burst("back", step_t, slow=slow_back,
                           settle=cfg.final_settle_s if slow_back else None)
                w = self.observe()
                near = ([q for q in w.get("dets", []) if dist(q, tgt) < 1.4] +
                        [q for q in w.get("blobs", []) if dist(q, tgt) < 1.6])
                if start is not None and near:
                    now = min(near, key=lambda q: dist(q, start))
                    moved = dist(now, start)
                    if moved > self.retreat_tol:
                        self.log(f"STOPPING the retreat: backing away has already moved the cylinder {moved:.2f} cell "
                                 f"(lift the arm first: --after-put \"m1 <UP>;1.0\")", w)
                        break
                elif start is not None and not near:
                    self.log(
                        "STOPPING the retreat: the cylinder is not at the target any more (it was dragged along)", w)
                    break
            if getattr(self, "close_when", "clear") == "retreat" and getattr(self, "after_retreat", ""):
                # the operator wants: release, ONE step back, then close the claw
                self.log("one step back is done: closing the claw now")
                self.run_sequence(self.after_retreat, "claw closing")
                self.after_retreat = ""

            def close_claw_when_clear(w_now):
                """Close the claw / reset the arm ONLY when the robot is far enough from the cylinder it has just put down."""
                if not getattr(self, "after_retreat", ""):
                    return False
                if w_now is not None and w_now["petoi"] is not None and tgt is not None and dist(w_now["petoi"], tgt) < 1.6:
                    # still standing over it: the closing jaws would push it
                    return False
                self.log(
                    "the robot is clear of the cylinder: closing the claw / resetting the arm now")
                self.run_sequence(self.after_retreat, "claw closing")
                self.after_retreat = ""                                # only once
                return True

            if self.park_after:
                # drive right away to the parking spot: the robot is then clear of the cylinder and the camera can see the result
                self.phase("PARK")
                w = self.observe()
                if w["petoi"] is None:
                    w = self.recover_marker()
                if self.avoid and w is not None and w["petoi"] is not None:
                    ok_p, why_p = self.route_to_park(
                        w, placed=start if start is not None else tgt)
                    if not ok_p:
                        self.log(f"could not reach the parking spot: {why_p}")
                    # done: skip the straight-line drive below
                    w = None
                if w is not None and w["petoi"] is not None and start is not None:
                    # first STRAIGHT back out of the no-turn zone: turning right next to the cylinder swept it 0.5 cell away (19:40)
                    w = self.back_out(w, start, "cylinder just put down")
                if w is not None and w["petoi"] is not None:
                    park = self.park_xy or self.default_park(w)
                    if park is None:
                        self.log(
                            "no free parking spot: the robot stays where it is")
                    elif dist(w["petoi"], park) <= 0.6:
                        self.log("already at the parking spot")
                    else:
                        self.log(
                            f"going to the parking spot ({park[0]:.1f},{park[1]:.1f})")
                        ok_p, why_p = self.navigate(
                            park, cfg.approach_tol, include_movable=False, label="parking spot")
                        if not ok_p:
                            self.log(
                                f"could not reach the parking spot: {why_p}")
                # at the parking spot: now the claw may close
                close_claw_when_clear(self.observe())
            else:
                close_claw_when_clear(self.observe())
            if getattr(self, "after_retreat", ""):
                w_end = self.observe()
                if not close_claw_when_clear(w_end):
                    self.log("the claw is NOT closed yet: the robot is still next to the cylinder (closing it there would push it). "
                             "Move the robot away, or use --retreat / --no-park-after differently.")
            self.phase("VERIFY")
            self.v.wait(0.8)
            target = tgt
            moved_id = self.sel_id
            moved = self.tracks.get(moved_id) if moved_id is not None else None
            if moved is not None:
                # it was put down there: the memory follows the cylinder
                moved["xy"] = tuple(target)
            self.sel_id, self.goal_xy = None, None
            seen = None
            fallen = []
            # the camera's own measurements of where it really lies (not the smoothed memory)
            landing = []
            # look at THE cylinder we moved (not at its neighbours)
            for _ in range(8):
                w = self.observe()
                t = self.tracks.get(moved_id) if moved_id is not None else None
                near = [q for q in w.get("dets", []) if dist(q, target) < 1.2]
                if near:
                    landing.append(min(near, key=lambda q: dist(q, target)))
                else:
                    lying = [q for q in w.get(
                        "blobs", []) if dist(q, target) < 1.5]
                    if lying:
                        fallen.append(
                            min(lying, key=lambda q: dist(q, target)))
                if t is not None and t["seen_now"]:
                    seen = t
                    if len(landing) >= 3:
                        break
                self.v.wait(0.3)
            if not landing and fallen:
                q = fallen[-1]
                return self.done(False, f"the cylinder FELL OVER: a blue shape lies at ({q[0]:.1f},{q[1]:.1f}) near the target - stand it up. "
                                 f"(PRE_PUT.png / POST_PUT.png in the runs folder show the moment of the release)")
            if seen is None and not landing:
                return self.done(True, "put down (the cylinder is not visible at the target - check it by eye)")
            land_xy = tuple(np.median(np.array(landing), axis=0)
                            ) if landing else tuple(seen["xy"])
            err = dist(land_xy, target)
            self.log(
                f"the cylinder lies at ({land_xy[0]:.2f},{land_xy[1]:.2f}); the target was ({target[0]:.2f},{target[1]:.2f}): {err:.2f} cells off")
            try:
                if pre_pose is not None and landing:
                    self.learn_put(pre_pose, land_xy, aim)
            except Exception as e:                                    # learning is a bonus: it must never stop the mission
                self.log(f"(put learning skipped: {type(e).__name__}: {e})")
            self.last_place_err, self.last_place_id, self.last_place_target = err, moved_id, tuple(
                target)
            cm = f" = {err * (self.v.cell_cm if self.v.cell_cm and self.v.cell_cm > 1 else 9.0):.1f} cm"
            if err <= cfg.verify_tol:
                return self.done(True, f"cylinder #{moved_id} stands {err:.2f} cells{cm} from the crossing you clicked")
            return self.done(False, f"cylinder #{moved_id} is {err:.2f} cells{cm} from the target")
        except Abort:
            self.stop()
            return self.done(False, "stopped by you" + ("  (the Petoi still holds the cylinder)" if self.holding else ""))


# ====================================================================== interface
def check_sequence(text, what):
    """A sequence like "m1 55;1.5;m2 -45;1.0" must contain NUMBERS. Catch placeholders such as "m1 LOWER" before the robot
    is sent nonsense (the robot ignores it silently and the claw never moves)."""
    bad = []
    for part in [p.strip() for p in str(text).split(";") if p.strip()]:
        try:
            float(part)
            # a plain number = a wait
            continue
        except ValueError:
            pass
        bits = part.split()
        if len(bits) == 2 and bits[0][:1].lower() == "m":
            try:
                float(bits[1])
            except ValueError:
                bad.append(part)
    if bad:
        raise SystemExit(
            f"{what}: {', '.join(repr(b) for b in bad)} is not a real command - LOWER / OPEN / CLOSED are PLACEHOLDERS that you must\n"
            f"replace by the angles of YOUR robot. Find them with:\n"
            f"    python petoi_console.py --port COMx     then type   sweep 2   (the claw)   and   sweep 1 20 80 10   (the arm)\n"
            f"Write down the angle where the claw OPENS and CLOSES and where the arm reaches the table, then use for example\n"
            f'    --put-skill "m1 60;1.5;m2 30;1.0"   --after-retreat "m2 -20;1.0"')


def snap_to_node(xy, cfg):
    return (clamp(round(xy[0]), 0, cfg.cols), clamp(round(xy[1]), 0, cfg.rows))


def load_settings(cfg):
    """geometry.json (grip / put-down point) and motion.json (walking / turning of the last self-test), like pickplace.py."""
    if os.path.exists(robot_path("geometry.json")):
        geo = json.load(open(robot_path("geometry.json")))
        if 0.8 <= geo.get("reach", 1.6) <= 2.6 and abs(geo.get("claw_offset", 0.0)) <= 0.8:
            for k, v in geo.items():
                setattr(cfg, k, v)
            k = float((load_json("camera.json", {})
                      or {}).get("marker_k") or 0.0)
            # learned without / with another perspective correction: not comparable
            if abs(float(geo.get("marker_k", 0.0)) - k) > 0.005:
                print("NOTE: the learned grip / put-down points belong to another camera correction (camera.json): starting from the standard values")
                cfg.reach, cfg.claw_offset, cfg.put_reach_mirror, cfg.put_offset_mirror = Config.reach, Config.claw_offset, None, None
            print(
                f"grip point from geometry.json: reach {cfg.reach:.2f}, sideways {cfg.claw_offset:+.2f}")
        else:
            print(
                "WARNING: geometry.json looks wrong and is ignored (run calibrate_geometry.py)")
    else:
        print("NOTE: no geometry.json: default grip point. Run calibrate_geometry.py (grip trials) first for reliable gripping.")
    if os.path.exists("motion.json"):
        for k, v in json.load(open("motion.json")).items():
            setattr(cfg, k, v)
        print("walking / turning values from motion.json")
    else:
        print("WARNING: no motion.json: run  python pickplace.py --selftest-only --port COMx  once first.")


def calib_id(vision):
    """A short fingerprint of the current grid calibration: how many ORIGINAL camera pixels one cell is, and the unit.
    If this changed, a grip point learned earlier belongs to the old camera position / calibration."""
    try:
        return f"{T.orig_cell_px(vision.tracker.calib):.0f}px/{vision.tracker.calib.unit}"
    except Exception:
        return None


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", default=None)
    ap.add_argument("--dry-run", action="store_true",
                    help="only print the robot commands")
    ap.add_argument("--robot", default=None, metavar="NAME",
                    help="which robot this is: its learned values are kept in robots/NAME (default: the one used last; another one is recognised while driving)")
    ap.add_argument("--auto-crop", action="store_true")
    ap.add_argument("--keep-calib", action="store_true",
                    help="do not even check the saved calibration at start-up")
    ap.add_argument("--no-grid-check", action="store_true",
                    help="start at once, without showing the grid for you to accept (a = accept, c = click corners, r = search again)")
    ap.add_argument("--recalib", action="store_true",
                    help="throw the saved calibration away and calibrate again if it looks wrong (by default it is only reported, "
                         "never overwritten)")
    ap.add_argument("--camera", type=int, default=None,
                    help="camera number (default: CAMERA_INDEX in track.py)")
    ap.add_argument("--no-snap", action="store_true",
                    help="do not snap the target to the nearest grid point")
    ap.add_argument("--aim-short", type=float, default=None, metavar="CELLS",
                    help="the final approach aims this much short of the grip point (default 0.10): landing too close forces a retreat "
                         "that drags the jaws over the cylinder")
    ap.add_argument("--turn-safe", type=float, default=None, metavar="CELLS",
                    help="stand back this far from the grip point before turning, so the jaws do not sweep over the cylinder "
                         "(default 0.7; 0 = turn right at the cylinder, faster but it can push it)")
    ap.add_argument("--slow", nargs="?", const="kcrF", default=None, metavar="GAIT",
                    help="use a SLOWER gait for the last step before the grip (default kcrF = crawl, see Petoi docs); "
                         "--slow-back GAIT sets the backward one")
    ap.add_argument("--slow-back", default=None, metavar="GAIT",
                    help="slow backward command (default: the normal one)")
    ap.add_argument("--settle", type=float, default=None, metavar="SECONDS",
                    help="standing-still time after each step of the final approach (default 1.2 s with --slow, 0.6 s without)")
    ap.add_argument("--place-retry", type=int, default=0, metavar="N",
                    help="if the cylinder ends up further than --place-good from the clicked crossing, pick it up and place it again, "
                         "up to N times (default 0 = accept the first placement)")
    ap.add_argument("--place-good", type=float, default=None, metavar="CELLS",
                    help="how close counts as good enough for --place-retry (default 0.12 cell = about 1 cm)")
    ap.add_argument("--no-park-after", action="store_true",
                    help="do NOT drive to the parking spot after the put-down (the robot stays next to the cylinder)")
    ap.add_argument("--retreat", type=int, default=None, metavar="STEPS",
                    help="short back steps after the put-down (default 4; 0 = the robot stays where it is, so it cannot push the "
                         "cylinder - you drive it away yourself afterwards)")
    ap.add_argument("--close-after", choices=("clear", "retreat"), default="clear",
                    help="when to send --after-retreat: 'clear' (default) = only when the robot is away from the cylinder, "
                         "'retreat' = right after the back step(s), e.g. --retreat 1 --close-after retreat")
    ap.add_argument("--after-retreat", default="", metavar="SEQUENCE",
                    help="commands sent AFTER the robot has backed away, e.g. --after-retreat \"m2 <CLOSED>;1.0\" or "
                         "--after-retreat \"kbalance;1.5\". The claw stays open until then, so closing it cannot push the cylinder.")
    ap.add_argument("--after-put", default="", metavar="SEQUENCE",
                    help="commands sent after the release, before the robot backs away, e.g. --after-put \"m1 20;1.0\" or "
                         "--after-put \"kbalance;1.5\". With kputD the cylinder lies UNDER the arm, so the arm must lift first.")
    ap.add_argument("--put-skill", default="mirror",
                    help="how to put the cylinder down: mirror (DEFAULT, tested on the robot 18 Dec: kpickF played backwards - stands at "
                         "the grip distance, bows, opens the claw once, lifts it out), kputF (it LIFTS the arm and then opens, so the cylinder FALLS), "
                         "kputD (places it under the arm), or your own sequence of robot commands with waits, e.g. "
                         "--put-skill \"m1 55;1.5;m2 -45;1.0\"  (lower the arm, wait, open the claw, wait)")
    ap.add_argument("--confirm", action="store_true",
                    help="after the automatic alignment STOP and wait for SPACE (j / l / i / k / + / - to adjust by hand)")
    ap.add_argument("--no-confirm", action="store_true",
                    help="(default now) grip and put down by itself")
    ap.add_argument("--avoid", action="store_true",
                    help="plan around the other cylinders and the Pocketbots with the Petoi's real shape, see routeplan.py (OFF by default)")
    ap.add_argument("--no-avoid", action="store_true",
                    help="with --moves: do NOT plan around the other cylinders and the Pocketbots")
    ap.add_argument("--moves", nargs="?", const="latest", default=None, metavar="FILE",
                    help="load the move list petoi_relocation.json of the NTNU Pocketbot program (without FILE: the newest one); key m carries it out")
    ap.add_argument("--not-pocketbot", type=int, nargs="*", default=[],
                    help="ArUco IDs that are NOT Pocketbots (with --avoid)")
    args = ap.parse_args()
    plan = None
    if args.moves:
        try:
            plan = petoi_moves.load(args.moves)
        except ValueError as e:
            raise SystemExit(str(e))
        args.avoid = not args.no_avoid
        print(f"move list {plan.path}, written {(time.time() - os.path.getmtime(plan.path)) / 60:.0f} minutes ago\n{plan.text()}")

    from petoi_io import PetoiSerial
    cfg = Config()
    use_robot(args.robot)
    load_settings(cfg)
    outdir = os.path.join("runs", "manual_" + time.strftime("%Y%m%d_%H%M%S"))
    os.makedirs(outdir, exist_ok=True)
    CameraVision.skip_calib_check = args.keep_calib
    CameraVision.recalibrate = args.recalib
    vision = CameraVision(camera_index=args.camera, record_to=os.path.join(
        outdir, "run.mp4"), snap_dir=outdir, auto_crop=args.auto_crop)
    if not args.no_grid_check:
        # show the red dots on the live picture: accept, or calibrate again
        vision.confirm_calibration()
    robot = connect_robot(vision, args.port, dry_run=args.dry_run)
    m = ManualMission(vision, robot, cfg, outdir)
    m._calib_id = calib_id(vision)
    geo_now = load_json("geometry.json", {}) or {}
    if geo_now.get("calib_id") and m._calib_id and geo_now["calib_id"] != m._calib_id:
        print(f"WARNING: the grip point in geometry.json was learned with a DIFFERENT camera calibration "
              f"({geo_now['calib_id']}, now {m._calib_id}). The camera or the grid calibration has changed since, so the grip "
              f"distance may be wrong. If the claw pushes the cylinder: delete grip_learned.json and run  python grip_test.py --port COMx")
    m.avoid = args.avoid
    m.confirm = args.confirm and not args.no_confirm
    for text, what in ((args.put_skill, "--put-skill"), (args.after_put, "--after-put"), (args.after_retreat, "--after-retreat")):
        if text:
            check_sequence(text, what)
    m.put_skill = args.put_skill
    m.after_put = args.after_put
    m.after_retreat = args.after_retreat
    m.close_when = args.close_after
    if m.after_retreat:
        print(f"after backing away the robot will send: {m.after_retreat!r}")
    if args.place_good is not None:
        m.place_good = args.place_good
    if args.place_retry:
        print(
            f"the cylinder will be placed again (up to {args.place_retry}x) if it ends up more than {m.place_good:.2f} cell from the crossing")
    m.park_after = not args.no_park_after
    if args.retreat is not None:
        m.retreat_steps = args.retreat
        print(f"retreat after the put-down: {m.retreat_steps} short back steps" + (
            "  (the robot will not move at all)" if not m.retreat_steps else ""))
    if m.after_put:
        print(
            f"after the put-down the robot will send: {m.after_put!r} before backing away")
    if args.avoid:
        # crawl only the last cell: a crawl step is just 0.14 cell
        cfg.slow_from = 1.0
    if args.slow:
        cfg.slow_gait, cfg.slow_gait_back = args.slow, (args.slow_back or "")
        print(f"slow gait for the last step: {cfg.slow_gait}"
              + (f" / back {cfg.slow_gait_back}" if cfg.slow_gait_back else " (backward: the normal command)")
              + f", standing still {cfg.final_settle_s:.1f} s after each step")
    if args.aim_short is not None:
        cfg.approach_bias = args.aim_short
        print(
            f"the final approach aims {cfg.approach_bias:.2f} cell short of the grip point")
    if args.turn_safe is not None:
        cfg.turn_safe = args.turn_safe
        print(
            f"standing back {cfg.turn_safe:.2f} cell before each turn near the cylinder")
    if args.settle is not None:
        cfg.final_settle_s = cfg.settle_s = args.settle
    # kpickF in reverse: put down exactly where it would pick up
    if args.put_skill == "mirror":
        geo = load_json("geometry.json", {}) or {}
        # where it really lands (learned); None = the grip point
        cfg.put_reach = geo.get("put_reach_mirror")
        cfg.put_offset = geo.get("put_offset_mirror")
        rows = load_json("put_learned_mirror.json")
        # the last 5 landings: it slowly lands closer (2.34 -> 2.02)
        if isinstance(rows, list) and len(rows) >= 2:
            cfg.put_reach, cfg.put_offset = (
                float(np.mean([r[k] for r in rows[-10:]])) for k in (0, 1))
        if cfg.put_reach is None:
            # the mean of 15 landings of 3 robots (perspective corrected)
            cfg.put_reach, cfg.put_offset = 2.07, 0.0
            print(f"put skill mirror (kpickF in reverse): first aim {cfg.put_reach:.2f} ahead, {cfg.put_offset:+.2f} "
                  f"sideways); it learns where the cylinder really lands")
        else:
            print(f"put skill mirror (kpickF in reverse): the cylinder lands {cfg.put_reach:.2f} ahead / {cfg.put_offset:+.2f} sideways "
                  f"of the Petoi (learned, grip point {cfg.reach:.2f}): the Petoi stands that far from the crossing")
        if args.after_put:
            print("NOTE: --after-put is not needed with mirror (the skill already lifts the arm and closes the claw high up)")
    # each put skill has its own landing point (learned after the first put-down)
    elif args.put_skill != "kputF":
        geo = load_json("geometry.json", {}) or {}
        # first guess: straight down from where the cylinder is carried
        cfg.put_reach = geo.get(f"put_reach_{args.put_skill}", cfg.hold_reach)
        cfg.put_offset = geo.get(
            f"put_offset_{args.put_skill}", cfg.hold_offset)
        print(f"put skill {args.put_skill}: expected landing {cfg.put_reach:.2f} ahead / {cfg.put_offset:+.2f} sideways of the Petoi (it learns the real one)")
    m.handover_ok = m.confirm
    if m.confirm:
        cfg.max_back_aways = 2
    # only the big numbers next to the cylinders
    vision.object_labels = False
    m.ignore_ids = set(args.not_pocketbot)
    c = vision.cell_cm
    ui = {"click": None, "status": "Type the number of a cylinder, then press Enter." if plan is None else
          f"Move list with {len(plan.moves)} move(s): check the arrows, then press m.",
          "ok": None, "mode": None, "typed": "", "raw_click": None}

    def on_click(x, y, button):
        ui["click"] = (x, y, button)
    vision.set_mouse(on_click)

    def to_view(q):
        p = vision.cm_to_view([np.array(q, float) * c])[0]
        return int(p[0]), int(p[1])

    def hook(view):
        for t in m.tracks.confirmed():
            p = to_view(t["xy"])
            seen = t["seen_now"]
            colr = (255, 255, 255) if seen else (170, 170, 170)
            # remembered, but the camera does not see it right now
            if not seen:
                cv2.circle(view, p, 28, colr, 2)
            label = f"{t['id']}" + ("" if seen else "?")
            org = (p[0] - 12 * len(label), p[1] - 36)
            # big number with a dark outline
            cv2.putText(view, label, org, cv2.FONT_HERSHEY_SIMPLEX,
                        1.3, (0, 0, 0), 6)
            cv2.putText(view, label, org, cv2.FONT_HERSHEY_SIMPLEX,
                        1.3, (0, 255, 255) if t["id"] == m.sel_id else colr, 2)
        # Pocketbots: magenta square + P1, P2 ...
        for t in m.all_pocketbots():
            p = to_view(t["xy"])
            seen = t["seen_now"]
            colr = (255, 0, 255) if seen else (170, 120, 170)
            cv2.rectangle(view, (p[0] - 30, p[1] - 30),
                          (p[0] + 30, p[1] + 30), colr, 3 if seen else 1)
            if t["heading"] is not None:
                a = math.radians(t["heading"])
                cv2.arrowedLine(view, p, to_view((t["xy"][0] + 0.45 * math.cos(
                    a), t["xy"][1] + 0.45 * math.sin(a))), colr, 3, tipLength=0.4)
            label = t["name"] + ("" if seen else "?")
            org = (p[0] - 12 * len(label), p[1] - 40)
            cv2.putText(view, label, org, cv2.FONT_HERSHEY_SIMPLEX,
                        1.1, (0, 0, 0), 6)
            cv2.putText(view, label, org,
                        cv2.FONT_HERSHEY_SIMPLEX, 1.1, colr, 2)
        for i, (a, b) in enumerate(plan.moves if plan else [], 1):
            cv2.arrowedLine(view, to_view(a), to_view(
                b), (0, 140, 255), 3, tipLength=0.12)
            q = to_view((0.4 * a[0] + 0.6 * b[0], 0.4 * a[1] + 0.6 * b[1]))
            cv2.putText(view, str(i), q, cv2.FONT_HERSHEY_SIMPLEX,
                        1.0, (0, 0, 0), 6)
            cv2.putText(view, str(i), q, cv2.FONT_HERSHEY_SIMPLEX,
                        1.0, (0, 140, 255), 2)
        if m.sel is not None:
            cv2.circle(view, to_view(m.sel), 36, (0, 255, 255), 3)
        # the grid crossings the target snaps to
        for i in range(cfg.cols + 1):
            for j in range(cfg.rows + 1):
                cv2.drawMarker(view, to_view((i, j)), (90, 90, 90),
                               cv2.MARKER_TILTED_CROSS, 10, 1)
        if ui.get("raw_click") is not None:
            # where you really clicked
            cv2.circle(view, to_view(ui["raw_click"]), 7, (255, 0, 255), 2)
            if m.goal_xy is not None:
                cv2.line(view, to_view(ui["raw_click"]), to_view(
                    m.goal_xy), (255, 0, 255), 1)
        if m.goal_xy is not None:
            cv2.drawMarker(view, to_view(m.goal_xy),
                           (0, 220, 0), cv2.MARKER_CROSS, 44, 4)
        if m.park_xy is not None:
            p = to_view(m.park_xy)
            cv2.rectangle(view, (p[0] - 20, p[1] - 20),
                          (p[0] + 20, p[1] + 20), (255, 255, 255), 3)
        colr = (0, 255, 0) if ui["ok"] is True else (
            0, 0, 255) if ui["ok"] is False else (0, 255, 255)
        extra = {"add": "  [ADD: click where the cylinder is]", "del": "  [DELETE: click the wrong cylinder]",
                 "target": "  [click where it must be put down]"}.get(ui["mode"], "")
        typed = f"   >>> cylinder number: {ui['typed']}_  (Enter = go)" if ui["typed"] else ""
        cv2.putText(view, (ui["status"] + extra + typed)[:140], (10,
                    view.shape[0] - 40), cv2.FONT_HERSHEY_SIMPLEX, 0.65, colr, 2)
        cv2.putText(view, "number+Enter = pick & park   p + click = put down   right-click = park   m = move list   a/d = add/delete   c = clear   x = stop   q = quit",
                    (10, view.shape[0] - 14), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1)
    vision.draw_hook = hook

    def run_pick(number):
        t = next((t for t in m.tracks.confirmed() if t["id"] == number), None)
        if t is None:
            ui["status"], ui["ok"] = f"There is no cylinder number {number} (look at the numbers in the picture).", False
        elif m.holding:
            ui["status"], ui["ok"] = "The Petoi already holds a cylinder: press p and click where to put it down.", False
        else:
            m.sel_id = number
            ui["status"], ui["ok"] = f"Going to cylinder {number} ...", None
            ok, why = m.pick_and_park()
            ui["status"], ui["ok"] = why, ok
            vision.reset_cancel()

    print(__doc__)
    try:
        while not vision._abort:
            vision.reset_cancel()
            vision.observe(1)
            if vision._abort:                                         # q / Esc was pressed: quit cleanly
                break
            try:
                # keeps the cylinder memory up to date also while nothing is running
                m.observe()
            except Abort:
                break
            key = vision.pop_key()
            while key is not None:
                if 48 <= key <= 57:                                    # digits: the number of the cylinder
                    ui["typed"] += chr(key)
                    ui["status"], ui["ok"] = "Press Enter to start (Backspace erases).", None
                elif key == 8:                                         # Backspace
                    ui["typed"] = ui["typed"][:-1]
                elif key in (13, 10, 32):                              # Enter / Space
                    if ui["typed"]:
                        number, ui["typed"] = int(ui["typed"]), ""
                        run_pick(number)
                elif key == ord("c"):
                    m.sel_id, m.goal_xy, ui["mode"], ui["typed"] = None, None, None, ""
                    ui["status"], ui["ok"] = "Cleared.", None
                elif key == ord("m"):
                    if plan is None:
                        ui["status"], ui[
                            "ok"] = "No move list loaded: start with  python manual.py --port COMx --moves", False
                    else:
                        ui["mode"], ui["typed"] = None, ""

                        def say(text):
                            ui["status"], ui["ok"] = text, None
                            print(text)
                        ok, why = m.carry_out(plan, args.place_retry, say)
                        ui["status"], ui["ok"] = why, ok
                        print(why)
                        vision.reset_cancel()
                elif key == ord("a"):
                    ui["mode"], ui["status"], ui["ok"] = "add", "Click where the missing cylinder is.", None
                elif key == ord("d"):
                    ui["mode"], ui["status"], ui["ok"] = "del", "Click the cylinder to delete.", None
                elif key == ord("p"):
                    if not m.holding:
                        ui["status"], ui[
                            "ok"] = "The Petoi is not holding a cylinder yet (type a number + Enter first).", False
                    else:
                        ui["mode"], ui["status"], ui["ok"] = "target", "Click on the table where the cylinder has to be put down.", None
                key = vision.pop_key()
            click, ui["click"] = ui["click"], None
            if click is not None:
                x, y, button = click
                if button == "right":
                    m.park_xy = (x, y)
                    ui["status"], ui["ok"] = f"Parking spot set at ({x:.1f},{y:.1f}).", None
                elif ui["mode"] == "add":
                    t = m.tracks.add_manual((x, y), time.time())
                    ui["status"], ui["ok"], ui[
                        "mode"] = f"Added cylinder number {t['id']} at ({x:.1f},{y:.1f}).", None, None
                elif ui["mode"] == "del":
                    t = m.tracks.nearest((x, y), 0.8)
                    if t is not None:
                        m.tracks.remove(t["id"])
                        if m.sel_id == t["id"]:
                            m.sel_id = None
                        ui["status"], ui["ok"] = f"Deleted cylinder {t['id']}.", None
                    else:
                        ui["status"], ui["ok"] = "No cylinder near that click.", False
                    ui["mode"] = None
                elif ui["mode"] == "target":
                    ui["raw_click"] = (x, y)
                    m.goal_xy = (x, y) if args.no_snap else snap_to_node(
                        (x, y), cfg)
                    ui["mode"] = None
                    d = math.hypot(m.goal_xy[0] - x, m.goal_xy[1] - y)
                    print(f"target: you clicked ({x:.2f},{y:.2f}) cells -> snapped to the crossing ({m.goal_xy[0]:.0f},{m.goal_xy[1]:.0f}), "
                          f"{d:.2f} cell away" + ("   <-- if this crossing is NOT the one you clicked, the grid calibration is off: "
                                                  "delete calibration.json and roi.json and start again" if d > 0.5 else ""))
                    ui["status"], ui["ok"] = f"clicked ({x:.1f},{y:.1f}) -> target crossing ({m.goal_xy[0]:.0f},{m.goal_xy[1]:.0f}) ...", None
                    ok, why = m.place_at()
                    for attempt in range(args.place_retry):
                        if not ok or m.last_place_err is None or m.last_place_err <= m.place_good:
                            break
                        tid, tgt = m.last_place_id, m.last_place_target
                        print(f"placement {m.last_place_err:.2f} cell off (more than {m.place_good:.2f}): picking cylinder "
                              f"#{tid} up and placing it again ({attempt + 1}/{args.place_retry})")
                        ui["status"], ui[
                            "ok"] = f"{m.last_place_err:.2f} cell off -> trying again ({attempt + 1}/{args.place_retry}) ...", None
                        m.sel_id = tid
                        ok, why = m.pick_and_park()
                        vision.reset_cancel()
                        if not ok:
                            break
                        m.goal_xy = tgt
                        ok, why = m.place_at()
                        vision.reset_cancel()
                    ui["status"], ui["ok"] = why, ok
                    vision.reset_cancel()
                else:
                    ui["status"], ui[
                        "ok"] = "Type the number of a cylinder and press Enter. (Clicks are only used after p, a, d, or as right-click.)", False
    finally:
        try:
            robot.close()
        finally:
            m.save_log() if m.rows else None
            vision.close()
        print("evidence saved in", outdir)


if __name__ == "__main__":
    main()
