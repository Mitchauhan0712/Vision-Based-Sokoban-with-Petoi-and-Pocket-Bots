"""
pickplace.py - the Petoi picks up the cylinder and puts it on the target, guided by the camera.

  python pickplace.py --plan-only            # camera only: show the planned route, robot does NOT move
  python pickplace.py --selftest-only        # robot takes one short walk + one turn, then stops (first real test)
  python pickplace.py --dry-run              # full mission logic, robot commands are only printed
  python pickplace.py --port COM5            # REAL run (start with --plan-only and --dry-run first!)

Needs: track.py (vision) + petoi_io.py (robot commands). The camera calibration is AUTOMATIC: the program finds
the printed grid by itself (nothing to click, nothing to measure) and works in GRID CELLS.
Roles (change in Config): the BLUE DISC is carried, the marked OBJ is the target.

The mission, all closed-loop (camera is checked after every small robot movement):
  SELFTEST -> APPROACH -> GRIP -> CARRY -> PLACE -> RETREAT -> VERIFY -> DONE / FAILED
Everything here is measured in GRID CELLS (1 cell = the distance between two neighbouring grid lines),
so the numbers do not depend on how big your grid is.
STOP at any time: press q or Esc in the video window (the robot is stopped immediately).
"""
import argparse
import csv
import heapq
import json
import math
import os
import time
from dataclasses import dataclass

import numpy as np


# ====================================================================== settings
@dataclass
class Config:
    # which detected thing plays which role
    movable: str = "disc"            # carried object: "disc" (blue disc) or "object" (marked frame)
    target: str = "object"
    pocketbot_aruco_id: int = None   # ArUco ID of the Pocketbot's marker (None = no Pocketbot)
    cols: int = 4                    # grid size in cells
    rows: int = 3
    # sizes, in GRID CELLS (measure on your picture; defaults come from your screenshot)
    reach: float = 1.98              # where the cylinder must stand BEFORE kpickF: cells ahead of the Petoi marker centre (measured on the grip video)
    robot_radius: float = 1.0        # keep-out radius around the Petoi's marker centre
    movable_radius: float = 0.25
    target_radius: float = 0.30
    pocketbot_radius: float = 1.0
    safety: float = 0.25
    pregrasp_extra: float = 1.0      # stop this much short of the grip distance, then align and creep in
    # tolerances
    goal_tol: float = 0.25
    reach_tol: float = 0.15          # the cylinder may be this far BEYOND the grip point (cells) when the approach stops
    park_margin: float = 1.7         # manual.py: the parking spot is this far outside the paper, at the side
    near_zone: float = 0.05          # turning is allowed from the grip distance outwards: the jaw tips are ~0.5 cell SHORT of the grip point, so a turn does not sweep over the cylinder
    near_turn_deg: float = 8.0      # ... a heading error up to this is accepted there (the robot creeps straight on)
    reach_tol_back: float = 0.12     # ... and this far SHORT of it: too close = the claw lands ON the cylinder and pushes it (changeable in geometry.json)
    align_tol_deg: float = 5.0
    grip_retry_shifts: tuple = (0.0, -0.15, 0.12, -0.28)   # attempt 1 / 2 / 3 / 4: the grip point is moved by this much (the skill's body step varies: 0.3 - 0.6 cell): closer, farther, much closer
    put_settle_s: float = 1.5       # after the put skill: stand still with the claw open so the cylinder settles, before backing away
    grip_skill_s: float = 8.0       # the program waits AT LEAST this long after kpickF before it sends anything else (anything else would interrupt the arm)
    put_skill_s: float = 8.0        # ... and after kputF
    approach_bias: float = 0.0      # --aim-short: the final approach aims this much SHORT of the grip point. In simulation 0.10 helped in one
                                    # test and hurt in another, so it is OFF by default: try  --aim-short 0.1  on the real robot the grip point: slightly too far is harmless (the grip skill
                                    # steps forward itself), while too close forces a retreat that drags the jaws over the cylinder
    turn_safe: float = 0.0          # 0 = turn where you stand (the grip point is already clear of the cylinder: the claw tips reach only
                                    # ~1.65 cells, the cylinder is at ~2.0). Lab runs of the Ostfalia system: contact starts ~1.83 cells,
                                    # kpickF grips from 1.95-2.0, and ANY final crawl knocked the cylinder over -> grip from the stand-off.
    _turn_safe_doc: float = 0.7     # the claw must be at least this far BEYOND the grip point before the robot turns: turning sweeps the jaws
                                    # sideways (tip 1.6 cells ahead x sin(10 deg) = 0.3 cell), which knocks the cylinder away
    pre_grip_settle_s: float = 2.0  # the robot must STAND STILL this long before kpickF (it starts the skill from a settled posture)
    grip_along_lo: float = -0.10    # auto_align: the cylinder may be at most this far CLOSER than the grip point ...
    grip_min: float = 1.88          # true distances (perspective corrected), 18 - 19 Dec: held between 1.86 and 2.07; the misses were at 1.42 - 1.59 and 2.14
    grip_along_hi: float = 0.08     # ... and this far FARTHER (the demo gripped at 2.14; 0.15 farther already failed in your runs)
    max_back_aways: int = 10        # approach_object gives up (or hands over to the operator) after this many 'back away and try again'
    approach_tol: float = 0.5        # how close (cells) the robot has to get to the standing point before the final approach
    fwd_burst_min: float = 0.6       # a forward command shorter than this may not move the robot at all (gait start-up)
    path_turn_deg: float = 15.0      # turn on the spot when the heading error is bigger than this
    verify_tol: float = 0.40         # disc centre must be this close to the target centre
    # motion model (SELFTEST measures these; they only need to be roughly right)
    walk_cells_per_s: float = 1.0
    turn_deg_per_s: float = 50.0
    left_sign: int = -1              # change of heading (deg) caused by turn_left: -1 = counter-clockwise on screen
    edge_margin_cells: float = 1.2   # the Petoi marker must be at least this far (cells) from the edge of the camera picture at the start
    allow_slow_turn: bool = False    # run the mission even if the turn command is very slow / turns in a wide arc
    swap_forward: bool = False       # True = the 'forward' command walks AWAY from the claw, so use 'backward' to approach
    burst_min: float = 0.25
    turn_burst_min: float = 0.15     # the measured response curve decides how long a turn really needs; this is only the floor
    burst_max: float = 1.2
    right_sign: int = 1              # heading change caused by turn_right: +1 = clockwise on screen (measured by the self-test)
    right_deg_per_s: float = 50.0
    right_lag_s: float = 0.0
    left_curve: list = None          # measured response of turn_left: [(burst s, degrees turned), ...] from the self-test
    right_curve: list = None
    put_reach: float = None          # where kputF puts the cylinder down: cells ahead of the marker (None = same as the grip point)
    put_offset: float = None         # ... and sideways
    claw_offset: float = 0.0        # ... and sideways (+ = the robot's right, seen from above); measured on the grip video
    hold_reach: float = 1.55         # where the CARRIED cylinder is (cells ahead of the marker): kpickF pulls it back towards the body
    hold_offset: float = 0.0        # ... and sideways
    turn_lag_s: float = 0.0          # a walking gait needs this long before it really starts to turn (measured by the self-test)
    settle_s: float = 0.6
    final_settle_s: float = 1.2     # extra standing-still time after a step in the FINAL approach (the gait coasts on; measuring too early = a wrong distance)
    slow_gait: str = ""             # "kcrF" = CRAWL forward (Petoi docs): slower and steadier than the walk kwkF. Empty = use the normal gait.
    slow_gait_back: str = ""        # the matching slow backward command, if there is one ("" = the normal one)
    slow_from: float = 1.5          # closer than this (cells beyond the grip point) the slow gait and the longer settling are used
    selftest_s: float = 1.2          # self-test bursts: 0.8 s was too short, the first gait step is not representative
    check_space: bool = True
    # planner / safety limits
    res: float = 0.1
    margin: float = 3.5              # how far (cells) around the grid the robot may drive
    lookahead: float = 0.7
    max_iters: int = 120
    block_retries: int = 6           # how long to wait for a blocked path (e.g. Pocketbot in the way)
    grip_attempts: int = 4           # how often to try to grip the cylinder before giving up
    stop_dist: float = 1.9           # pause when the Pocketbot centre is closer than this to the Petoi (cells)
    stop_dist_claw: float = 1.2      # ... or closer than this to the claw tip
    pause_limit: int = 40            # give up after this many half-second pauses
    retreat_after: int = 2           # still too close after this many pauses -> step backwards


class Abort(Exception):
    pass


def duration_for(curve, wanted):
    """Burst length (s) that turns the robot by `wanted` degrees, read from the measured curve [(t, deg), ...] (sorted, deg non-decreasing).
    If the curve never reaches that far, the longest measured burst is returned."""
    d_max = curve[-1][1]
    if wanted >= 0.95 * d_max:                                    # as far as this command goes: the SHORTEST burst that gets there
        return next(t for t, d in curve if d >= 0.95 * d_max)
    for (t0, d0), (t1, d1) in zip(curve, curve[1:]):
        if d0 <= wanted <= d1 and d1 > d0:
            return t0 + (wanted - d0) / (d1 - d0) * (t1 - t0)
    return curve[-1][0]


def wrap(a):
    return (a + 180.0) % 360.0 - 180.0


def bearing(p, q):
    return math.degrees(math.atan2(q[1] - p[1], q[0] - p[0]))


def dist(p, q):
    return math.hypot(q[0] - p[0], q[1] - p[1])


def clamp(v, lo, hi):
    return max(lo, min(hi, v))


# ====================================================================== path planning
class Planner:
    """Occupancy grid (cells) + A* + line-of-sight smoothing."""

    def __init__(self, bounds, res):
        self.x0, self.y0, self.x1, self.y1 = bounds
        self.res = res
        self.nx = int(math.ceil((self.x1 - self.x0) / res))
        self.ny = int(math.ceil((self.y1 - self.y0) / res))
        self.occ = np.zeros((self.ny, self.nx), bool)

    def cell(self, p):
        return (int(math.floor((p[0] - self.x0) / self.res)), int(math.floor((p[1] - self.y0) / self.res)))

    def world(self, c):
        return (self.x0 + (c[0] + 0.5) * self.res, self.y0 + (c[1] + 0.5) * self.res)

    def inside(self, c):
        return 0 <= c[0] < self.nx and 0 <= c[1] < self.ny

    def add_circle(self, x, y, r, value=True):
        xs = self.x0 + (np.arange(self.nx) + 0.5) * self.res
        ys = self.y0 + (np.arange(self.ny) + 0.5) * self.res
        mask = (xs[None, :] - x) ** 2 + (ys[:, None] - y) ** 2 <= r * r
        self.occ[mask] = value

    def build(self, obstacles, start):
        self.occ[:] = False
        for (x, y, r) in obstacles:
            d = math.hypot(start[0] - x, start[1] - y)
            if d < r:                                          # already inside this keep-out zone (tracking error):
                r = max(d - 0.05, 0.3)                         # shrink it so the robot can plan its way OUT
            self.add_circle(x, y, r, True)
        self.add_circle(start[0], start[1], 0.3, False)

    def blocked(self, p):
        c = self.cell(p)
        return (not self.inside(c)) or bool(self.occ[c[1], c[0]])

    def line_free(self, a, b):
        n = max(2, int(math.ceil(dist(a, b) / (self.res * 0.5))))
        for i in range(n + 1):
            t = i / n
            if self.blocked((a[0] + t * (b[0] - a[0]), a[1] + t * (b[1] - a[1]))):
                return False
        return True

    def path_clear(self, path):
        return all(self.line_free(path[i], path[i + 1]) for i in range(len(path) - 1))

    def plan(self, start, goal):
        s, g = self.cell(start), self.cell(goal)
        if not self.inside(s) or not self.inside(g) or self.occ[g[1], g[0]]:
            return None
        nbrs = [(-1, 0, 1.0), (1, 0, 1.0), (0, -1, 1.0), (0, 1, 1.0),
                (-1, -1, 1.414), (-1, 1, 1.414), (1, -1, 1.414), (1, 1, 1.414)]
        openq = [(0.0, s)]
        gs, came, closed = {s: 0.0}, {}, set()
        while openq:
            _, cur = heapq.heappop(openq)
            if cur in closed:
                continue
            if cur == g:
                cells = [cur]
                while cur in came:
                    cur = came[cur]
                    cells.append(cur)
                pts = [self.world(c) for c in reversed(cells)]
                pts[0], pts[-1] = tuple(start), tuple(goal)
                return self._smooth(pts)
            closed.add(cur)
            for dx, dy, cost in nbrs:
                n = (cur[0] + dx, cur[1] + dy)
                if not self.inside(n) or n in closed or self.occ[n[1], n[0]]:
                    continue
                ng = gs[cur] + cost
                if ng < gs.get(n, 1e18):
                    gs[n], came[n] = ng, cur
                    heapq.heappush(openq, (ng + math.hypot(g[0] - n[0], g[1] - n[1]), n))
        return None

    def _smooth(self, pts):
        if len(pts) <= 2:
            return pts
        out, i = [pts[0]], 0
        while i < len(pts) - 1:
            j = len(pts) - 1
            while j > i + 1 and not self.line_free(pts[i], pts[j]):
                j -= 1
            out.append(pts[j])
            i = j
        return out


def lookahead_point(path, pos, la):
    """First point on the path that is at least `la` ahead of the robot (or the goal)."""
    best_i, best_d = 0, 1e18
    for i in range(len(path) - 1):                                  # closest segment
        a, b = np.array(path[i]), np.array(path[i + 1])
        ab = b - a
        t = clamp(float(np.dot(np.array(pos) - a, ab) / (np.dot(ab, ab) + 1e-9)), 0, 1)
        d = float(np.linalg.norm(a + t * ab - np.array(pos)))
        if d < best_d:
            best_d, best_i = d, i
    for i in range(best_i, len(path)):
        if dist(pos, path[i]) >= la:
            return path[i]
    return path[-1]


# ====================================================================== the mission
class Mission:
    def __init__(self, vision, robot, cfg=None, outdir=None):
        self.v, self.r, self.cfg = vision, robot, cfg or Config()
        self.latch = {}
        self.replans = 0
        self.t0 = time.time()
        self.rows = []
        self.outdir = outdir
        self.phase_name = "INIT"
        self.last_path, self.last_goal = None, None
        self.target0 = None                   # the target's place, fixed when it is first seen (it does not move)
        self.ignored = set()
        self.moved_cand = None
        self.target_start = None
        self.fwd_hist = []                  # (burst seconds, cells gained toward the object) of the final approaches
        self.fwd_hist_slow = []             # the same for the slow gait (crawl): it moves a different distance per second
        self._slow_nil = 0                  # how many slow steps in a row moved (almost) nothing
        self.yaw_hist = []                  # heading change per cell of forward walking (deg/cell), measured by the robot's own bursts
        self.carrying = False                 # True from a successful grip until the cylinder is put down

    # ---------------------------------------------------------------- logging / display
    def log(self, note, w=None):
        w = w or getattr(self, "_w", None)
        p = w["petoi"] if w else None
        self.rows.append(dict(t=round(time.time() - self.t0, 2), phase=self.phase_name,
                              x=None if p is None else round(p[0], 3), y=None if p is None else round(p[1], 3),
                              heading=None if p is None else round(p[2], 1), replans=self.replans, note=note))
        print(f"[{self.rows[-1]['t']:6.1f}s] {self.phase_name:9s} {note}")

    def phase(self, name):
        self.phase_name = name
        self.log("start")
        self.v.overlay(text=name)
        self.v.snapshot(name)

    def save_log(self):
        if self.outdir:
            with open(os.path.join(self.outdir, "run_log.csv"), "w", newline="") as f:
                wr = csv.DictWriter(f, fieldnames=list(self.rows[0].keys()))
                wr.writeheader()
                wr.writerows(self.rows)

    # ---------------------------------------------------------------- perception
    def observe(self):
        """Camera -> everything in grid cells. Latches the last known positions of objects."""
        if self.v.aborted():
            raise Abort()
        st = self.v.observe()
        c = self.v.cell_cm

        def pick(kind):
            lst = st["discs"] if kind == "disc" else st["objects"]
            if not lst:
                return None
            if kind == self.cfg.target and self.target0 is not None:   # the target normally stays where it is
                pet = None if st["petoi"] is None else np.array(st["petoi"]["xy"]) / c
                pos_list = [tuple(np.array(it["xy"]) / c) for it in lst]
                best = min(pos_list, key=lambda q: dist(q, self.target0))
                if dist(best, self.target0) <= 0.6:
                    self.moved_cand = None
                    return best
                # nothing at the target's place. Either the CLAW (always close to the robot) is mistaken for a target, or the robot
                # PUSHED the target somewhere else. A detection far from the robot that stays put is the real, moved target.
                far = [q for q in pos_list if pet is None or dist(q, pet) > self.cfg.reach + 0.7]
                for q in pos_list:
                    if q not in far and tuple(np.round(q, 1)) not in self.ignored:
                        self.ignored.add(tuple(np.round(q, 1)))
                        self.log(f"ignored a false 'target' at ({q[0]:.1f},{q[1]:.1f}) cells next to the robot (probably the claw / the held cylinder)")
                if far:
                    q = min(far, key=lambda q: dist(q, self.target0))
                    if dist(q, self.target0) < 3.0:
                        if self.moved_cand is not None and dist(q, self.moved_cand[0]) < 0.3:
                            self.moved_cand = (q, self.moved_cand[1] + 1)
                        else:
                            self.moved_cand = (q, 1)
                        if self.moved_cand[1] >= 2:
                            self.log(f"the TARGET HAS MOVED from ({self.target0[0]:.2f},{self.target0[1]:.2f}) to ({q[0]:.2f},{q[1]:.2f}) "
                                     f"(pushed by the robot?) -> following it")
                            self.target0 = q
                            self.moved_cand = None
                            return q
                return None
            return tuple(np.array(lst[0]["xy"]) / c)

        w = dict(petoi=None, movable=pick(self.cfg.movable), target=pick(self.cfg.target), pocket=None)
        w["edge"] = None
        if st["petoi"] is not None:
            xy = np.array(st["petoi"]["xy"]) / c
            w["petoi"] = (float(xy[0]), float(xy[1]), float(st["petoi"]["heading_deg"]))
            vx, size, cpx = st["petoi"].get("view_xy"), st.get("view_size"), st.get("cell_px")
            if vx is not None and size and cpx:                      # distance to the nearest border of the picture, in cells
                w["edge"] = float(min(vx[0], vx[1], size[0] - vx[0], size[1] - vx[1]) / cpx)
        if self.cfg.pocketbot_aruco_id is not None:
            for a in st["other_aruco"]:
                if a["id"] == self.cfg.pocketbot_aruco_id:
                    w["pocket"] = tuple(np.array(a["xy"]) / c)
        if w["pocket"] is not None:                       # is the Pocketbot moving? (more than camera noise)
            prev = self.latch.get("pocket")
            if prev is not None and dist(prev, w["pocket"]) > 0.12:
                self.pocket_moving = 3                    # stays "moving" for the next 3 observations
            else:
                self.pocket_moving = max(0, getattr(self, "pocket_moving", 0) - 1)
        for k in ("movable", "target", "pocket"):
            if w[k] is not None:
                self.latch[k] = w[k]
        if self.target0 is not None:
            self.latch["target"] = self.target0
        if self.target0 is None and w["target"] is not None and not self.carrying:
            self.target0 = self.target_start = w["target"]
        w["movable_obs"] = w["movable"]                                   # the cylinder as the camera sees it NOW (None = not visible)
        w["movable_seen"] = w["movable"] is not None
        w["movable"] = self.latch.get("movable") if getattr(self, "track_movable", True) is False else (w["movable"] or self.latch.get("movable"))
        w["target"] = w["target"] or self.latch.get("target")
        w["pocket"] = w["pocket"] or self.latch.get("pocket")
        self._w = w
        return w

    def obstacles(self, w, include_movable, include_target=True, extra=0.0):
        cfg, out = self.cfg, []
        if w["pocket"] is not None:
            out.append((w["pocket"][0], w["pocket"][1], cfg.pocketbot_radius + cfg.robot_radius + cfg.safety + extra))
        if include_target and w["target"] is not None:
            out.append((w["target"][0], w["target"][1], cfg.target_radius + cfg.robot_radius + cfg.safety + extra))
        if include_movable and w["movable"] is not None:
            out.append((w["movable"][0], w["movable"][1], cfg.movable_radius + cfg.robot_radius + cfg.safety + extra))
        return out

    def bounds(self, w):
        m = self.cfg.margin
        xs = [-m, self.cfg.cols + m]
        ys = [-m, self.cfg.rows + m]
        for k in ("petoi", "movable", "target", "pocket"):
            if w[k] is not None:
                xs += [w[k][0] - 1.5, w[k][0] + 1.5]
                ys += [w[k][1] - 1.5, w[k][1] + 1.5]
        return (min(xs), min(ys), max(xs), max(ys))

    # ---------------------------------------------------------------- robot motion in small bursts
    def burst(self, kind, secs, slow=False, settle=None):
        """slow=True: use the slow gait (crawl) for a forward / backward step, if one is configured. settle: extra standing-still time."""
        r, cfg = self.r, self.cfg
        if cfg.swap_forward and kind in ("fwd", "back"):
            kind = "back" if kind == "fwd" else "fwd"
        token = (cfg.slow_gait if kind == "fwd" else cfg.slow_gait_back) if (slow and kind in ("fwd", "back")) else ""
        self._slow_used = bool(token)
        if token:
            r.send(token)                                          # e.g. kcrF: crawl forward (Petoi: slower and steadier than kwkF)
        else:
            {"fwd": r.forward, "back": r.backward, "left": r.turn_left, "right": r.turn_right}[kind]()
        self.v.wait(secs)
        self.stop()
        self.v.wait(cfg.settle_s if settle is None else settle)
        self._moves = getattr(self, "_moves", 0) + 1
        self._last_move_t = time.time()

    def turn_kind_for(self, err_deg):
        need = 1 if err_deg > 0 else -1
        return "left" if self.cfg.left_sign == need else "right"

    def turn_step_deg(self, kind):
        """The smallest turn this command really gives (degrees), from the self-test's response curve."""
        cfg = self.cfg
        curve = cfg.left_curve if kind == "left" else cfg.right_curve
        if curve:
            pts = [d for t, d in curve if d > 2.0]
            if pts:
                return float(min(pts))
        rate = cfg.turn_deg_per_s if kind == "left" else cfg.right_deg_per_s
        return float(max(5.0, rate * cfg.turn_burst_min))

    def turn_burst(self, err_deg):
        cfg = self.cfg
        need = 1 if err_deg > 0 else -1
        wanted = 0.8 * abs(err_deg)                                   # aim a little short: the camera corrects the rest
        opts = []                                                     # (kind, duration, degrees the robot will really turn)
        for kind, sign, curve, rate, lag in (("left", cfg.left_sign, cfg.left_curve, cfg.turn_deg_per_s, cfg.turn_lag_s),
                                              ("right", cfg.right_sign, cfg.right_curve, cfg.right_deg_per_s, cfg.right_lag_s)):
            if sign != need:
                continue
            if curve:
                t = duration_for(curve, wanted)
                opts.append((kind, max(t, cfg.turn_burst_min), min(wanted, curve[-1][1])))
            else:
                t = lag + clamp(wanted / rate, cfg.turn_burst_min, cfg.burst_max)
                opts.append((kind, t, wanted))
        if not opts:                                                  # should not happen after a successful self-test
            opts = [("left", clamp(wanted / cfg.turn_deg_per_s, cfg.burst_min, cfg.burst_max), wanted)]
        kind, t, _ = max(opts, key=lambda o: o[2] / max(o[1], 1e-6))  # the command that turns fastest
        self.burst(kind, t)

    def fwd_duration(self, needed):
        """Burst length that should move the robot `needed` cells, learnt from the last forward bursts of the final approach
        (gain = rate * (time - start-up lag)); until then the normal estimate, never shorter than fwd_burst_min."""
        cfg = self.cfg
        h = [(t, g) for t, g in self.fwd_hist[-8:]]
        default = max(clamp(needed / cfg.walk_cells_per_s * 0.8, cfg.burst_min, cfg.burst_max), cfg.fwd_burst_min)
        if len(h) >= 3 and max(t for t, _ in h) - min(t for t, _ in h) >= 0.2:
            ts, gs = np.array([t for t, _ in h]), np.array([g for _, g in h])
            A = np.vstack([ts, np.ones_like(ts)]).T
            (v, c), *_ = np.linalg.lstsq(A, gs, rcond=None)
            if v > 0.3:
                lag = clamp(-c / v, 0.0, 1.2)
                return clamp(lag + 0.85 * needed / v, 0.3, 1.6)
        return default

    def fwd_step_min(self):
        """How far the SHORTEST forward burst really moves the robot (cells): shorter commands may not move it at all, so this is
        the finest forward step there is. Learned from the robot's own bursts, until then walking speed x minimum burst."""
        cfg = self.cfg
        hist = self.fwd_hist_slow if (cfg.slow_gait and getattr(self, "_use_slow", False)) else self.fwd_hist
        gains = [g for t, g in hist[-10:] if t <= cfg.fwd_burst_min + 0.15 and g > 0.1]
        if len(gains) >= 2:
            return float(clamp(np.median(gains), 0.08, 1.5))
        guess = cfg.walk_cells_per_s * cfg.fwd_burst_min
        if cfg.slow_gait and getattr(self, "_use_slow", False):
            guess *= 0.45                                          # a crawl moves roughly half as far as the walk until it is measured
        return float(clamp(guess, 0.08, 1.5))

    def forward_burst(self, d_cells):
        t = clamp(d_cells / self.cfg.walk_cells_per_s * 0.8, self.cfg.burst_min, self.cfg.burst_max)
        self.burst("fwd", max(t, self.cfg.fwd_burst_min))

    def stop(self):
        try:
            (getattr(self.r, "stop_carry", self.r.stop) if self.carrying else self.r.stop)()
        except Exception as e:
            print("stop failed:", e)

    def pocket_close(self, w):
        """True if the Pocketbot is dangerously close to the robot body or to the claw."""
        if w["pocket"] is None or w["petoi"] is None or getattr(self, "pocket_moving", 0) <= 0:
            return False      # a static Pocketbot is handled by the planner's keep-out zone, not by pausing
        p, a = w["petoi"], math.radians(w["petoi"][2])
        claw = (p[0] + self.cfg.reach * math.cos(a), p[1] + self.cfg.reach * math.sin(a))
        return dist(p, w["pocket"]) < self.cfg.stop_dist or dist(claw, w["pocket"]) < self.cfg.stop_dist_claw

    def pause_for_pocketbot(self, w, state):
        """Stop and wait while the Pocketbot is close. Returns (keep_going, message)."""
        if not self.pocket_close(w):
            state["paused"] = 0
            return True, ""
        state["paused"] = state.get("paused", 0) + 1
        self.stop()
        if state["paused"] == 1:
            self.log("Pocketbot very close -> robot stopped and waiting", w)
        if state["paused"] > self.cfg.pause_limit:
            return False, "Pocketbot stayed too close for too long"
        if state["paused"] % self.cfg.retreat_after == 0:
            self.log("Pocketbot keeps coming -> stepping back", w)
            self.burst("back", 0.6)
        else:
            self.v.wait(0.5)
        return None, ""

    # ---------------------------------------------------------------- navigation with re-planning
    def navigate(self, goal, tol, include_movable, label):
        cfg, prev, blocked, lost, pstate = self.cfg, None, 0, 0, {}
        turns_in_row = 0
        for _ in range(cfg.max_iters):
            w = self.observe()
            if w["petoi"] is None:
                lost += 1
                self.stop()
                if lost >= 5:
                    return False, "Petoi marker lost"
                self.v.wait(0.3)
                continue
            lost = 0
            if w.get("edge") is not None and w["edge"] < 0.5:
                self.stop()
                return False, "the Petoi is about to leave the camera picture (choose a bigger crop: python track.py, press r)"
            p = w["petoi"]
            if dist(p, goal) <= tol:
                return True, "reached " + label
            go, msg = self.pause_for_pocketbot(w, pstate)
            if go is None:
                continue
            if go is False:
                return False, msg
            planner = Planner(self.bounds(w), cfg.res)
            planner.build(self.obstacles(w, include_movable, extra=0.10), start=p[:2])
            if prev is not None:                          # tolerance: camera noise must not trigger replans
                tol_pl = Planner(self.bounds(w), cfg.res)
                tol_pl.build(self.obstacles(w, include_movable, extra=-0.15), start=p[:2])
            if prev is not None and not tol_pl.path_clear(prev):
                self.replans += 1
                self.log(f"path no longer clear -> replanning (#{self.replans})", w)
            path = planner.plan(p[:2], goal)
            if path is None:
                blocked += 1
                self.stop()
                self.log(f"no collision-free path to {label} (wait {blocked}/{cfg.block_retries})", w)
                if blocked >= cfg.block_retries:
                    return False, f"no collision-free path to {label}"
                self.v.overlay(path=None, goal=goal, text=f"{self.phase_name}: BLOCKED")
                self.v.wait(1.0)
                continue
            blocked, prev = 0, path
            self.v.overlay(path=path, goal=goal, text=f"{self.phase_name}: {label}")
            wp = lookahead_point(path, p[:2], cfg.lookahead)
            err = wrap(bearing(p, wp) - p[2])
            if abs(err) > cfg.path_turn_deg:
                if turns_in_row >= 7:                         # circling around the goal: back up so it is outside the turning circle
                    self.log("turning in circles -> backing up", w)
                    self.burst("back", 0.8)
                    turns_in_row = 0
                else:
                    self.turn_burst(err)
                    turns_in_row += 1
            else:
                turns_in_row = 0
                self.forward_burst(min(dist(p, wp), dist(p, goal)))
        return False, f"gave up navigating to {label}"

    def approach_object(self, label, key):
        """Face the object and creep in until it is exactly between the claw jaws."""
        cfg, lost, pstate = self.cfg, 0, {}
        turns_in_row, best_err, back_aways, last_fwd, last_back = 0, 360.0, 0, None, None
        for _ in range(cfg.max_iters):
            w = self.observe()
            if w["petoi"] is None or w[key] is None:
                lost += 1
                self.stop()
                if lost >= 5:
                    return False, "Petoi marker lost" if w["petoi"] is None else f"{label} not visible"
                self.v.wait(0.4)
                continue
            lost = 0
            if w.get("edge") is not None and w["edge"] < 0.5:
                self.stop()
                return False, "the Petoi is about to leave the camera picture (choose a bigger crop: python track.py, press r)"
            go, msg = self.pause_for_pocketbot(w, pstate)
            if go is None:
                continue
            if go is False:
                return False, msg
            p, o = w["petoi"], w[key]
            d = dist(p, o)
            reach = cfg.reach if (key == "movable" or cfg.put_reach is None) else cfg.put_reach    # grip point, or the put-down point
            reach += cfg.approach_bias                                   # aim slightly SHORT: too far is harmless, too close drags the jaws
            off = cfg.claw_offset if (key == "movable" or cfg.put_offset is None) else cfg.put_offset
            a_fwd = math.sqrt(max(d * d - off * off, 0.0))           # distance along the claw's own axis
            err = wrap(bearing(p, o) - p[2] - math.degrees(math.atan2(off, a_fwd)))
            self.v.overlay(path=[p[:2], o], goal=o, text=f"{self.phase_name}: aligning to {label} ahead={a_fwd:.2f} (target point at {reach:.2f}) err={err:.0f}"
                                                         + (f"  (walking veers {np.median(self.yaw_hist):+.0f} deg/cell)" if len(self.yaw_hist) >= 2 else ""))
            if last_back is not None:                                       # did the last SHORT back step move the robot at all? (a gait needs time to start)
                moved_back = a_fwd - last_back
                if moved_back < 0.05:
                    self.back_min_t = min(getattr(self, "back_min_t", cfg.burst_min) * 1.6 + 0.05, 1.0)
                elif moved_back > 0.4:
                    self.back_min_t = max(cfg.burst_min, getattr(self, "back_min_t", cfg.burst_min) * 0.8)
                last_back = None
            if last_fwd is not None:                                        # how far did the last forward burst really take us?
                gained = last_fwd[1] - a_fwd
                was_slow = len(last_fwd) > 3 and last_fwd[3]
                (self.fwd_hist_slow if was_slow else self.fwd_hist).append((last_fwd[0], gained))
                if was_slow and cfg.slow_gait:
                    # does the slow gait move this robot at all? If three bursts in a row give nothing, go back to the normal gait,
                    # otherwise the robot stands in front of the cylinder and never reaches it.
                    self._slow_nil = (self._slow_nil + 1) if gained < 0.05 else 0
                    if self._slow_nil >= 3:
                        self.log(f"the slow gait {cfg.slow_gait!r} does not move this robot (3 steps gained nothing): "
                                 f"switching back to the normal gait", w)
                        cfg.slow_gait = ""
                        self.fwd_hist_slow = []
                if len(last_fwd) > 2:                                       # ... and how much did the heading veer meanwhile?
                    moved = dist(p[:2], last_fwd[2][:2])
                    if moved >= 0.25:
                        self.yaw_hist.append(clamp(wrap(p[2] - last_fwd[2][2]) / moved, -40.0, 40.0))
                        self.yaw_hist = self.yaw_hist[-8:]
                last_fwd = None
            self._use_slow = bool(cfg.slow_gait) and a_fwd < reach + cfg.slow_from
            near = a_fwd < reach + cfg.near_zone
            near_turn = cfg.near_turn_deg + (2.0 if back_aways >= 4 else 0.0)    # hunting for too long: accept a little more
            # the robot veers while it walks: aim OFF by the drift it will pick up on the way, so that it arrives straight
            drift = float(np.median(self.yaw_hist)) if len(self.yaw_hist) >= 2 else 0.0
            err_true = err
            err = wrap(err - clamp(drift * max(a_fwd - reach, 0.0), -25.0, 25.0))
            tol = cfg.align_tol_deg
            if abs(err) < best_err - 5.0:                                      # the heading error is getting smaller: not circling
                best_err, turns_in_row = abs(err), 0
            if abs(err) > tol and near and abs(err) <= near_turn:
                # beside the cylinder a small heading error is accepted: turning would swing the claw into it
                if a_fwd > reach + cfg.reach_tol:
                    turns_in_row = 0
                    t_f = self.fwd_duration(a_fwd - reach)
                    self.burst("fwd", t_f)
                    last_fwd = (t_f, a_fwd, p)
                elif a_fwd < reach - cfg.reach_tol_back:
                    self.burst("back", cfg.burst_min)
                else:
                    return True, f"{label} is at the right place (ahead={a_fwd:.2f}, wanted {reach:.2f}, heading error {err:.0f} deg accepted)"
            elif abs(err) > tol and near:
                back_aways += 1
                if back_aways > cfg.max_back_aways and getattr(self, "handover_ok", False):
                    return True, (f"{label}: heading error {err:.0f} deg after {back_aways - 1} tries - close enough, the OPERATOR finishes the "
                                  f"alignment (j / l)")
                if back_aways > max(cfg.max_back_aways, 10 if not getattr(self, "handover_ok", False) else 0):
                    return False, (f"could not get the {label} lined up: the heading error stays {err:.0f} deg although the robot backed away "
                                   f"{back_aways - 1} times. Look at the turn commands (python pickplace.py --selftest-only).")
                self.log(f"{label}: heading error {err:.0f} deg too large and too close to turn -> backing away first ({back_aways})", w)
                self.burst("back", 0.8)
                best_err = 360.0
            elif abs(err) > tol:
                if turns_in_row >= 9:
                    self.log("turning in circles (the heading error does not get smaller) -> backing up", w)
                    self.burst("back", 0.8)
                    turns_in_row, best_err = 0, 360.0
                else:
                    self.turn_burst(err)
                    turns_in_row += 1
            elif a_fwd > reach + cfg.reach_tol:
                turns_in_row = 0
                step = self.fwd_step_min()
                excess = (a_fwd - reach) - step                       # how much farther than ONE shortest step the grip point is
                slow = self._use_slow
                st = cfg.final_settle_s if slow else None
                if excess > 0.15:                                     # far away: walk to the outer standoff (grip point + one step)
                    t_f = self.fwd_duration(excess)
                    self.burst("fwd", t_f, slow=slow, settle=st)
                    last_fwd = (t_f, a_fwd, p, slow)
                elif excess >= -cfg.reach_tol_back:                   # exactly one shortest step away: take it, it lands on the grip point
                    self.burst("fwd", cfg.fwd_burst_min, slow=slow, settle=st)
                    last_fwd = (cfg.fwd_burst_min, a_fwd, p, slow)
                else:
                    # closer than one step: even the shortest step would run the claw INTO the cylinder (the jaw tips are only ~1.65 cells
                    # ahead). Back up first (a backward step is only ~0.2 cell), then take the one forward step.
                    back_t = clamp(-excess / max(0.8 * cfg.walk_cells_per_s, 0.3), max(cfg.burst_min, getattr(self, "back_min_t", cfg.burst_min)), 0.9)
                    self.log(f"{label}: {a_fwd - reach:.2f} cells from the grip point is less than one step ({step:.2f}): backing up {back_t:.1f} s first", w)
                    self.burst("back", back_t, slow=self._use_slow, settle=cfg.final_settle_s if self._use_slow else None)
                    last_back = a_fwd
            elif a_fwd < reach - cfg.reach_tol_back:
                self.burst("back", max(cfg.burst_min, getattr(self, "back_min_t", cfg.burst_min)),
                           slow=self._use_slow, settle=cfg.final_settle_s if self._use_slow else None)
                last_back = a_fwd
            else:
                return True, f"{label} is at the right place (ahead={a_fwd:.2f}, wanted {reach:.2f}, err={err:.0f} deg)"
        return False, f"could not align to {label}"

    def standoff(self, w, obj, obstacles, radius_obj):
        """Free point near `obj` from where the robot can face it (outside the keep-out circle)."""
        cfg = self.cfg
        pre = max(cfg.reach + cfg.pregrasp_extra, radius_obj + cfg.robot_radius + cfg.safety + 0.25)
        pl = Planner(self.bounds(w), cfg.res)
        pl.build([(x, y, r + 0.25) for (x, y, r) in obstacles], start=w["petoi"][:2])   # margin: stay clear of the edges
        best, bd = None, 1e18
        for k in range(24):
            a = math.radians(360 * k / 24)
            cand = (obj[0] + pre * math.cos(a), obj[1] + pre * math.sin(a))
            if pl.blocked(cand) or not pl.line_free(cand, (obj[0] + (pre - 0.3) * math.cos(a), obj[1] + (pre - 0.3) * math.sin(a))):
                continue
            d = dist(w["petoi"], cand)
            if d < bd:
                best, bd = cand, d
        return best

    # ---------------------------------------------------------------- self test of the robot's motion
    def free_ahead(self, w):
        """The self-test walks blindly: about 1.7 cells ahead, plus the claw reach. Return a message if something known is in the way."""
        cfg = self.cfg
        x, y, th = w["petoi"]
        ux, uy = math.cos(math.radians(th)), math.sin(math.radians(th))
        reach_ahead = 2 * cfg.selftest_s * max(cfg.walk_cells_per_s, 1.5) * 1.1 + cfg.reach + 0.3
        things = [("the Pocketbot", w["pocket"], cfg.pocketbot_radius), ("the target", w["target"], cfg.target_radius),
                  ("the cylinder", w["movable"], cfg.movable_radius)]
        for name, pos, r in things:
            if pos is None:
                continue
            dx, dy = pos[0] - x, pos[1] - y
            t, lat = dx * ux + dy * uy, abs(-dx * uy + dy * ux)
            if -0.5 < t < reach_ahead and lat < r + 0.35:
                return (f"{name} is in the way of the self-test: it walks about {reach_ahead - cfg.reach:.1f} cells straight ahead "
                        f"(claw reaching {cfg.reach:.1f} more). Turn the robot or move it so that the space in front of it is free.")
        return ""

    def claw_point(self, w, key="movable"):
        """Where the grip point (or put-down point) is on the table, from the robot's pose."""
        cfg = self.cfg
        p = w["petoi"]
        th = math.radians(p[2])
        reach = cfg.reach if (key == "movable" or cfg.put_reach is None) else cfg.put_reach
        off = cfg.claw_offset if (key == "movable" or cfg.put_offset is None) else cfg.put_offset
        return (p[0] + reach * math.cos(th) - off * math.sin(th), p[1] + reach * math.sin(th) + off * math.cos(th))

    def ready_arm(self):
        """Before walking up to a cylinder: release the arm from manual m1 / m2 control and fold it to the standing posture
        (petoi_io.CMD_ARM_READY). Without this, the arm keeps the angles of the last put-down. The open jaws then reach about
        0.3 cell farther and touch the cylinder before kpickF starts."""
        fn = getattr(self.r, "arm_ready", None)
        if fn is None:
            return
        self.log("arm ready: releasing the manual arm angles (i) and folding the claw to the standing posture (kbalance)")
        fn()
        self.v.wait(0.3)

    def wait_skill(self, t_sent, minimum, name):
        """An arm skill (kpickF / kputF) takes several seconds; any other command sent before it ends INTERRUPTS it."""
        elapsed = time.time() - t_sent
        self.log(f"{name}: petoi_io waited {elapsed:.1f} s; the program waits until {minimum:.0f} s so that the skill is finished")
        if elapsed < minimum:
            self.v.wait(minimum - elapsed)

    def hold_point(self, w):
        """Where the CARRIED cylinder is on the table (it hangs closer to the body than the grip distance: the video shows ~1.5 cells)."""
        cfg = self.cfg
        p = w["petoi"]
        th = math.radians(p[2])
        return (p[0] + cfg.hold_reach * math.cos(th) - cfg.hold_offset * math.sin(th),
                p[1] + cfg.hold_reach * math.sin(th) + cfg.hold_offset * math.cos(th))

    def room_behind(self):
        """How far (cells, at most 2) the Petoi can back up before its marker gets too close to the edge of the camera picture."""
        w = self.observe()
        if w["petoi"] is None or not hasattr(self.v, "view_box"):
            return 2.0
        x0, y0, x1, y1 = self.v.view_box(0.5)
        p, a = w["petoi"], math.radians(w["petoi"][2])
        for k in range(1, 21):
            x, y = p[0] - 0.1 * k * math.cos(a), p[1] - 0.1 * k * math.sin(a)
            if not (x0 <= x <= x1 and y0 <= y <= y1):
                return 0.1 * (k - 1)
        return 2.0

    def check_grip(self):
        """After kpickF: step back (2 to 3 short steps) and see where the cylinder is. A HELD cylinder moves with the claw and stays
        within a few tenths of a cell of it; a missed one lies on the table and falls farther and farther behind the claw."""
        self.track_movable = True
        self._came_along = False
        d = None
        for step in range(3):
            room = self.room_behind()
            if room < 0.95 and step >= 1:
                break                                                    # another step back would leave the camera picture
            self.burst("back", 0.8 if room >= 0.95 else 0.4)
            w = self.observe()
            for _ in range(3):                                           # backed out of the picture: come back, do not guess
                if w["petoi"] is not None:
                    break
                self.burst("fwd", 0.6)
                w = self.observe()
            if w.get("movable_obs") is not None and w["petoi"] is not None:
                d = dist(w["movable_obs"], self.hold_point(w))
                if d >= 0.9:
                    break                                                # clearly left behind
                if step >= 1:
                    break                                                # two steps back: the distance is meaningful now
        if d is None:
            return True, "the cylinder stayed hidden behind the claw while backing up (taken as held)"
        start = getattr(self, "_sel_before", None)
        self._came_along = start is not None and dist(w["movable_obs"], start) > 0.35 and d < 0.75      # it is not where it stood, it is at the claw
        if d < 0.45 or self._came_along:
            return True, f"the cylinder is {d:.2f} cells from the claw after backing up: held"
        return False, f"the cylinder is NOT in the claw: it is {d:.2f} cells behind the claw (it lies at ({w['movable_obs'][0]:.2f},{w['movable_obs'][1]:.2f}))"

    def _measure_turn(self, kind, w_prev):
        """Send the turn command in separate bursts of different length and fit  heading change = rate * (time - lag)
        from the bursts that clearly turned. Returns (dict(sign, rate, lag, arc90, signed) or None, message, last observation)."""
        cfg = self.cfg
        T = cfg.selftest_s
        meas, shifts, w = [], [], w_prev                              # (burst seconds, heading change deg), centre shift per burst

        def clear(sign=None):
            pts = [(t, d) for t, d in meas if abs(d) >= 8]
            if sign is None and pts:
                sign = 1 if max(pts, key=lambda m: abs(m[1]))[1] > 0 else -1
            return [(t, d) for t, d in pts if sign is None or d * sign > 0]

        for secs in (T, T / 2, 2 * T, 3 * T):
            if len(clear()) >= 2:                                      # two clear points are enough for the fit
                break
            if secs == 3 * T and not clear():                          # nothing turned even after 2T: give up
                break
            hb, pb = w["petoi"][2], np.array(w["petoi"][:2])
            self.burst(kind, secs)
            w = self.observe()
            if w["petoi"] is None:
                return None, f"Petoi marker lost during the turn-{kind} test", w
            dh = wrap(w["petoi"][2] - hb)
            shift = float(np.linalg.norm(np.array(w["petoi"][:2]) - pb))
            meas.append((secs, dh))
            shifts.append(shift)
            self.log(f"turn_{kind} burst of {secs:.1f} s: heading changed by {dh:+.1f} deg, robot centre moved {shift:.2f} cells", w)
        pts = clear()
        if not pts:
            cmd = "CMD_TURN_LEFT" if kind == "left" else "CMD_TURN_RIGHT"
            return None, (f"the 'turn {kind}' command did not turn the robot (bursts: "
                          + ", ".join(f"{t:.1f} s -> {d:+.1f} deg" for t, d in meas) + f"; last burst moved the centre {shifts[-1]:.2f} cells). "
                          f"Probably {cmd} in petoi_io.py is not understood or is a sideways step: try  python try_command.py --port COMx --scan-turns"), w
        pts.sort()
        t_a, d_a = pts[-1]                                            # the longest burst that clearly turned
        shift_a = shifts[meas.index((t_a, d_a))]
        sign = 1 if d_a > 0 else -1
        rate, lag = abs(d_a) / t_a, 0.0
        if len(pts) >= 2:
            (t_b, d_b) = pts[-2]
            r2 = (abs(d_a) - abs(d_b)) / (t_a - t_b)                  # turning speed once it has started
            if r2 > 2.0:
                rate, lag = r2, max(0.0, min(t_a - abs(d_a) / r2, 1.5))
        arc90 = shift_a / max(abs(d_a), 1e-6) * 90.0                  # how far the centre moves while turning 90 deg (cells)
        # measured response curve: degrees turned (in the turning direction) against burst length; never decreasing
        curve, best = [(0.0, 0.0)], 0.0
        for t, d in sorted(meas):
            best = max(best, max(0.0, sign * d))
            curve.append((t, best))
        t_ref = min(cfg.burst_max, curve[-1][0])                      # judge the command by what a mission burst really gives
        d_ref = curve[-1][1]
        for (t0, d0), (t1, d1) in zip(curve, curve[1:]):
            if t0 <= t_ref <= t1 and t1 > t0:
                d_ref = d0 + (t_ref - t0) / (t1 - t0) * (d1 - d0)
        eff = d_ref / max(t_ref, 1e-6)                                # effective deg/s of a burst of the mission's longest length
        return dict(sign=sign, rate=eff, lag=lag, arc90=arc90, signed=d_a / t_a, curve=curve), "", w

    def selftest(self):
        cfg = self.cfg
        self.phase("SELFTEST")
        w0 = self.observe()
        if w0["petoi"] is None:
            return False, "Petoi marker not visible"
        blocked = self.free_ahead(w0) if cfg.check_space else ""
        if blocked:
            return False, blocked + "  (or run with --skip-space-check at your own risk)"
        # --- forward test: bursts of walking. The FIRST burst after connecting is often a start-up glitch (the robot stands up,
        #     steps back or rotates), so two agreeing bursts are needed; a third one is walked only if the first two disagree.
        def kind(diff):
            return "toward" if abs(diff) <= 60 else "away" if abs(diff) >= 120 else "sideways"
        bursts, w1 = [], w0                                         # (diff in deg, cells moved)
        for k in (1, 2, 3):
            if k == 3:
                blocked3 = self.free_ahead(w1) if cfg.check_space else ""
                if blocked3:
                    return False, "the first two forward bursts disagree and there is no room for a third: " + blocked3
            pa, ha = np.array(w1["petoi"][:2]), w1["petoi"][2]
            self.burst("fwd", cfg.selftest_s)
            w1 = self.observe()
            if w1["petoi"] is None:
                return False, "Petoi marker lost during self test"
            d = np.array(w1["petoi"][:2]) - pa
            moved = float(np.linalg.norm(d))
            if moved < 0.1:
                return False, "robot did not move forward - check the serial connection / commands"
            ang_d = math.degrees(math.atan2(d[1], d[0]))
            diff = wrap(ang_d - ha)
            bursts.append((diff, moved))
            self.log(f"forward burst {k}: arrow (claw side) pointed to {ha:.0f} deg; the robot moved {moved:.2f} cells toward "
                     f"{ang_d:.0f} deg => difference {diff:+.0f} deg", w1)
            kinds = [kind(x[0]) for x in bursts]
            if k == 2 and kinds[0] == kinds[1] and kinds[0] != "sideways":
                good = bursts
                break
            if k == 3:
                if kinds[1] == kinds[2] and kinds[1] != "sideways":
                    good = bursts[1:]
                    self.log("the first burst was a start-up glitch and is ignored (bursts 2 and 3 agree)")
                    break
                return False, ("the forward walk is not consistent: the three bursts went "
                               + ", ".join(f"{x[0]:+.0f}" for x in bursts) + " deg away from the arrow. Typical reasons: low battery, "
                               "legs not calibrated, or a marker that is not stuck straight on the robot (PETOI_FRONT_OFFSET_DEG in "
                               "track.py). Check the battery and run the robot's calibration, then try again.")
        if kind(good[0][0]) == "toward":
            self.log("forward command walks toward the claw side: OK")
        else:
            cfg.swap_forward = True
            self.log("forward command walks AWAY from the claw -> from now on 'backward' is used to approach (swapped)")
        cfg.walk_cells_per_s = float(np.mean([x[1] for x in good])) / cfg.selftest_s     # measured speed of one forward burst
        # --- turn tests (left AND right): a walking gait needs a moment to start turning, so try longer and longer
        #     SEPARATE bursts and fit   heading change = rate * (burst time - lag)
        L, msg, w2 = self._measure_turn("left", w1)
        if L is None:
            return False, msg
        R, msg, w3 = self._measure_turn("right", w2)
        if R is None:
            return False, msg
        if L["sign"] == R["sign"]:
            drift = (L["signed"] + R["signed"]) / 2.0                  # what both commands have in common
            turn = (L["signed"] - R["signed"]) / 2.0                   # what really differs between left and right
            return False, (f"the 'turn left' and the 'turn right' commands turn the robot the SAME way (left {L['signed']:+.0f} deg/s, "
                           f"right {R['signed']:+.0f} deg/s). The robot seems to drift about {drift:+.0f} deg/s whenever it walks, which is "
                           f"stronger than the real turning of these commands (about {abs(turn):.0f} deg/s). Check the battery, calibrate the "
                           f"legs, or use other turn commands: python try_command.py --port COMx --scan-turns")
        cfg.left_sign, cfg.turn_deg_per_s, cfg.turn_lag_s = L["sign"], L["rate"], L["lag"]
        cfg.right_sign, cfg.right_deg_per_s, cfg.right_lag_s = R["sign"], R["rate"], R["lag"]
        cfg.left_curve, cfg.right_curve = L["curve"], R["curve"]

        poor = []
        for name, X in (("left", L), ("right", R)):
            if X["rate"] < 12 or X["arc90"] > 2.5:
                poor.append(f"turn {name}: only {X['rate']:.0f} deg/s, a 90-degree turn takes about {90 / max(X['rate'], 0.1):.0f} s "
                            f"and moves the robot about {X['arc90']:.1f} cells")
            elif X["arc90"] > 1.0:
                self.log(f"note: turn {name} drifts about {X['arc90']:.1f} cells per 90-degree turn - acceptable, but keep clear of walls and the Pocketbot")
        self.turn_warning = ""
        if poor:
            self.turn_warning = ("WARNING: poor turn command: " + "; ".join(poor) + f" (your grid is only {cfg.cols} x {cfg.rows} cells). "
                                 "It walks in a wide curve instead of turning on the spot. Find a better one:  "
                                 "python try_command.py --port COMx --scan-turns")
            self.log(self.turn_warning)

        self.log(f"walk {cfg.walk_cells_per_s:.2f} cells/s; turn_left: {cfg.left_sign:+d} x {cfg.turn_deg_per_s:.0f} deg/s (lag {cfg.turn_lag_s:.1f} s); "
                 f"turn_right: {cfg.right_sign:+d} x {cfg.right_deg_per_s:.0f} deg/s (lag {cfg.right_lag_s:.1f} s)  [effective values of a "
                 f"{min(cfg.burst_max, 1.2):.1f} s burst]")
        self.log("measured turn response (burst s -> degrees):  left " + ", ".join(f"{t:.1f}s->{d:.0f}" for t, d in L["curve"][1:])
                 + "   right " + ", ".join(f"{t:.1f}s->{d:.0f}" for t, d in R["curve"][1:]))
        if self.outdir:
            data = dict(walk_cells_per_s=cfg.walk_cells_per_s, turn_deg_per_s=cfg.turn_deg_per_s,
                        left_sign=cfg.left_sign, swap_forward=cfg.swap_forward, turn_lag_s=cfg.turn_lag_s,
                        right_sign=cfg.right_sign, right_deg_per_s=cfg.right_deg_per_s, right_lag_s=cfg.right_lag_s,
                        left_curve=cfg.left_curve, right_curve=cfg.right_curve)
            json.dump(data, open(os.path.join(self.outdir, "motion.json"), "w"))
            json.dump(data, open("motion.json", "w"))                 # also keep the latest one next to the program
        return True, "ok"

    # ---------------------------------------------------------------- the whole task
    def run(self, do_selftest=True, plan_only=False, selftest_only=False):
        cfg = self.cfg
        try:
            self.phase("DETECT")
            w = None
            for _ in range(30):
                w = self.observe()
                if w["petoi"] and (selftest_only or (w["movable"] and w["target"])):
                    break
                self.v.wait(0.3)
            if not (w and w["petoi"] and (selftest_only or (w["movable"] and w["target"]))):
                have_p, have_m, have_t = bool(w and w["petoi"]), bool(w and w["movable"]), bool(w and w["target"])
                seen = [a["id"] for a in (getattr(self.v, "state", None) or {}).get("other_aruco", [])]
                tips = []
                if not have_p:
                    tips.append("The Petoi's marker (ArUco ID 150) is not found. Check: the robot stands INSIDE the camera picture "
                                "(python track.py, press o, to see the whole table); the marker lies flat on its back, is not covered "
                                "by the arm or a cable, and has no glare or shadow on it; the camera and the paper have not moved since "
                                "the calibration (delete calibration.json to calibrate again)."
                                + (f" Other ArUco markers that ARE seen: {seen}." if seen else " No ArUco marker is seen at all."))
                if not have_m:
                    tips.append("The cylinder (blue disc) is not found: is it on the table, inside the picture and not covered?")
                if not have_t:
                    tips.append("The target (black square frame) is not found: is it on the table, inside the picture and not covered?")
                self.v.snapshot("detect_failed")                                # the picture is saved in the runs folder
                return self.finish(False, f"missing in view: petoi={have_p} movable={have_m} target={have_t}.  " + "  ".join(tips)
                                   + "  (a picture of what the camera saw is saved as detect_failed.png in the runs folder)")
            fmt = lambda p_: "not in view" if p_ is None else f"({p_[0]:.2f},{p_[1]:.2f})"
            self.log(f"petoi=({w['petoi'][0]:.2f},{w['petoi'][1]:.2f}) head={w['petoi'][2]:.0f}  "
                     f"cylinder={fmt(w['movable'])}  target={fmt(w['target'])}", w)

            edge_msg = (f"the Petoi is at the edge of the camera picture (its marker is only {w['edge']:.1f} cells from the border, "
                        f"needs {cfg.edge_margin_cells:.1f}): part of the robot is out of view. Choose a bigger crop: "
                        f"python track.py, press r, drag a box around the grid AND about 2 cells of floor on every side"
                        if w.get("edge") is not None and w["edge"] < cfg.edge_margin_cells else "")
            if edge_msg:
                self.log("WARNING: " + edge_msg)
                if not plan_only:
                    return self.finish(False, edge_msg)

            if plan_only:
                st1 = self.standoff(w, w["movable"], self.obstacles(w, False), cfg.movable_radius)
                path = None
                if st1:
                    pl = Planner(self.bounds(w), cfg.res)
                    pl.build(self.obstacles(w, True), start=w["petoi"][:2])
                    path = pl.plan(w["petoi"][:2], st1)
                self.v.overlay(path=path, goal=st1, text="PLAN ONLY: route to the cylinder (robot not moving)")
                self.log("plan found" if path else "NO PLAN FOUND")
                self.v.snapshot("plan")
                self.v.hold(8)
                return self.finish(bool(path), "plan only")

            if not plan_only:                                         # the board restarted when the port was opened: stand up first
                self.log("standing up (kbalance) ...")
                self.stop()
                self.v.wait(3.0)
            if do_selftest:
                ok, why = self.selftest()
                if not ok:
                    return self.finish(False, "selftest: " + why)
                if self.turn_warning and not cfg.allow_slow_turn and not selftest_only:
                    return self.finish(False, self.turn_warning + "  (or run with --allow-slow-turn)")
                if selftest_only:
                    return self.finish(not self.turn_warning, ("" if not self.turn_warning else self.turn_warning + "  ") + f"selftest only: walks {cfg.walk_cells_per_s:.2f} cells/s, "
                                             f"turns {cfg.turn_deg_per_s:.0f} deg/s (left changes heading by {cfg.left_sign:+d}), "
                                             f"{'forward/backward SWAPPED' if cfg.swap_forward else 'forward = claw side'}")

            # ---- 1. approach the cylinder
            self.phase("APPROACH")
            self.track_movable = True
            self.ready_arm()                                            # a folded claw while walking up: it must not touch the cylinder
            w = self.observe()
            goal = self.standoff(w, w["movable"], self.obstacles(w, False), cfg.movable_radius)
            if goal is None:
                return self.finish(False, "no free standing point next to the cylinder")
            if dist(w["petoi"], goal) > 1.0:
                ok, why = self.navigate(goal, cfg.approach_tol, include_movable=True, label="cylinder standoff")
                if not ok:
                    return self.finish(False, why)
            else:
                self.log("the standing point is already close: no walk to it, straight to the final approach")

            # ---- 2. grip (with a check that the cylinder really came along, and a retry)
            self.phase("GRIP")
            original = tuple(self.observe()["movable"])
            held = False
            for attempt in range(1, cfg.grip_attempts + 1):
                self.track_movable = True
                if attempt > 1:
                    self.ready_arm()
                self.r.grip_open(); self.v.wait(1.0)
                ok, why = self.approach_object("cylinder", "movable")
                self.log(why)
                if not ok:
                    return self.finish(False, why)
                t_sent = time.time()
                self.r.grip_close()
                self.wait_skill(t_sent, self.cfg.grip_skill_s, "kpickF")
                self.r.arm_up(); self.v.wait(1.0)
                held, note = self.check_grip()
                self.log(f"grip attempt {attempt}/{cfg.grip_attempts}: {note}")
                if held:
                    break
                t_sent = time.time()
                self.r.arm_down()                                   # open again and try once more
                self.wait_skill(t_sent, self.cfg.put_skill_s, "kputF")
            if not held:
                return self.finish(False, f"could not grip the cylinder in {cfg.grip_attempts} attempts")
            self.track_movable = False                      # the carried cylinder is hidden / moves with us
            self.carrying = True

            # ---- 3. carry
            self.phase("CARRY")
            w = self.observe()
            goal = self.standoff(w, w["target"], self.obstacles(w, False, include_target=False), cfg.target_radius)
            if goal is None:
                return self.finish(False, "no free standing point next to the target")
            if dist(w["petoi"], goal) > 1.0:
                ok, why = self.navigate(goal, cfg.approach_tol, include_movable=False, label="target standoff")
                if not ok:
                    return self.finish(False, why)
            else:
                self.log("the standing point is already close: no walk to it, straight to the final approach")

            # ---- 4. place
            self.phase("PLACE")
            w = self.observe()
            if w.get("movable_obs") is not None and w["petoi"] is not None:
                d_claw = dist(w["movable_obs"], self.hold_point(w))
                if d_claw > 1.2:
                    return self.finish(False, f"the cylinder is not in the claw: it lies at ({w['movable_obs'][0]:.2f},{w['movable_obs'][1]:.2f}), "
                                              f"{d_claw:.1f} cells from the claw. Stopping instead of putting down nothing.")
            ok, why = self.approach_object("target", "target")
            self.log(why)
            if not ok:
                return self.finish(False, why)
            self.carrying = False
            t_sent = time.time()
            self.r.arm_down()
            self.wait_skill(t_sent, self.cfg.put_skill_s, "kputF")
            self.r.grip_open(); self.v.wait(1.2)

            # ---- 5. retreat
            self.phase("RETREAT")
            for _ in range(2):
                self.burst("back", 1.0)
            self.track_movable = True
            self.latch.pop("movable", None)

            # ---- 6. verify
            self.phase("VERIFY")
            self.v.wait(0.8)
            w = None
            for _ in range(10):
                w = self.observe()
                if w["movable_seen"]:
                    break
                self.v.wait(0.3)
            if not w["movable_seen"]:
                return self.finish(False, "cylinder not visible after placing - cannot confirm")
            tgt = self.target0 if self.target0 is not None else self.latch["target"]
            err = dist(w["movable"], tgt)
            self.log(f"cylinder is {err:.2f} cells from the target centre (limit {cfg.verify_tol})")
            if self.target_start is not None and dist(self.target_start, tgt) > 0.3:
                self.log(f"NOTE: the target itself was moved by {dist(self.target_start, tgt):.2f} cells during the run (pushed by the robot's claw?)")
            if err <= cfg.verify_tol:
                return self.finish(True, f"cylinder on target (error {err:.2f} cells)")
            return self.finish(False, f"cylinder {err:.2f} cells away from the target (limit {cfg.verify_tol})")
        except Abort:
            self.stop()
            return self.finish(False, "aborted by user")
        except Exception as e:                      # never leave the robot walking
            self.stop()
            self.log(f"ERROR {type(e).__name__}: {e}")
            raise

    def finish(self, ok, why):
        self.stop()
        self.phase_name = "DONE" if ok else "FAILED"
        msg = ("TASK SUCCEEDED: " if ok else "TASK FAILED: ") + why
        self.log(msg)
        self.v.overlay(text=msg, banner=ok)
        self.v.snapshot("final")
        self.save_log()
        self.result = (ok, why)
        return ok, why


# ====================================================================== real camera + robot
def connect_robot(vision, port, dry_run=False):
    """Open the robot's COM port in the background while the camera window keeps running. Opening a Bluetooth port can take 5-10 s,
    and a window that is not served for 5 s is shown by Windows as 'Not Responding'."""
    import threading
    from petoi_io import PetoiSerial
    box = {}

    def work():
        try:
            box["robot"] = PetoiSerial(port=port, dry_run=dry_run)
        except BaseException as e:                       # SystemExit (clear messages of petoi_io) must reach the main thread too
            box["err"] = e
    th = threading.Thread(target=work, daemon=True)
    th.start()
    t0 = time.time()
    while th.is_alive():
        vision._splash(f"Connecting to the robot on {port or 'the COM port'} ... {time.time() - t0:.0f} s  (Bluetooth can take 10 s)")
        time.sleep(0.05)
    if "err" in box:
        raise box["err"]
    robot = box["robot"]
    plain_send = robot.send

    def send(cmd):
        """Same as PetoiSerial.send, but while a skill runs ('command', seconds) the camera window keeps being served (and recorded)."""
        if isinstance(cmd, tuple) and len(cmd) == 2 and isinstance(cmd[0], str):
            plain_send(cmd[0])
            vision.wait(float(cmd[1]))
        elif isinstance(cmd, list):
            for c in cmd:
                send(c)
                vision.wait(0.15)
        else:
            plain_send(cmd)
    robot.send = send                                      # the 6 s skills (kpickF / kputF) no longer freeze the window
    return robot


class CameraVision:
    """Uses track.py: camera -> markers -> positions in cm. Implements the interface the Mission needs."""

    def __init__(self, camera_index=None, record_to=None, snap_dir=None, auto_crop=False):
        import cv2
        import track as T
        self.cv2, self.T = cv2, T
        idx = T.CAMERA_INDEX if camera_index is None else camera_index
        cv2.namedWindow("pickplace", cv2.WINDOW_AUTOSIZE)
        try:
            self._splash(f"Opening camera {idx} ...")
        except cv2.error:
            raise SystemExit("This OpenCV cannot open windows (probably opencv-python-headless is installed).\n"
                             "  Fix:  pip uninstall -y opencv-python opencv-contrib-python opencv-python-headless\n"
                             "        pip install opencv-contrib-python==4.10.0.84")
        print("opening the camera ... (the window 'pickplace' shows what the program is doing; if you do not see it, look in the taskbar)")
        self.cap = cv2.VideoCapture(idx, cv2.CAP_DSHOW)
        self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, T.REQUEST_W)
        self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, T.REQUEST_H)
        frame, t0 = None, time.time()
        while time.time() - t0 < 2.0:                 # warm-up: the first frames are dark / blurry while the camera adjusts
            ok, f = self.cap.read()
            if ok:
                frame = f
                self._splash("Camera warming up ...", f)
        if frame is None:
            raise SystemExit(f"Cannot read camera {idx}. Is it plugged in, and is another program (track.py ...) using it? "
                             f"Try  --camera 0  or  --camera 2.")
        self.camera_index = idx
        print(f"camera {idx}: {frame.shape[1]} x {frame.shape[0]} px")
        first_start = not os.path.exists(T.ROI_FILE)
        # no saved crop yet: look at the WHOLE picture, find the grid, and cut the picture to the grid + a margin automatically
        self.roi = json.load(open(T.ROI_FILE)) if not first_start else [0, 0, frame.shape[1], frame.shape[0]]
        auto_crop = auto_crop or first_start
        self.zoom = T.auto_zoom(T.Calibration.load()) if T.Calibration.load().ok else 1.0
        self.tracker = T.WorkspaceTracker()
        self.tracker.frame_size = (frame.shape[1], frame.shape[0])          # the lens is above the centre of the ORIGINAL picture (parallax correction)
        if self.tracker.calib.ok and not getattr(self, "skip_calib_check", False):
            # does the SAVED calibration still fit the picture? (the camera or the paper is easily moved)
            err = self._calib_error()
            if err is not None and err > 0.25:
                if getattr(self, "recalibrate", False):
                    print(f"the saved calibration is {err:.2f} cell off (--recalib): throwing it away and calibrating again")
                    self.tracker.calib = T.Calibration()                # forget it and fall into the automatic search below
                else:
                    print(f"WARNING: the saved calibration looks {err:.2f} cell off (the camera or the paper may have moved). "
                          f"It is KEPT as it is. To calibrate again: delete calibration.json, or start with --recalib, "
                          f"or press c in track.py.")
            elif err is not None:
                print(f"saved calibration checked: the grid sits where it says (off by {err:.2f} cell)")
        if not self.tracker.calib.ok:
            print("No calibration yet -> finding the grid automatically (keep the camera and the paper still)...")
            look = {"n": 0}

            def view_with_status():
                look["n"] += 1
                v = self._view()
                self._splash(f"Looking for the grid ... {look['n']}  (keep the camera and the paper still)", v)
                return v
            cal = T.auto_calibrate(view_with_status, self.roi, self.zoom, tries=60, cell_cm=T.CELL_CM)
            if cal is None and self.roi != [0, 0, frame.shape[1], frame.shape[0]]:
                print(f"the saved crop {self.roi} does not show the whole grid -> trying the WHOLE camera picture")
                self.roi = [0, 0, frame.shape[1], frame.shape[0]]
                self.zoom = 1.0
                auto_crop = True                                   # and cut the picture to the grid again afterwards
                look["n"] = 0
                cal = T.auto_calibrate(view_with_status, self.roi, self.zoom, tries=60, cell_cm=T.CELL_CM)
            if cal is None:
                cal = self._click_calibration(idx)
            if cal is None:
                whole = self._view()
                cv2.imwrite("grid_not_found.png", whole)
                import track as _T
                d = _T.LAST_FIND
                raise SystemExit(
                    f"Could not find the grid, and no corners were clicked.\n"
                    f"  - what the finder saw in the last try: {d.get('marks', 0)} black marks, corner marks found "
                    f"{d.get('corners', {})} (it needs at least one of each of the 4 kinds), {d.get('crosses', 0)} crosses.\n"
                    f"  - OPEN  grid_not_found.png  (in this folder): it is what camera {idx} shows.\n"
                    f"  - Wrong camera? Run again with  --camera 0  or  --camera 2.\n"
                    f"  - Is the WHOLE grid in the picture, lit, not covered, and is one cell at least ~80 px wide?")
            self.tracker.calib = cal
        self.zoom = T.auto_zoom(self.tracker.calib)              # one grid cell = about TARGET_CELL_PX px in the working picture
        if auto_crop:
            self.roi = T.auto_roi(self.tracker.calib, frame.shape)
            json.dump(self.roi, open(T.ROI_FILE, "w"))
            print(f"crop set automatically: the grid + {T.ROI_MARGIN_CELLS} cells of floor around it {self.roi}")
        print(f"working zoom x{self.zoom:.2f}, picture {int(self.roi[2] * self.zoom)} x {int(self.roi[3] * self.zoom)} px")
        self.cell_cm = self.tracker.calib.cell_cm
        self.state, self._over, self._abort, self.snap_dir = None, {}, False, snap_dir
        self._cancel, self._fit, self.draw_hook, self._keys = False, 1.0, None, []
        self.object_labels = True                    # False: no coordinates next to the cylinders (manual.py shows numbers instead)
        self.writer = None
        self.record_to = record_to
        cv2.namedWindow("pickplace", cv2.WINDOW_AUTOSIZE)

    def _splash(self, text, img=None):
        """Show a status message in the window (so the window is open from the first second, also while the grid is searched)."""
        cv2 = self.cv2
        if img is None:
            img = np.zeros((300, 1000, 3), np.uint8)
        else:
            fit = min(1.0, 1500 / img.shape[1], 820 / img.shape[0])        # same size as the normal picture, so the window does not jump
            self._fit = fit            # the mouse handler divides by this: without it the clicks land somewhere else
            img = cv2.resize(img, None, fx=fit, fy=fit, interpolation=cv2.INTER_AREA) if fit < 1.0 else img.copy()
        lines, scale = [], 0.9
        for part in str(text).split("   "):                                 # wrap: three spaces mark a sensible break
            if lines and len(lines[-1]) + len(part) < int(img.shape[1] / (19 * scale)):
                lines[-1] += "   " + part
            else:
                lines.append(part)
        for i, line in enumerate(lines[:3]):
            y = 42 + i * 34
            cv2.putText(img, line, (20, y), cv2.FONT_HERSHEY_SIMPLEX, scale, (0, 0, 0), 5)
            cv2.putText(img, line, (20, y), cv2.FONT_HERSHEY_SIMPLEX, scale, (0, 255, 255), 2)
        cv2.imshow("pickplace", img)
        cv2.waitKey(1)

    def _view(self):
        ok, frame = self.cap.read()
        if not ok:
            raise SystemExit("camera stopped")
        x, y, w, h = self.roi
        return self.cv2.resize(frame[y:y + h, x:x + w], None, fx=self.zoom, fy=self.zoom, interpolation=self.cv2.INTER_CUBIC)

    def _to_orig(self, pts):
        x, y = self.roi[:2]
        return np.asarray(pts, np.float64) / self.zoom + np.array([x, y])

    def cm_to_view(self, pts_cm):
        cv2 = self.cv2
        Hinv = np.linalg.inv(self.tracker.calib.H)
        o = cv2.perspectiveTransform(np.array(pts_cm, np.float32).reshape(-1, 1, 2), Hinv).reshape(-1, 2)
        return ((o - np.array(self.roi[:2])) * self.zoom).astype(int)

    def _update_safely(self, view):
        """tracker.update, but turn an OpenCV 'out of memory' error into a clear message (after one retry)."""
        try:
            return self.tracker.update(view, self._to_orig)
        except self.cv2.error as e:
            if "memory" not in str(e).lower():
                raise
            import gc
            gc.collect()
            try:
                return self.tracker.update(view, self._to_orig)
            except self.cv2.error:
                raise SystemExit(
                    "OpenCV ran out of memory (it could not even allocate a few MB).\n"
                    "  - Look at python.exe in Task Manager (Details tab): does its memory keep GROWING while the program waits?\n"
                    "    If yes, this is a memory leak of your OpenCV build (version " + self.cv2.__version__ + ").\n"
                    "    Fix:  pip uninstall -y opencv-python opencv-contrib-python opencv-python-headless\n"
                    "          pip install opencv-contrib-python==4.10.0.84\n"
                    "  - If it is NOT growing, the computer is simply out of free memory: close other programs (browser, VS Code ...).\n"
                    "  - You can also try:  python pickplace.py --no-video ...")

    def observe(self, n=4):
        for _ in range(2):
            self._view()                                   # drop stale buffered frames
        sts = []
        for _ in range(n):
            view = self._view()
            st = self._update_safely(view)
            sts.append(st)
            self._show(view, st)
        self.state = self._merge(sts)
        return self.state

    def _merge(self, sts):
        """Average several frames: Petoi pose (circular mean for the heading) and the first object / disc."""
        last = sts[-1]
        out = dict(petoi=None, objects=[], discs=[], blobs=[], other_aruco=last["other_aruco"],
                   view_size=last.get("view_size"), cell_px=last.get("cell_px"))
        ps = [s["petoi"] for s in sts if s["petoi"] is not None]
        if ps:
            xy = np.mean([p["xy"] for p in ps], axis=0)
            sn = np.mean([math.sin(math.radians(p["heading_deg"])) for p in ps])
            cs = np.mean([math.cos(math.radians(p["heading_deg"])) for p in ps])
            out["petoi"] = dict(xy=xy, heading_deg=math.degrees(math.atan2(sn, cs)) % 360, view_xy=ps[-1].get("view_xy"))
        numbered = {}                                             # Pocketbots with a number: seen in any frame, the newest pose counts
        for s_ in sts:
            for b in s_.get("pocketbots", []):
                numbered[b["id"]] = b
        out["pocketbots"] = list(numbered.values())
        for key in ("objects", "discs", "blobs"):                 # every item seen in ANY of the frames (a one-frame dropout loses nothing)
            clusters = []                                          # [[items of one object over the frames]]
            for s_ in sts:
                for it in s_[key]:
                    for cl in clusters:
                        if np.linalg.norm(np.array(it["xy"]) - np.array(cl[-1]["xy"])) < 0.15 * self.cell_cm:
                            cl.append(it)
                            break
                    else:
                        clusters.append([it])
            items = []
            need = 2 if len(sts) >= 3 else 1                       # a single-frame blip is not an object
            for cl in clusters:
                if len(cl) < need:
                    continue
                item = dict(cl[-1])
                item["xy"] = np.mean([x["xy"] for x in cl], axis=0)
                items.append(item)
            out[key] = items
        return out

    def wait(self, secs):
        t_end = time.time() + secs
        while time.time() < t_end:
            self._show(self._view(), None)

    def hold(self, secs):
        self.wait(secs)

    def overlay(self, path=None, goal=None, text=None, banner=None):
        self._over = dict(path=path, goal=goal, text=text, banner=banner)

    def _show(self, view, st):
        cv2, T = self.cv2, self.T
        if st is not None:
            self._last_state = st
            T.draw(view, st, self.tracker.calib.unit, labels=self.object_labels)
        c = self.cell_cm
        o = self._over
        if o.get("path"):
            pts = self.cm_to_view([(p[0] * c, p[1] * c) for p in o["path"]])
            cv2.polylines(view, [pts.reshape(-1, 1, 2)], False, (0, 165, 255), 3)
        if o.get("goal") is not None:
            g = self.cm_to_view([(o["goal"][0] * c, o["goal"][1] * c)])[0]
            cv2.drawMarker(view, tuple(int(v) for v in g), (0, 165, 255), cv2.MARKER_CROSS, 30, 3)
        if o.get("text"):
            col = (0, 255, 0) if o.get("banner") is True else (0, 0, 255) if o.get("banner") is False else (0, 255, 255)
            cv2.putText(view, o["text"], (10, 28), cv2.FONT_HERSHEY_SIMPLEX, 0.7, col, 2)
        if self.draw_hook is not None:
            self.draw_hook(view)                                # extra drawing of an interactive program (cylinders, goal ...)
        fit = min(1.0, 1500 / view.shape[1], 820 / view.shape[0])
        self._fit = fit
        shown = cv2.resize(view, None, fx=fit, fy=fit, interpolation=cv2.INTER_AREA) if fit < 1.0 else view
        cv2.imshow("pickplace", shown)
        if self.record_to:
            if self.writer is None:
                self.writer = cv2.VideoWriter(self.record_to, cv2.VideoWriter_fourcc(*"mp4v"), 15.0,
                                              (shown.shape[1], shown.shape[0]))
            now_w = time.time()
            if now_w - getattr(self, "_last_write", 0.0) >= 1.0 / 15.0 - 0.004:        # 15 frames per REAL second: the video time = the log time
                self.writer.write(shown)
                self._last_write = now_w
        self._last_shown = shown
        self._frames_shown = getattr(self, "_frames_shown", 0) + 1
        if self._frames_shown % 150 == 0:
            try:
                import psutil
                mb = psutil.Process().memory_info().rss / 1e6
                if mb > 1500:
                    raise SystemExit(f"python.exe is using {mb:.0f} MB and still growing: a memory leak (OpenCV {cv2.__version__}). "
                                     f"Install OpenCV 4.10:  pip uninstall -y opencv-python opencv-contrib-python opencv-python-headless  "
                                     f"then  pip install opencv-contrib-python==4.10.0.84")
            except ImportError:
                pass
        k = cv2.waitKey(1) & 0xFF
        if k in (27, ord("q")):
            self._abort = True
        elif k == ord("x"):
            self._cancel = True                                 # x = stop the current task (the program keeps running)
        elif k != 255:
            self._keys.append(k)

    def aborted(self):
        return self._abort or self._cancel

    def reset_cancel(self):
        self._cancel = False

    def pop_key(self):
        return self._keys.pop(0) if self._keys else None

    def confirm_calibration(self, seconds=120):
        """Show the saved calibration ON the live picture so the operator can see whether it is right. It is only SHOWN here:
        a new calibration is made with track.py (press a for the automatic search, or c to click the 4 corners).
        Keys: a / ENTER / SPACE start, q quit."""
        import track as _T
        cv2 = self.cv2
        print(f"grid check: the red dots must sit on the black crossings ({_T.GRID_COLS + 1} across, {_T.GRID_ROWS + 1} down).  "
              f"a = start   q = quit (to calibrate again use track.py)")
        n_off, warned = 0, False
        t0 = time.time()
        while time.time() - t0 < seconds:
            view = self._view()
            side = self.grid_shift(view)                                   # (before the dots are drawn on the picture)
            n_off = n_off + 1 if side else 0
            if self.tracker.calib.ok:
                _T.draw_lattice(view, self.tracker.calib, self.roi, self.zoom)
            err = self._calib_error(frames=1)
            if n_off >= 5:                                                 # several pictures in a row: not just a hand in the way
                for i, line in enumerate((f"WRONG CALIBRATION: the {side} row of red dots is not on the grid (shifted by a whole cell?)",
                                          "press q, then run:  python track.py --camera 0   and press a (or c)")):
                    cv2.putText(view, line, (10, 90 + 34 * i), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 0, 255), 2)
                if not warned:
                    print(f"WARNING: the {side} row of the saved grid does not lie on the real grid: calibrate again with  python track.py --camera 0")
                    warned = True
            txt = (f"grid check: the dots must sit on the crossings ({_T.GRID_COLS + 1} across x {_T.GRID_ROWS + 1} down)"
                   + (f", off by {err:.2f} cell" if err is not None else "")
                   + "   a = start   q = quit (calibrate in track.py)")
            self._splash(txt, view)
            k = cv2.waitKey(30) & 0xFF
            if k in (ord("a"), 13, 10, 32):
                print("calibration accepted" + (f" (off by {err:.2f} cell)" if err is not None else ""))
                return True
            if k in (ord("q"), 27):
                raise SystemExit("stopped at the grid check - calibrate with  python track.py  (key a or c), then start again")
        return True

    def _calib_error(self, frames=4):
        """How far (in cells) are the grid's real black marks from where the saved calibration says the crossings are?
        None = could not tell (no marks found)."""
        import track as _T
        cv2 = self.cv2
        best = None
        for _ in range(frames):
            v = self._view()
            by_lines = self.line_error(v)
            if by_lines is not None:
                best = by_lines if best is None else min(best, by_lines)
                continue
            marks = [m["c"] for m in _T._grid_marks(v)]
            if len(marks) < 6:
                continue
            u = self.tracker.calib.cell_cm or 1.0
            lat = np.array([[i * u, j * u] for i in range(_T.GRID_COLS + 1) for j in range(_T.GRID_ROWS + 1)], np.float32)
            orig = cv2.perspectiveTransform(lat.reshape(-1, 1, 2), np.linalg.inv(self.tracker.calib.H)).reshape(-1, 2)
            px = (orig - np.array(self.roi[:2])) * self.zoom                       # the same picture the marks were found in
            inside = [p for p in px if 0 <= p[0] < v.shape[1] and 0 <= p[1] < v.shape[0]]
            if len(inside) < 6:
                continue
            M = np.array(marks)
            cell_px = (_T.orig_cell_px(self.tracker.calib) * self.zoom) or 1.0
            d = float(np.median([np.min(np.linalg.norm(M - p, axis=1)) for p in inside])) / cell_px
            best = d if best is None else min(best, d)
        return best

    def _click_calibration(self, idx, seconds=120):
        """The automatic search failed: let the operator click the 4 OUTER corners of the printed grid."""
        cv2 = self.cv2
        names = ["TOP-LEFT", "TOP-RIGHT", "BOTTOM-RIGHT", "BOTTOM-LEFT"]
        pts, done = [], {"quit": False}

        def on_mouse(event, x, y, flags, param):
            if event == cv2.EVENT_LBUTTONDOWN and len(pts) < 4:
                fit = max(getattr(self, "_fit", 1.0), 1e-6)
                pts.append((x / fit, y / fit))
            elif event == cv2.EVENT_RBUTTONDOWN and pts:
                pts.pop()
        cv2.setMouseCallback("pickplace", on_mouse)
        print("the grid was not found automatically -> CLICK ITS 4 OUTER CORNERS in the window: "
              "top-left, top-right, bottom-right, bottom-left (right-click undoes, q skips)")
        t0 = time.time()
        while time.time() - t0 < seconds and len(pts) < 4 and not done["quit"]:
            view = self._view()
            for k, p in enumerate(pts):
                cv2.circle(view, (int(p[0]), int(p[1])), 7, (0, 255, 255), 2)
                cv2.putText(view, str(k + 1), (int(p[0]) + 10, int(p[1])), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 255), 2)
            if len(pts) > 1:
                cv2.polylines(view, [np.array(pts, np.int32).reshape(-1, 1, 2)], False, (0, 255, 255), 2)
            self._splash(f"CLICK the {names[len(pts)]} outer corner of the grid ({len(pts)}/4)   right-click = undo, q = skip", view)
            k = cv2.waitKey(30) & 0xFF
            if k in (ord("q"), 27):
                done["quit"] = True
        cv2.setMouseCallback("pickplace", lambda *a: None)
        if len(pts) < 4:
            return None
        import track as _T
        order, cc, rr, err, _ = _T.fit_clicked_corners(self._view(), pts)      # any click order / 90 deg rotation is sorted out
        if (cc, rr) != (_T.GRID_COLS, _T.GRID_ROWS):
            print(f"your grid looks like {cc} x {rr} cells, not {_T.GRID_COLS} x {_T.GRID_ROWS}: set GRID_COLS, GRID_ROWS in track.py")
        print(f"the clicked rectangle fits {cc} x {rr} square cells (shape error {err:.2f})")
        order2, nmatch, d0, d1 = _T.refine_on_marks(self._view(), order, cc, rr)
        if d0 is not None and d1 is not None and d1 <= d0:
            print(f"your clicks were off by {d0:.2f} cell; corrected to {d1:.2f} using {nmatch} real marks of the grid")
            order = order2
        elif d0 is not None:
            print(f"WARNING: the lattice misses the grid's black marks by {d0:.2f} cell"
                  + (" and snapping would have shifted it by a whole cell, so your clicks were kept."
                     if nmatch < 0 else ". Click the OUTER CROSSINGS of the black grid, not the corners of the paper."))
        msg, _out = _T.check_coverage(self._view(), order, cc, rr)
        if msg:
            print("WARNING: " + msg)
        cal = _T.calibrate_from_clicks(order, self._to_orig, cell_cm=_T.CELL_CM, cols=cc, rows=rr)
        print(f"calibration from your 4 clicks: grid = {_T.GRID_COLS} x {_T.GRID_ROWS} cells, saved to calibration.json")
        cal.save()
        return cal

    def view_box(self, margin_cells=0.65):
        """(x0, y0, x1, y1) in grid cells: the part of the table where the Petoi's marker is safely inside the camera picture."""
        x, y, w, h = self.roi
        q = np.asarray(self.tracker.calib.to_cm([[x, y], [x + w, y], [x + w, y + h], [x, y + h]]), float) / self.cell_cm
        m, xs, ys = margin_cells, np.sort(q[:, 0]), np.sort(q[:, 1])                     # the inner box, whichever way round the grid is
        x0, y0, x1, y1 = float(xs[1]) + m, float(ys[1]) + m, float(xs[2]) - m, float(ys[2]) - m
        par = self.tracker.parallax
        if par.enabled and self.tracker.frame_size:                          # the marker is SEEN farther out than it is
            g = np.asarray(self.tracker.calib.to_cm([par.ground_px or [self.tracker.frame_size[0] / 2.0, self.tracker.frame_size[1] / 2.0]])[0], float) / self.cell_cm
            k = 1.0 - par.k_marker
            x0, x1, y0, y1 = (float(g[i] + (v - g[i]) * k) for i, v in ((0, x0), (0, x1), (1, y0), (1, y1)))
        return (x0, y0, x1, y1)

    def line_error(self, view):
        """How far (cells) the saved grid LINES are from the black lines in the picture, where they can be seen. Works with cylinders on the
        crossings (the old check compared the crossings only and gave a false alarm of 1.05 cell on 19 Dec). None = too little to see."""
        cv2, T, c = self.cv2, self._track(), self.tracker.calib
        gray = cv2.GaussianBlur(cv2.cvtColor(view, cv2.COLOR_BGR2GRAY), (5, 5), 0).astype(np.float32)
        u, n, m, found = c.cell_cm or 1.0, T.GRID_COLS, T.GRID_ROWS, []
        lines = [((i, 0), (i, m)) for i in range(n + 1)] + [((0, j), (n, j)) for j in range(m + 1)]
        offs = np.arange(-0.40, 0.41, 0.04)
        for a, b in lines:
            a, b = np.array(a, float), np.array(b, float)
            ln = np.linalg.norm(b - a)
            d, hits, tries = (b - a) / ln, [], 0
            for t in np.arange(0.2, ln, 0.1):
                if abs(t % 1.0 - 0.5) > 0.3:
                    continue
                pts = self.cm_to_view([(a + t * d + o * np.array([-d[1], d[0]])) * u for o in offs])
                pr = [gray[int(round(float(p[1]))), int(round(float(p[0])))] if 0 <= p[0] < gray.shape[1] - 1 and 0 <= p[1] < gray.shape[0] - 1 else np.nan for p in pts]
                if np.isnan(pr).any():
                    continue
                tries += 1
                k = int(np.argmin(pr))
                if min(max(pr[:k], default=0), max(pr[k + 1:], default=0)) > pr[k] + 45:
                    hits.append(abs(offs[k]))
            if tries:
                found += hits
        return float(np.median(found)) if len(found) >= 25 else None

    def grid_shift(self, view):
        """Is the saved grid shifted by about one whole cell? Then the crossings still 'fit' (the old check missed that on 19 Dec), but one
        outer row / column lies on no black lines at all. Returns the side that is off the grid ('top', ...) or None."""
        cv2, T = self.cv2, self._track()
        c = self.tracker.calib
        if not c.ok:
            return None
        gray = cv2.GaussianBlur(cv2.cvtColor(view, cv2.COLOR_BGR2GRAY), (5, 5), 0).astype(np.float32)
        u, n, m = c.cell_cm or 1.0, T.GRID_COLS, T.GRID_ROWS

        def line(a, b):
            """Share of the points along this grid line that are clearly darker than the paper on both sides of it."""
            a, b = np.array(a, float), np.array(b, float)
            side = np.array([-(b - a)[1], (b - a)[0]]) / np.linalg.norm(b - a)
            good = 0
            ts = [t for t in np.linspace(0.0, 1.0, 41) if abs(t * np.linalg.norm(b - a) % 1.0 - 0.5) < 0.35]
            for t in ts:
                prof = []
                for off in np.arange(-0.34, 0.35, 0.04):                      # across the line; small shifts are allowed
                    p = self.cm_to_view([(a + t * (b - a) + off * side) * u])[0]
                    x, y = int(round(float(p[0]))), int(round(float(p[1])))
                    prof.append(gray[y, x] if 0 <= x < gray.shape[1] and 0 <= y < gray.shape[0] else np.nan)
                if np.isnan(prof).any():
                    continue
                k = int(np.argmin(prof))
                left, right = max(prof[:k], default=0), max(prof[k + 1:], default=0)
                good += min(left, right) > prof[k] + 45
            return good / max(1, len(ts))
        sides = dict(top=((0, 0), (n, 0)), bottom=((0, m), (n, m)), left=((0, 0), (0, m)), right=((n, 0), (n, m)))
        score = {k: line(*v) for k, v in sides.items()}
        worst = min(score, key=score.get)
        return worst if score[worst] < 0.25 and sorted(score.values())[1] > 0.4 else None

    @staticmethod
    def _track():
        import track
        return track

    def in_view(self, xy_cells, margin_cells=0.6):
        """Is this table position inside the camera picture (with a margin)? The parking spot must be, or the marker is lost there."""
        try:
            v = self._view()
            p = self.cm_to_view([np.array(xy_cells, float) * self.cell_cm])[0]
        except Exception:
            return True
        cpx = None
        st = getattr(self, "_last_state", None)
        if st:
            cpx = st.get("cell_px")
        m = (margin_cells * cpx) if cpx else 60.0
        return m <= p[0] <= v.shape[1] - m and m <= p[1] <= v.shape[0] - m

    def set_mouse(self, callback):
        """callback(x_cells, y_cells, button) gets table coordinates (grid cells) of a mouse click on the picture."""
        cv2 = self.cv2

        def on_mouse(event, x, y, flags, param):
            if event in (cv2.EVENT_LBUTTONDOWN, cv2.EVENT_RBUTTONDOWN):
                view_pt = np.array([[x / self._fit, y / self._fit]])
                cells = self.tracker.calib.to_cm(self._to_orig(view_pt))[0] / self.cell_cm
                callback(float(cells[0]), float(cells[1]), "left" if event == cv2.EVENT_LBUTTONDOWN else "right")
        cv2.setMouseCallback("pickplace", on_mouse)

    def snapshot(self, name):
        if self.snap_dir and getattr(self, "_last_shown", None) is not None:
            self.cv2.imwrite(os.path.join(self.snap_dir, f"{name}.png"), self._last_shown)

    def close(self):
        if self.writer:
            self.writer.release()
        self.cap.release()
        self.cv2.destroyAllWindows()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", default=None, help="serial port, e.g. COM5 (default: first one found)")
    ap.add_argument("--dry-run", action="store_true", help="print robot commands instead of sending them")
    ap.add_argument("--plan-only", action="store_true", help="only show the planned route; the robot does not move")
    ap.add_argument("--no-selftest", action="store_true", help="never run the self-test (motion.json is loaded if it exists)")
    ap.add_argument("--selftest", action="store_true", help="run the self-test even if motion.json exists")
    ap.add_argument("--selftest-only", action="store_true", help="only walk forward ~1 step and turn once, then stop")
    ap.add_argument("--selftest-secs", type=float, default=None, help="length of the self-test bursts in seconds (default 1.2)")
    ap.add_argument("--skip-space-check", action="store_true", help="do not refuse the self-test when something is in front of the robot")
    ap.add_argument("--camera", type=int, default=None, help="camera number (default: CAMERA_INDEX in track.py)")
    ap.add_argument("--no-video", action="store_true", help="do not record the run.mp4 video")
    ap.add_argument("--auto-crop", action="store_true", help="use the whole grid + a wide margin of floor as the camera picture")
    ap.add_argument("--allow-slow-turn", action="store_true", help="run the mission even with a slow / curving turn command")
    ap.add_argument("--pocketbot-id", type=int, default=None, help="ArUco ID on the Pocketbot")
    ap.add_argument("--movable", default="disc", choices=["disc", "object"])
    ap.add_argument("--target", default="object", choices=["disc", "object"])
    args = ap.parse_args()

    outdir = os.path.join("runs", time.strftime("%Y%m%d_%H%M%S"))
    os.makedirs(outdir, exist_ok=True)
    cfg = Config(pocketbot_aruco_id=args.pocketbot_id, movable=args.movable, target=args.target,
                 allow_slow_turn=args.allow_slow_turn, check_space=not args.skip_space_check)
    if args.selftest_secs:
        cfg.selftest_s = args.selftest_secs
    if os.path.exists("geometry.json"):
        geo = json.load(open("geometry.json"))
        if (0.8 <= geo.get("reach", 1.6) <= 2.6 and abs(geo.get("claw_offset", 0.0)) <= 0.8
                and 0.5 <= geo.get("put_reach", 1.6) <= 2.8 and abs(geo.get("put_offset", 0.0)) <= 0.8):
            for k, v in geo.items():
                setattr(cfg, k, v)
            print(f"loaded the grip point from geometry.json: reach {cfg.reach:.2f} cells, sideways offset {cfg.claw_offset:+.2f} cells"
                  + (f"; put-down point {cfg.put_reach:.2f} ahead" if cfg.put_reach is not None else "; put-down point = grip point (not measured)"))
        else:
            print(f"WARNING: geometry.json looks wrong (grip point {geo.get('reach')} cells ahead, {geo.get('claw_offset')} sideways): a claw "
                  f"holds things about 1 to 2 cells in front of the marker. IGNORED. Delete it and run  python calibrate_geometry.py  again, "
                  f"clicking BETWEEN THE JAWS on the robot.")
    else:
        print(f"NOTE: no geometry.json: using the default grip point {cfg.reach:.2f} cells ahead. Run  python calibrate_geometry.py  to measure it.")

    import cv2 as _cv2
    print("OpenCV", _cv2.__version__)
    import track as _T
    print(f"looking for the Petoi marker: {_T.ARUCO_DICT} ID {_T.PETOI_ARUCO_ID}, claw direction = marker 'up' + {_T.PETOI_FRONT_OFFSET_DEG:.0f} deg"
          + (" (from marker.json)" if os.path.exists(_T.MARKER_FILE) else " (default; run identify_marker.py if you changed the marker)"))
    vision = CameraVision(camera_index=args.camera, record_to=None if args.no_video else os.path.join(outdir, "run.mp4"),
                          snap_dir=outdir, auto_crop=args.auto_crop)
    from petoi_io import PetoiSerial
    robot = connect_robot(vision, args.port, dry_run=(args.dry_run or args.plan_only))
    import cv2
    print("Press SPACE in the video window to start (q / Esc stops everything).")
    while True:
        vision.observe(1)
        k = cv2.waitKey(30) & 0xFF
        if k == 32:
            break
        if k in (27, ord("q")):
            return
    mission = Mission(vision, robot, cfg, outdir)
    do_selftest = True
    if args.no_selftest:
        do_selftest = False
        if os.path.exists("motion.json"):
            for k, v in json.load(open("motion.json")).items():
                setattr(cfg, k, v)
            print("using motion.json (--no-selftest)")
    elif not (args.selftest or args.selftest_only or args.plan_only):
        if os.path.exists("motion.json"):                       # the measurements of the last self-test are good enough
            for k, v in json.load(open("motion.json")).items():
                setattr(cfg, k, v)
            do_selftest = False
            print("using the walking / turning measurements of the last self-test (motion.json). "
                  "Add --selftest to measure again (after a new battery, a different floor or other commands).")
        else:
            print("no motion.json yet: running the self-test once.")
    try:
        ok, why = mission.run(do_selftest=do_selftest, plan_only=args.plan_only, selftest_only=args.selftest_only)
        print(("SUCCESS: " if ok else "FAILED: ") + why)
        vision.wait(4)
    finally:
        robot.close()
        vision.close()
        print("evidence saved in", outdir)


if __name__ == "__main__":
    main()