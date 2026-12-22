"""
routeplan.py - route planning with the Petoi's REAL SHAPE and its REAL MOVES (used by manual.py --avoid).

Method: a state lattice (position + heading) searched with the robot's own measured moves, the approach of the Nav2 "Smac State Lattice"
and SBPL planners for robots that are not round and do not steer like a car. Because the Petoi's steps are coarse and never exact,
every move has several possible results and the table below is solved by value iteration: for EVERY pose it gives the expected number
of moves to the goal. The robot then simply takes the move that leaves the fewest. Nothing is re-planned unless something on the table moved.
MOVES: measured in the runs of 18 Dec 20:48 - 20:56. A right turn (kvtR) is an ARC, a left turn (kvtL) drifts back a little, and the
shortest walking step is about 0.7 cell - so the plan never asks for steps the robot cannot make.
Shape, in grid cells from the marker centre: 0.84 behind, 0.61 to each side, the arm reaches 1.56 ahead (1.76 with a cylinder).
Conventions: x right, y down, heading in degrees, 0 = +x, 90 = +y; "side" + = the robot's right.
"""
import math

import numpy as np

BODY = (-0.84, 0.75, 0.61)              # x from, x to, half width
ARM = (0.75, 1.56, 0.33)                # the folded arm
ARM_HELD = (0.75, 1.76, 0.33)           # ... with a cylinder in the claw
SKILL_BOX = (0.75, 2.30, 0.48)          # swept by kpickF / the mirror put-down (bow + open jaws)
CYL_R = 0.22                            # a cylinder
BOT_R = 0.35                            # a Pocketbot box (half its diagonal)
MARGIN = 0.12                           # planned distance to anything
MARGIN_BOT = 0.25                       # ... to a Pocketbot: it can move
COMFORT = 0.40                          # closer than this costs a little extra, so wide routes are preferred
ARC_RIGHT = 0.020                       # cells forward per degree of a right turn (for the check of the small steps)
NTH = 24                                # headings in the table (15 deg apart)
TOUCH = 25.0                            # cost (in moves) of a pose that touches something or is out of the picture

# name: (command, seconds, turns deg, forward, sideways, spread of the turn, spread of the distance)
MOVES = {
    "walk":       ("fwd", 0.60, 0.0, 0.71, 0.02, 3.0, 0.15),
    "walk on":    ("fwd", 0.90, 0.0, 1.20, 0.04, 3.0, 0.18),
    "walk far":   ("fwd", 1.20, -1.0, 1.85, 0.05, 4.0, 0.20),
    "back":       ("back", 0.50, 1.0, -0.33, -0.05, 4.0, 0.15),
    "back far":   ("back", 1.00, -3.0, -1.13, -0.05, 4.0, 0.12),
    "left":       ("left", 1.20, -31.0, -0.18, 0.10, 4.0, 0.15),
    "left bit":   ("left", 0.55, -11.0, 0.02, 0.00, 3.0, 0.10),
    "right":      ("right", 1.10, 25.0, 0.42, -0.07, 4.0, 0.12),
    "right mid":  ("right", 0.45, 10.0, 0.12, -0.04, 3.5, 0.08),       # (estimate until the robot has made it)
    "right bit":  ("right", 0.65, 14.0, 0.24, -0.02, 3.0, 0.08),
}


TRUE = 0.90                             # the tables and sizes were measured BEFORE the perspective correction of the marker (camera.json:
                                        # marker_k): everything at the height of the marker looked 10 % too big
MOVES = {k: (c, t, d, f * TRUE, s * TRUE, sd, sf * TRUE) for k, (c, t, d, f, s, sd, sf) in MOVES.items()}


def wrap(a):
    return (a + 180.0) % 360.0 - 180.0


def rects(held=False):
    return (BODY, ARM_HELD if held else ARM)


def clearance(px, py, th, ob, shape):
    """Distance from the edge of obstacle ob=(x, y, r, ...) to the robot's outline (negative = touching). th in radians; arrays allowed."""
    dx, dy = ob[0] - px, ob[1] - py
    c, s = np.cos(th), np.sin(th)
    a, b = dx * c + dy * s, -dx * s + dy * c
    best = None
    for x0, x1, h in shape:
        ex, ey = np.maximum(np.maximum(x0 - a, a - x1), 0.0), np.maximum(np.abs(b) - h, 0.0)
        d = np.hypot(ex, ey)
        best = d if best is None else np.minimum(best, d)
    return best - ob[2]


def sweep(pose, kind, amount, arc=ARC_RIGHT):
    """Poses the robot passes through. kind 'fwd' / 'back': amount in cells; 'turn': amount in degrees (signed)."""
    x, y, h = pose
    n = max(2, int(math.ceil(abs(amount) / (8.0 if kind == "turn" else 0.1))))
    out = []
    for i in range(1, n + 1):
        q = amount * i / n
        if kind == "turn":
            f, mid = arc * max(q, 0.0), math.radians(h + q / 2)         # a right turn (+) also moves forward
            out.append((x + f * math.cos(mid), y + f * math.sin(mid), h + q))
        else:
            q = q if kind == "fwd" else -q
            out.append((x + q * math.cos(math.radians(h)), y + q * math.sin(math.radians(h)), h))
    return out


def first_hit(pose, kind, amount, obstacles, held=False, margin=0.04, arc=ARC_RIGHT):
    """The first obstacle this move would touch, or None. Moving AWAY from something already too close is allowed."""
    shape, now = rects(held), {}
    for ob in obstacles:
        now[id(ob)] = float(clearance(pose[0], pose[1], math.radians(pose[2]), ob, shape))
    for x, y, h in sweep(pose, kind, amount, arc):
        for ob in obstacles:
            if clearance(x, y, math.radians(h), ob, shape) < min(margin, now[id(ob)] - 0.03):
                return ob
    return None


def after(pose, deg, fwd, side):
    """Where the robot stands after a move (distances measured along the old heading). Arrays allowed."""
    c, s = np.cos(np.radians(pose[2])), np.sin(np.radians(pose[2]))
    return pose[0] + fwd * c - side * s, pose[1] + fwd * s + side * c, pose[2] + deg


def move_hits(pose, mv, obstacles, held=False, margin=0.03):
    """The first obstacle the expected move would touch, or None. Moving AWAY from something already too close is allowed."""
    shape = rects(held)
    now = [float(clearance(pose[0], pose[1], math.radians(pose[2]), ob, shape)) for ob in obstacles]
    for q in (0.25, 0.5, 0.75, 1.0):
        x, y, h = after(pose, mv[2] * q, mv[3] * q, mv[4] * q)
        for ob, c0 in zip(obstacles, now):
            if clearance(x, y, math.radians(h), ob, shape) < min(margin, c0 - 0.03):
                return ob
    return None


def safe_move(pose, mv, obstacles, held=False, margin=0.05):
    """Like move_hits, but also for the typical errors of the move: turned a bit more / less, walked a bit too far."""
    d, f, s, sd, sf = mv[2:7]
    far = f + (sf if f >= 0 else -sf)
    for q in ((d, f, s), (d + sd, far, s), (d - sd, far, s)):
        hit = move_hits(pose, mv[:2] + q, obstacles, held, margin)
        if hit is not None:
            return hit
    return None


def lane_free(x, y, th, length, others, box, less=0.0):
    """Vectorised: is the straight lane from poses (x, y, th) to the grip pose `length` ahead free, incl. the skill and 1.5 cells back out?"""
    ok = np.ones(np.shape(x), bool)
    ux, uy = np.cos(th), np.sin(th)
    gx, gy = x + length * ux, y + length * uy
    ok &= (gx >= box[0]) & (gx <= box[2]) & (gy >= box[1]) & (gy <= box[3])
    for ob in others:
        ok &= clearance(gx, gy, th, ob, (SKILL_BOX,)) >= 0.04 - less
        for t in np.arange(0.0, 1.01, 0.1):                                # the way in
            ok &= clearance(x + t * length * ux, y + t * length * uy, th, ob, rects(True)) >= 0.08 - less
        for t in (0.5, 1.0, 1.5):                                          # backing out with the cylinder
            ok &= clearance(gx - t * ux, gy - t * uy, th, ob, rects(True)) >= 0.05 - less
    return ok


def facing(x, y, h, obj, reach, off, others, box, tol=10.0, near=0.10, far=3.5, less=0.0):
    """Vectorised: True where the robot only has to walk STRAIGHT to reach obj with the claw, on a free lane."""
    dx, dy = obj[0] - x, obj[1] - y
    a = np.sqrt(np.maximum(dx * dx + dy * dy - off * off, 0.0))             # distance ahead once it points exactly at obj
    err = wrap(np.degrees(np.arctan2(dy, dx) - np.arctan2(off, np.maximum(a, 1e-6))) - h)
    good = (np.abs(err) <= tol) & (a >= reach + near) & (a <= reach + far)
    good &= (x >= box[0]) & (x <= box[2]) & (y >= box[1]) & (y <= box[3])
    if good.any():
        x, y, h, a, err = (np.broadcast_to(v, good.shape)[good] for v in (x, y, h, a, err))
        good = good.copy()
        good[good] = lane_free(x, y, np.radians(h + err), a - reach, others, box, less)
    return good


class MoveField:
    """Expected number of moves to the goal from every pose. obstacles: [(x, y, radius, margin, name)],
    box: (x0, y0, x1, y1) = where the marker may be (the camera must see it)."""

    def __init__(self, box, obstacles, held=False, moves=None, res=0.25):
        self.box, self.obs, self.held, self.res, self.moves = box, list(obstacles), held, res, dict(moves or MOVES)
        self.x0, self.y0 = box[0] - 0.5, box[1] - 0.5
        self.nx, self.ny = int(math.ceil((box[2] + 0.5 - self.x0) / res)) + 1, int(math.ceil((box[3] + 0.5 - self.y0) / res)) + 1
        hh = np.arange(NTH) * 360.0 / NTH
        self.H, self.Y, self.X = np.meshgrid(hh, self.y0 + np.arange(self.ny) * res, self.x0 + np.arange(self.nx) * res, indexing="ij")
        self.S = self.pose_cost(self.X, self.Y, self.H)
        self.V = None
        self.expected = None

    def pose_cost(self, x, y, h):
        """Extra cost of standing there: touching = TOUCH, inside the safety margin = some, close = a little, near the picture edge = some."""
        cost = np.zeros(np.shape(x))
        for ob in self.obs:
            c = clearance(x, y, np.radians(h), ob, rects(self.held))
            m = ob[3]
            cost = np.maximum(cost, np.where(c < 0.0, TOUCH, np.where(c < m, 2.0 + 4.0 * (m - c) / m, np.clip((COMFORT - c) / COMFORT, 0.0, 1.0) * 0.5)))
        b = self.box
        e = np.minimum(np.minimum(x - b[0], b[2] - x), np.minimum(y - b[1], b[3] - y))
        return np.maximum(cost, np.where(e < -0.25, TOUCH, np.where(e < 0.0, 4.0, np.clip((0.3 - e) / 0.3, 0.0, 1.0) * 0.7)))

    def _corners(self, x, y, h):
        """Indices and weights for reading the table between its raster points."""
        fx, fy = np.clip((x - self.x0) / self.res, 0, self.nx - 1.001), np.clip((y - self.y0) / self.res, 0, self.ny - 1.001)
        fk = (np.asarray(h, float) % 360.0) * NTH / 360.0
        i, j, k = fx.astype(int), fy.astype(int), np.floor(fk).astype(int)
        a, b, c = fx - i, fy - j, fk - k
        idx, w = [], []
        for dk, wk in ((0, 1 - c), (1, c)):
            for dj, wj in ((0, 1 - b), (1, b)):
                for di, wi in ((0, 1 - a), (1, a)):
                    idx.append((((k + dk) % NTH) * self.ny + j + dj) * self.nx + i + di)
                    w.append(wk * wj * wi)
        return np.stack(idx, -1), np.stack(w, -1)

    @staticmethod
    def outcomes(mv):
        """The expected result of a move and two typical errors (turned / walked more or less than expected)."""
        _, _, d, f, s, sd, sf = mv
        return ((d, f, s, 0.5), (d + sd, f + sf, s, 0.25), (d - sd, f - sf, s, 0.25))

    def solve(self, goals, rounds=45):
        """goals: boolean table. False if there is none."""
        if not goals.any():
            return False
        pose, flat = (self.X.ravel(), self.Y.ravel(), self.H.ravel()), self.S.ravel()
        goal = goals.ravel()
        use = np.flatnonzero((flat < TOUCH) & ~goal)                         # poses that touch something are only filled in at the end
        tab = []
        for mv in self.moves.values():
            cost, parts = np.full(flat.size, 1.0 + 0.15 * mv[1]), []
            idx, w = self._corners(*after(pose, mv[2] / 2, mv[3] / 2, mv[4] / 2))
            cost += 0.5 * np.maximum((flat[idx] * w).sum(-1), 0.0)           # half-way
            for d, f, s, p in self.outcomes(mv):
                idx, w = self._corners(*after(pose, d, f, s))
                cost += p * (flat[idx] * w).sum(-1)
                parts.append((idx.astype(np.int32), (p * w).astype(np.float32)))
            tab.append((cost.astype(np.float32), np.concatenate([q[0] for q in parts], 1), np.concatenate([q[1] for q in parts], 1)))
        V = np.where(goal, 0.0, 60.0).astype(np.float32)
        part = [(c[use], i[use], w[use]) for c, i, w in tab]
        for _ in range(rounds):
            old = V[use]
            N = old.copy()
            for cost, idx, w in part:
                np.minimum(N, cost + np.einsum("ij,ij->i", V[idx], w), out=N)
                V[use] = N                                                  # use the better values at once: fewer rounds
            if not use.size or float(np.max(old - N)) < 0.15:
                break
        N = V.copy()
        for cost, idx, w in tab:
            np.minimum(N, cost + np.einsum("ij,ij->i", V[idx], w), out=N)
        N[goal] = 0.0
        V = N
        self.V, self.goals = V, goals
        return True

    def value(self, x, y, h):
        idx, w = self._corners(np.asarray(x, float), np.asarray(y, float), h)
        return (self.V[idx] * w).sum(-1)

    def best(self, pose):
        """(move name, expected number of moves left incl. this one, obstacle that blocks the best one or None) from the TRUE pose."""
        res, hit_best = [], None
        for name, mv in self.moves.items():
            c = 1.0 + 0.15 * mv[1]
            for d, f, s, p in self.outcomes(mv):
                q = after(pose, d, f, s)
                c += p * (float(self.value(*q)) + float(self.pose_cost(*[np.asarray(v, float) for v in q])))
            res.append((c, name))
        res.sort()
        for c, name in res[:5]:
            hit = move_hits(pose, self.moves[name], self.obs, self.held)
            if hit is None:
                return name, c, None
            hit_best = hit_best or hit
        return None, res[0][0], hit_best

    def preview(self, pose, n=14):
        """The route as it is expected to go (for the picture)."""
        pts = [pose[:2]]
        for _ in range(n):
            if float(self.value(*pose)) < 0.6:
                break
            name, _, _ = self.best(pose)
            if name is None:
                break
            mv = self.moves[name]
            x, y, h = after(pose, mv[2], mv[3], mv[4])
            pose = (float(x), float(y), float(h))
            pts.append(pose[:2])
        return pts


def plausible(ref, got):
    """Is this result (deg, fwd, side) a normal variation of the move, or was the robot pushed / caught / did a command get lost?"""
    return abs(got[0] - ref[2]) <= max(12.0, 3.0 * ref[5]) and abs(got[1] - ref[3]) <= max(0.25, 0.35 * abs(ref[3]), 3.0 * ref[6]) and abs(got[2] - ref[4]) <= 0.35


def misfit(mv, got):
    """How badly a result fits a move of the table (0 = as expected, at most 9)."""
    return min(9.0, ((got[0] - mv[2]) / max(5.0, 1.5 * mv[5])) ** 2 + ((got[1] - mv[3]) / max(0.12, 1.5 * mv[6])) ** 2)


def same_again(rows):
    """Two 'unusual' results in a row that agree with each other are not accidents: this robot simply moves like that."""
    r = np.array(rows[-2:], float)
    return len(r) == 2 and np.ptp(r[:, 0]) <= 14.0 and np.ptp(r[:, 1]) <= 0.4 and np.ptp(r[:, 2]) <= 0.35


def learned(moves, seen):
    """The table of moves with the medians of what the camera measured (seen: command -> [[deg, fwd, side], ...])."""
    out = {}
    for name, mv in moves.items():
        rows = np.array(seen.get(f"{mv[0]} {mv[1]:.2f}", [])[-10:], float).reshape(-1, 3)
        if len(rows) >= 2:
            q = min(1.0, len(rows) / 4.0)                                  # the more measurements, the more they count
            med, sd = np.median(rows, 0), np.std(rows, 0)
            mv = mv[:2] + tuple(float((1 - q) * a + q * b) for a, b in zip(mv[2:5], med)) + (
                float(np.clip((1 - q) * mv[5] + q * sd[0], 1.0, 6.0)), float(np.clip((1 - q) * mv[6] + q * sd[1], 0.03, 0.3)))
        out[name] = mv
    return out


# ---------------------------------------------------------------------- close to the cylinder: small corrections, then grip
# (command, seconds, turns deg, forward, sideways, spread of the turn, spread of the distance), measured in the runs of 18 Dec 18:53 - 21:13
CLOSE_MOVES = {
    "walk far":      ("fwd", 1.20, -1.0, 1.85, 0.05, 4.0, 0.20),       # 6 walks of 18 Dec 21:12 - 21:30 (first guess was 1.35: it ran into the cylinders)
    "walk on":       ("fwd", 0.90, 0.0, 1.20, 0.04, 3.0, 0.18),
    "walk":          ("fwd", 0.60, 0.0, 0.71, 0.02, 3.0, 0.15),
    "crawl":         ("slow", 0.60, 0.0, 0.12, 0.00, 1.5, 0.06),
    "long crawl":    ("slow", 1.20, 0.0, 0.33, 0.00, 2.0, 0.10),       # (estimate until the robot has made it)
    "tiny back":     ("back", 0.40, 0.0, -0.11, -0.03, 2.0, 0.07),
    "short back":    ("back", 0.50, 0.0, -0.33, -0.03, 4.0, 0.08),
    "tiny left":     ("left", 0.18, -4.0, 0.05, 0.00, 1.5, 0.05),
    "small left":    ("left", 0.37, -9.0, 0.06, 0.00, 2.0, 0.07),
    "mid left":      ("left", 0.27, -6.0, 0.05, 0.00, 2.5, 0.06),      # (the two "mid" turns are estimates until the robot has made them)
    "left":          ("left", 0.55, -11.0, 0.02, 0.00, 3.0, 0.08),
    "big left":      ("left", 1.20, -30.0, -0.15, 0.10, 4.0, 0.15),
    "tiny right":    ("right", 0.22, 2.6, 0.02, 0.00, 1.8, 0.05),
    "small right":   ("right", 0.30, 6.0, 0.13, 0.00, 2.5, 0.05),
    "mid right":     ("right", 0.45, 10.0, 0.12, -0.04, 3.5, 0.08),
    "right":         ("right", 0.62, 15.0, 0.20, -0.02, 2.5, 0.07),
    "big right":     ("right", 1.10, 25.0, 0.42, -0.07, 4.0, 0.12),
}


CLOSE_MOVES = {k: (c, t, d, f * TRUE, s * TRUE, sd, sf * TRUE) for k, (c, t, d, f, s, sd, sf) in CLOSE_MOVES.items()}


class CloseIn:
    """Same idea as MoveField, but the state is only where the object is SEEN FROM THE ROBOT: ahead and sideways (cells).
    For every such place the table knows which small move leads to the grip window with the fewest moves."""
    A0, A1, S0, S1, RES = 1.2, 6.0, -1.8, 1.8, 0.05

    def __init__(self, ahead, side, moves=None):
        """ahead = (from, to), side = (from, to): the window in which the claw can close."""
        self.win, self.moves = (ahead, side), dict(moves or CLOSE_MOVES)
        r = self.RES
        a, s = np.meshgrid(np.arange(self.A0, self.A1 + r / 2, r), np.arange(self.S0, self.S1 + r / 2, r), indexing="ij")
        self.na, self.ns = a.shape
        a, s = a.ravel(), s.ravel()
        mid = 0.5 * (side[0] + side[1])
        close = ahead[0] - 0.10                                             # closer than this the jaws touch the cylinder
        pen = np.where((a < close) & (np.abs(s - mid) < 0.6), 4.0 + 10.0 * (close - a), 0.0)
        goal = (a >= ahead[0]) & (a <= ahead[1]) & (s >= side[0]) & (s <= side[1])
        self.mid = mid
        tab = []
        for mv in self.moves.values():
            parts = [(p, self._corners(*self.seen_after(a, s, d, f, q))) for d, f, q, p in self.outcomes(mv)]
            cost = 1.0 + self.off_lane(a, s, mv) + sum(p * (pen[i] * w).sum(-1) for p, (i, w) in parts)
            tab.append((cost, np.concatenate([i for _, (i, _) in parts], 1), np.concatenate([p * w for p, (_, w) in parts], 1)))
        use = np.flatnonzero(~goal)
        tab = [(c[use].astype(np.float32), i[use].astype(np.int32), w[use].astype(np.float32)) for c, i, w in tab]
        V = np.where(goal, 0.0, 40.0).astype(np.float32)
        for _ in range(40):
            old = V[use]
            N = old.copy()
            for cost, i, w in tab:
                np.minimum(N, cost + np.einsum("ij,ij->i", V[i], w), out=N)
                V[use] = N
            if float(np.max(old - N)) < 0.05:
                break
        self.V, self.pen = V, pen

    def off_lane(self, a, s, mv):
        """Extra cost of moves that look clever in the table but are not: walking while the object is seen more than ~5 deg to one side
        (leaves the free lane), turning AWAY from the object (19 Dec: a big right + big left 'shortcut' swept the claw into a neighbour),
        and stepping back while still far away."""
        e = (s - self.mid) / np.maximum(a, 1.0)                             # + = the object is to the right
        if mv[3] >= 0.5:
            over = np.where(a - mv[3] - 0.7 * mv[6] < self.win[0][0] - 0.02, 4.0, 0.0)      # this step could run PAST the grip point: no
            return over + np.clip((np.abs(e) - 0.09) / 0.03, 0.0, 3.0)
        if abs(mv[2]) >= 4.0:
            return np.where(e * mv[2] < 0.0, 4.0, np.where(np.abs(np.degrees(e)) + 8.0 < abs(mv[2]), 2.0, 0.0))
        if mv[3] < -0.05:
            return np.where(a > self.win[0][1] + 0.6, 2.0, 0.0)
        return 0.0

    @staticmethod
    def outcomes(mv):
        _, _, d, f, s, sd, sf = mv
        return ((d, f, s, 0.4), (d + sd, f, s, 0.15), (d - sd, f, s, 0.15), (d, f + sf, s, 0.15), (d, f - sf, s, 0.15))

    @staticmethod
    def seen_after(a, s, deg, fwd, side):
        """Where the object is seen after the robot has moved."""
        a, s, c, q = a - fwd, s - side, math.cos(math.radians(deg)), math.sin(math.radians(deg))
        return a * c + s * q, -a * q + s * c

    def _corners(self, a, s):
        fa = np.clip((a - self.A0) / self.RES, 0, self.na - 1.001)
        fs = np.clip((s - self.S0) / self.RES, 0, self.ns - 1.001)
        i, j = fa.astype(int), fs.astype(int)
        x, y = fa - i, fs - j
        k = i * self.ns + j
        return np.stack([k, k + self.ns, k + 1, k + self.ns + 1], -1), np.stack([(1 - x) * (1 - y), x * (1 - y), (1 - x) * y, x * y], -1)

    def ready(self, a, s, extra=0.0):
        (a0, a1), (s0, s1) = self.win
        return a0 - extra <= a <= a1 + extra and s0 - extra <= s <= s1 + extra

    def ranked(self, a, s):
        """[(expected number of moves, move name)], best first."""
        res = []
        for name, mv in self.moves.items():
            c = 1.0 + float(self.off_lane(a, s, mv))
            for d, f, q, p in self.outcomes(mv):
                i, w = self._corners(*[np.asarray(v, float) for v in self.seen_after(a, s, d, f, q)])
                c += p * float(((self.V[i] + self.pen[i]) * w).sum())
            res.append((c, name))
        return sorted(res)
