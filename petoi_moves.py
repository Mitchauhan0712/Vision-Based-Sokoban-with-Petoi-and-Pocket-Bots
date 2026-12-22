"""
petoi_moves.py - reads the list of cylinders that the Pocketbot program of the NTNU team wants the Petoi to move.

Their program (pocketbot/Assignment3_Sokoban_Runtime) writes  run/photo_.../petoi_relocation.json  when the Pocketbots cannot solve the
board alone. Their crossings count y UP from the bottom-left corner, ours count y DOWN from the top-left corner:  y_petoi = 3 - y.

Before every move the list is compared with what OUR camera sees. So an old list, a wrong corner order or a moved cylinder is noticed,
and after a stop the program knows by itself which move is next.

  python petoi_moves.py            show the newest list in Petoi coordinates (no camera, no robot)
  python petoi_moves.py FILE       show this list
"""
import glob
import json
import math
import os
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
NTNU_RUNS = os.path.join(HERE, "pocketbot", "Assignment3_Sokoban_Runtime", "Assignment3_Sokoban_Runtime", "run")
CYL_TOL = 0.40                   # cells: a cylinder this close to a crossing stands on it
PLACE_TOL = 0.28                 # cells: a put-down must be this good (the Pocketbot program accepts a cap up to 0.30 from its crossing)
BOT_TOL = 0.50                   # cells: the same for a Pocketbot


class MoveList:
    """moves: [((x, y), (x, y)), ...] in Petoi crossings; boards[k]: where all cylinders stand after k moves; robots: {number: (x, y)}"""

    def __init__(self, data, cols=5, rows=4, path=""):
        self.path = path
        board = data["original_board"]
        for part in (data, board):
            if part.get("coordinate_system") != "bottom-left-y-up":
                raise ValueError("unknown coordinates in the move list (expected bottom-left-y-up)")
        if (board["cols"], board["rows"]) != (cols, rows):
            raise ValueError(f"the move list is for {board['cols']} x {board['rows']} crossings, the Petoi's grid has {cols} x {rows}")

        def ours(p):
            x, y = int(p[0]), rows - 1 - int(p[1])
            if not (0 <= x < cols and 0 <= y < rows):
                raise ValueError(f"crossing {p} is outside the grid")
            return x, y
        self.robots = {int(r["id"]): ours(r["pos"]) for r in board["robots"]}
        self.moves = [(ours(m["from"]), ours(m["to"])) for m in data["moves"]]
        self.boards = [frozenset(ours(p) for p in board["cups"])]
        for i, (a, b) in enumerate(self.moves, 1):
            now = self.boards[-1]
            if a not in now or b in now or b in self.robots.values():
                raise ValueError(f"move {i} {a} -> {b} is impossible: the move list is damaged")
            self.boards.append(now - {a} | {b})
        if self.boards[-1] != frozenset(ours(p) for p in data["board_after_relocation"]["cups"]):
            raise ValueError("the moves do not lead to the board at the end of the list: the move list is damaged")
        self.cols, self.rows = cols, rows

    def text(self):
        out = [f"{len(self.moves)} cylinder(s) to move (crossings counted from the TOP-left corner, x to the right, y down):"]
        return "\n".join(out + [f"  {i}. ({a[0]},{a[1]}) -> ({b[0]},{b[1]})" for i, (a, b) in enumerate(self.moves, 1)])

    def progress(self, cylinders, robots=()):
        """cylinders: seen positions in cells; robots: [(number or None, (x, y))]. -> (how many moves are already done, remark) or (None, why not)"""
        seen = set()
        for x, y in cylinders:
            n = (round(x), round(y))
            if not (0 <= n[0] < self.cols and 0 <= n[1] < self.rows):
                continue                                        # beside the grid: not part of the board
            if math.hypot(x - n[0], y - n[1]) > CYL_TOL:
                return None, f"the cylinder at ({x:.1f},{y:.1f}) does not stand on a crossing: put it straight"
            if n in seen:
                return None, f"two cylinders are seen on the crossing {n}: delete the wrong one (d + click)"
            seen.add(n)
        known = {n: xy for n, xy in robots if n is not None}
        for n, want in self.robots.items():
            if n in known and math.dist(known[n], want) > BOT_TOL:
                return None, (f"Pocketbot {n} stands at ({known[n][0]:.1f},{known[n][1]:.1f}) but the list was made for {want}: "
                              f"take a new photo in the Pocketbot program")
        for n in known:
            q = (round(known[n][0]), round(known[n][1]))
            if n not in self.robots and 0 <= q[0] < self.cols and 0 <= q[1] < self.rows:
                return None, f"Pocketbot {n} is on the grid but not in the list: take a new photo in the Pocketbot program"
        for k, b in enumerate(self.boards):
            if b == seen:
                lost = [str(n) for n in self.robots if n not in known]
                return k, f"the camera cannot read the marker of Pocketbot {', '.join(lost)}" if lost else ""
        near = min(self.boards, key=lambda b: len(b ^ seen))
        gone, extra = sorted(near - seen), sorted(seen - near)
        return None, ("the cylinders do not stand as in the list:" + (f" missing at {gone}" if gone else "") +
                      (f" not expected at {extra}" if extra else "") +
                      ". Is the Petoi standing over one? Drive it off the grid. Add a cylinder the camera misses (a + click), or take a new photo in the Pocketbot program")


def newest(folder=NTNU_RUNS):
    files = glob.glob(os.path.join(folder, "**", "petoi_relocation.json"), recursive=True)
    return max(files, key=os.path.getmtime) if files else None


def load(path="latest", cols=5, rows=4):
    """-> MoveList. Raises ValueError with a clear message."""
    if path == "latest":
        path = newest()
        if path is None:
            raise ValueError("there is no petoi_relocation.json yet. The Pocketbot program only writes it when the Pocketbots need help")
    try:
        with open(path, encoding="utf-8-sig") as f:
            return MoveList(json.load(f), cols, rows, path)
    except (OSError, KeyError, TypeError, json.JSONDecodeError) as e:
        raise ValueError(f"cannot read the move list {path}: {type(e).__name__} {e}")


if __name__ == "__main__":
    try:
        ml = load(sys.argv[1] if len(sys.argv) > 1 else "latest")
    except ValueError as err:
        sys.exit(str(err))
    print(f"{ml.path}  (written {(time.time() - os.path.getmtime(ml.path)) / 60:.0f} minutes ago)")
    print(ml.text())
