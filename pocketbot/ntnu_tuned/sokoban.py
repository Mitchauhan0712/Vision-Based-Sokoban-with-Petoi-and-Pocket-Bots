"""Grid solver and robot plan format. Importable without OpenCV."""

import argparse
import hashlib
import heapq
import itertools
import json
import math
import time
from collections import deque
from dataclasses import dataclass
from functools import lru_cache
from pathlib import Path

HEADINGS = "NESW"
# Public grid: bottom-left origin, positive y points north.
OFFSETS = ((0, 1), (1, 0), (0, -1), (-1, 0))
COORDINATE_SYSTEM = "bottom-left-y-up"
LEGACY_COORDINATE_SYSTEM = "top-left-y-down"
PLAN_FORMAT = "pocketbot-sokoban-plan-v2"
TURNS = "FRUL"
WIRE_MAX_STEPS = 220
MAX_ROBOTS = 8
HEURISTIC_WEIGHT = 5
DEFAULT_TIMEOUT = 8.0
DEFAULT_MAX_STATES = 180_000


class NoSolution(Exception):
    pass


class SearchLimit(Exception):
    def __init__(self, reason, expanded, limit):
        self.reason = reason
        self.expanded = expanded
        self.limit = limit
        detail = f"{limit:,} states" if reason == "states" else f"{limit:g} seconds"
        super().__init__(f"search reached the {detail} limit ({expanded:,} states expanded)")


def default_goals(cols, rows, count, walls=()):
    """Fill the image's bottom row left to right, then rise one row at a time."""
    blocked = set(map(tuple, walls))
    return [[x, y] for y in range(rows) for x in range(cols)
            if (x, y) not in blocked][:count]


def flip_y(point, rows):
    """Translate between logical and legacy image-row coordinates."""
    x, y = point
    return [x, rows - 1 - y]


def normalize_coordinates(data, *, require_marker=False):
    """Normalize external board/config coordinates; leave pixel calibration unchanged.

    Direct Python callers default to the new convention. JSON files containing
    positions must explicitly declare their convention, so old files cannot be
    silently mistaken for new ones. Explicitly tagged legacy scenes/configs
    can still be loaded; legacy *plans* must be solved again.
    """
    if not isinstance(data, dict):
        raise ValueError("Board or config must be a JSON object.")
    convention = data.get("coordinate_system")
    spatial = any(key in data for key in ("cups", "goals", "walls", "robots"))
    if convention is None:
        if require_marker and spatial:
            raise ValueError('Coordinates are ambiguous. Set coordinate_system to '
                             '"bottom-left-y-up" for new coordinates or "top-left-y-down" '
                             'for older scene/config files.')
        convention = COORDINATE_SYSTEM
    if convention not in (COORDINATE_SYSTEM, LEGACY_COORDINATE_SYSTEM):
        raise ValueError(f"Unsupported coordinate_system: {convention!r}")
    result = dict(data, coordinate_system=COORDINATE_SYSTEM)
    if convention == LEGACY_COORDINATE_SYSTEM and spatial:
        rows = data.get("rows")
        if type(rows) is not int or rows < 2:
            raise ValueError("Legacy coordinates require a valid rows value.")
        for key in ("cups", "goals", "walls"):
            if key in result:
                result[key] = [flip_y(point, rows) for point in result[key]]
        if "robots" in result:
            result["robots"] = [dict(bot, pos=flip_y(bot["pos"], rows))
                                for bot in result["robots"]]
    return result


@dataclass(frozen=True)
class Board:
    cols: int
    rows: int
    walls: frozenset[int]
    goals: frozenset[int]
    cups: tuple[int, ...]
    ids: tuple[int, ...]
    robots: tuple[int, ...]
    headings: tuple[int, ...]

    @classmethod
    def read(cls, scene):
        scene = normalize_coordinates(scene)
        cols, rows = scene["cols"], scene["rows"]
        if type(cols) is not int or type(rows) is not int or min(cols, rows) < 2:
            raise ValueError("cols and rows must be integers of at least two")

        def node(value):
            x, y = value
            if type(x) is not int or type(y) is not int or not (0 <= x < cols and 0 <= y < rows):
                raise ValueError(f"invalid grid position {value}")
            # Keep top-to-bottom internal node numbering for stable search tie-breaks.
            return (rows - 1 - y) * cols + x

        walls = frozenset(map(node, scene.get("walls", [])))
        cups = tuple(sorted(map(node, scene["cups"])))
        if not 1 <= len(cups) <= 10:
            raise ValueError("one to ten cups required")
        if "goals" in scene:
            goals = frozenset(map(node, scene["goals"]))
        else:
            goals = frozenset(map(node, default_goals(cols, rows, len(cups), scene.get("walls", []))))
        robots = sorted(scene["robots"], key=lambda robot: robot["id"])
        ids = tuple(robot["id"] for robot in robots)
        if (not 1 <= len(ids) <= MAX_ROBOTS or len(set(ids)) != len(ids)
                or any(type(robot_id) is not int or robot_id < 0 for robot_id in ids)):
            raise ValueError("one to eight Pocket Bots with distinct non-negative integer IDs required")
        if any(robot["heading"] not in tuple(HEADINGS) for robot in robots):
            raise ValueError("robot headings must be N, E, S or W")
        positions = tuple(node(robot["pos"]) for robot in robots)
        headings = tuple(HEADINGS.index(robot["heading"]) for robot in robots)
        occupied = (*positions, *cups)
        if len(set(occupied)) != len(occupied) or walls.intersection((*occupied, *goals)):
            raise ValueError("robots, cups or walls overlap, or a goal lies on a wall")
        if len(goals) != len(cups):
            raise ValueError("the number of distinct goals must equal the number of cups")
        return cls(cols, rows, walls, goals, cups, ids, positions, headings)

    def xy(self, node):
        return [node % self.cols, self.rows - 1 - node // self.cols]

    def as_dict(self):
        def ordered(nodes):
            return sorted(map(self.xy, nodes), key=lambda p: (p[1], p[0]))
        return {
            "coordinate_system": COORDINATE_SYSTEM,
            "cols": self.cols, "rows": self.rows,
            "walls": ordered(self.walls),
            "goals": ordered(self.goals),
            "cups": ordered(self.cups),
            "robots": [
                {"id": robot_id, "pos": self.xy(node), "heading": HEADINGS[heading]}
                for robot_id, node, heading in zip(self.ids, self.robots, self.headings)
            ],
        }

    def _physical_layout(self):
        """Stable image-row serialization used only for existing firmware run IDs."""
        def image_xy(node):
            return [node % self.cols, node // self.cols]
        return {
            "cols": self.cols, "rows": self.rows,
            "walls": [image_xy(node) for node in sorted(self.walls)],
            "goals": [image_xy(node) for node in sorted(self.goals)],
            "cups": [image_xy(node) for node in self.cups],
            "robots": [
                {"id": robot_id, "pos": image_xy(node), "heading": HEADINGS[heading]}
                for robot_id, node, heading in zip(self.ids, self.robots, self.headings)
            ],
        }

    def neighbors(self):
        result = []
        for node in range(self.cols * self.rows):
            x, y = self.xy(node)
            row = []
            for dx, dy in OFFSETS:
                nx, ny = x + dx, y + dy
                neighbor = (self.rows - 1 - ny) * self.cols + nx
                valid = 0 <= nx < self.cols and 0 <= ny < self.rows
                row.append(neighbor if valid and neighbor not in self.walls else -1)
            result.append(tuple(row))
        return result


def pull_distances(goal, neighbors):
    distances = {goal: 0}
    frontier = deque([goal])
    while frontier:
        node = frontier.popleft()
        for direction, previous in enumerate(neighbors[node]):
            if previous >= 0 and previous not in distances and neighbors[previous][direction] >= 0:
                distances[previous] = distances[node] + 1
                frontier.append(previous)
    return distances


def transition(cups, robots, actor, direction, neighbors):
    """Return new cup layout, robot positions and optional cup destination."""
    node = neighbors[robots[actor]][direction]
    if node < 0 or node in robots:
        return None
    cup_destination = None
    if node in cups:
        cup_destination = neighbors[node][direction]
        if cup_destination < 0 or cup_destination in cups or cup_destination in robots:
            return None
        cups = tuple(sorted(cup_destination if cup == node else cup for cup in cups))
    robots = (*robots[:actor], node, *robots[actor + 1:])
    return cups, robots, cup_destination


def frozen_patterns(board):
    """A solid 2-by-2 square of walls and cups cannot move any of its cups."""
    patterns = set()
    for y in range(-1, board.rows):
        for x in range(-1, board.cols):
            cells = frozenset(
                ny * board.cols + nx for ny in (y, y + 1) for nx in (x, x + 1)
                if 0 <= nx < board.cols and 0 <= ny < board.rows
                and ny * board.cols + nx not in board.walls
            )
            if cells.difference(board.goals):
                patterns.add(cells)
    return patterns


def identify_actors(board, actions, neighbors):
    """Assign moves on interchangeable grid positions to the actual robot IDs."""
    positions = list(board.robots)
    for source, direction in actions:
        actor = positions.index(source)
        yield actor, direction
        positions[actor] = neighbors[source][direction]


def solve(scene, timeout=DEFAULT_TIMEOUT, max_states=DEFAULT_MAX_STATES):
    """Solve a scene dict and return a replayable plan or raise a definite error."""
    if not math.isfinite(timeout) or timeout <= 0 or max_states <= 0:
        raise ValueError("search limits must be positive")
    board = Board.read(scene)
    neighbors = board.neighbors()
    goals = tuple(sorted(board.goals))
    distances = [pull_distances(goal, neighbors) for goal in goals]
    dead = set(range(board.cols * board.rows)).difference(*distances)
    frozen = frozen_patterns(board)

    @lru_cache(maxsize=32_768)
    def estimate(cups):
        if any(cup in dead for cup in cups):
            return math.inf
        locations = frozenset(cups)
        if any(cells <= locations for cells in frozen):
            return math.inf
        costs = {0: 0}
        for cup in cups:
            updated = {}
            for mask, subtotal in costs.items():
                for index, distance in enumerate(distances):
                    bit = 1 << index
                    if not mask & bit and cup in distance:
                        updated[mask | bit] = min(updated.get(mask | bit, math.inf),
                                                  subtotal + distance[cup])
            if not updated:
                return math.inf
            costs = updated
        return costs[(1 << len(goals)) - 1]

    # Only positions constrain the next action. Vehicle IDs and headings can
    # be recovered when replaying the plan, including any required turns.
    start = board.cups, tuple(sorted(board.robots))
    initial_estimate = estimate(board.cups)
    if math.isinf(initial_estimate):
        raise NoSolution("cup placement cannot reach the requested goals by pushing")
    counter = itertools.count()
    frontier = [(HEURISTIC_WEIGHT * initial_estimate, initial_estimate, 0, next(counter), start)]
    history = {start: (0, None, None)}
    deadline = time.monotonic() + timeout
    expanded = 0
    while frontier:
        _, heuristic, cost, _, state = heapq.heappop(frontier)
        if cost != history[state][0]:
            continue
        if state[0] == goals:
            actions = []
            while history[state][1] is not None:
                _, previous, action = history[state]
                actions.append(action)
                state = previous
            return make_plan(board, identify_actors(board, reversed(actions), neighbors), expanded)
        if expanded >= max_states:
            raise SearchLimit("states", expanded, max_states)
        if time.monotonic() >= deadline:
            raise SearchLimit("time", expanded, timeout)
        expanded += 1
        for actor in range(len(board.ids)):
            for direction in range(len(HEADINGS)):
                candidate = transition(*state, actor, direction, neighbors)
                if candidate is None:
                    continue
                cups, robots, pushed_to = candidate
                successor = cups, tuple(sorted(robots))
                next_cost = cost + 1
                if successor in history and history[successor][0] <= next_cost:
                    continue
                next_estimate = heuristic if pushed_to is None else estimate(cups)
                if math.isinf(next_estimate):
                    continue
                history[successor] = next_cost, state, (state[1][actor], direction)
                heapq.heappush(frontier, (next_cost + HEURISTIC_WEIGHT * next_estimate, next_estimate,
                                          next_cost, next(counter), successor))
    raise NoSolution(f"all reachable board states exhausted ({expanded:,} states expanded)")


def make_plan(board, actions, expanded):
    cups, robots = board.cups, board.robots
    headings = list(board.headings)
    neighbors = board.neighbors()
    steps = []
    for index, (actor, direction) in enumerate(actions, 1):
        source = robots[actor]
        result = transition(cups, robots, actor, direction, neighbors)
        if result is None:
            raise ValueError(f"illegal move at step {index}")
        cups, robots, pushed_to = result
        command = TURNS[(direction - headings[actor]) % 4]
        headings[actor] = direction
        step = {"step": index, "robot_id": board.ids[actor], "from": board.xy(source),
                "to": board.xy(robots[actor]), "heading": HEADINGS[direction],
                "kind": "move", "command": command}
        if pushed_to is not None:
            step.update(kind="push", command=command.lower(), cup_from=step["to"],
                        cup_to=board.xy(pushed_to))
        steps.append(step)
    if frozenset(cups) != board.goals:
        raise ValueError("plan ends with cups outside the goals")
    return {"format": PLAN_FORMAT, "coordinate_system": COORDINATE_SYSTEM,
            "board": board.as_dict(),
            "steps": steps, "states_expanded": expanded}


def checked_tape(plan):
    """Replay a plan and encode interleaved robot-slot and move characters."""
    if plan.get("format") != PLAN_FORMAT:
        raise ValueError("Old or unsupported plan format. Re-solve and export a new bottom-left coordinate plan.")
    if (plan.get("coordinate_system") != COORDINATE_SYSTEM
            or plan["board"].get("coordinate_system") != COORDINATE_SYSTEM):
        raise ValueError("Plan and board must declare bottom-left-y-up coordinates.")
    board = Board.read(plan["board"])
    steps = plan["steps"]
    if len(steps) > WIRE_MAX_STEPS:
        raise ValueError(f"Pocket Bot firmware accepts up to {WIRE_MAX_STEPS} moves")
    actions = [(board.ids.index(step["robot_id"]), HEADINGS.index(step["heading"]))
               for step in steps]
    if make_plan(board, actions, 0)["steps"] != steps:
        raise ValueError("step metadata or route commands disagree with replay")
    # Hash the physical route in its original canonical representation. The
    # coordinate relabeling alone must not change the run ID or vehicle tape.
    physical_steps = [dict(step, **{key: flip_y(step[key], board.rows)
                                   for key in ("from", "to", "cup_from", "cup_to") if key in step})
                      for step in steps]
    canonical = json.dumps({"board": board._physical_layout(), "steps": physical_steps}, sort_keys=True)
    run_id = hashlib.sha256(canonical.encode("utf-8")).hexdigest()[:8].upper()
    sequence = "".join(f"{slot}{step['command']}" for (slot, _), step in zip(actions, steps))
    return board.ids, run_id, sequence


def write_json(path, value):
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    temporary = path.with_suffix(path.suffix + ".tmp")
    temporary.write_text(json.dumps(value, indent=2) + "\n", encoding="utf-8")
    temporary.replace(path)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("scene", type=Path)
    parser.add_argument("--out", type=Path, default=Path("run/plan.json"))
    parser.add_argument("--timeout", type=float, default=DEFAULT_TIMEOUT)
    parser.add_argument("--max-states", type=int, default=DEFAULT_MAX_STATES)
    args = parser.parse_args()
    try:
        scene = normalize_coordinates(json.loads(args.scene.read_text(encoding="utf-8-sig")), require_marker=True)
        plan = solve(scene, args.timeout, args.max_states)
        _, run_id, _ = checked_tape(plan)
        write_json(args.out, plan)
    except (OSError, KeyError, ValueError, NoSolution, SearchLimit) as error:
        parser.exit(1, f"{error}\n")
    print(f"{len(plan['steps'])} moves, {sum(s['kind'] == 'push' for s in plan['steps'])} pushes, "
          f"{plan['states_expanded']} states expanded, run {run_id}. Wrote {args.out}")


if __name__ == "__main__":
    main()
