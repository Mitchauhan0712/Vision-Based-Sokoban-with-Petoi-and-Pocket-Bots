"""Search pre-start Petoi cup relocations; never relocate Pocket Bots."""

import time
import math
from dataclasses import dataclass, replace
from heapq import heappush, heappop
from itertools import count

from sokoban import Board, COORDINATE_SYSTEM, NoSolution, SearchLimit, WIRE_MAX_STEPS, checked_tape, solve


class RecoveryLimit(Exception):
    pass


@dataclass(frozen=True)
class Relocation:
    kind: str
    source: list[int]
    destination: list[int]

    def instruction(self):
        return f"Petoi: move the cup from {tuple(self.source)} to {tuple(self.destination)}."

    def as_dict(self):
        return {"kind": self.kind, "from": self.source, "to": self.destination}


@dataclass(frozen=True)
class Recovery:
    moves: tuple[Relocation, ...]
    followup: dict

    def instruction(self):
        return "\n".join(f"{i}. {move.instruction()}" for i, move in enumerate(self.moves, 1))

    def as_dict(self):
        return {
            "phase": "petoi_before_pocketbot",
            "coordinate_system": COORDINATE_SYSTEM,
            "moves": [move.as_dict() for move in self.moves],
            "instruction": self.instruction(),
            "board_after_relocation": self.followup["board"],
            "direct_target_placements": sum(move.destination in self.followup["board"]["goals"] for move in self.moves),
            "verified_followup_moves": len(self.followup["steps"]),
            "verified_followup_pushes": sum(step["kind"] == "push" for step in self.followup["steps"]),
            "pocketbot_preview": self.followup,
        }


def find_relocation(board, timeout=30.0, max_layouts=20000):
    """Minimize target placements first, then Petoi move count.

    Every edge is a single cup pick-and-place onto a currently empty junction.
    Pocket Bot positions stay fixed, and a follow-up must include a push.
    A bounded/inconclusive search is never described as proof of impossibility.
    """
    if not math.isfinite(timeout) or timeout <= 0 or max_layouts <= 0:
        raise ValueError("Petoi search limits must be positive")
    deadline = time.monotonic() + timeout
    open_cells = set(range(board.cols * board.rows)) - board.walls - set(board.robots)
    initial = board.cups
    # Lexicographic search: minimize direct placements on goals FIRST, then
    # total Petoi moves. A higher target-count tier may not be explored while
    # any lower tier has an inconclusive Pocket Bot search.
    serial = count()
    queue = [(0, 0, 0, next(serial), initial, ())]
    best = {initial: (0, 0, 0)}
    expanded = 0
    inconclusive_target_count = None
    winning_tier = None
    candidates = []

    def result_or_limit():
        if candidates:
            return min(candidates, key=lambda item: item[0])[1]
        raise RecoveryLimit("Petoi search budget reached; target necessity/solvability is not established.")

    while queue:
        targets, depth, distance, _, cups, moves = heappop(queue)
        if best[cups] != (targets, depth, distance):
            continue
        if winning_tier is not None and (targets, depth) > winning_tier:
            return min(candidates, key=lambda item: item[0])[1]
        if inconclusive_target_count is not None and targets > inconclusive_target_count:
            raise RecoveryLimit("Lower-target searches were inconclusive; direct target placement is not proven necessary.")
        if time.monotonic() >= deadline or expanded >= max_layouts:
            return result_or_limit()
        expanded += 1
        if moves and set(cups) != board.goals:
            try:
                plan = solve(replace(board, cups=cups).as_dict(),
                             timeout=max(.001, min(.75, deadline - time.monotonic())), max_states=40000)
                pushes = sum(step["kind"] == "push" for step in plan["steps"])
                if pushes and len(plan["steps"]) <= WIRE_MAX_STEPS:
                    checked_tape(plan)
                    winning_tier = targets, depth
                    candidates.append(((pushes, len(plan["steps"]), distance), Recovery(moves, plan)))
                elif pushes:
                    inconclusive_target_count = targets
            except NoSolution:
                pass
            except SearchLimit:
                inconclusive_target_count = targets
        if winning_tier is not None:
            continue
        occupied = set(cups)
        for source in cups:
            for destination in sorted(open_cells - occupied):
                changed = tuple(sorted(destination if node == source else node for node in cups))
                x, y = board.xy(source)
                tx, ty = board.xy(destination)
                priority = (targets + int(destination in board.goals), depth + 1,
                            distance + abs(x-tx) + abs(y-ty))
                if changed in best and best[changed] <= priority:
                    continue
                if changed not in best and len(best) >= max_layouts:
                    # Do not discard layouts and then claim that target moves
                    # are necessary. Report the bound explicitly instead.
                    return result_or_limit()
                best[changed] = priority
                path = (*moves, Relocation("cup", [x,y], [tx,ty]))
                heappush(queue, (*priority, next(serial), changed, path))
    if candidates:
        return min(candidates, key=lambda item: item[0])[1]
    if inconclusive_target_count is not None:
        raise RecoveryLimit("Some Pocket Bot searches were inconclusive; no proof of impossibility.")
    raise NoSolution("No Petoi cup-relocation sequence leaves a solvable board with Pocket Bot pushes.")


def analyze_scene(scene, allow_petoi=True):
    """Return a drive plan or a verified pre-start Petoi sequence."""
    try:
        plan = solve(scene)
    except NoSolution:
        if not allow_petoi:
            raise NoSolution("Pocket Bot-only phase: no solution. Petoi assistance is disabled.")
        return None, find_relocation(Board.read(scene))
    checked_tape(plan)
    return plan, None
