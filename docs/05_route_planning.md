# 5. Route planning (`--avoid`)

## The task

Find a way to a pose from which the robot only has to walk straight to the cylinder, without touching anything, without leaving the camera picture, and with as few moves as possible.

Two things make this special:

- The robot is **long**: 0.84 cell behind the marker, 1.56 ahead (1.76 with a cylinder), but only 0.61 to each side. A circle around it would be far too large at the sides or too small at the claw.
- Its **moves are coarse and inexact** ([page 4](04_motion_and_learning.md)).

## The method

The planner is a **state lattice with measured motion primitives, solved by value iteration**.

| Term | Here |
|---|---|
| State | Robot pose: x, y in steps of 0.25 cell, heading in steps of 15° |
| Motion primitives | 10 real moves of this robot, e.g. "walk far", "right bit" |
| Uncertainty | Every move has three possible results: as expected (50 %), or too much / too little by its typical spread (25 % each) |
| Value `V(state)` | Expected cost from this pose to the goal; about 1 per move, plus risk |

For every state, the best value is computed again and again until it no longer changes:

```
V(s) = min over all moves m of [ cost(s, m) + sum over results s' of p(s') * V(s') ]
V(goal) = 0
```

This is the Bellman equation of a Markov decision process. Values between the raster points are interpolated (x, y and heading).

**Result:** a table that gives the best next move for *every* pose. When a move ends somewhere else than expected, the robot simply looks up the new pose. A new table is needed only if an object has moved more than 0.12 cell or the robot's learned moves have changed. The calculation takes about 0.5 to 3 seconds and runs in the background.

![Expected cost and planned route](figures/05_route_planning.png)

*The table of 19 Dec, 15:33, solved by the planner. Light = close to the goal. Black line: the expected route around the top, 14 moves. The expected cost at the start is 24, more than the 14 moves, because it also contains the risk of the narrow passage at the top. This is a plan, not a recorded drive. The white areas have no safe pose.*

## Cost function

```
cost(s, m) = 1 + 0.15 * seconds  +  0.5 * pose cost half-way  +  expected pose cost at the end
```

| Situation of a pose | Pose cost |
|---|---|
| Touches an object | 25 |
| Inside the safety margin (cylinder 0.12, Pocketbot 0.25 cell) | 2 to 6 |
| Closer than 0.40 cell | up to 0.5 |
| Near the edge of the allowed area | up to 0.7 |
| Up to 0.25 cell outside the allowed area | 4 |
| Farther outside | 25 |

So the planner prefers few moves, but it accepts a detour to avoid risk.

**Distance to an object.** The robot's outline is two rectangles (body and arm). The object's centre is converted to the robot's coordinates; the distance to the nearest rectangle minus the object's radius is the clearance. Radii: cylinder 0.22, Pocketbot 0.35 cell.

## Goals

A pose is a goal if all of this is true:

- The object is straight ahead within 16° and 0.1 to 3.5 cells beyond the grip distance.
- The straight lane to the object is free (0.08 cell).
- There is room for the grip movement itself (box up to 2.30 cells ahead, 0.48 to each side).
- The robot can back out 1.5 cells afterwards.
- The grip pose is inside the camera picture.

All such poses are goals at the same time; the planner finds the cheapest one. If the robot already stands in a goal pose, no route is planned at all. That makes **easy targets** quick.

## Safety rules while driving

- Before each move, the expected motion is checked against the outline. If it would touch something, the next best move is taken.
- If the marker disappears, the last move is undone.
- If the first expected cost is 28 or more, the route is refused. The program then leaves out one object at a time and reports which one blocks the way.
- A limit on the number of moves (at least 20, otherwise 2.5 times the expected cost plus 8) stops endless attempts.
- If a moving Pocketbot comes close, the robot waits or steps back.

## Why this method

| Alternative | Why not |
|---|---|
| A\* on a map with a round robot | Used in the first version. The shape is wrong and headings are ignored |
| Hybrid-A\* | Made for vehicles that steer like a car |
| Sampling-based control (MPPI) | Made for continuous control; this robot only makes separate, coarse steps |
| **State lattice** | Uses the robot's own moves and its real outline. Recommended by the Nav2 documentation for robots with unusual shapes |

Nav2 itself was not used, because it needs ROS 2. The version here is an own, small implementation in NumPy.

## The older planner (without `--avoid`)

Without `--avoid` the program uses A\* on a 0.1-cell map, smooths the path, and follows it with a look-ahead point of 0.7 cell. In that mode the obstacle list is empty, so the robot goes straight.

## Sources

- Nav2, Smac Planner: <https://docs.nav2.org/configuration/packages/configuring-smac-planner.html>
- Macenski et al., *Open-Source, Cost-Aware Kinematically Feasible Planning for Mobile and Surface Robotics*: <https://arxiv.org/abs/2401.13078>
