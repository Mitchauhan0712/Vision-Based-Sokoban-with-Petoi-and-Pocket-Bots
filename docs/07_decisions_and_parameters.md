# 7. Decisions and priorities

## What the program prefers

When there is a choice, these rules apply in this order:

1. **The operator's command comes first.** `x` stops everything at once.
2. **Stay visible.** Without the marker the robot is blind, so goals outside the safe camera area are not allowed and the edge costs extra.
3. **Touch nothing.** Touching costs 25 moves in the plan and is checked again before every step.
4. **Few moves.** Among safe routes, the one with the lowest expected number of moves wins.
5. **Keep some distance.** With equal length, the route with more space wins.

| Question | Decision |
|---|---|
| From which side to approach? | Every side with a free lane is allowed; the cheapest to reach wins |
| Plan a route or go straight? | Straight, if the robot already stands on a free lane facing the object |
| Which move near the cylinder? | The one that leads to the grip window with the fewest expected moves |
| Adjust again or grip? | Grip as soon as the cylinder is in the window; after 8 moves accept 0.05 cell more |
| Neighbour too close for the best small move? | First look for a good move with 0.05 cell of space, then without extra space, then a small detour. Drive away only as the last resort |
| Where to park? | Any visible place at least 0.8 cell beside the paper and 0.25 cell from everything; the nearest in moves wins |
| Which crossing is meant? | The one nearest to the click |
| Which measured values to trust? | The newest 10. A move that does not fit is learned only if it happens twice in the same way |
| No route? | Refuse, say which object blocks the way, do not push through |

## Important parameters

All distances in grid cells. The values are in the code, so check there if something has changed since 21 December 2026.

### Geometry

| Parameter | Value | Where |
|---|---|---|
| Cell size | 9 cm | `calibration.json` |
| Perspective factor `marker_k` | 0.10 | `camera.json` |
| Point under the lens `ground_px` | (946, 558) px = (1.47, 2.80) cells, 21 Dec | `camera.json` |
| Body: behind / ahead / half width | 0.84 / 0.75 / 0.61 | `routeplan.py`, `BODY` |
| Arm: ahead / half width | 1.56 (1.76 with cylinder) / 0.33 | `ARM`, `ARM_HELD` |
| Space for the grip: ahead / half width | 2.30 / 0.48 | `SKILL_BOX` |
| Radius of a cylinder / Pocketbot | 0.22 / 0.35 | `CYL_R`, `BOT_R` |
| Grip point, `robot1` | 1.97 ahead, 0.00 sideways | `robots/robot1/geometry.json` |
| Put-down point, `robot1` | 2.05 ahead, 0.00 sideways | same file |
| Grip point / put-down point, `D6` | 2.00 / 2.04 ahead, -0.08 / -0.05 sideways (learned on 21 Dec) | `robots/D6/geometry.json` |

### Planning

| Parameter | Value | Where |
|---|---|---|
| Safety margin, cylinder / Pocketbot | 0.12 / 0.25 | `MARGIN`, `MARGIN_BOT` |
| Comfort distance | 0.40 | `COMFORT` |
| Raster | 0.25 cell, 24 headings | `MoveField`, `NTH` |
| Cost of touching | 25 | `TOUCH` |
| Refuse a route from | expected cost 28 | `manual.py`, `drive_route` |
| Plan again when an object moved | 0.12 | `drive_route` |

### Gripping

| Parameter | Value | Where |
|---|---|---|
| Smallest grip distance | 1.88 | `pickplace.py`, `grip_min` |
| Standing still before the grip | 2 s | `pre_grip_settle_s` |
| Waiting for `kpickF` / the put-down | 8 s / 6 s | `grip_skill_s`, `MIRROR_PUT_SECONDS` |
| Changed distances for retries | 0, -0.15, +0.12, -0.28 | `grip_retry_shifts` |
| Standing still after a move, normal / near the object | 0.6 s / 1.2 s | `settle_s`, `final_settle_s` |
| Placement counts as OK up to | 0.40 | `verify_tol` |

## Which file stores what

| File | Content |
|---|---|
| `calibration.json` | The homography from pixels to the table |
| `roi.json` | The camera crop |
| `camera.json` | The perspective factor and the point under the lens |
| `pocket_corners.json` | The four corner crossings in the picture (used by the Pocketbot tools) |
| `calibration_backup/` | Old camera settings, written by `camera_setup.py` |
| `marker.json` | Which marker is on the robot, and its direction |
| `robots/<name>/geometry.json` | Grip and put-down point of one robot |
| `robots/<name>/moves_learned.json` | What its moves really do |
| `robots/<name>/grip_learned.json`, `put_learned_mirror.json` | The last grips and landings |
| `grip_attempts.csv` | Every grip attempt |
| `runs/manual_<time>/` | Video, log and pictures of every run |
