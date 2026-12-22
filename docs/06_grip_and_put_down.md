# 6. Gripping and putting down

## Preparing the arm

Any direct command to joints 0 to 3 (arm and claw) makes the firmware **hold** these angles, also during walking and `kbalance`. A claw left open then touched the next cylinder before the grip. So before every approach the program sends `i` (release) and `kbalance` (fold the arm).

## Close-range alignment

When the cylinder is straight ahead on a free lane, a second, smaller table takes over. It works like the route planner, but its state is only **where the object is seen from the robot**: ahead and sideways, in steps of 0.05 cell. It knows 17 moves, from "walk far" down to turns of about 3°.

The goal is a window around the grip point:

| | Ahead (cells) | Sideways |
|---|---|---|
| Grip | about 1.89 to 2.05 | ±0.11 |
| Put-down | learned point ±0.08 | ±0.10 |

Extra rules, each added after a real failure:

| Rule | Failure it prevents |
|---|---|
| Line up first, then walk (no walking at more than about 5° error) | Leaving the free lane |
| Never turn away from the object | A large right turn swept the claw into a neighbour |
| No step that could pass the grip point | Walking into the cylinder |
| Only moves that really help; check the typical errors against neighbours | Back-and-forth movements, brushing others |
| More than 28° off: drive to a free lane again | 30 useless small moves after a foot was caught |
| After 8 moves, accept 0.05 cell more tolerance | Endless fine adjustment |

## Where the grip works

![Grip results against distance](figures/04_grip_distance.png)

*28 real grip attempts from before the correction was installed. Top: distance as the camera showed it. Bottom: the same attempts with the corrected distance. Vertical position has no meaning.*

Uncorrected, hits and misses lie on top of each other. Corrected, three of the six misses stand out at 1.4 to 1.6 cells: the robot was much too close. Held grips lie between 1.74 and 2.07 cells, on average at 1.97. All three "too close" misses come from the same run, so this is a strong hint but not a statistical proof.

## Grip and check

1. Stand still for 2 seconds.
2. Send `kpickF` and wait 8 seconds. Any other command would interrupt the movement.
3. Step back, as far as the camera picture allows.
4. Look: the grip **counts as held** if the cylinder is within 0.45 cell of where it should hang, or if it has moved more than 0.35 cell from its old place and is within 0.75 cell of the claw.
5. If it failed: try again at a changed distance (0, -0.15, +0.12, -0.28 cell), at most four times. If the cylinder was pushed more than 0.8 cell, stop and tell the operator.

## The "mirror" put-down

The firmware's own `kputF` lifted the arm before opening, so the cylinder fell. The solution is `kpickF` **played backwards**, with the joint angles taken from the firmware source. If gripping lifts the cylinder from a certain place, the reverse movement sets it down near there.

| Step | Arm | Claw | Body |
|---|---|---|---|
| 1 | folded | closed | stands |
| 2 | lowered slowly | closed | bows forward |
| 3 | lowered | **opens** | bowed |
| 4 | lifts out | open | leans back |
| 5 | raised | open | stands |
| 6 | raised | closes, high above the cylinder | stands |
| 7 | folded | closed | stands |

The seven frames (16 joint angles plus speed and pause) are uploaded with the firmware's `K` command. They are in `petoi_io.py`, `MIRROR_PUT_ROWS`.

## Learning the two points

- **Grip point:** mean of the last 10 confirmed grips, only if the cylinder stood within 0.25 / 0.20 cell of the expected point.
- **Put-down point:** mean of the last 10 landings, measured **right after the release**, before the robot moves.

The robot then stands so that the learned put-down point lies on the chosen crossing. After releasing, it backs away before turning, so that the claw does not hit the cylinder.

## Sources

- Petoi robot arm guide: <https://guide.petoi.com/extensible-modules/robot-arm.md>
- Firmware: <https://github.com/PetoiCamp/OpenCatEsp32> (`src/InstinctBittleESP_arm.h`, `src/skill.h`, `src/reaction.h`)
