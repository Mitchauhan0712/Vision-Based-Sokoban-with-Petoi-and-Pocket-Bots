# 8. Experiments and results

**"Real"** means measured on the table with the camera. **"Simulated"** means the simulator written for this project.

## Real: accuracy of the put-down

Error = distance between the landing and the nearest crossing, measured right after the release, "mirror" put-down only.

| | Number | Median | Largest |
|---|---|---|---|
| Before the perspective correction | 14 | 0.22 cell (1.9 cm) | 0.39 cell (3.5 cm) |
| After it | **2** | 0.10 cell (0.9 cm) | 0.11 cell (1.0 cm) |

Two measurements after the correction are far too few for a conclusion. They only fit the expectation.

*Do not use the `VERIFY` values of all runs without checking the video.* In two runs they show more than 1 cell, because the cylinder was removed by hand before the check and the program then measured a neighbour. The data in `data/landings.csv` do not have this problem.

## Real: the last runs of 21 Dec 2026 (robot D6, Pocketbot 4 on the field, planning with `--avoid`)

| Run | Result |
|---|---|
| 17:02 | failed: values of another robot were used, the cylinder was pushed |
| 17:06 | 1 cylinder moved as shown in the final picture, 0.7 cm from the crossing |
| 17:19 | failed: marker turned by 90 degrees, Pocketbot hit ([cause and fix](02_vision_and_calibration.md#the-petoi-marker)) |
| 17:32 | next cylinder: no free route, because the camera did not see enough floor above the field |
| 17:50 | failed: lens position not updated after tilting the camera, grip beside the cylinder |
| 17:53 | **2 of 2 cylinders moved**: 0.4 and 0.9 cm |
| 18:03 | **2 of 2 cylinders moved**: 0.3 and 0.4 cm |

After the last correction all 4 put-downs were within 1 cm. This is one robot, one field and one afternoon: a good sign, not a success rate.

## Real: gripping

- `grip_attempts.csv` contains 47 attempts. In 38 of them the camera check said "held".
- These attempts cover many program versions and at least two robots, so 38 of 47 is **not** the success rate of the current version.
- For 28 attempts before the correction, position and distance could be reconstructed: 22 held, 6 missed ([figure](06_grip_and_put_down.md#where-the-grip-works)).

## Real: the latest run with a difficult target

Run of 19 Dec, 15:33, cylinder 9, reachable only around the top of the grid: the cylinder was gripped at the first attempt, 120 seconds after the start of the program. About 50 seconds were lost with useless turns, because the program used the stored moves of another robot. This was changed afterwards (recognising the robot). **The changed version has not been run on the real robot yet.**

## Simulated: effect of the latest changes

The simulated robot has the measured moves, random errors, lost stop commands and feet that get caught on the paper edge.

| Situation | Before | After |
|---|---|---|
| Starting with the stored moves of the *wrong* robot: cylinder placed | 29 of 35 | 39 of 41 |
| Starting with the right ones | 45 of 50 | 46 of 50 |
| Runs that touched another object (wrong / right moves) | 3 of 35 / 0 of 50 | 1 of 41 / 1 of 50 |

**Why these numbers are optimistic:** planner and simulator use the same outline of the robot and similar move data. Earlier simulated success rates were not reached on the real table, because the simulator did not yet know an effect (for example, that a right turn can be an arc). Real runs always decide.

## How the solution developed

Each step came from watching a real run, usually from its video and log.

| Observed on the real robot | Cause | Solution |
|---|---|---|
| Cylinder pushed away before the grip | Arm held at old angles, claw open | Release and fold the arm before each approach |
| Cylinder dropped when put down | `kputF` opens in the air | `kpickF` played backwards |
| Landing 0.25 cell too far | Assumed to be the same as the grip point | Learn the landing point |
| A Pocketbot was numbered as a cylinder | Both markers went into one list | Cylinders by colour, Pocketbots by shape |
| Robot moved back and forth for 80 s | Planner expected turns on the spot, but the right turn was an arc | Plan with measured moves |
| Too many small moves | Planned steps the robot cannot make; new plan after every step | State lattice with real moves, one table for all poses |
| Drove away although it was almost at the cylinder | Wrong step length in the collision check | Close-range alignment with small moves |
| Walked into the cylinder | Length of the long step was estimated, not measured | Measure all moves, learn continuously |
| Put-down error depended on place and direction | Marker seen from an angle | Perspective correction |
| "No free route" although there was one | Camera crop cut off the necessary floor | Larger crop; program names the obstacle |
| Useless turning in the latest run | Moves of another robot, chosen by COM port | Recognise the robot by its movement |

**The common lesson:** most errors came from an assumption that had not been measured. Every assumption that was replaced by a measurement made the system better.

## Data for own analyses

| File | Content |
|---|---|
| `data/landings.csv` | 16 put-downs with robot pose, landing, and values before and after the correction |
| `data/grips.csv` | 28 grips with seen and corrected distance |
| `../grip_attempts.csv` | All grip attempts |
| `../runs/*/run_log.csv` | Every step of every run with time and robot pose |

**Careful:** robot positions in logs before 19 Dec, 15:20 are **not** corrected for perspective. Later ones are. Use the formula on [page 3](03_coordinates_and_distances.md) before comparing them.
