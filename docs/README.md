# Petoi helper: how it works

A Petoi **Bittle X V2 with robot arm** helps the Pocketbots. When a cylinder is stuck, the Petoi walks to it, picks it up, parks beside the grid, and later puts it down on a crossing the operator clicks. One overhead camera is the only sensor. A Python program on a laptop makes all decisions and sends short commands to the robot over a serial (Bluetooth) port.

These pages describe the concepts, the algorithms and the measured results, so that a report can be written from them. They describe the code as of **21 December 2026**. Pages 1 - 9 were written on 19 December and updated on 22 December with the changes of 21 December: numbered Pocketbot markers, the robot D6, checking the front with the arm, the tilted camera and the point under the lens (pages 1 - 4, 7 - 11).

![The scene with the grid coordinates](figures/01_scene_and_coordinates.png)

*The working picture. Orange: the calibrated grid, origin at the top-left crossing, x to the right, y down. Numbers = cylinders, P1/P2 = Pocketbots.*

## Pages

| Page | Content |
|---|---|
| [1. System overview](01_system_overview.md) | Parts, data flow, the mission step by step |
| [2. Vision and calibration](02_vision_and_calibration.md) | What the camera detects, how the grid is calibrated and checked |
| [3. Coordinates and distances](03_coordinates_and_distances.md) | How every distance is computed, the perspective correction, worked examples |
| [4. Robot motion and learning](04_motion_and_learning.md) | What the commands really do, how the program learns this, how it recognises a robot |
| [5. Route planning](05_route_planning.md) | The planning algorithm with `--avoid`, its cost function, the older planner |
| [6. Gripping and putting down](06_grip_and_put_down.md) | Close-range alignment, grip check, the "mirror" put-down |
| [7. Decisions and priorities](07_decisions_and_parameters.md) | What the program prefers when it has a choice, and all important parameters |
| [8. Experiments and results](08_experiments_and_results.md) | Real measurements, simulations, what was tried and why it changed |
| [9. Limits and next steps](09_limits_and_next_steps.md) | What is not proven, known weak points |
| [10. Interface to the Pocketbots](10_pocketbot_interface.md) | Move list and markers of the NTNU team, who did what |
| [11. Pocketbot: real runs](11_pocketbot_real_runs.md) | What we changed, what happened, photo of the success |

## The main ideas in short

1. **Closed loop.** The robot makes one short move, stops, the camera looks, and the program decides again. The robot itself reports nothing about its position.
2. **Everything is measured in grid cells** (1 cell = 9 cm). This makes the numbers independent of the camera zoom.
3. **Plan with what the robot really does.** Its steps are coarse and inexact. The planner uses moves measured by the camera, with their typical errors.
4. **Learn from every run.** Moves, grip point and put-down point are corrected by measurement and stored per robot.
5. **Correct the perspective.** The robot's marker sits above the table and is therefore seen too far out. Correcting this explained most of the put-down errors.

## For the report: please note

- **Real and simulated results are different things.** Every result in these pages says which one it is. The simulator was written for this project and uses the same measurements as the planner, so its success rates are optimistic.
- The newest version has only a few runs on the real robot. [Page 8](08_experiments_and_results.md) lists them.
- The figures are made from recorded data by `python docs/make_figures.py`. The numbers behind them are in `docs/data/`.

## Glossary

| Term | Meaning |
|---|---|
| Cell | Distance between two neighbouring grid lines, 9 cm |
| Crossing | Point where two grid lines meet. The grid has 4 x 3 cells, so 5 x 4 crossings |
| Pose | Position and heading of the robot: `(x, y, heading)` |
| Ahead / sideways | Distance along the robot's heading / to its right, from the marker centre |
| Grip point | Where a cylinder must stand, seen from the robot, so that the grip works |
| Lane | The straight way to the grip point that must be free |
| Skill | A movement stored in the robot's firmware, e.g. `kpickF` |
| Standoff | A pose from which the robot only needs to walk straight in |
