# 1. System overview

## Parts

| Part | Role |
|---|---|
| Petoi Bittle X V2 + arm | Walks, grips, carries. Has an ArUco marker (ID 150) on its back |
| Overhead camera, 1920 x 1080 | The only sensor |
| Paper grid, 4 x 3 cells of 9 cm | Reference for all positions |
| Cylinders with a blue top | Objects to move |
| Pocketbots | Other robots on the grid: numbered ArUco markers 1 - 8 of the NTNU team (older ones: a square black frame) |
| Laptop with Python (OpenCV, NumPy, pySerial) | Vision, planning, control |

## Software

| File | Task |
|---|---|
| `manual.py` | The main program: operator window, mission logic, close-range alignment, learning |
| `pickplace.py` | Camera class, basic robot movements, grip check, the older planner |
| `track.py` | Detection of markers, cylinders and grid; calibration |
| `routeplan.py` | Route planner and close-range decision table |
| `petoi_io.py` | The only file that talks to the robot; the put-down movement |
| `petoi_moves.py` | Reads the move list that the Pocketbot program writes for the Petoi ([page 10](10_pocketbot_interface.md)) |
| `camera_setup.py`, `align_grid.py` | Calibration after the camera was moved a lot / a little ([page 2](02_vision_and_calibration.md)) |
| `grip_test.py`, `identify_marker.py`, `find_port.py`, `petoi_console.py`, `calibrate_geometry.py` | Set-up tools |
| `board_photo.py`, `pocket_record.py`, `pocket_measure.py` | Photo of the field for the Pocketbot program; filming and measuring Pocketbot runs |

## Data flow

```mermaid
flowchart LR
    C[Camera picture] --> D[Detect marker, cylinders, Pocketbots]
    D --> T[Convert pixels to grid cells]
    T --> P[Correct the perspective of the robot marker; check its front with the arm]
    P --> S[Robot pose and object map]
    S --> N[Choose the next move]
    N --> R[One short command to the robot]
    R --> W[Stop and stand still]
    W --> C
    S --> L[Learn: what did the last move really do?]
    L --> N
```

This is **closed-loop control with the camera in the loop**. One cycle takes roughly two seconds.

## The mission

| Phase | What happens |
|---|---|
| APPROACH | Fold the arm, plan a route, drive to a pose from which the cylinder is straight ahead on a free lane |
| GRIP | Line up with small moves, stand still, run `kpickF`, step back, check with the camera that the cylinder came along |
| PARK | Drive to a free place beside the paper and wait, holding the cylinder |
| CARRY | The operator clicks a target; it is snapped to the nearest crossing. Drive to a pose facing it |
| PLACE | Line up, run the "mirror" put-down |
| RETREAT | Measure where the cylinder landed, before the robot moves |
| PARK, VERIFY | Drive away, measure the final position |

## What the operator decides

The operator chooses the cylinder (number + Enter), the target (`p` + click) and, if wanted, the parking place (right-click). `x` stops the task. Everything else is automatic.

The everyday command, run from the project folder:

```powershell
python manual.py --port COM4 --avoid --robot D6
```

`--avoid` switches on the planner of [page 5](05_route_planning.md). Without it the robot drives straight and does not look out for other objects. `--robot D6` chooses the stored values of the robot used on 21 December ([page 4](04_motion_and_learning.md)). The port depends on the laptop: `python find_port.py` lists it.
