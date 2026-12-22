# Vision-based Sokoban with Petoi and Pocketbot (Assignment 3)

Repository: https://github.com/Mitchauhan0712/-Vision-Based-Sokoban-with-Petoi-and-Pocket-Bots

Authors: Mitbhai Bipinkumar Chauhan, Shivam Mukeshbhai Padmani, Bibiane Tchouankam (Ostfalia); Pocketbot program by Phan Thi Diem Ly, Yanchen Lin, Jie'an Yang (NTNU).

A ceiling camera watches a 5 x 4 grid of crossings (4 x 3 squares of 9 cm). A Petoi **Bittle X V2 with robot arm** walks to a blue
cylinder, grips it and puts it down on a crossing, and plans its way around the other cylinders and the Pocketbots. The Pocketbots
push cylinders along the black lines with the program of the NTNU team.

![The Petoi lines up with cylinder 4, grips it, carries it past Pocketbot P4 and puts it down on the clicked crossing](docs/media/petoi_grab.gif)

*Run of 21 Dec 2026, about 5x speed: the Petoi grips cylinder 4 and puts it down 0.3 cm from the target crossing, while it plans around Pocketbot P4.*

| Part | Folder | Who made it |
|---|---|---|
| Petoi: vision, mapping, route planning, robot control | this folder (`*.py`), `robots/`, `docs/` | us, with the help of an AI assistant |
| Pocketbot program | `pocketbot/Assignment3_Sokoban_Runtime/` | NTNU team, Taiwan; unchanged |
| Pocketbot program adapted to our robot 4 | `pocketbot/ntnu_tuned/` | NTNU, changes by us: `pocketbot/ntnu_tuned/CHANGES.md` |
| Interface between both (markers, coordinates, move list) | `petoi_moves.py`, `docs/10_pocketbot_interface.md` | us |

The full description for the report is in **[docs/README.md](docs/README.md)**.

## Setup

Windows, Python 3.13, a USB camera above the field, the Petoi paired over Bluetooth.

```powershell
pip install -r requirements.txt
```

## Run the Petoi

```powershell
python manual.py --port COM4 --avoid --robot D6
```

- `COM4`: the Petoi's port on our laptop; `python find_port.py` shows yours. `D6`: the robot's name, its learned values are in `robots/D6/`.
- `--avoid`: plan around cylinders and Pocketbots with the robot's real shape. Without it the Petoi walks straight.
- First screen (grid check): the red dots must sit on the crossings. Click the window and press `a` or Enter.
- **Check that the green arrow points at the claw.** If the marker was put on turned, the program corrects it from the yellow arm and prints a note.

In the window:

| Key | Action |
|---|---|
| number + Enter | walk to that cylinder, grip it, park beside the field holding it |
| `p`, then click a crossing | carry it there, put it down, report how far off it landed (final status) |
| right click | choose the parking spot |
| `a` / `d` + click | add a cylinder the camera misses / delete a false one |
| `m` | carry out a move list of the Pocketbot program (start with `--moves`) |
| `x` / `q` | stop the current task / quit |

Every run writes `runs/manual_<date>_<time>/`: video, `run_log.csv` and pictures of each phase.

## When the camera was moved

```powershell
python camera_setup.py
```

Tilt the camera until the field is inside the green frame, click the four corner crossings, press Enter. It fits the grid to the
black lines (`calibration.json`, `roi.json`, `pocket_corners.json`) and measures from at least 3 standing blue cylinders where the
lens is (`camera.json`, `ground_px`). Old settings are copied to `calibration_backup/`.

## Pocketbot

See [pocketbot/README.md](pocketbot/README.md). In short: plan the board with `photo_solver.py` in the NTNU folder,
load the plan with `pocketbot_isp.py flash` from `pocketbot/ntnu_tuned/`. With the Petoi's camera:

| Program | Use |
|---|---|
| `board_photo.py` | sharp photo of the field (`board.jpg`) for the Pocketbot program |
| `pocket_record.py`, `pocket_measure.py` | film a Pocketbot run and measure its turns and drives from the marker |
| `petoi_moves.py` | show the newest move list (`petoi_relocation.json`) that the Pocketbot program wrote for the Petoi |

## Files

| File | Content |
|---|---|
| `manual.py` | the program to run: operator interface, the Petoi tasks, learning of moves and grip / put-down point |
| `pickplace.py` | robot skills used by `manual.py` (approach, grip, put down, camera window); also a self-test (`--selftest-only`) |
| `routeplan.py` | route planning with `--avoid`: state lattice over the robot's measured moves, solved by value iteration |
| `track.py` | camera, ArUco markers (Petoi 150, Pocketbots 1-8), blue cylinders, grid calibration, perspective correction |
| `petoi_io.py` | the only file that sends commands to the robot |
| `camera_setup.py`, `align_grid.py` | calibration after the camera was moved a lot / a little |
| `find_port.py`, `identify_marker.py`, `grip_test.py`, `calibrate_geometry.py`, `petoi_console.py` | set-up tools for a new robot or marker |
| `calibration.json`, `roi.json`, `camera.json`, `pocket_corners.json` | camera settings |
| `marker.json`, `motion.json`, `geometry.json` | marker of the Petoi, walk / turn values of the self-test, grip point |
| `robots/<name>/` | what each robot learned; `robots/last.json` = robot used last |
| `grip_attempts.csv` | every grip attempt with its result |
| `runs/manual_20261221_180302/` | the one recording included (see below); others were left out to keep the submission small |

`moves_learned.json`, `grip_learned.json` and `put_learned_mirror.json` in this folder are older copies; the program uses the ones in `robots/<name>/`.

## Results (real robots, 21 Dec 2026)

- **Petoi:** in the last two runs, after the camera corrections, 4 of 4 cylinders were put down 0.3 - 0.9 cm from the chosen crossing,
  with Pocketbot 4 standing on the field. Recording: `runs/manual_20261221_180302/`.
- **Pocketbot:** robot 4 solved a board with 3 caps (16 moves) once; earlier runs and the changes are in `docs/11_pocketbot_real_runs.md`.
- Failures and their causes (wrong robot values, marker put on turned, camera moved) are in `docs/08_experiments_and_results.md`.
