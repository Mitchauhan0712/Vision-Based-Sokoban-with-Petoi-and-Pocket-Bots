# Pocketbot part

| Folder / file | What it is | Who made it |
|---|---|---|
| `Assignment3_Sokoban_Runtime/` | Original Pocketbot program: detection, solver, robot firmware, flash tools | NTNU team, Taiwan (Phan Thi Diem Ly, Yanchen Lin, Jie'an Yang). Unchanged |
| `ntnu_tuned/` | Copy of that program with the changes that made it work on our robot 4 | NTNU, **changes by us**: see `ntnu_tuned/CHANGES.md` |
| `Demo_Pocketbots/`, `Sokoban_markers_A4.pdf`, report `.docx` | Demo pictures, marker sheet, their report | NTNU team |

The motor and sensor drivers inside the NTNU package come from the manufacturer Midnight Make.
Our changes and measurements were made with the help of an AI assistant.

## Use

Plan a board: start `photo_solver.py` in the original folder. Tag family: `DICT_4X4_50`.
Load a plan into robot 4 (programmer connected, robot switched on, wheels off the table):

```powershell
cd pocketbot\ntnu_tuned; python pocketbot_isp.py flash --plan run\robot4\plan.json --robot 4
```

| Plan in `ntnu_tuned/run/` | Board |
|---|---|
| `robot4` | 3 caps, 16 moves. Solved on the real field on 21 Dec 2026 |
| `after_petoi` | 4 cylinders after the Petoi has moved two of them, 7 moves. Start: `docs/figures/start_after_petoi.jpg` |

`run/robot4/backups/` holds the program that was on the robot before. Results: `docs/11_pocketbot_real_runs.md`. Interface: `docs/10_pocketbot_interface.md`.
