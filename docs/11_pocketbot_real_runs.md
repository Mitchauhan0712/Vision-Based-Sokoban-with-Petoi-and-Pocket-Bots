# 11 Pocketbot: real runs on 21 Dec 2026

Board: 3 caps at (1,1), (2,1), (3,1), robot 4 at (0,1) facing right, goals (0,0), (1,0), (2,0). Plan: 16 moves, 5 pushes, made by the solver of the NTNU team.
The program is the NTNU original with changes by us (`pocketbot/ntnu_tuned/CHANGES.md`).

![All three caps on their goals](figures/pocketbot_success_20261221.jpg)

| Version | Change | Result |
|---|---|---|
| NTNU original | - | 2 runs filmed. Failed after the first push: a right turn was about 124 degrees instead of 90 |
| 1 | turn times for this robot (left 0.85 s, right 0.73 s) | stopped at move 10 |
| 2 | shorter push (35 % instead of 50 %) | caps closer to the goals, stopped at move 10 (3 red blinks) |
| 3 | lower darkness limit for crossings on the border | stopped at move 10 again: not enough |
| 4 | border crossing also counts at the learned time | 3 runs: all 16 moves but the last cap slipped off (not filmed); 15 moves; 10 moves |
| 5 | steering no longer pauses beside the line; right turn 0.70 s | **1 run: all 3 caps on their goals**, 0.10 - 0.17 cell (0.9 - 1.5 cm) off |

Measured with the ceiling camera: `pocket_record.py` films the run, `pocket_measure.py` reads the marker in every picture.

**Limits:** version 5 has succeeded in one run, on one board, with one robot. That run was not filmed; the photo shows the result.
Several robots with infrared, and the Petoi moving a cap first, have not been tried on the real field.
