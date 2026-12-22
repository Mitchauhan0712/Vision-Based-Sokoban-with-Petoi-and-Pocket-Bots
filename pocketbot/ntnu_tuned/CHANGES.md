# Tuned copy of the NTNU Pocket Bot program

This is the program of the NTNU team (`../Assignment3_Sokoban_Runtime`), with a few changes **by us**. The original is untouched.

| File | Change |
|---|---|
| `robot_tuning.json` | new: turn times and push length for each robot number |
| `firmware/main.c` | uses these times. Without them it turns 1000 ms, as in the original |
| `boundary_plan.py`, `firmware/main.c`, `firmware/motion_control.h` | along the border of the field a crossing is accepted at a lower darkness, if two sensors see black. If it is not seen at all, it counts at the learned arrival time while the line is visible. Reason: robot 4 missed the crossing (4,1) in every run (3 red blinks). The NTNU report describes the same problem |
| `firmware/navigation.h`, `adaptive_control.h`, `boundary_control.h` | the steering pauses only when both side sensors see black, not one. Reason: on film the robot swung 20 degrees left and right and arrived crooked. In a small model of the robot it arrives 3 to 5 times straighter |
| `firmware/adaptive_model.h` | a crossing is accepted from 60 % of the learned time (was 75 %) |
| `build_firmware.py`, `pocketbot_isp.py` | put the times into the .hex file; look for the tools in the original folder; output folder `hex_tuned` |

Why: turns are timed. On our robot 4, 1000 ms was about 124 degrees to the right instead of 90 (measured with `pocket_record.py`).
The push is shorter too (35 % of a cell time instead of 50 %), because caps ended about 2 cm behind the goal.
A robot without an entry in `robot_tuning.json` uses the original times.
