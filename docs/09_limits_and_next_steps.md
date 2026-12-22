# 9. Limits and next steps

## Known limits

| Limit | Effect |
|---|---|
| Few real runs with the newest version | Reliability is not proven |
| The robot's steps are coarse and vary | Placement cannot be much better than about 0.1 cell at the moment |
| The camera is the only sensor | If the marker is hidden or outside the picture, the robot is blind |
| Perspective correction for the robot only | Small remaining errors for the cylinders, which are also above the table |
| Lens distortion is not corrected | Possible errors near the edge of the picture |
| The camera sees only a strip of floor around the field | Routes around the field exist only where the marker stays in the picture. On 21 Dec, with about 1 square visible above the field, a Pocketbot at the left edge blocked every route; for the same situation with the camera tilted (about 3 squares) the planner found a route in a calculation; afterwards the real runs succeeded |
| Moving the camera changes two settings | Grid and the point under the lens must both be measured again (`camera_setup.py`). With the old lens point the robot gripped beside the cylinder |
| The front check needs the yellow arm in view | A marker that is put on turned is corrected only when the arm is clearly visible; otherwise the operator must check the green arrow |
| Feet get caught on the edge of the paper | The robot is suddenly turned by about 35°. The program can only react afterwards |
| Pocketbots with the old marker cannot be identified | Their names can swap if two of them meet. Use the numbered markers |
| Only blue cylinders are found | Caps in other colours must be added by hand (`a` + click) |
| Moving Pocketbots are not predicted | The robot only waits or steps back |
| The calculation treats the robot as a flat outline | The height of arm and cylinders is ignored |
| Some moves are still estimates | "Long crawl" and the medium turns, until they have been measured often enough |

## Suggested next steps

1. **Measure the current version.** For example 20 complete runs: 10 easy and 10 difficult targets, spread over the whole grid, always with the same robot. Record: gripped at the first attempt, put-down error, number of moves, time, touched objects. Do not touch anything before `VERIFY` is finished.
2. **Tape the edge of the paper flat**, especially on the left.
3. **Check the perspective factor:** measure the real width of the marker and the heights of marker and camera with a ruler. The result should fit 0.10.
4. **Fix the camera mount** so that it cannot be tilted by accident, and glue the Petoi marker on in the right direction.
5. **Compare the three modes** (without `--avoid`, current version, different safety margins) on the same table layouts.
6. **Correct the perspective of the cylinders** in the same way, if step 1 still shows an error that depends on the position.

## Suggested outline for the report

1. Task and set-up - pages 1 and 2
2. From the picture to the position - pages 2 and 3
3. Behaviour of the robot and learning - page 4
4. Planning and gripping - pages 5 and 6
5. Experiments, with a clear separation of real and simulated results - page 8
6. Discussion and outlook - pages 8 and 9
