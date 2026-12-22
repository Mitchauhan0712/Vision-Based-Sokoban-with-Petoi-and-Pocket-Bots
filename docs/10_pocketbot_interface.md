# 10 Interface to the Pocketbots of the NTNU team

The Pocketbot program (`pocketbot/Assignment3_Sokoban_Runtime`) is the work of the NTNU team. The Petoi program, and the connection described here, is ours. We changed nothing in their code.

## Who does what

1. Their program photographs the board and plans the pushes.
2. If the Pocketbots cannot solve the board alone, it writes `petoi_relocation.json`: which cylinder the Petoi must move, and where to.
3. **Our program reads this list and carries it out.** The Pocketbots stand still during this phase.
4. The Petoi leaves the grid. Their program takes a new photo and makes the final plan. After that the Petoi does not help any more.

## How to use it

```powershell
python petoi_moves.py
```

shows the newest list without camera or robot.

```powershell
python manual.py --port COM13 --moves
```

loads it. Check the orange arrows in the picture, then press `m`. `x` stops; `m` goes on with the next open move.

## Agreed data

| Item | NTNU | Petoi program |
|---|---|---|
| Crossings | 5 x 4, (0,0) = bottom-left, y up | 5 x 4, (0,0) = top-left, y down |
| Conversion | | `y_petoi = 3 - y`, x is the same |
| Pocketbot marker | ArUco 4x4_50, number = robot | numbers 1-8 are read |
| Petoi marker | must not stand on the grid when they take a photo | ArUco original, 150 |
| Accepted error of a cylinder | 0.30 cell | a put-down worse than 0.28 cell stops the list |

Both programs must see the board the same way up: in their program, "bottom" must be the side that is at the bottom of the Petoi's camera picture.

## Safety checks (`petoi_moves.py`)

Before every move the cylinders and Pocketbots seen by our camera are compared with the list.

- The board fits the state after k moves: move k+1 is next. So the program can be stopped and started again.
- It fits no state (old list, wrong corner order, moved cylinder): the Petoi does not start, and the difference is shown.
- A put-down that the camera cannot see, or that is too far off, stops the list. It never goes on blindly.
- `--moves` switches on planning around cylinders and Pocketbots (`--avoid`). A Pocketbot whose marker cannot be read is avoided at the place given in the list.

## Results

| Test (21 Dec 2026, simulation) | Result |
|---|---|
| Random boards that need the Petoi, lists made by the NTNU planner, 1-3 moves | 34 of 38 lists finished. In 20 of the 38, the marker of Pocketbot 1 was made unreadable |
| Finished, but the board was wrong | 0 |
| Petoi touched a Pocketbot | 0 |
| The other 4 | stopped with a message: no free route (2), claw could not be lined up (1), cylinder hidden under the arm at the start (1) |
| Normal use without a list, compared with the version before | 36 of 36 missions identical |

**Not yet tested with the real Petoi and real Pocketbots.** The simulated Petoi is an assumption based on measured runs.
