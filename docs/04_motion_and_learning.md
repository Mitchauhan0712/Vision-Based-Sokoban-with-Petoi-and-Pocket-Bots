# 4. Robot motion and learning

## Commands

| Command | Meaning |
|---|---|
| `kwkF` | Walk forward |
| `kbk` | Walk backward |
| `kcrF` | Crawl forward: slower, for the last centimetres |
| `kvtL`, `kvtR` | Turn left, right |
| `kbalance` | Stand still |
| `i` | Release arm joints that were set by hand |
| `kpickF` | Grip and lift the object in front |
| `K` + data | Upload and play an own movement |

A gait runs until the next command. So a "move" is: send the gait, wait a fixed time, send `kbalance`, stand still. The stop is sent **twice**, because a lost stop once made the robot walk back two cells instead of a short step.

## The robot's moves are coarse

This is the central difficulty of the project. Measured with the camera (cells, after the perspective correction; start values of the program):

| Move | Time | Turn | Forward |
|---|---|---|---|
| walk | 0.6 s | 0° | 0.64 |
| walk on | 0.9 s | 0° | 1.08 |
| walk far | 1.2 s | -1° | 1.67 |
| crawl | 0.6 s | 0° | 0.11 |
| short back | 0.5 s | 0° | -0.30 |
| back far | 1.0 s | -3° | -1.02 |
| left | 1.2 s | -31° | -0.16 |
| right | 1.1 s | +25° | +0.38 |

Three consequences:

- **There is no step between about 0.1 and 0.6 cell.** A "long crawl" of about 0.3 cell was added; its value is still an estimate.
- **Distance is not proportional to time.** Twice the time gives 2.6 times the distance, probably because the gait needs time to get going.
- **Turning can also move the robot.** See below.

## Robots differ

| | Robot of 18 Dec (`robot2`) | Robot of 19 Dec (`robot1`) | Robot of 21 Dec (`D6`) |
|---|---|---|---|
| Right turn, 1.1 s | about 20°, **0.5 cell forward** (an arc) | about 27°, **almost on the spot** | about 36°, 0.15 cell forward |
| Long crawl, 1.2 s | not measured | about 0.3 cell | about **0.6 cell** |

Values as learned by 21 December 2026 (medians in `robots/<name>/moves_learned.json`). Using the values of one robot for the other caused about 35 useless left-right turns in one run. On 21 December the robot D6 was first driven with the values of `robot1`: its crawl went twice as far as planned and pushed the cylinder away before the grip. D6 then got its own profile (`--robot D6`), started with the moves measured in that run.

## Learning the moves

After every move the program compares the pose before and after and gets turn, forward and sideways motion.

1. **Plausible result:** stored in `robots/<name>/moves_learned.json` (the last 15 per command).
2. **Use:** the median of the last 10 replaces the start value, the more measurements, the stronger. From 4 measurements on, only measured values count. The spread is learned too.
3. **Implausible result** (roughly: more than 12° off, or more than 0.25 cell and 35 % off): logged as `UNUSUAL`, not learned. Typical causes are a foot caught on the paper edge, a push, or a lost command.
4. **Two implausible turns that agree** are not an accident: the robot moves like that, and the new value is learned. A straight step that turned the robot is never learned this way.

A clear change is used **at once**: the route is planned again with the new values. Moves made while carrying a cylinder are not learned.

## Recognising the robot

The program starts with the robot used last. The COM port is not used, because the same robot appeared on different ports. During driving, each move is compared with the stored values of all known robots:

```
misfit = (turn error / turn spread)² + (forward error / forward spread)²       (at most 9 per move)
```

The misfits are summed, with older moves counting less. If another robot fits clearly better (difference of 6 or more), the program switches to its values. `--robot NAME` sets the robot by hand and creates a new one if needed.
