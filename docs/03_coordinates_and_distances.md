# 3. Coordinates and distances

## Table coordinates

- Origin: the top-left crossing. x to the right, y **down**.
- Unit: grid cells. 1 cell = 9 cm.
- Heading: 0° = to the right, 90° = down, increasing clockwise as seen in the picture.

## Distance between two points

```
distance = sqrt((x2 - x1)² + (y2 - y1)²)
```

## Ahead and sideways

For gripping, the plain distance is not enough. The program splits it into a part along the heading `h` and a part to the robot's right. With the robot at `(x, y)` and the object at `(ox, oy)`:

```
dx = ox - x          dy = oy - y

ahead    =  dx * cos(h) + dy * sin(h)
sideways = -dx * sin(h) + dy * cos(h)        (+ = to the robot's right)
```

![The robot's own coordinate frame](figures/03_robot_frame.png)

*Outline of the robot as the planner uses it, with the grip point and the put-down point.*

**Worked example** (run 19 Dec 15:20, put-down). Robot at (0.137, -0.107), heading 31.4°. The cylinder landed at (1.90, 0.96).

```
dx = 1.763,  dy = 1.067,  cos(h) = 0.854,  sin(h) = 0.521
ahead    =  1.763*0.854 + 1.067*0.521 = 2.06 cells
sideways = -1.763*0.521 + 1.067*0.854 = -0.01 cells
```

## How far must the robot turn?

```
direction to the object = atan2(dy, dx)
turn = direction - atan2(offset, ahead) - h        (brought into -180° ... +180°)
```

`offset` is the sideways position of the grip point. With the perspective correction it is practically 0.

## Perspective correction of the robot marker

### The problem

The homography is valid only for points **on the table**. The robot's marker is several centimetres higher. The camera sees it along a slanted line, so it appears farther from the point `G` directly under the camera than it really is.

![Perspective error and its correction](figures/02_perspective_correction.png)

*Left: the cause. Middle and right: where 14 put-downs landed, seen from the robot, before and after the correction.*

### The correction

With `M` = seen position, marker height `a` and camera height `c`:

```
k = a / c
true position = G + (M - G) * (1 - k)
```

Here `k = 0.10` (file `camera.json`). `G` is the point of the table directly under the lens. The heading does not change.

**Where is G?** Until 19 December the camera looked straight down, so `G` was taken as the point under the centre of the picture, about (1.18, 2.77) cells. On 21 December the camera was unplugged, put back and tilted; the centre of the picture was then no longer above `G`, and the Petoi's position was off by about 0.15 cell (1.4 cm) - enough to grip beside the cylinder. Since then `G` is measured and stored in `camera.json` as `ground_px` (pixel in the full picture):

- **From the cylinders.** A standing cylinder is seen leaning away from `G`: its outline is stretched along the line to `G`. The program draws this line for every cylinder and takes the point closest to all of them (weighted least squares). Leaving out one cylinder at a time must change the result by less than 120 pixels.
- **From the last setup.** Tilting the camera hardly moves the lens, so the old `G` on the table is converted into the new picture. This is used when fewer than 3 cylinders are seen.

On 21 December both ways agreed within 29 pixels, (953, 546) and (939, 571); the mean (946, 558) is used. On the grid this is (1.47, 2.80) cells, close to the (1.18, 2.77) of 19 December, which fits a lens that did not move much.

**Worked example** (run 19 Dec 14:53). The marker was seen at (3.965, -1.111), heading 147.9°. The cylinder landed at (1.91, 0.37).

```
true x = 1.18 + (3.965 - 1.18) * 0.9 = 3.69
true y = 2.77 + (-1.111 - 2.77) * 0.9 = -0.72

landing seen from the robot:   before 2.53 ahead, -0.17 sideways
                               after  2.09 ahead, +0.02 sideways
```

### How k was found

The put-down movement is always the same, so the cylinder should always land at the same place *relative to the robot*. The recorded landings did not. A least-squares fit to 15 put-downs, with one landing point per series of runs and one common `k`, gave:

| | Without correction | With `k` |
|---|---|---|
| Fitted `k` | - | 0.10 |
| Mean prediction error, leave-one-out | 0.17 cell | **0.10 cell** |
| Landing point of the three series (ahead / sideways) | 2.25 / +0.20, 2.06 / +0.20, 2.31 / +0.10 | 2.09 / +0.05, 2.08 / -0.02, 2.05 / +0.02 |

"Leave-one-out" means that each put-down was predicted from the others, so the result is not just a better fit because of an extra parameter. After the correction, all series agree.

**Second hint:** the marker appears 5.55 cm wide. If its real width is 5.0 cm, that is also 10 %. The real width has not been measured with a ruler yet.

**Limits:** `k` depends on the camera height and must be measured again if that changes. The cylinders' tops are also above the table; their smaller error is not corrected.
