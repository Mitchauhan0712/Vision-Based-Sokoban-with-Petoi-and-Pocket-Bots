# 2. Vision and calibration

## What is detected

The camera picture is cropped (`roi.json`) and zoomed so that one grid cell is about 120 pixels wide. All size limits below are relative to the cell, so they work at any zoom.

| Object | Method (OpenCV) | Accepted if |
|---|---|---|
| **Petoi** | ArUco marker, dictionary `DICT_ARUCO_ORIGINAL`, ID 150, sub-pixel corners | Correct ID and at least 0.25 cell wide. If it is not found, the picture is tried again at 0.79, 0.65 and 1.5 times the size |
| **Cylinder** | Blue colour in HSV (hue 95-130, saturation >= 60, value >= 90), then contour | Area 0.03-0.45 cell² and circularity `4*pi*area/perimeter²` >= 0.70, or (for a frayed edge) the convex outline round >= 0.90 and filled >= 0.90 |
| **Pocketbot with a number** | ArUco 4x4_50, numbers 1-8 (marker sheet of the NTNU team), only perfect readings | Side 0.18-0.55 cell. Top edge = front |
| **Pocketbot, old marker** | Adaptive threshold, contour tree: a dark square containing exactly one bright area | Side 0.22-0.50 cell, nearly square, bright area 10-55 % |

The old Pocketbot markers are not readable as ArUco codes. They are found by shape only, so two of them cannot be told apart. The numbered markers of the NTNU team give number, position and heading. A numbered Pocketbot that is hidden stays an obstacle for 60 s.

Checked on 21 Dec 2026 without the robots: number and heading correct on 4 of 4 NTNU photos, 36 of 36 markers pasted into a real camera picture found, no false Pocketbot in 50 frames of real runs. The height of the Pocketbot marker is not corrected (see the perspective correction), so its position can be a little off far from the picture centre.

**Why the extra rules (21 Dec 2026).** The marker was missed at some picture sizes (6 of 13 tested sizes, found at another size in 13 of 13). A cylinder seen from the side has a frayed edge and fell just below 0.70; with the outline rule, 275 pictures of earlier runs lost no cylinder and gained many real ones that had been missed. Empty squares of the grid were sometimes read as ArUco number 0 or 1023: these numbers are ignored.

**Mirror images.** Below the field the camera sees a glass wall that mirrors robots and cylinders. The crop (`roi.json`) ends at the white skirting board above it.

**Robot heading.** The marker's "up" direction (middle of the top edge minus middle of the bottom edge) is converted to table coordinates. `marker.json` stores the angle between the marker and the claw; here it is 0 degrees.

## Making the detection stable

- **Several pictures per measurement.** Four pictures are averaged after two old ones are dropped. Headings are averaged as vectors (sine and cosine), so 359 and 1 degree give 0, not 180. An object must appear in at least two of the pictures.
- **Object memory.** Each cylinder keeps its number:
  - A detection within 0.5 cell of a known cylinder is the same one.
  - A cylinder that disappears and reappears within 1.3 cells was pushed and keeps its number.
  - A new cylinder needs three sightings.
  - A hidden one is remembered for 60 seconds.
- **The carried cylinder** is always the selected one, so no other number can jump onto it.

## Calibration: from pixels to the table

The calibration is a **homography** `H`, a 3 x 3 matrix that maps points of one plane to another:

```
[u]       [px]
[v] = H * [py]        x = u / w,   y = v / w      (centimetres on the table)
[w]       [ 1]
```

It is computed from four known points, the outer crossings of the grid: (0,0), (36,0), (36,27) and (0,27) cm. Dividing by 9 gives grid cells. `H` refers to the *uncropped* camera picture, so changing the crop does not require a new calibration.

**Assumption:** the camera has no noticeable lens distortion. It is not corrected separately.

### How to calibrate

Needed only when the camera or the paper has moved. Usual way since 21 December 2026:

```powershell
python camera_setup.py
```

1. A live picture with a green frame: tilt the camera until the field lies inside, so that about 3 squares of floor are visible above the field.
2. Click the four corner crossings. The program then moves the corners until the black dashes of the print lie under the grid lines: at 279 test points between the crossings it must be dark, beside them bright. On 21 December 97 - 99 % of the points fit.
3. It measures the point under the lens (see [page 3](03_coordinates_and_distances.md#perspective-correction-of-the-robot-marker)) and saves `calibration.json`, `roi.json`, `pocket_corners.json` and `camera.json`. Old files are copied to `calibration_backup/`.

`python align_grid.py --save` does step 2 alone, for a camera moved only a little. The older way, with an empty grid:

```powershell
python track.py --camera 0
```

| Key | Action |
|---|---|
| `r` | Choose the crop: much floor on all sides, but nothing the robot cannot walk on |
| `a` | Find the grid automatically |
| `c` | By hand: click the four outermost crossings, then type `9` (cell size in cm) in the terminal |
| `g` | Show or hide the red control dots |
| `Esc` | Quit. The result is already saved in `calibration.json` |

- **Automatic (`a`).** Finds the L-shaped corner marks and the crosses, tests which combination fits a 4 x 3 grid, and combines up to 40 pictures. It is accepted only if at least 8 pictures agree within 8 pixels.
- **By hand (`c`).** The clicks may start at any corner. The program tests all orders, counts how many crossings land on real black marks, and then moves the corners onto the nearest marks.

### How the calibration is checked

1. **By eye:** red dots are drawn on the crossings at every start. The operator accepts with `a`.
2. **Distance of the lines:** along every grid line the program looks for the darkest point across the line. The median distance is the error. A good value is about 0.04 cell (4 mm). This works even when cylinders cover the crossings.
3. **Shift by a whole cell:** then crossings still seem to fit, but one outer line lies on no black line. This is tested separately and gives a red warning.

Checks 2 and 3 were added after real problems: a false alarm of 1.05 cells caused by covered crossings, and an unnoticed shift of exactly one cell.

## The Petoi marker

ArUco original, number 150, settings in `marker.json` (`front_offset_deg` 0). It must lie on the robot like this:

![Petoi marker 150](figures/petoi_marker_150.jpg)

On 21 Dec 2026 it was put on turned by 90 and by 180 degrees; the robot then "sees" its front on the wrong side. Check before every run that the green arrow points at the claw. At some picture sizes the marker was not read (6 of 13 tested); the program now also tries other sizes (13 of 13).

**Check of the front with the arm.** On 21 Dec 2026 at 17:19 the Petoi hit Pocketbot 4: the marker was on turned by 90 degrees, so the route was planned downwards while the robot walked to the right. Now the program also looks where the yellow arm points (pixels 1.15 to 1.8 cells from the marker). If it disagrees with the marker by a quarter turn in 12 of 15 pictures, the direction is corrected and a note is printed. Tested on recordings: 165 clear pictures, largest deviation 28 degrees, no wrong correction; in the recording of the crash the correction comes before the first step.
