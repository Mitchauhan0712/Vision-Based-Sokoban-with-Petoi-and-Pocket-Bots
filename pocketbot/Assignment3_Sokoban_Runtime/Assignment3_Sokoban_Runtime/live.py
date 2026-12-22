"""Live board recognition, Sokoban planning and camera-based goal verification."""

import argparse
import json
from pathlib import Path

import cv2 as cv
import numpy as np

from petoi_recovery import RecoveryLimit, analyze_scene
from sokoban import (Board, COORDINATE_SYSTEM, HEADINGS, NoSolution, SearchLimit,
                     checked_tape, normalize_coordinates, write_json)

from recognition import PITCH, MARGIN, detect_robots
from cup_detection import cup_mode, shape_centers
HUES = {
    "red": [(0, 12), (165, 179)], "orange": [(13, 30)], "green": [(38, 87)],
    "blue": [(88, 138)], "yellow": [(23, 36)],
}
INK = (20, 225, 255)
WINDOW = "Pocket Bot Sokoban"


def project(points, matrix):
    values = np.asarray(points, dtype=np.float32).reshape(-1, 1, 2)
    return cv.perspectiveTransform(values, matrix).reshape(-1, 2)


class Vision:
    def __init__(self, config):
        config = self.config = normalize_coordinates(config)
        self.cols, self.rows = config["cols"], config["rows"]
        if min(self.cols, self.rows) < 2:
            raise ValueError("calibration requires at least two rows and two columns")
        self.robot_ids = set(config.get("robot_ids", []))
        self.dynamic_robots = "robot_ids" not in config
        self.cap_ids = set(config.get("cap_tag_ids", []))
        self.petoi_id = config.get("petoi_tag_id")
        if (not self.dynamic_robots and not self.robot_ids) or self.robot_ids.intersection(self.cap_ids):
            raise ValueError("robot_ids and cap_tag_ids must be disjoint, with at least one robot")
        if self.petoi_id in self.robot_ids | self.cap_ids:
            raise ValueError("Petoi must use a distinct marker ID")
        self.cap_mode = cup_mode(config)
        self.cap_colors = set(config.get("cap_colors", []))
        if self.cap_colors.difference(HUES):
            raise ValueError("unknown cap color")
        if self.cap_mode == "color" and not self.cap_ids and not self.cap_colors:
            raise ValueError("configure cap_colors or cap_tag_ids")
        self.expected = config.get("cup_count")
        if self.expected is not None and (not 1 <= self.expected <= 10 or len(self.cap_ids) > self.expected):
            raise ValueError("cup_count must be 1 to 10 and include all cap_tag_ids")
        self.snap = config.get("max_node_distance", 0.30)
        if not 0 < self.snap < 0.5:
            raise ValueError("max_node_distance must be between 0 and 0.5")
        self.heading_tolerance = config.get("heading_tolerance_deg", 27)
        if not 0 < self.heading_tolerance < 45:
            raise ValueError("heading_tolerance_deg must be between 0 and 45")
        name = self.marker_dictionary = config.get("marker_dictionary", "Auto")
        dictionary = cv.aruco.getPredefinedDictionary(
            getattr(cv.aruco, "DICT_4X4_50" if name == "Auto" else name)
        )
        self.detector = cv.aruco.ArucoDetector(dictionary)
        self.matrix = None

    def calibrate(self, corners):
        points = np.asarray(corners, dtype=np.float32)
        if points.shape != (4, 2) or not np.isfinite(points).all() \
                or not cv.isContourConvex(points) or cv.contourArea(points) < 250:
            raise ValueError("select four different outer junctions in walking order")
        if cv.contourArea(points, oriented=True) <= 0:
            raise ValueError("click NW, NE, SE, SW clockwise")
        edge_x, edge_y = MARGIN + PITCH * (self.cols - 1), MARGIN + PITCH * (self.rows - 1)
        ground = np.float32([(MARGIN, MARGIN), (edge_x, MARGIN),
                             (edge_x, edge_y), (MARGIN, edge_y)])
        self.corners = points
        self.matrix = cv.getPerspectiveTransform(points, ground)
        self.inverse = np.linalg.inv(self.matrix)
        self.size = (edge_x + MARGIN, edge_y + MARGIN)

    def grid_position(self, pixel):
        """Rectified OpenCV pixels (y down) to continuous logical grid (y up)."""
        x, image_y = (np.asarray(pixel, dtype=float) - MARGIN) / PITCH
        return np.array([x, self.rows - 1 - image_y])

    def rectified_position(self, node):
        x, y = node
        return np.array([x, self.rows - 1 - y], dtype=float) * PITCH + MARGIN

    def cell(self, pixel):
        normalized = self.grid_position(pixel)
        node = np.rint(normalized).astype(int)
        x, y = node.tolist()
        if (0 <= x < self.cols and 0 <= y < self.rows
                and np.linalg.norm(normalized - node) <= self.snap):
            return [x, y]
        return None

    def image_position(self, node):
        rectified = self.rectified_position(node)
        return tuple(np.rint(project([rectified], self.inverse)[0]).astype(int).tolist())

    def colors(self, rectified):
        hsv = cv.cvtColor(rectified, cv.COLOR_BGR2HSV)
        saturation = self.config.get("cap_min_saturation", 100)
        mask = np.zeros(hsv.shape[:2], dtype=np.uint8)
        for color in self.cap_colors:
            for low, high in HUES[color]:
                mask |= cv.inRange(hsv, (low, saturation, 65), (high, 255, 255))
        mask = cv.morphologyEx(mask, cv.MORPH_CLOSE, np.ones((5, 5), np.uint8))
        contours, _ = cv.findContours(mask, cv.RETR_EXTERNAL, cv.CHAIN_APPROX_SIMPLE)
        for contour in contours:
            moment = cv.moments(contour)
            area = moment["m00"]
            _, _, width, height = cv.boundingRect(contour)
            if 0.025 * PITCH**2 <= area <= 0.65 * PITCH**2 and area >= 0.45 * width * height:
                yield np.array([moment["m10"] / area, moment["m01"] / area])

    def cup_centers(self, rectified, excluded=()):
        """Shared cap recognition for photo, live review and goal monitoring."""
        occupied = set(map(tuple, excluded))
        if self.cap_mode == "color":
            candidates = self.colors(rectified)
        else:
            candidates = shape_centers(rectified, self, occupied, use_color=self.cap_mode == "auto")
        seen = set(occupied)
        offgrid = []
        for center in candidates:
            grid = self.grid_position(center)
            if not (-.38 <= grid[0] <= self.cols-.62 and -.38 <= grid[1] <= self.rows-.62):
                continue
            node = self.cell(center)
            if node is not None:
                if tuple(node) not in seen:
                    seen.add(tuple(node))
                    yield center
            elif all(np.linalg.norm(center-other)>.34*PITCH for other in offgrid) and all(
                    np.linalg.norm(grid-np.asarray(p))>.45 for p in occupied):
                offgrid.append(center)
                yield center

    def observe(self, frame):
        rectified = cv.warpPerspective(frame, self.matrix, self.size)
        robot_observations, tag_cups = {}, {}
        problems, petoi = [], None
        robot_points = []
        ids = None
        unknown = set()
        if self.marker_dictionary == "Auto":
            decoded = detect_robots(frame, self, self.corners, "Auto", self.petoi_id, self.cap_ids, unknown)
            for pos in sorted(unknown):
                problems.append(f"unresolved marker at {pos}; use photo_solver.py for manual review")
            for tag_id, bot in decoded.items():
                center = self.rectified_position(bot["pos"])
                if tag_id == self.petoi_id:
                    petoi = dict(id=tag_id,pixel=self.image_position(bot["pos"]),pos=bot["pos"])
                    problems.append("Petoi overlaps the selected field")
                elif tag_id in self.cap_ids:
                    tag_cups[tag_id] = center
                elif self.dynamic_robots or tag_id in self.robot_ids:
                    robot_points.append(center)
                    offset = self.config.get("marker_heading_offsets", {}).get(str(tag_id), 0)
                    robot_observations[tag_id] = dict(bot, heading=HEADINGS[(HEADINGS.index(bot["heading"])+offset)%4])
        else:
            corners, ids, _ = self.detector.detectMarkers(cv.cvtColor(frame, cv.COLOR_BGR2GRAY))
        if ids is not None:
            for raw, tag_id in zip(corners, ids.ravel().tolist()):
                points = project(raw.reshape(4, 2), self.matrix)
                center = points.mean(axis=0)
                node = self.cell(center)
                if tag_id == self.petoi_id:
                    petoi = {"id": tag_id, "pixel": raw.reshape(4, 2).mean(axis=0).tolist(),
                             "pos": node}
                    grid = self.grid_position(center)
                    if -0.45 <= grid[0] <= self.cols - 0.55 and -0.45 <= grid[1] <= self.rows - 0.55:
                        problems.append("Petoi overlaps the selected field")
                elif tag_id in self.cap_ids:
                    if tag_id in tag_cups:
                        problems.append(f"duplicate cup marker {tag_id}")
                    tag_cups[tag_id] = center
                elif self.dynamic_robots or tag_id in self.robot_ids:
                    robot_points.append(center)
                    front = (points[0] + points[1] - points[2] - points[3]) / 2
                    angle = np.degrees(np.arctan2(front[0], -front[1])) % 360
                    quarter = int(round(angle / 90))
                    if (node is None or abs(angle - quarter * 90) > self.heading_tolerance
                            or tag_id in robot_observations):
                        problems.append(f"robot {tag_id} not aligned or duplicated")
                        continue
                    offset = self.config.get("marker_heading_offsets", {}).get(str(tag_id), 0)
                    robot_observations[tag_id] = {"id": tag_id, "pos": node,
                                                  "heading": HEADINGS[(quarter + offset) % 4]}
        if self.cap_ids.difference(tag_cups):
            problems.append("missing cup marker")
        cup_centers = list(tag_cups.values())
        ignored_centers = [*cup_centers, *robot_points]
        excluded = {tuple(node) for center in ignored_centers
                    if (node := self.cell(center)) is not None} | unknown
        if petoi and petoi.get("pos") is not None:
            excluded.add(tuple(petoi["pos"]))
        cup_centers.extend(self.cup_centers(rectified, excluded))
        cups = []
        for center in cup_centers:
            grid = self.grid_position(center)
            if not (-0.38 <= grid[0] <= self.cols - 0.62 and -0.38 <= grid[1] <= self.rows - 0.62):
                continue
            node = self.cell(center)
            if node is None:
                problems.append("cup between junctions")
            else:
                cups.append(node)
        if self.expected is not None and len(cups) != self.expected:
            problems.append(f"cups {len(cups)}/{self.expected}")
        if not self.dynamic_robots and set(robot_observations) != self.robot_ids:
            problems.append("missing Pocket Bot marker")
        scene = {"coordinate_system": COORDINATE_SYSTEM,
                 "cols": self.cols, "rows": self.rows, "cups": sorted(cups),
                 "robots": list(robot_observations.values())}
        for key in ("walls", "goals"):
            if key in self.config:
                scene[key] = self.config[key]
        try:
            if not problems:
                scene = Board.read(scene).as_dict()
        except ValueError as error:
            problems.append(str(error))
        overlay = frame.copy()
        goals = scene.get("goals", [])
        for y in range(self.rows):
            for x in range(self.cols):
                pos = self.image_position([x, y])
                if [x, y] in goals:
                    cv.circle(overlay, pos, 12, (70, 225, 70), 2)
                cv.circle(overlay, pos, 3, INK, -1)
        for center in cup_centers:
            point = tuple(np.rint(project([center], self.inverse)[0]).astype(int).tolist())
            cv.circle(overlay, point, 9, (40, 120, 255), 2)
        for robot in scene["robots"]:
            x, y = self.image_position(robot["pos"])
            cv.putText(overlay, f"R{robot['id']} {robot['heading']}", (x + 7, y - 7),
                       cv.FONT_HERSHEY_SIMPLEX, 0.52, (255, 155, 50), 2)
        if petoi is not None:
            point = tuple(np.rint(petoi["pixel"]).astype(int).tolist())
            cv.putText(overlay, "Petoi", point, cv.FONT_HERSHEY_SIMPLEX, 0.6, INK, 2)
        return scene, problems, overlay


def save_plan(out, scene, plan, overlay):
    _, run_id, _ = checked_tape(plan)
    out.mkdir(parents=True, exist_ok=True)
    write_json(out / "scene.json", scene)
    if not cv.imwrite(str(out / "observation.png"), overlay):
        raise OSError("could not save the camera observation")
    write_json(out / "plan.json", plan)
    return run_id


def draw_relocation(overlay, vision, move):
    start = vision.image_position(move.source)
    end = vision.image_position(move.destination)
    cv.circle(overlay, start, 9, (190, 35, 185), 2)
    cv.arrowedLine(overlay, start, end, (190, 35, 185), 3, tipLength=.24)
    cv.circle(overlay, end, 9, (190, 35, 185), 2)


def draw_relocations(overlay, vision, moves):
    for i, move in enumerate(moves, 1):
        draw_relocation(overlay, vision, move)
        x, y = vision.image_position(move.destination)
        cv.putText(overlay, str(i), (x+5, y-5), cv.FONT_HERSHEY_SIMPLEX, .65, (190,35,185), 2)


def save_recovery(out, scene, recovery, overlay):
    out.mkdir(parents=True, exist_ok=True)
    write_json(out / "petoi_relocation.json", {"original_board": scene, **recovery.as_dict()})
    if not cv.imwrite(str(out / "petoi_observation.png"), overlay):
        raise OSError("could not save the annotated Petoi relocation")


def draw_status(overlay, lines):
    for index, line in enumerate(lines):
        location = (8, 23 + index * 22)
        cv.putText(overlay, line, location, cv.FONT_HERSHEY_SIMPLEX, 0.52, (0, 0, 0), 4)
        cv.putText(overlay, line, location, cv.FONT_HERSHEY_SIMPLEX, 0.52, (255, 255, 255), 1)


def run(args, config):
    config = normalize_coordinates(config, require_marker=True)
    vision = Vision(config)
    if args.still:
        if "corners_px" not in config:
            raise ValueError("--still requires corners_px in the config")
        frame = cv.imread(str(args.still))
        if frame is None:
            raise OSError(f"could not read {args.still}")
        if config.get("frame_size") not in (None, [frame.shape[1], frame.shape[0]]):
            raise ValueError("image size differs from the saved calibration")
        vision.calibrate(config["corners_px"])
        scene, problems, overlay = vision.observe(frame)
        if problems:
            raise ValueError(", ".join(problems))
        plan, recovery = analyze_scene(scene)
        if recovery:
            draw_relocations(overlay, vision, recovery.moves)
            save_recovery(args.out, scene, recovery, overlay)
            print(recovery.instruction())
            print(f"Verified follow-up: {len(recovery.followup['steps'])} moves. Recheck the board after all relocations.")
            return
        run_id = save_plan(args.out, scene, plan, overlay)
        print(f"Run {run_id}. Detected a valid board and planned {len(plan['steps'])} moves.")
        return

    # Both interactive entry points must share the review and phase-lock UI.
    from photo_solver import start_gui
    start_gui(args.source, config)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", type=Path, required=True)
    parser.add_argument("--source", default="0", help="camera index or video path")
    parser.add_argument("--still", type=Path, help="process one calibrated image without the GUI")
    parser.add_argument("--out", type=Path, default=Path("run"))
    args = parser.parse_args()
    try:
        config = json.loads(args.config.read_text(encoding="utf-8-sig"))
        run(args, config)
    except (OSError, KeyError, ValueError, AttributeError, NoSolution, SearchLimit, RecoveryLimit, cv.error) as error:
        parser.exit(1, f"{error}\n")


if __name__ == "__main__":
    main()
