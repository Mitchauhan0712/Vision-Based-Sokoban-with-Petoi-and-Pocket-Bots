"""Select a picture, calibrate its playing field, and solve a photographed board."""

import argparse
import gc
import json
import os
import tempfile
import tkinter as tk
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
from tkinter import filedialog, messagebox, simpledialog, ttk

import cv2 as cv
import numpy as np

from live import HEADINGS, MARGIN, PITCH, Vision, draw_relocations, project, save_plan, save_recovery
from sokoban import Board, COORDINATE_SYSTEM, default_goals, normalize_coordinates
from recognition import DICTIONARIES, detect_robots
from cup_detection import CUP_MODES, MODE_KEYS, cup_mode
from petoi_recovery import RecoveryLimit, analyze_scene
from sokoban import NoSolution, SearchLimit
import pocketbot_isp as isp

HERE = Path(__file__).resolve().parent
COLORS = ("Blue", "Red", "Orange", "Green", "Yellow")
HEAD = {"North": "N", "East": "E", "South": "S", "West": "W"}
BACKGROUND = "#eef3ee"


class PhotoSolver:
    def __init__(self, root, camera=None, config=None):
        self.root = root
        self.camera = camera
        self.capture = None
        self.streaming = False
        self.last_key = None
        self.stable_frames = 0
        self.detect_at = 0
        self.pending = None
        self.frame_revision = 0
        self.detected_revision = None
        self.pending_revision = None
        self.locked = False
        self.selected = None
        self.petoi = None
        self.config = normalize_coordinates(config or {})
        self.frame = self.view = self.vision = self.future = self.result_dir = None
        self.recovery = None
        self.transfer_active = False
        self.hex_ready = False
        self.uploaded_ids = set()
        self.corners, self.cups, self.goals, self.robots = [], [], [], {}
        self.unknown_robots = set()
        self.offgrid_cups = []
        self.selected_offgrid = None
        self.auto_goals = "goals" not in self.config
        self.cols, self.rows = tk.StringVar(value=str(self.config.get("cols", 5))), tk.StringVar(value=str(self.config.get("rows", 4)))
        self.cup_detection = tk.StringVar(value=next(label for label,key in MODE_KEYS.items() if key == cup_mode(dict(self.config, cap_detection=self.config.get("cap_detection", "auto")))))
        self.color = tk.StringVar(value=(self.config.get("cap_colors") or ["blue"])[0].title())
        self.dictionary = tk.StringVar(value=self.config.get("marker_dictionary", DICTIONARIES[0]))
        self.petoi_id = tk.StringVar(value=str(self.config.get("petoi_tag_id") if self.config.get("petoi_tag_id") is not None else ""))
        self.robot_id, self.heading = tk.StringVar(value="1"), tk.StringVar(value="North")
        self.mode = tk.StringVar(value="edit")
        self.status = tk.StringVar(value="Choose a board photo to get started.")
        self.pool = ThreadPoolExecutor(max_workers=1)
        self.setup()

    def setup(self):
        root = self.root
        root.title("Pocket Bot Sokoban - Detection Review")
        root.geometry("1200x820")
        root.minsize(900, 740)
        root.protocol("WM_DELETE_WINDOW", self.close)
        root.option_add("*Font", ("Segoe UI", 10))
        style = ttk.Style(root)
        style.theme_use("clam")
        style.configure("TFrame", background=BACKGROUND)
        style.configure("TLabel", background=BACKGROUND, foreground="#162c33")
        style.configure("Title.TLabel", font=("Segoe UI", 20, "bold"))
        style.configure("TRadiobutton", background=BACKGROUND)
        style.configure("TLabelframe", background=BACKGROUND, padding=8)
        style.configure("TLabelframe.Label", background=BACKGROUND)
        style.configure("TButton", padding=(9, 6))
        style.configure("Primary.TButton", background="#14635a", foreground="white")
        style.map("Primary.TButton", background=[("active", "#115249"), ("disabled", "#839693")])
        outer = ttk.Frame(root, padding=15)
        outer.pack(expand=True, fill="both")
        ttk.Label(outer, text="Pocket Bot Sokoban | Detection Review", style="Title.TLabel").pack(anchor="w", pady=(0, 10))
        body = ttk.Frame(outer)
        body.pack(expand=True, fill="both")
        side = ttk.Frame(body)
        side.pack(side="right", fill="y", padx=(12, 0))
        self.canvas = tk.Canvas(body, background="#263838", highlightthickness=0)
        self.canvas.pack(side="left", expand=True, fill="both")
        self.canvas.bind("<Configure>", self.draw)
        self.canvas.bind("<Button-1>", self.click)
        ttk.Button(side, text="1  Open / Refresh Camera" if self.camera is not None else "1  Choose Photo",
                   command=self.refresh_camera if self.camera is not None else self.open_photo).pack(fill="x", pady=(0, 6))
        if self.camera is not None:
            ttk.Button(side, text="Freeze Frame & Review", command=self.freeze_camera).pack(fill="x", pady=(0, 6))
        cfg = ttk.Labelframe(side, text="2  Set grid size and mark four corners")
        cfg.pack(fill="x", pady=(0, 8))
        ttk.Label(cfg, text="Columns").grid(row=0, column=0, sticky="w")
        ttk.Entry(cfg, width=3, textvariable=self.cols).grid(row=0, column=1)
        ttk.Label(cfg, text="Rows").grid(row=0, column=2, padx=4)
        ttk.Entry(cfg, width=3, textvariable=self.rows).grid(row=0, column=3)
        ttk.Label(cfg, text="Cup Detection").grid(row=1, column=0, sticky="w", pady=4)
        selector = ttk.Combobox(cfg, values=CUP_MODES, width=17, textvariable=self.cup_detection,
                                state="readonly")
        selector.grid(row=1, column=1, columnspan=3, sticky="w")
        ttk.Label(cfg, text="Cup Color").grid(row=2, column=0, sticky="w", pady=4)
        self.color_selector = ttk.Combobox(cfg, values=COLORS, width=12, textvariable=self.color)
        self.color_selector.grid(row=2, column=1, columnspan=3, sticky="w")
        selector.bind("<<ComboboxSelected>>", self.cup_mode_changed)
        self.update_color_selector()
        ttk.Label(cfg, text="Tag family").grid(row=3, column=0, sticky="w", pady=4)
        ttk.Combobox(cfg, values=DICTIONARIES, width=19, textvariable=self.dictionary,
                     state="readonly").grid(row=3, column=1, columnspan=3, sticky="w")
        ttk.Label(cfg, text="Petoi tag (optional)").grid(row=4, column=0, sticky="w")
        ttk.Entry(cfg, width=8, textvariable=self.petoi_id).grid(row=4, column=1, columnspan=3, sticky="w")
        ttk.Button(cfg, text="Reset Corners", command=self.clear_corners).grid(row=5, column=0, sticky="ew")
        ttk.Button(cfg, text="Detect Again", command=self.detect).grid(row=5, column=1, columnspan=3, sticky="ew")
        pieces = ttk.Labelframe(side, text="3  Review detections and targets")
        pieces.pack(fill="x", pady=(0, 8))
        for row, (label, value) in enumerate((
            ("Toggle Goal", "goal"), ("Add Cup", "cup"), ("Add / Update Robot", "robot"),
            ("Select / Edit Robot", "edit"), ("Move Object", "move"), ("Delete Object", "erase"),
            ("Mark Petoi", "petoi")
        )):
            ttk.Radiobutton(pieces, text=label, value=value, variable=self.mode, command=self.reset_selection).grid(row=row, column=0, sticky="w")
        ttk.Label(pieces, text="Robot ID").grid(row=1, column=1, padx=(6, 0))
        ttk.Entry(pieces, width=5, textvariable=self.robot_id).grid(row=1, column=2)
        ttk.Label(pieces, text="Heading").grid(row=2, column=1, padx=(6, 0))
        ttk.Combobox(pieces, values=tuple(HEAD), width=7, textvariable=self.heading,
                     state="readonly").grid(row=2, column=2)
        ttk.Button(pieces, text="Auto Targets", command=self.reset_goals).grid(row=7, column=0, columnspan=3, sticky="ew", pady=(4,0))
        self.solve_button = ttk.Button(side, text="4  Confirm & Solve", command=self.start_solve, style="Primary.TButton")
        self.solve_button.pack(fill="x")
        self.output_button = ttk.Button(side, text="Open Output Folder", command=self.open_output)
        self.output_button.pack(fill="x", pady=(6, 0))
        self.output_button.state(["disabled"])
        transfer = ttk.Frame(side)
        transfer.pack(fill="x", pady=(6, 0))
        self.export_button = ttk.Button(transfer, text="Export HEX", command=self.export_firmware)
        self.export_button.pack(side="left", expand=True, fill="x")
        self.upload_button = ttk.Button(transfer, text="Upload to Pocket Bot", command=self.upload_firmware)
        self.upload_button.pack(side="left", expand=True, fill="x", padx=(4,0))
        self.export_button.state(["disabled"])
        self.upload_button.state(["disabled"])
        self.board_summary = tk.StringVar(value="No detections yet.")
        ttk.Label(side, textvariable=self.board_summary, wraplength=325, justify="left").pack(fill="x", pady=(8, 2))
        ttk.Button(side, text="Start New Task (reset phase)", command=self.new_task).pack(fill="x", pady=(6, 0))
        ttk.Label(outer, textvariable=self.status, wraplength=900).pack(anchor="w", pady=(10, 0))

    def update_color_selector(self):
        self.color_selector.configure(state="readonly" if self.cup_detection.get() == "Specific Color" else "disabled")

    def cup_mode_changed(self, _event=None):
        self.update_color_selector()
        if self.future is not None or self.locked:
            return
        if self.vision is not None:
            self.streaming = False
            self.detected_revision = None
            self.status.set("Cup detection mode changed. Click Detect Again to review the new detections.")

    def reset_selection(self):
        if self.vision is not None and self.streaming:
            self.freeze_camera()
        self.selected = None
        self.selected_offgrid = None
        self.draw()

    def new_task(self):
        if self.future is not None:
            return
        if not messagebox.askyesno("New task", "Have all Pocket Bots stopped? Start a NEW task and reset Petoi permission?", parent=self.root):
            return
        self.locked = False
        self.pending = None
        self.pending_revision = None
        self.solve_button.state(["!disabled"])
        self.clear_corners()
        if self.camera is not None:
            self.refresh_camera()
        else:
            self.open_photo()

    def refresh_camera(self):
        if self.future is not None:
            return
        if self.capture is None:
            self.capture = cv.VideoCapture(self.camera)
        if not self.capture.isOpened():
            self.capture.release()
            self.capture = None
            messagebox.showerror("Camera", "Cannot open camera/video source.", parent=self.root)
            return
        if self.streaming:
            return
        self.streaming = True
        self.last_key = None
        self.stable_frames = 0
        self.detect_at = 0
        self.status.set("Pocket Bot phase locked. Monitoring goals." if self.locked else "Live camera: mark four corners, then wait for stable recognition or freeze a frame.")
        self.camera_tick()

    def camera_tick(self):
        if not self.streaming:
            return
        ok, frame = self.capture.read()
        if not ok:
            self.streaming = False
            self.status.set("Camera stopped supplying frames.")
            return
        if self.frame is not None and self.frame.shape != frame.shape:
            self.corners = []
            self.vision = None
        if self.frame is None and self.config.get("frame_size") in (None, [frame.shape[1], frame.shape[0]]) and len(self.config.get("corners_px", [])) == 4:
            self.corners = self.config["corners_px"].copy()
        self.frame = frame
        self.frame_revision += 1
        self.detect_at += 1
        if len(self.corners) == 4 and self.detect_at % 5 == 0 and not self.locked:
            if self.detect():
                key = (tuple(sorted(tuple(p) for p in self.cups)),
                       tuple(sorted((r['id'], tuple(r['pos']), r['heading']) for r in self.robots.values())),
                       tuple(self.petoi['pos']) if self.petoi else None, tuple(sorted(self.unknown_robots)),
                       tuple(sorted((round(x/10),round(y/10)) for x,y in self.offgrid_cups)))
                self.stable_frames = self.stable_frames + 1 if key == self.last_key else 1
                self.last_key = key
                if self.stable_frames >= 3:
                    self.streaming = False
                    self.show_counts("Stable detection. Review or correct the frozen frame, then confirm.")
        elif self.locked and self.vision is not None and self.detect_at % 5 == 0:
            self.verify_goals(frame)
        self.draw()
        if self.streaming:
            self.root.after(90, self.camera_tick)

    def freeze_camera(self):
        if self.future is not None or self.locked:
            return
        self.streaming = False
        if len(self.corners) == 4:
            self.detect()
        else:
            self.status.set("Frozen frame: mark the four corners.")

    def verify_goals(self, frame):
        warped = cv.warpPerspective(frame, self.vision.matrix, self.vision.size)
        # Robots may have moved since planning; exclude their current positions,
        # not the starting positions. An unresolved robot prevents a false success.
        unknown = set()
        petoi_tag = self.petoi_id.get().strip()
        petoi_id = int(petoi_tag) if petoi_tag.isdecimal() else None
        cap_ids = set(self.config.get("cap_tag_ids", []))
        found = detect_robots(frame, self.vision, self.corners, self.vision.config["marker_dictionary"],
                              petoi_id, cap_ids, unknown)
        tagged_cups = {tuple(found.pop(i)["pos"]) for i in cap_ids if i in found}
        occupied = {tuple(bot["pos"]) for bot in found.values()} | unknown
        centers = list(self.vision.cup_centers(warped, occupied | tagged_cups))
        mapped = [self.vision.cell(center) for center in centers]
        nodes = tagged_cups | {tuple(p) for p in mapped if p is not None}
        self.status.set("Pocket Bot phase locked. " + ("All goals appear occupied (visual check)." if not unknown and None not in mapped and nodes == set(map(tuple,self.goals)) else "Goals not yet verified."))

    def open_photo(self):
        if self.future is not None or self.locked:
            return
        path = filedialog.askopenfilename(title="Choose a board photo",
                                          filetypes=[("Images", "*.png *.jpg *.jpeg *.webp *.bmp"), ("All files", "*.*")])
        if not path:
            return
        try:
            frame = cv.imdecode(np.fromfile(path, dtype=np.uint8), cv.IMREAD_COLOR)
            if frame is None:
                raise ValueError
        except (OSError, cv.error, ValueError):
            self.status.set("Could not open this image. Choose a JPG, PNG, or WebP file.")
            return
        same_view = self.pending is not None and self.frame is not None and self.frame.shape == frame.shape and len(self.corners) == 4
        self.frame = frame
        self.frame_revision += 1
        if same_view and messagebox.askyesno("Calibration", "Same camera position? Reuse four corners and goals?", parent=self.root):
            self.detect()
        else:
            self.clear_corners()

    def clear_corners(self):
        if self.future is not None or self.locked:
            return
        self.corners, self.cups, self.robots = [], [], {}
        self.unknown_robots = set()
        self.offgrid_cups = []
        self.selected_offgrid = None
        self.auto_goals = "goals" not in self.config
        self.goals = [list(p) for p in self.pending.followup["board"]["goals"]] if self.pending else []
        self.petoi = None
        self.selected = None
        self.last_key = None
        self.stable_frames = 0
        self.vision = None
        self.detected_revision = None
        self.clear_result()
        self.board_summary.set("No detections yet.")
        self.status.set("Click the outer junctions in order: top left, top right, bottom right, bottom left."
                        if self.frame is not None else "Choose a board photo to get started.")
        self.draw()

    def clear_result(self):
        self.recovery = self.result_dir = None
        self.hex_ready = False
        self.uploaded_ids = set()
        self.output_button.state(["disabled"])
        self.export_button.state(["disabled"])
        self.upload_button.state(["disabled"])

    def detect(self):
        if self.future is not None or self.locked:
            return
        if self.frame is None or len(self.corners) != 4:
            self.status.set("Mark all four corners first.")
            return
        try:
            cols, rows = int(self.cols.get()), int(self.rows.get())
            if min(cols, rows) < 2 or max(cols, rows) > 16:
                raise ValueError("Use 2 to 16 junctions per side.")
            config = dict(self.config, cols=cols, rows=rows,
                          cap_detection=MODE_KEYS[self.cup_detection.get()],
                          cap_colors=[self.color.get().lower()],
                          cap_min_saturation=self.config.get("cap_min_saturation", 55),
                          max_node_distance=.38, marker_dictionary=self.dictionary.get())
            for key in ("robot_ids", "cup_count", "petoi_tag_id"):
                config.pop(key, None)
            vision = Vision(config)
            vision.calibrate(self.corners)
            warped = cv.warpPerspective(self.frame, vision.matrix, vision.size)
            petoi_id = self.petoi_id.get().strip()
            if petoi_id and (not petoi_id.isdecimal()):
                raise ValueError("Petoi tag must be a non-negative integer or blank.")
            petoi_id = int(petoi_id) if petoi_id else None
            cap_ids = set(self.config.get("cap_tag_ids", []))
            if petoi_id in cap_ids:
                raise ValueError("Petoi and cup marker IDs must be distinct.")
            unknown = set()
            found = detect_robots(self.frame, vision, self.corners, self.dictionary.get(), petoi_id, cap_ids, unknown)
            self.petoi = found.pop(petoi_id, None)
            tagged_cups = [found.pop(i)["pos"] for i in cap_ids if i in found]
            for i, bot in found.items():
                offset = self.config.get("marker_heading_offsets", {}).get(str(i), 0)
                bot["heading"] = HEADINGS[(HEADINGS.index(bot["heading"]) + offset) % 4]
            occupied = {tuple(bot["pos"]) for bot in found.values()} | unknown
            cups = {tuple(p) for p in tagged_cups}
            if self.petoi:
                occupied.add(tuple(self.petoi["pos"]))
            offgrid = []
            for center in vision.cup_centers(warped, occupied | cups):
                node = vision.cell(center)
                if node is None:
                    offgrid.append(tuple(map(float,center)))
                elif tuple(node) not in occupied:
                    cups.add(tuple(node))
        except (ValueError, cv.error) as error:
            self.vision = None
            self.status.set(f"Calibration failed. {error} Use Reset Corners to try again.")
            self.draw()
            return
        self.vision, self.robots = vision, found
        self.unknown_robots = unknown
        self.offgrid_cups = offgrid
        self.selected_offgrid = None
        self.detected_revision = self.frame_revision
        self.robot_id.set(str(next(i for i in range(1, 100000) if i not in self.robots)))
        self.clear_result()
        self.cups = [list(p) for p in sorted(cups)]
        if self.pending:
            self.goals = [list(p) for p in self.pending.followup["board"]["goals"]]
        elif self.auto_goals:
            self.sync_goals()
        elif not self.goals and self.config.get("goals"):
            self.goals = [list(p) for p in self.config["goals"]]
        self.selected = None
        self.show_counts(f"{self.cup_detection.get()} cup detection. Move off-grid cups to junctions and re-detect, or correct mistaken positions.")
        self.draw()
        return True

    def sync_goals(self):
        if self.auto_goals and not self.pending and self.vision is not None:
            self.goals = default_goals(self.vision.cols, self.vision.rows, len(self.cups) + len(self.offgrid_cups), self.config.get("walls", []))

    def reset_goals(self):
        if self.future is not None or self.locked or self.pending or self.vision is None:
            return
        if self.streaming:
            self.freeze_camera()
        self.auto_goals = True
        self.sync_goals()
        self.clear_result()
        self.show_counts()
        self.draw()

    def show_counts(self, instruction="Review the board, then click Solve."):
        self.status.set(f"Robots: {len(self.robots)} | Cups: {len(self.cups)+len(self.offgrid_cups)} "
                        f"({len(self.offgrid_cups)} off-grid) | Goals: {len(self.goals)} | Unknown robots: {len(self.unknown_robots)}. {instruction}")
        robots = ", ".join(f"R{i}: {tuple(b['pos'])} {b['heading']}" for i,b in sorted(self.robots.items()))
        self.board_summary.set(f"Origin: bottom-left (0,0); +Y up\nDetected robots ({len(self.robots)}): {robots or 'none'}\nUnknown robots (ID/heading unknown): {sorted(self.unknown_robots)}\nCups: {self.cups} (+{len(self.offgrid_cups)} off-grid)\nGoals ({'auto' if self.auto_goals else 'manual'}): {self.goals}\nPetoi: {self.petoi['pos'] if self.petoi else 'not on board / unknown'}")

    def draw(self, _event=None):
        self.canvas.delete("all")
        if self.frame is None:
            self.canvas.create_text(self.canvas.winfo_width() / 2, self.canvas.winfo_height() / 2,
                                    text="Choose a photo to mark its four board corners.", fill="#f2f6ed")
            return
        height, width = self.frame.shape[:2]
        scale = min(self.canvas.winfo_width() / width, self.canvas.winfo_height() / height)
        size = max(1, round(width * scale)), max(1, round(height * scale))
        image = cv.cvtColor(cv.resize(self.frame, size, interpolation=cv.INTER_AREA), cv.COLOR_BGR2RGB)
        self.view = tk.PhotoImage(data=f"P6 {size[0]} {size[1]} 255\n".encode("ascii") + image.tobytes(),
                                  format="PPM")
        left = (self.canvas.winfo_width() - size[0]) // 2
        top = (self.canvas.winfo_height() - size[1]) // 2
        self.display = left, top, size[0] / width, size[1] / height
        self.canvas.create_image(left, top, image=self.view, anchor="nw")

        def at(point):
            return left + point[0] * self.display[2], top + point[1] * self.display[3]

        if len(self.corners) > 1:
            edge = self.corners + self.corners[:1] if len(self.corners) == 4 else self.corners
            self.canvas.create_line(*[coord for point in edge for coord in at(point)], fill="#76ecda", width=2)
        for i, point in enumerate(self.corners, 1):
            x, y = at(point)
            self.canvas.create_oval(x-4, y-4, x+4, y+4, fill="#00e1c1", outline="")
            if self.vision is None:
                self.canvas.create_text(x-10, y-11, text=str(i), fill="#c5fff4")
            else:
                last_x, last_y = self.vision.cols - 1, self.vision.rows - 1
                node = ((0, last_y), (last_x, last_y), (last_x, 0), (0, 0))[i-1]
                self.canvas.create_text(x, y-18 if i <= 2 else y+18,
                                        text=f"({node[0]},{node[1]})",
                                        fill="#00636a", font=("Segoe UI", 10, "bold"))
        if self.vision is None:
            return

        def mark(node, color, radius, label=""):
            x, y = at(self.vision.image_position(node))
            self.canvas.create_oval(x-radius, y-radius, x+radius, y+radius,
                                    outline=color, width=2)
            if label:
                self.canvas.create_text(x+radius+3, y-radius, text=label, fill=color, anchor="w")

        for y in range(self.vision.rows):
            for x in range(self.vision.cols):
                mark([x, y], "#b3e6e1", 2)
        for goal in self.goals:
            mark(goal, "#197f49", 11, "Goal")
        for cup in self.cups:
            mark(cup, "#ee8b12", 9, "Cup")
        for cup in self.offgrid_cups:
            x,y = at(project([cup], self.vision.inverse)[0])
            color = "#fff000" if cup == self.selected_offgrid else "#ff3860"
            self.canvas.create_oval(x-12,y-12,x+12,y+12,outline=color,width=3)
            self.canvas.create_text(x+15,y-12,text="Cup: off-grid",fill=color,anchor="w")
        arrows = dict(zip(HEADINGS, "↑→↓←"))
        palette = ("#423fae", "#b7326d", "#008f91", "#6a42c0", "#c43d26", "#507d1b", "#884f25", "#2473c4")
        for n, robot in enumerate(sorted(self.robots.values(), key=lambda b:b["id"])):
            mark(robot["pos"], palette[n % len(palette)], 8, f'R{robot["id"]}{arrows[robot["heading"]]}')
        for pos in sorted(self.unknown_robots):
            mark(pos, "#ff3860", 13, "Robot? ID / heading ?")
        if self.petoi:
            mark(self.petoi["pos"], "#ff40db", 13, "Petoi")
        if self.selected:
            mark(self.selected, "#fff000", 15, "Selected")
        if self.recovery:
            for i, move in enumerate(self.recovery.moves, 1):
                start = at(self.vision.image_position(move.source))
                end = at(self.vision.image_position(move.destination))
                self.canvas.create_line(*start, *end, fill="#c127ac", width=3, arrow=tk.LAST)
                mark(move.destination, "#c127ac", 10, f"Petoi {i}")

    def click(self, event):
        if self.future is not None or self.frame is None or self.locked:
            return
        left, top, sx, sy = self.display
        pixel = [(event.x - left) / sx, (event.y - top) / sy]
        if not (0 <= pixel[0] < self.frame.shape[1] and 0 <= pixel[1] < self.frame.shape[0]):
            return
        if len(self.corners) < 4:
            self.corners.append(pixel)
            if len(self.corners) == 4:
                self.detect()
            else:
                self.status.set(f"{len(self.corners)} of 4 corners marked.")
                self.draw()
            return
        if self.streaming:
            self.freeze_camera()
        if self.vision is None:
            return
        rectified = project([pixel], self.vision.matrix)[0]
        pos = self.vision.cell(rectified)
        self.streaming = False
        mode = self.mode.get()
        near = min(self.offgrid_cups, key=lambda c: np.linalg.norm(rectified-c), default=None)
        if near is not None and np.linalg.norm(rectified-near)<.24*PITCH:
            if mode == "erase":
                self.offgrid_cups.remove(near)
                self.selected_offgrid = None
                self.sync_goals()
                self.clear_result()
                self.show_counts()
                self.draw()
                return
            if mode == "move":
                self.selected = None
                self.selected_offgrid = near
                self.status.set("Off-grid cup selected. Click its correct junction; physically move the cap and re-detect if needed.")
                self.draw()
                return
        if pos is None:
            self.status.set("Click a junction, or select an off-grid cup with Move Object / Delete Object.")
            return
        robot_at = next((i for i, bot in self.robots.items() if bot["pos"] == pos), None)
        candidate_at = tuple(pos) in self.unknown_robots
        if mode == "move" and self.selected_offgrid is not None:
            if robot_at is not None or candidate_at or pos in self.cups or (self.petoi and self.petoi["pos"] == pos):
                self.status.set("Destination occupied. Choose an empty junction.")
                return
            self.offgrid_cups.remove(self.selected_offgrid)
            self.selected_offgrid = None
            self.cups.append(pos)
        elif mode == "erase":
            self.unknown_robots.discard(tuple(pos))
            if pos in self.cups:
                self.cups.remove(pos)
            if robot_at is not None:
                del self.robots[robot_at]
            if self.petoi and self.petoi["pos"] == pos:
                self.petoi = None
        elif mode == "edit":
            if robot_at is None and not candidate_at:
                self.status.set("Click a robot to edit its ID and heading.")
                return
            if candidate_at:
                self.robot_id.set("")
                self.heading.set("")
            else:
                bot = self.robots[robot_at]
                self.robot_id.set(str(robot_at))
                self.heading.set(next(k for k,v in HEAD.items() if v == bot["heading"]))
            self.selected = pos
            self.mode.set("robot")
            self.status.set("Edit ID/heading, then click the selected robot's junction to apply.")
            self.draw()
            return
        elif mode == "move":
            if self.selected is None:
                if robot_at is None and not candidate_at and pos not in self.cups and not (self.petoi and self.petoi["pos"] == pos):
                    self.status.set("Click an object first.")
                    return
                self.selected = pos
                self.draw()
                return
            if robot_at is not None or candidate_at or pos in self.cups or (self.petoi and self.petoi["pos"] == pos):
                self.selected = None
                self.status.set("Destination occupied; select the object again.")
                self.draw()
                return
            old = self.selected
            if tuple(old) in self.unknown_robots:
                self.unknown_robots.remove(tuple(old))
                self.unknown_robots.add(tuple(pos))
            elif old in self.cups:
                self.cups[self.cups.index(old)] = pos
            elif self.petoi and self.petoi["pos"] == old:
                self.petoi["pos"] = pos
            else:
                for bot in self.robots.values():
                    if bot["pos"] == old:
                        bot["pos"] = pos
                        break
        elif mode == "robot" and pos not in self.cups and not (self.petoi and self.petoi["pos"] == pos):
            try:
                if self.heading.get() not in HEAD or (candidate_at and self.selected != pos):
                    raise ValueError
                robot_id = int(self.robot_id.get())
                edit = self.selected == pos and robot_at is not None
                if robot_id < 0 or (robot_id in self.robots and robot_at != robot_id) or (robot_at is not None and robot_id != robot_at and not edit) or (edit and robot_id != robot_at and robot_id in self.robots):
                    raise ValueError
                if edit and robot_id != robot_at:
                    del self.robots[robot_at]
            except ValueError:
                self.status.set("Select the unknown robot if needed, enter a unique non-negative ID and choose its heading.")
                return
            self.unknown_robots.discard(tuple(pos))
            self.robots[robot_id] = {"id": robot_id, "pos": pos, "heading": HEAD[self.heading.get()]}
            self.robot_id.set(str(next(i for i in range(1, 100000) if i not in self.robots)))
        elif mode == "cup" and robot_at is None and not candidate_at and not (self.petoi and self.petoi["pos"] == pos):
            if pos not in self.cups:
                self.cups.append(pos)
        elif mode == "petoi" and robot_at is None and pos not in self.cups:
            self.unknown_robots.discard(tuple(pos))
            self.petoi = {"pos": pos}
        elif mode == "goal":
            if self.pending:
                self.status.set("Targets are locked while verifying Petoi's relocation sequence.")
                return
            self.auto_goals = False
            if pos in self.goals:
                self.goals.remove(pos)
            else:
                self.goals.append(pos)
        else:
            self.status.set("This junction already contains an object.")
            return
        self.selected = None
        self.sync_goals()
        self.clear_result()
        self.show_counts()
        self.draw()

    def start_solve(self):
        if self.locked or self.future is not None:
            return
        if self.streaming or (self.vision is not None and self.detected_revision != self.frame_revision):
            self.freeze_camera()
            self.status.set("Review the newly frozen detections, then click Confirm & Solve again.")
            return
        if self.offgrid_cups:
            self.status.set("Move off-grid cups to intersections and re-detect, or correct their positions before solving.")
            return
        if self.unknown_robots:
            self.status.set("Resolve all unknown robots using Select / Edit Robot, Mark Petoi, or Delete Object before solving.")
            return
        if self.vision is None or not self.cups or not self.robots or len(self.goals) != len(self.cups):
            self.status.set("Mark four corners, review all robots/cups, and add one goal per cup.")
            return
        self.streaming = False
        vision = self.vision
        scene = {"coordinate_system": COORDINATE_SYSTEM,
                 "cols": vision.cols, "rows": vision.rows, "cups": self.cups.copy(),
                 "goals": self.goals.copy(), "robots": list(self.robots.values()), "walls": self.config.get("walls", [])}
        try:
            scene = Board.read(scene).as_dict()
        except ValueError as error:
            messagebox.showerror("Invalid board", str(error), parent=self.root)
            return
        if self.pending and self.frame_revision <= self.pending_revision:
            self.status.set("Capture a NEW photo or refresh the camera after completing all Petoi moves.")
            return
        if self.pending and scene != self.pending.followup["board"]:
            self.status.set("Board differs from verified Petoi result. Finish/correct all moves, then review again.")
            messagebox.showwarning("Petoi result mismatch", "All cups, goals and robot poses must match the verified board. Correct the detection or finish the Petoi moves. Start a new task only if you intend to abandon this plan.", parent=self.root)
            return
        if not messagebox.askyesno("Confirm detection", f"{self.board_summary.get()}\n\nConfirm these detections and start planning?", parent=self.root):
            return
        self.clear_result()
        self.draw()
        self.solve_button.state(["disabled"])
        self.status.set("Solving. Petoi assistance is considered only before the Pocket Bot phase.")
        if self.pending:
            # The actual board matches the already replay-validated preview.
            self.future = self.pool.submit(lambda plan: (plan, None), self.pending.followup)
        else:
            self.future = self.pool.submit(analyze_scene, scene)
        self.root.after(70, self.finish, scene)

    def finish(self, scene):
        if not self.future.done():
            self.root.after(70, self.finish, scene)
            return
        future, self.future = self.future, None
        self.solve_button.state(["!disabled"])
        try:
            plan, recovery = future.result()
            root = HERE / "run"
            root.mkdir(parents=True, exist_ok=True)
            directory = Path(tempfile.mkdtemp(prefix="photo_", dir=root))
            overlay = self.frame.copy()
            if recovery:
                draw_relocations(overlay, self.vision, recovery.moves)
                save_recovery(directory, scene, recovery, overlay)
                self.recovery, self.result_dir = recovery, directory
                self.pending = recovery
                self.pending_revision = self.frame_revision
                self.output_button.state(["!disabled"])
                self.draw()
                moves = len(recovery.followup["steps"])
                self.status.set(f"{len(recovery.moves)} Petoi relocations required; verified Pocket Bot follow-up: {moves} moves. Complete all relocations, park Petoi outside, then capture and confirm again.")
                messagebox.showinfo("Petoi pre-start sequence", recovery.instruction() + f"\n\nVerified Pocket Bot follow-up: {moves} moves.\nPerform ALL relocations before starting any Pocket Bot. Refresh camera or choose a new photo afterwards.", parent=self.root)
                return
            if self.petoi is not None:
                self.status.set("Park Petoi outside the board, then refresh recognition before exporting the Pocket Bot plan.")
                return
            if not messagebox.askyesno("Start Pocket Bot phase", "Petoi must be parked outside and will be disabled for the rest of this task. Export the verified Pocket Bot plan?", parent=self.root):
                self.status.set("Plan not exported. Review or confirm again when ready.")
                return
            for objects, color in ((plan["board"]["goals"], (20, 150, 20)),
                                   (plan["board"]["cups"], (25, 125, 240)),
                                   ((bot["pos"] for bot in plan["board"]["robots"]), (220, 80, 65))):
                for node in objects:
                    cv.circle(overlay, self.vision.image_position(node), 8, color, 2)
            save_plan(directory, plan["board"], plan, overlay)
            self.result_dir = directory
            self.locked = True
            self.solve_button.state(["disabled"])
            self.output_button.state(["!disabled"])
            if plan["steps"]:
                self.export_button.state(["!disabled"])
            pushes = sum(step["kind"] == "push" for step in plan["steps"])
            self.status.set(f"Plan verified: {len(plan['steps'])} moves, including {pushes} pushes. Saved plan.json. Petoi locked out.")
            if self.camera is not None:
                self.refresh_camera()
        except (NoSolution, RecoveryLimit) as error:
            self.status.set(str(error))
        except SearchLimit:
            self.status.set("Reached the search limit. The board may still be solvable.")
        except (OSError, ValueError, cv.error) as error:
            self.status.set(str(error))

    def _confirmed_plan(self):
        if not self.locked or self.result_dir is None or not (self.result_dir/"plan.json").is_file():
            raise ValueError("Complete Petoi if necessary and confirm a final Pocket Bot plan first.")
        return self.result_dir/"plan.json"

    def _transfer_started(self, work, message, done):
        self.transfer_active = True
        self.streaming = False
        self.status.set(message)
        self.export_button.state(["disabled"])
        self.upload_button.state(["disabled"])
        self.future = self.pool.submit(work)
        self.root.after(80, self._transfer_finished, done)

    def _restore_transfer_buttons(self):
        self.transfer_active = False
        self.export_button.state(["!disabled"] if self.locked and self.result_dir is not None else ["disabled"])
        self.upload_button.state(["!disabled"] if self.hex_ready and self.locked else ["disabled"])

    def _transfer_finished(self, done):
        if not self.future.done():
            self.root.after(80, self._transfer_finished, done)
            return
        future, self.future = self.future, None
        self._restore_transfer_buttons()
        try:
            result = future.result()
        except Exception as error:
            self.status.set("Export / upload failed. See error message.")
            messagebox.showerror("Pocket Bot transfer failed", str(error), parent=self.root)
            return
        done(result)

    def export_firmware(self):
        if self.future is not None:
            return
        try:
            plan_path = self._confirmed_plan()
            _, plan, ids, run_id, _ = isp.read_plan(plan_path)
        except (OSError, ValueError, KeyError) as error:
            messagebox.showerror("Export HEX", str(error), parent=self.root)
            return
        vendor = isp.default_vendor()
        toolchain = isp.default_toolchain()
        if vendor is None:
            messagebox.showinfo("Vendor files", "Extract PocketBot_Windows_Tools.zip into this project, or select the root of the official pocket-bot-downloads repository.", parent=self.root)
            path = filedialog.askdirectory(parent=self.root, title="Select pocket-bot-downloads root", initialdir=HERE)
            if not path:
                return
            vendor = Path(path)
        if toolchain is None:
            path = filedialog.askdirectory(parent=self.root, title="Select AVR-GCC bin folder (contains avr-gcc.exe)", initialdir=HERE)
            if not path:
                return
            toolchain = Path(path)
        if not messagebox.askyesno("Confirm HEX export",
                f"Compile verified run {run_id} for robot IDs {', '.join(map(str,ids))}?\nNo robot will be programmed.",
                parent=self.root):
            return
        def done(folder):
            self.hex_ready = True
            self.upload_button.state(["!disabled"])
            self.status.set(f"Exported {len(ids)} verified HEX files in {folder.name}/. Connect one robot at a time.")
            messagebox.showinfo("HEX export complete", f"Run {run_id}\n{folder}", parent=self.root)
        self._transfer_started(lambda: isp.export_hex(plan_path,vendor,toolchain),
                               "Compiling one flash image per robot...",done)

    def upload_firmware(self):
        if self.future is not None or not self.hex_ready:
            return
        try:
            plan_path = self._confirmed_plan()
            _, plan, ids, run_id, _ = isp.read_plan(plan_path)
            isp.verify_export(plan_path)
        except (OSError, ValueError, KeyError) as error:
            messagebox.showerror("Upload",str(error),parent=self.root)
            return
        program = isp.default_programmer()
        if program is None:
            path = filedialog.askopenfilename(parent=self.root,title="Select official avrdude.exe",
                                               initialdir=HERE,filetypes=[("AVRDUDE","avrdude.exe"),("All files","*.*")])
            if not path:
                return
            program = Path(path)
        robot = simpledialog.askinteger("Select physical Pocket Bot",
                    f"Available marker IDs: {', '.join(map(str,ids))}\nEnter the ID on the robot connected to the programmer.",
                    minvalue=0,parent=self.root)
        if robot is None:
            return
        if robot not in ids:
            messagebox.showerror("Wrong robot ID", "This robot is not in the confirmed plan.",parent=self.root)
            return
        if not messagebox.askyesno("Read-only connection check",
                f"Run {run_id} | Physical robot R{robot}\n"
                "Connect the correct 6-pin ISP cable with the robot powered ON, wheels safely lifted, and no other robots running. "
                "Keep Petoi outside.\nCheck the ATmega328P signature and clock fuse without writing anything?",
                parent=self.root):
            return
        def probed(_):
            # AVR signature identifies a chip model, not a unique robot/ArUco ID.
            if not messagebox.askyesno("Confirm firmware replacement",
                    f"Connection OK. Run {run_id}; selected physical robot R{robot}.\n"
                    "Verify its sticker ID again. The teacher must allow firmware replacement. "
                    "The existing flash/EEPROM will be backed up first; flash will then be erased, written and verified. "
                    "EEPROM may be erased by ISP. No fuse or lock bits will be written. "
                    "Keep wheels lifted and do not disconnect power/cable during the write.\n"
                    f"Program Pocket Bot {robot} now?",
                    parent=self.root):
                self.status.set("Upload cancelled. No firmware was written.")
                return
            self.uploaded_ids.discard(robot)
            def done(backup):
                self.uploaded_ids.add(robot)
                remaining = set(ids)-self.uploaded_ids
                info = ("Remaining physical IDs: " + ", ".join(map(str, sorted(remaining))) if remaining
                        else f"All {len(ids)} selected IDs verified. First active robot: R{plan['steps'][0]['robot_id']}.")
                self.status.set(f"R{robot}: flash verified ({len(self.uploaded_ids)}/{len(ids)}). {info}")
                messagebox.showinfo("Upload verified",
                    f"R{robot} | Run {run_id}\nBackup: {backup}\n{info}\nDo not start motion until every required robot is programmed and at its confirmed starting pose.",
                    parent=self.root)
            self._transfer_started(lambda:isp.flash_robot(plan_path,robot,program),
                f"Backing up R{robot} and programming flash. Do not disconnect...",done)
        self._transfer_started(lambda:isp.check_connection(program),"Reading chip signature and clock fuse...",probed)

    def open_output(self):
        if self.result_dir and hasattr(os, "startfile"):
            os.startfile(self.result_dir)

    def close(self):
        if self.transfer_active:
            messagebox.showwarning("Transfer in progress","Wait until the export or AVRDUDE operation has completed before closing.",parent=self.root)
            return
        self.streaming = False
        if self.capture is not None:
            self.capture.release()
        self.pool.shutdown(wait=False, cancel_futures=True)
        self.root.destroy()


class SourcePicker:
    def __init__(self, root):
        self.root = root
        self.selection = None
        self.default_config = HERE / "live_config.json"
        self.example_config = HERE / "examples" / "live_config.json"
        self.camera = tk.StringVar(value="0")
        self.config = tk.StringVar(value=str(self.default_config) if self.default_config.is_file() else "")
        root.title("Pocket Bot Sokoban - Select Source")
        root.resizable(False, False)
        root.option_add("*Font", ("Segoe UI", 10))
        panel = ttk.Frame(root, padding=20)
        panel.pack(fill="both", expand=True)
        ttk.Label(panel, text="Select recognition source", font=("Segoe UI", 17, "bold")).pack(anchor="w")
        ttk.Label(panel, text="Choose how to recognize the Sokoban board.").pack(anchor="w", pady=(4, 14))
        ttk.Button(panel, text="1  Image / Photo", command=self.choose_photo).pack(fill="x")
        ttk.Label(panel, text="Open an image, calibrate, review detections, and solve.",
                  wraplength=420).pack(anchor="w", pady=(4, 12))
        live = ttk.Labelframe(panel, text="2  Real-time Camera", padding=10)
        live.pack(fill="x")
        ttk.Label(live, text="Camera index").grid(row=0, column=0, sticky="w")
        ttk.Entry(live, textvariable=self.camera, width=8).grid(row=0, column=1, sticky="w", padx=6)
        ttk.Label(live, text="Board config for either source (optional)").grid(row=1, column=0, columnspan=3, sticky="w", pady=(8, 2))
        ttk.Entry(live, textvariable=self.config, width=42).grid(row=2, column=0, columnspan=2, sticky="ew")
        ttk.Button(live, text="Browse...", command=self.browse).grid(row=2, column=2, padx=(6, 0))
        ttk.Label(live, text="Robot IDs and cup count are detected automatically; no fixed list is required.",
                  wraplength=420).grid(row=3, column=0, columnspan=3, sticky="w", pady=(6, 8))
        ttk.Button(live, text="Start Live Recognition", command=self.choose_live).grid(row=4, column=0, columnspan=3, sticky="ew")
        ttk.Button(panel, text="Cancel", command=root.destroy).pack(anchor="e", pady=(12, 0))

    def browse(self):
        path = filedialog.askopenfilename(parent=self.root, title="Choose live board configuration",
                                          initialdir=HERE, filetypes=[("JSON", "*.json"), ("All files", "*.*")])
        if path:
            self.config.set(path)

    def choose_photo(self):
        try:
            path = self.config.get().strip()
            config = json.loads(Path(path).read_text(encoding="utf-8-sig")) if path else {}
            config = normalize_coordinates(config, require_marker=True)
        except (OSError, ValueError) as error:
            messagebox.showerror("Invalid board settings", str(error), parent=self.root)
            return
        self.selection = ("photo", None, config)
        self.root.destroy()

    def choose_live(self):
        try:
            source = self.camera.get().strip()
            if not source.isascii() or not source.isdecimal():
                raise ValueError("Enter a non-negative camera index, such as 0 or 1.")
            path = self.config.get().strip()
            config = json.loads(Path(path).read_text(encoding="utf-8-sig")) if path else {}
            config = normalize_coordinates(config, require_marker=True)
            self.selection = ("live", int(source), config)
        except (OSError, TypeError, KeyError, ValueError, AttributeError, cv.error) as error:
            messagebox.showerror("Invalid live settings", str(error), parent=self.root)
            return
        self.root.destroy()


def start_gui(camera=None, config=None, auto_open=True):
    root = tk.Tk()
    solver = PhotoSolver(root, camera, config)
    if camera is not None:
        if isinstance(camera, str) and camera.isdecimal():
            solver.camera = int(camera)
        root.after(100, solver.refresh_camera)
    elif auto_open:
        root.after(100, solver.open_photo)
    root.mainloop()


def main():
    parser = argparse.ArgumentParser(description="Choose photo or real-time board recognition.")
    parser.add_argument("--photo", action="store_true", help="open photo solver directly")
    args = parser.parse_args()
    if args.photo:
        start_gui(auto_open=False)
        return
    root = tk.Tk()
    picker = SourcePicker(root)
    root.mainloop()
    if picker.selection is None:
        return
    mode, source, settings = picker.selection
    del picker, root
    gc.collect()  # Release the source-picker Tk objects on the main thread.
    start_gui(source if mode == "live" else None, settings)


if __name__ == "__main__":
    main()
