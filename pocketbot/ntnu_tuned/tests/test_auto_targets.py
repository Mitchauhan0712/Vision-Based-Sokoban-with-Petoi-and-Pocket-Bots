import json
import unittest
from pathlib import Path
from types import SimpleNamespace

import cv2 as cv
import numpy as np
from live import Vision
from photo_solver import PhotoSolver
from recognition import detect_robots
from sokoban import Board, default_goals

ROOT = Path(__file__).resolve().parents[1]


class Variable:
    def __init__(self, value=None):
        self.value = value
    def get(self):
        return self.value
    def set(self, value):
        self.value = value


class AutomaticTargets(unittest.TestCase):
    def test_order_and_overflow(self):
        self.assertEqual(default_goals(5,4,4), [[0,0],[1,0],[2,0],[3,0]])
        self.assertEqual(default_goals(5,4,7), [[0,0],[1,0],[2,0],[3,0],[4,0],[0,1],[1,1]])
        self.assertEqual(default_goals(3,3,4,[[1,0]]), [[0,0],[2,0],[0,1],[1,1]])

    def test_board_default_and_manual_override(self):
        scene = dict(cols=3,rows=3,cups=[[1,1],[2,1]],robots=[dict(id=1,pos=[0,0],heading='E')])
        self.assertEqual(Board.read(scene).as_dict()['goals'], [[0,0],[1,0]])
        scene['goals'] = [[0,2],[1,2]]
        self.assertEqual(Board.read(scene).as_dict()['goals'], scene['goals'])

    def test_auto_recognition(self):
        cfg = json.loads((ROOT/'examples/camera_fixture_config.json').read_text())
        frame = cv.imread(str(ROOT/'examples/camera_fixture.png'))
        vision = Vision(cfg); vision.calibrate(cfg['corners_px'])
        unknown = set()
        bots = detect_robots(frame,vision,cfg['corners_px'],'Auto',unknown=unknown)
        self.assertEqual(set(bots), {1,2,3})
        self.assertFalse(unknown)
        self.assertTrue(all(b['heading']=='N' for b in bots.values()))

    def test_unknown_marker_and_manual_review(self):
        frame = np.full((390,490,3),255,np.uint8)
        corners = [[45,45],[445,45],[445,345],[45,345]]
        vision = Vision(dict(cols=5,rows=4,cap_colors=['blue']))
        vision.calibrate(corners)
        # Two unresolved square tags at different intersections.
        for x,y in ((145,345),(345,245)):
            cv.rectangle(frame,(x-20,y-20),(x+20,y+20),(0,0,0),-1)
            cv.rectangle(frame,(x-11,y-11),(x+11,y+11),(255,255,255),-1)
        unknown = set()
        bots = detect_robots(frame,vision,corners,'Auto',unknown=unknown)
        self.assertEqual(bots,{})
        self.assertEqual(unknown,{(1,0),(3,1)})
        # Exercise real click handlers without attaching a physical desktop.
        gui = PhotoSolver.__new__(PhotoSolver)
        gui.frame, gui.vision, gui.corners = frame,vision,corners
        gui.display = (0,0,1,1); gui.future = gui.pending = gui.petoi = gui.selected = None
        gui.locked = gui.streaming = False
        gui.frame_revision = gui.detected_revision = 1
        gui.offgrid_cups = []; gui.selected_offgrid = None
        gui.unknown_robots = unknown; gui.robots = {}; gui.cups = []; gui.goals = []
        gui.config = {}; gui.auto_goals = True
        gui.mode=Variable('edit'); gui.robot_id=Variable(); gui.heading=Variable()
        gui.status=Variable(); gui.board_summary=Variable()
        gui.draw=lambda: None; gui.clear_result=lambda: None
        def click(x,y): gui.click(SimpleNamespace(x=45+100*x,y=45+100*y))
        gui.start_solve()
        self.assertIn('Resolve all unknown',gui.status.get())
        click(1,3)
        self.assertEqual(gui.robot_id.get(),'')
        gui.robot_id.set('4'); click(1,3)  # no heading, cannot confirm
        self.assertIn((1,0),gui.unknown_robots)
        gui.heading.set('North'); click(1,3)
        self.assertEqual(gui.robots[4]['pos'],[1,0])
        gui.mode.set('edit'); click(3,2); gui.robot_id.set('5'); gui.heading.set('East'); click(3,2)
        self.assertEqual(set(gui.robots),{4,5}); self.assertFalse(gui.unknown_robots)
        gui.mode.set('cup')
        for pos in [(0,1),(1,1),(2,1),(3,1),(4,1),(0,2)]: click(*pos)
        self.assertEqual(gui.goals,[[0,0],[1,0],[2,0],[3,0],[4,0],[0,1]])
        gui.mode.set('erase'); click(0,2)
        self.assertEqual(len(gui.goals),5)
        gui.mode.set('goal'); click(0,3)
        self.assertFalse(gui.auto_goals)
        gui.reset_goals()
        self.assertTrue(gui.auto_goals)
        self.assertEqual(len(gui.goals),5)


if __name__ == '__main__':
    unittest.main()
