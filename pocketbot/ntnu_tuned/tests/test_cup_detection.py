"""Regression tests for mixed-color caps, junctions and the review workflow."""
import json
import unittest
from pathlib import Path
from types import SimpleNamespace

import cv2 as cv
import numpy as np
from live import Vision
from photo_solver import PhotoSolver
from sokoban import default_goals
from test_auto_targets import Variable

ROOT = Path(__file__).resolve().parents[1]
CORNERS = [[45,45],[445,45],[445,345],[45,345]]


def board_image(with_caps=True):
    frame = np.full((390,490,3),220,np.uint8)
    for y in range(4):
        for x in range(5):
            a,b=45+100*x,45+100*y
            cv.rectangle(frame,(a-13,b-13),(a+13,b+13),(18,18,18),-1)
            if x<4:
                cv.rectangle(frame,(a+20,b-6),(a+79,b+6),(18,18,18),-1)
            if y<3:
                cv.rectangle(frame,(a-6,b+20),(a+6,b+79),(18,18,18),-1)
    if with_caps:
        for center,color in [((45,145),(10,40,230)),((145,145),(220,40,15)),
                             ((245,245),(15,210,180)),((345,245),(12,12,12)),
                             ((445,245),(248,248,248)),((145,295),(120,10,175))]:
            cv.circle(frame,(center[0]+2,center[1]+2),22,(130,130,130),-1,cv.LINE_AA)
            cv.circle(frame,center,20,color,-1,cv.LINE_AA)
    return frame


def vision(mode):
    v=Vision(dict(cols=5,rows=4,cap_detection=mode,cap_colors=['red'],max_node_distance=.38))
    v.calibrate(CORNERS)
    return v


class CupDetectionTests(unittest.TestCase):
    def test_empty_grid_is_not_caps(self):
        for mode in ('auto','shape'):
            self.assertEqual(list(vision(mode).cup_centers(board_image(False))),[])

    def test_mixed_caps_and_offgrid(self):
        for mode in ('auto','shape'):
            v=vision(mode)
            centers=list(v.cup_centers(board_image()))
            nodes=[v.cell(c) for c in centers]
            self.assertEqual(len(nodes),6)
            self.assertEqual(nodes.count(None),1)
            self.assertEqual({tuple(p) for p in nodes if p is not None},
                             {(0,2),(1,2),(2,1),(3,1),(4,1)})
            v2=vision(mode)
            self.assertNotIn([1,2],[v2.cell(c) for c in v2.cup_centers(board_image(),[(1,2)])])

    def test_legacy_color_mode(self):
        v=vision('color')
        self.assertEqual([v.cell(c) for c in v.cup_centers(board_image())],[[0,2]])

    def test_auto_existing_fixture(self):
        cfg=json.loads((ROOT/'examples/camera_fixture_config.json').read_text())
        cfg['cap_detection']='auto'
        v=Vision(cfg); v.calibrate(cfg['corners_px'])
        frame=cv.imread(str(ROOT/'examples/camera_fixture.png'))
        scene, problems, _=v.observe(frame)
        self.assertEqual(problems,[])
        self.assertEqual(len(scene['cups']),6)

    def test_offgrid_requires_review_and_targets_track(self):
        gui=PhotoSolver.__new__(PhotoSolver)
        gui.frame=board_image(); gui.vision=vision('auto'); gui.corners=CORNERS
        gui.future=gui.pending=gui.petoi=gui.selected=gui.selected_offgrid=None
        gui.locked=gui.streaming=False; gui.frame_revision=gui.detected_revision=1
        gui.auto_goals=True; gui.config={}; gui.display=(0,0,1,1)
        gui.offgrid_cups=[(145.,295.)]; gui.cups=[[0,2],[1,2],[2,1],[3,1],[4,1]]
        gui.robots={1:{"id":1,"pos":[0,3],"heading":"E"}}
        gui.unknown_robots=set(); gui.mode=Variable('move'); gui.status=Variable();gui.board_summary=Variable()
        gui.draw=lambda:None;gui.clear_result=lambda:None
        gui.sync_goals()
        self.assertEqual(gui.goals,default_goals(5,4,6))
        gui.start_solve(); self.assertIn('off-grid',gui.status.get())
        gui.click(SimpleNamespace(x=145,y=295))
        self.assertEqual(gui.selected_offgrid,(145.,295.))
        gui.click(SimpleNamespace(x=145,y=345))
        self.assertEqual(gui.offgrid_cups,[])
        self.assertIn([1,0],gui.cups); self.assertEqual(gui.goals,default_goals(5,4,6))
        gui.mode.set('erase');gui.click(SimpleNamespace(x=145,y=345))
        self.assertEqual(gui.goals,default_goals(5,4,5))


if __name__=='__main__':
    unittest.main()
