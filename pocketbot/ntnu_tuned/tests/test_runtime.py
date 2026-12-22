import json
import gc
import os
import tempfile
import time
import tkinter as tk
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch

import cv2 as cv
import numpy as np
from sokoban import Board, NoSolution, SearchLimit, checked_tape, solve
from petoi_recovery import RecoveryLimit, analyze_scene, find_relocation
from photo_solver import PhotoSolver, SourcePicker, detect_robots
from live import Vision
import photo_solver

ROOT = Path(__file__).resolve().parents[1]


def scene(cups, goals, robot, walls=()):
    return dict(cols=3, rows=3, cups=cups, goals=goals, walls=list(walls),
                robots=[dict(id=1, pos=robot, heading='N')])


class RecoveryTests(unittest.TestCase):
    def assert_recovery(self, s, targets, moves):
        with self.assertRaises(NoSolution):
            solve(s)
        plan, recovery = analyze_scene(s)
        self.assertIsNone(plan)
        self.assertEqual(len(recovery.moves), moves)
        self.assertEqual(recovery.as_dict()['direct_target_placements'], targets)
        occupied = set(map(tuple, s['cups']))
        blocked = set(map(tuple, s['walls'])) | {tuple(r['pos']) for r in s['robots']}
        for move in recovery.moves:
            a,b = tuple(move.source),tuple(move.destination)
            self.assertIn(a, occupied)
            self.assertNotIn(b, occupied | blocked)
            occupied.remove(a); occupied.add(b)
        self.assertEqual(occupied, set(map(tuple, recovery.followup['board']['cups'])))
        self.assertEqual(recovery.followup['board']['robots'], s['robots'])
        self.assertGreater(recovery.as_dict()['verified_followup_pushes'], 0)
        checked_tape(recovery.followup)
        return recovery

    def test_solvable_no_petoi(self):
        s=json.loads((ROOT/'examples/video_board.json').read_text())
        with patch('petoi_recovery.find_relocation', side_effect=AssertionError('unexpected Petoi')):
            plan,recovery=analyze_scene(s)
        self.assertIsNone(recovery)
        self.assertEqual(len(plan['board']['robots']),3)
        checked_tape(plan)

    def test_one_non_target(self):
        self.assert_recovery(scene([[0,0],[2,0]], [[0,0],[1,0]], [1,0]),0,1)

    def test_two_non_target(self):
        self.assert_recovery(scene([[2,0],[2,1]], [[0,0],[1,0]], [0,0]),0,2)

    def test_target_necessary(self):
        self.assert_recovery(scene([[0,0],[0,1]], [[0,0],[1,0]], [1,1]),1,1)

    def test_no_all_petoi_solution(self):
        # A 2x2 field has no possible push, even if Petoi could fill the goal.
        s=dict(cols=2,rows=2,cups=[[0,0]],goals=[[1,1]],robots=[dict(id=1,pos=[0,1],heading='N')])
        with self.assertRaises(NoSolution): analyze_scene(s)

    def test_inconclusive_is_not_target_permission(self):
        s=scene([[0,0],[0,1]], [[0,0],[1,0]], [1,1])
        with patch('petoi_recovery.solve', side_effect=SearchLimit('states',1,1)):
            with self.assertRaises(RecoveryLimit): find_relocation(Board.read(s))
        with self.assertRaises(RecoveryLimit): find_relocation(Board.read(s),max_layouts=1)

    def test_locked_phase(self):
        s=scene([[0,0],[0,1]], [[0,0],[1,0]], [1,1])
        with patch('petoi_recovery.find_relocation', side_effect=AssertionError('unexpected Petoi')):
            with self.assertRaises(NoSolution): analyze_scene(s,allow_petoi=False)

    def test_three_robot_recognition(self):
        c=json.loads((ROOT/'examples/camera_fixture_config.json').read_text())
        frame=cv.imread(str(ROOT/'examples/camera_fixture.png'))
        vision=Vision(c); vision.calibrate(c['corners_px'])
        bots=detect_robots(frame,vision,c['corners_px'],c['marker_dictionary'])
        self.assertEqual(set(bots),{1,2,3})
        self.assertEqual([bots[i]['pos'] for i in (1,2,3)],[[0,0],[1,0],[3,0]])


@unittest.skipUnless(os.environ.get('DISPLAY') or os.name=='nt','GUI requires a display')
class ReviewTests(unittest.TestCase):
    def tearDown(self):
        # Collect destroyed Tk widgets on the main thread, not a later solver worker.
        gc.collect()

    def test_source_picker(self):
        for mode in ('photo','live'):
            root=tk.Tk(); picker=SourcePicker(root); picker.config.set('')
            if mode=='photo': picker.choose_photo()
            else: picker.choose_live()
            self.assertEqual(picker.selection[0],mode)

    def test_review_edit_and_confirm(self):
        root=tk.Tk()
        c=json.loads((ROOT/'examples/camera_fixture_config.json').read_text())
        gui=PhotoSolver(root,config=c)
        try:
            gui.frame=cv.imread(str(ROOT/'examples/camera_fixture.png'))
            gui.corners=c['corners_px']; root.update(); self.assertTrue(gui.detect()); root.update()
            self.assertEqual(set(gui.robots),{1,2,3}); self.assertEqual(len(gui.cups),6)
            self.assertIsNone(gui.future)
            def click(node):
                x,y=gui.vision.image_position(node); left,top,sx,sy=gui.display
                gui.click(SimpleNamespace(x=left+x*sx,y=top+y*sy))
            gui.mode.set('robot'); gui.robot_id.set('4'); click([2,0]); self.assertIn(4,gui.robots)
            gui.mode.set('move'); click([2,0]); click([3,2]); self.assertEqual(gui.robots[4]['pos'],[3,2])
            gui.mode.set('edit'); click([3,2]); gui.robot_id.set('7'); gui.heading.set('East'); click([3,2]); self.assertEqual(gui.robots[7]['heading'],'E')
            gui.mode.set('erase'); click([3,2]); self.assertNotIn(7,gui.robots)
            gui.goals=Board.read(json.loads((ROOT/'examples/video_board.json').read_text())).as_dict()['goals']; gui.show_counts()
            with patch('photo_solver.messagebox.askyesno',return_value=False): gui.start_solve()
            self.assertIsNone(gui.future)
            with tempfile.TemporaryDirectory() as d, patch.object(photo_solver,'HERE',Path(d)), patch('photo_solver.messagebox.askyesno',return_value=True):
                gui.start_solve(); deadline=time.monotonic()+10
                while gui.future is not None and time.monotonic()<deadline:
                    root.update(); time.sleep(.02)
                self.assertTrue(gui.locked); self.assertTrue((gui.result_dir/'plan.json').exists())
                gui.start_solve(); self.assertIsNone(gui.future)
        finally: gui.close()

    def test_petoi_requires_fresh_review_before_export(self):
        root=tk.Tk(); gui=PhotoSolver(root,config={'cols':3,'rows':3})
        try:
            gui.frame=np.full((400,400,3),255,np.uint8)
            gui.corners=[[80,80],[320,80],[320,320],[80,320]]
            root.update(); gui.detect()
            initial=scene([[0,0],[0,1]],[[0,0],[1,0]],[1,1])
            gui.cups=initial['cups']; gui.goals=initial['goals']; gui.robots={1:initial['robots'][0]}; gui.show_counts()
            def wait():
                deadline=time.monotonic()+10
                while gui.future is not None and time.monotonic()<deadline:
                    root.update(); time.sleep(.02)
                self.assertIsNone(gui.future)
            with tempfile.TemporaryDirectory() as d, patch.object(photo_solver,'HERE',Path(d)), patch('photo_solver.messagebox.askyesno',return_value=True), patch('photo_solver.messagebox.showinfo'), patch('photo_solver.messagebox.showwarning'):
                gui.start_solve(); wait()
                self.assertIsNotNone(gui.pending); self.assertFalse(gui.locked)
                self.assertTrue((gui.result_dir/'petoi_relocation.json').exists())
                self.assertFalse((gui.result_dir/'plan.json').exists())
                gui.cups=gui.pending.followup['board']['cups']; gui.show_counts()
                gui.start_solve(); self.assertIsNone(gui.future); self.assertFalse(gui.locked)
                # Simulate a new recognized and reviewed frame with matching positions.
                gui.frame_revision+=1; gui.detected_revision=gui.frame_revision
                gui.start_solve(); wait(); self.assertTrue(gui.locked)
                self.assertTrue((gui.result_dir/'plan.json').exists())
                gui.start_solve(); self.assertIsNone(gui.future)
        finally: gui.close()

if __name__=='__main__': unittest.main()
