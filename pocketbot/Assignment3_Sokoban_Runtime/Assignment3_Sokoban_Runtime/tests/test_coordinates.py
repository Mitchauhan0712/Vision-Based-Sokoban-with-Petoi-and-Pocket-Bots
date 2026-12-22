"""Regression coverage for the bottom-left Cartesian coordinate migration."""
import copy
import json
import unittest
from pathlib import Path

import cv2 as cv
import numpy as np

from live import Vision
from recognition import detect_robots
from sokoban import (Board, COORDINATE_SYSTEM, HEADINGS, OFFSETS, PLAN_FORMAT,
                     checked_tape, normalize_coordinates, solve)
from petoi_recovery import analyze_scene

ROOT = Path(__file__).resolve().parents[1]


class CoordinateTests(unittest.TestCase):
    def test_rectified_and_image_round_trip(self):
        v = Vision(dict(cols=5, rows=4))
        corners = [[75, 40], [485, 66], [448, 376], [40, 350]]
        v.calibrate(corners)
        for image, node in zip(corners, ([0, 3], [4, 3], [4, 0], [0, 0])):
            self.assertEqual(v.image_position(node), tuple(image))
        for y in range(v.rows):
            for x in range(v.cols):
                node = [x, y]
                self.assertEqual(v.cell(v.rectified_position(node)), node)
                im = np.array([[v.image_position(node)]], dtype=np.float32)
                p = cv.perspectiveTransform(im, v.matrix)[0, 0]
                self.assertEqual(v.cell(p), node)

    def test_all_four_directions_and_relative_turns(self):
        for direction, (dx, dy) in zip(HEADINGS, OFFSETS):
            for initial in HEADINGS:
                with self.subTest(direction=direction, initial=initial):
                    # The only goal is one step beyond the neighboring cup.
                    scene = dict(cols=5, rows=5, robots=[dict(id=9,pos=[2,2],heading=initial)],
                                 cups=[[2+dx,2+dy]], goals=[[2+2*dx,2+2*dy]])
                    plan = solve(scene)
                    self.assertEqual(len(plan['steps']),1)
                    step = plan['steps'][0]
                    self.assertEqual(step['heading'],direction)
                    self.assertEqual(step['to'], [2+dx,2+dy])
                    self.assertEqual(step['cup_to'],[2+2*dx,2+2*dy])
                    self.assertEqual(step['command'], 'frul'[(HEADINGS.index(direction)-HEADINGS.index(initial))%4])
                    checked_tape(plan)

    def test_legacy_file_migration_and_plan_guard(self):
        old = dict(cols=5,rows=4,cups=[[1,1]],goals=[[1,0]],walls=[[4,3]],
                   robots=[dict(id=5,pos=[1,2],heading='N')], corners_px=[[0,0],[4,0],[4,3],[0,3]])
        with self.assertRaisesRegex(ValueError, 'ambiguous'):
            normalize_coordinates(old,require_marker=True)
        old['coordinate_system']='top-left-y-down'
        converted=normalize_coordinates(old,require_marker=True)
        self.assertEqual(converted['coordinate_system'],COORDINATE_SYSTEM)
        self.assertEqual(converted['cups'],[[1,2]])
        self.assertEqual(converted['goals'],[[1,3]])
        self.assertEqual(converted['walls'],[[4,0]])
        self.assertEqual(converted['robots'][0]['pos'],[1,1])
        self.assertEqual(converted['robots'][0]['heading'],'N')
        self.assertEqual(converted['corners_px'],old['corners_px'])
        self.assertEqual(old['cups'],[[1,1]])
        plan=solve(converted)
        self.assertEqual(plan['format'], PLAN_FORMAT)
        self.assertEqual(checked_tape(plan)[2],'0f')
        for tampered in (dict(plan,format='pocketbot-sokoban-plan-v1'),
                         dict(plan,coordinate_system='top-left-y-down'),
                         dict(plan,board=dict(plan['board'],coordinate_system='top-left-y-down'))):
            with self.assertRaises(ValueError): checked_tape(tampered)
        wrong=copy.deepcopy(plan); wrong['steps'][0]['to'][1]-=1
        with self.assertRaises(ValueError): checked_tape(wrong)

    def test_packaged_examples_keep_identical_wire_commands(self):
        old_signatures={
            'single_bot_plan.json':('D2414556','0L0R0l'),
            'video_plan.json':('B9FC80E4','2f2f2f2l0F0f0f0U2f1R1L1f1f1U1F0l1u0U1R1L2L1l2u0L0F0L0l1U2R0f'),
        }
        for name, expected in old_signatures.items():
            plan=json.loads((ROOT/'examples'/name).read_text())
            self.assertEqual(checked_tape(plan)[1:],expected)

    def test_automatic_and_specific_marker_positions_including_petoi(self):
        corners=[[45,45],[445,45],[445,345],[45,345]]
        frame=np.full((390,490,3),255,np.uint8)
        dictionary=cv.aruco.getPredefinedDictionary(cv.aruco.DICT_4X4_50)
        # Upper-left robot, lower-right Petoi, top-middle tagged cup.
        for ident,(x,y) in [(1,(45,45)),(8,(445,345)),(9,(245,45))]:
            marker=cv.aruco.generateImageMarker(dictionary,ident,40)
            frame[y-20:y+20,x-20:x+20]=cv.cvtColor(marker,cv.COLOR_GRAY2BGR)
        for name in ('Auto','DICT_4X4_50'):
            config=dict(cols=5,rows=4,marker_dictionary=name,petoi_tag_id=8,cap_tag_ids=[9])
            v=Vision(config);v.calibrate(corners)
            bots=detect_robots(frame,v,corners,name,petoi_id=8,cap_ids=[9])
            self.assertEqual({i:b['pos'] for i,b in bots.items()},{1:[0,3],8:[4,0],9:[2,3]})
            self.assertEqual(bots[1]['heading'],'N')
            scene,problems,_=v.observe(frame)
            self.assertEqual(scene['robots'][0]['pos'],[0,3])
            self.assertIn([2,3],scene['cups'])
            self.assertTrue(any('Petoi' in p for p in problems))
            self.assertEqual(scene['coordinate_system'],COORDINATE_SYSTEM)

    def test_petoi_recovery_metadata_and_default_goals(self):
        scene=dict(cols=3,rows=3,cups=[[0,0],[0,1]],goals=[[0,0],[1,0]],
                   robots=[dict(id=1,pos=[1,1],heading='N')])
        plan,recovery=analyze_scene(scene)
        self.assertIsNone(plan)
        self.assertEqual(recovery.as_dict()['coordinate_system'],COORDINATE_SYSTEM)
        self.assertEqual(recovery.followup['board']['coordinate_system'],COORDINATE_SYSTEM)
        self.assertEqual(recovery.followup['board']['goals'],[[0,0],[1,0]])
        checked_tape(recovery.followup)


if __name__ == '__main__':
    unittest.main()
