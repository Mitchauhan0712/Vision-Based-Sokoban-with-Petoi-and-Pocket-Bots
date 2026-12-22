import json
import unittest
from pathlib import Path
from unittest.mock import patch

import cv2 as cv
from live import Vision
from photo_solver import detect_robots
from petoi_recovery import RecoveryLimit, analyze_scene, find_relocation
from sokoban import Board, NoSolution, SearchLimit, checked_tape, solve

ROOT = Path(__file__).resolve().parents[1]


def scene(goals, cups, robot, walls=()):
    return dict(cols=4, rows=3, goals=goals, cups=cups,
                robots=[dict(id=1, pos=robot, heading='N')], walls=walls)


class RecoveryTests(unittest.TestCase):
    def verify(self, board, expected_targets, expected_moves):
        with self.assertRaises(NoSolution):
            solve(board)
        plan, recovery = analyze_scene(board)
        self.assertIsNone(plan)
        self.assertEqual(len(recovery.moves), expected_moves)
        self.assertEqual(recovery.as_dict()['direct_target_placements'], expected_targets)
        cups = {tuple(p) for p in board['cups']}
        blocked = {tuple(p) for p in board['walls']} | {tuple(r['pos']) for r in board['robots']}
        for move in recovery.moves:
            src, dst = tuple(move.source), tuple(move.destination)
            self.assertIn(src, cups)
            self.assertNotIn(dst, cups | blocked)
            cups.remove(src)
            cups.add(dst)
        self.assertEqual(cups, {tuple(p) for p in recovery.followup['board']['cups']})
        self.assertGreater(recovery.as_dict()['verified_followup_pushes'], 0)
        checked_tape(recovery.followup)
        with self.assertRaises(NoSolution):
            analyze_scene(board, allow_petoi=False)

    def test_multiple_moves_no_target(self):
        self.verify(scene([[2,2],[1,0]], [[0,0],[0,1]], [3,0], [[3,2],[2,1]]), 0, 2)

    def test_necessary_target(self):
        self.verify(scene([[3,2],[2,2]], [[0,2],[2,1]], [3,0], [[3,1],[0,1]]), 1, 1)

    def test_multiple_moves_with_necessary_target(self):
        self.verify(scene([[1,1],[1,2]], [[0,1],[0,0]], [3,1], [[2,2],[0,2]]), 1, 2)

    def test_inconclusive_does_not_allow_target(self):
        board = Board.read(scene([[3,2],[2,2]], [[0,2],[2,1]], [3,0], [[3,1],[0,1]]))
        with patch('petoi_recovery.solve', side_effect=SearchLimit('states', 1, 1)):
            with self.assertRaises(RecoveryLimit):
                find_relocation(board)
        with self.assertRaises(RecoveryLimit):
            find_relocation(board, max_layouts=1)

    def test_three_robots_six_cups(self):
        cfg = json.loads((ROOT/'examples/camera_fixture_config.json').read_text())
        im = cv.imread(str(ROOT/'examples/camera_fixture.png'))
        v = Vision(cfg)
        v.calibrate(cfg['corners_px'])
        self.assertEqual(set(detect_robots(im, v, cfg['corners_px'], cfg['marker_dictionary'])), {1,2,3})
        board, problems, _ = v.observe(im)
        self.assertFalse(problems)
        self.assertEqual(len(board['cups']), 6)
        plan, recovery = analyze_scene(board)
        self.assertIsNone(recovery)
        self.assertEqual(len(plan['steps']), 30)
        checked_tape(plan)

if __name__ == '__main__':
    unittest.main()
