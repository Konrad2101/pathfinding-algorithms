"""Student acceptance tests. Expected to FAIL until the TODOs are implemented.

Run separately from existing lab tests:
    python -m unittest -v test_motion_student
"""
import math
import unittest

import numpy as np

from model import Grid
from motion_primitives import MotionPlan, successors
from primitive_planner import primitive_astar


class MotionPrimitivesStudentTests(unittest.TestCase):
    def setUp(self):
        self.grid = Grid(np.zeros((12, 12), dtype=bool), 1.0, (0, 0), 0.1)

    def test_seven_primitives_and_correct_heading(self):
        moves = {name: (next_state, cost)
                 for next_state, name, cost in successors(self.grid, (4, 4, 0))}
        expected = {
            "F1": (5, 4, 0), "F2": (6, 4, 0), "B1": (3, 4, 0),
            "L45": (4, 4, 1), "R45": (4, 4, 7),
            "FL45": (5, 5, 1), "FR45": (5, 3, 7),
        }
        self.assertEqual(set(moves), set(expected))
        for name, state in expected.items():
            self.assertEqual(moves[name][0], state, name)
            self.assertTrue(math.isfinite(moves[name][1]))
            self.assertGreater(moves[name][1], 0)

    def test_two_step_move_checks_intermediate_cell(self):
        blocked = np.zeros((12, 12), dtype=bool)
        blocked[4, 5] = True
        grid = Grid(blocked, 1.0, (0, 0), 0.1)
        names = {name for _, name, _ in successors(grid, (4, 4, 0))}
        self.assertNotIn("F1", names)
        self.assertNotIn("F2", names)

    def test_no_diagonal_corner_cutting(self):
        blocked = np.zeros((12, 12), dtype=bool)
        blocked[4, 5] = True  # blocks E edge of NE diagonal
        grid = Grid(blocked, 1.0, (0, 0), 0.1)
        names = {name for _, name, _ in successors(grid, (4, 4, 0))}
        self.assertNotIn("FL45", names)

    def test_primitive_astar_returns_usable_plan(self):
        plan = primitive_astar(self.grid, (3, 3), 0, (6, 5))
        self.assertIsInstance(plan, MotionPlan)
        self.assertEqual(plan.states[0], (3, 3, 0))
        self.assertEqual(plan.states[-1][:2], (6, 5))
        self.assertEqual(len(plan.actions), len(plan.states) - 1)
        for before, after, action in zip(plan.states, plan.states[1:], plan.actions):
            legal = {(state, name) for state, name, _ in successors(self.grid, before)}
            self.assertIn((after, action), legal)

    def test_unreachable_goal(self):
        blocked = np.zeros((12, 12), dtype=bool)
        blocked[:, 6] = True
        grid = Grid(blocked, 1.0, (0, 0), 0.1)
        self.assertIsNone(primitive_astar(grid, (3, 3), 0, (9, 3)))


if __name__ == "__main__":
    unittest.main()
