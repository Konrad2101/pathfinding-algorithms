"""Acceptance checks. Starter exercises fail until implemented."""
import math
from pathlib import Path
import unittest

import numpy as np

from exercises import astar, weighted_astar, path_length, minimum_gap
from model import Grid, read_map, read_path


class Contract(unittest.TestCase):
    def setUp(self):
        self.floor = np.zeros((10, 10), dtype=bool)

    def test_inputs_and_coordinates(self):
        image = b"P2\n2 2\n255\n0 255\n255 205\n"
        self.assertEqual(
            read_map(image).tolist(), [[False, True], [True, False]]
        )
        self.assertEqual(read_path(b"x,y\n1.25,2\n"), [(1.25, 2.0)])
        with self.assertRaises(ValueError):
            read_path(b"x,y\nnan,1\n")
        grid = Grid(self.floor, 0.5, (-3, 2), 0)
        self.assertEqual(grid.xy((0, 0)), (-2.75, 2.25))

    def test_length(self):
        self.assertEqual(path_length([(0, 0), (3, 4), (3, 6)]), 7)
        self.assertEqual(path_length([(2, 1)]), 0)

    def test_clearance_between_waypoints(self):
        self.floor[3, 3] = True
        grid = Grid(self.floor, 1, (0, 0), 0.2)
        self.assertAlmostEqual(minimum_gap(grid, [(2, 2), (6, 2)]), 0.8)
        # Both endpoints are clear, but the segment crosses an occupied cell.
        self.assertEqual(minimum_gap(grid, [(1, 3.5), (6, 3.5)]), 0)
        self.assertAlmostEqual(minimum_gap(grid, [(0.5, 5)]), 0.3)
        self.assertEqual(minimum_gap(grid, [(-1, 4), (-2, 4)]), 0)

    def test_example_routes(self):
        root = Path(__file__).resolve().parent / "examples"
        grid = Grid(
            read_map((root / "aisle.pgm").read_bytes()),
            0.25, (0, 0), math.hypot(0.660, 0.405)
        )
        expected = (
            ("path_a.csv", 11.866885, 0.350645),
            ("path_b.csv", 11.045387, 0.100645),
        )
        for filename, length, gap in expected:
            route = read_path((root / filename).read_bytes())
            self.assertAlmostEqual(path_length(route), length, places=5)
            self.assertAlmostEqual(minimum_gap(grid, route), gap, places=5)

    def test_planners(self):
        grid = Grid(self.floor, 1, (0, 0), 0.1)
        start, goal = (1, 1), (6, 3)
        path = astar(grid, start, goal)
        self.assertIsNotNone(path)
        self.assertAlmostEqual(
            path_length([grid.xy(cell) for cell in path]),
            3 + 2 * math.sqrt(2)
        )
        for route in (path, weighted_astar(grid, start, goal, 1.5)):
            self.assertEqual((route[0], route[-1]), (start, goal))
            for a, b in zip(route, route[1:]):
                self.assertIn(b, dict(grid.neighbors(a)))
        self.assertEqual(astar(grid, start, start), [start])

    def test_unreachable_and_blocked(self):
        self.floor[:, 4] = True
        grid = Grid(self.floor, 1, (0, 0), 0.1)
        for plan in (astar, lambda g, a, b: weighted_astar(g, a, b, 1.5)):
            self.assertIsNone(plan(grid, (1, 4), (7, 4)))
            self.assertIsNone(plan(grid, (4, 4), (7, 4)))

        corner = Grid([[False, True], [True, False]], 1, (0, 0), 0)
        self.assertIsNone(astar(corner, (0, 0), (1, 1)))


if __name__ == "__main__":
    unittest.main()
