"""Student task 2 (Day 3): adapt exercises._search() to orientation-aware A*.

Do not change the student's existing A* and Weighted A* in exercises.py.
Use motion_primitives.successors() instead of grid.neighbors().
"""
from __future__ import annotations

from heapq import heappop, heappush
from math import hypot

from model import Cell, Grid
from motion_primitives import MotionPlan, State, successors


def primitive_astar(
    grid: Grid, start: Cell, start_heading: int, goal: Cell
) -> MotionPlan | None:
    """Return a MotionPlan, or None if the goal is unreachable.

    Hints (intentionally no algorithm solution here):
    1. Handle blocked start/goal and start == goal.
    2. start_state = (start[0], start[1], start_heading).
    3. Copy the heapq / g_score / came_from pattern from exercises._search().
    4. Your search keys are State tuples, not Cell tuples.
    5. Expand for next_state, action, cost in successors(grid, state).
    6. A useful heuristic is grid.res * hypot(goal_x - x, goal_y - y).
       This stays a lower bound if translation costs >= actual travel distance.
    7. A goal is any state with state[:2] == goal (final heading is free).
    8. Reconstruct BOTH lists: states and actions. Include the start state.
       Store action names together with parent links in came_from.
    9. Return None if the priority queue empties without finding the goal.

    Positive turn penalties matter: in-place rotations should not be free.
    """
    raise NotImplementedError(
        "TODO: implement primitive_astar() in primitive_planner.py (Day 3)"
    )
