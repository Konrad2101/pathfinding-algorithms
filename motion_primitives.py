"""Student task 1: define seven orientation-aware, grid-based motion primitives.

Implement the seven TODO functions below. Do not edit the existing Grid class.
This lab deliberately uses discrete turns + straight translations, NOT arcs.

State is (column, row, heading), heading 0..7 in counterclockwise 45° steps.
Each function returns ((new_column, new_row, new_heading), cost_in_metres)
or None when the primitive cannot be executed safely.
"""
from __future__ import annotations

from dataclasses import dataclass
from math import isfinite
from typing import Callable

from model import Grid

State = tuple[int, int, int]

# Counterclockwise: E, NE, N, NW, W, SW, S, SE.
DIRECTIONS = (
    (1, 0), (1, 1), (0, 1), (-1, 1),
    (-1, 0), (-1, -1), (0, -1), (1, -1),
)
HEADING_NAMES = (
    "0° East", "45° Northeast", "90° North", "135° Northwest",
    "180° West", "225° Southwest", "270° South", "315° Southeast",
)

# You can adjust these two factors (keep all action costs > 0).
TURN_COST_FACTOR = 0.35     # multiply by grid.res for each 45° rotation
REVERSE_COST_FACTOR = 1.20  # backward translation is more expensive

PRIMITIVE_DESCRIPTIONS = {
    "F1": "Move forward one grid step",
    "F2": "Move forward two grid steps",
    "B1": "Move backward one grid step",
    "L45": "Rotate 45° left without translation",
    "R45": "Rotate 45° right without translation",
    "FL45": "Rotate left 45°, then move one step forward",
    "FR45": "Rotate right 45°, then move one step forward",
}


@dataclass
class MotionPlan:
    """Result contract for primitive_astar().

    states: [start_pose, ..., final_pose]. The start is always included.
    actions: primitive used to get from states[i] to states[i+1].
    Thus len(actions) == len(states)-1, including in-place turns.
    """

    states: list[State]
    actions: list[str]


def step_cost_if_clear(grid: Grid, source: tuple[int, int],
                       destination: tuple[int, int]) -> float | None:
    """Provided helper: safe ONE-cell translation and its metric distance.

    Checks the full edge (and diagonal corner cutting) using Grid.neighbors.
    It returns None if blocked. You can call it multiple times for F2.
    """
    return dict(grid.neighbors(source)).get(destination)


# =============== STUDENT TODO FUNCTIONS (Days 1-2) ===============

def forward_one(grid: Grid, state: State) -> tuple[State, float] | None:
    """TODO F1: use DIRECTIONS[heading] and check one safe grid edge."""
    raise NotImplementedError("TODO F1: implement forward_one() in motion_primitives.py")


def forward_two(grid: Grid, state: State) -> tuple[State, float] | None:
    """TODO F2: move twice along the heading; check BOTH edges."""
    raise NotImplementedError("TODO F2: implement forward_two() in motion_primitives.py")


def backward_one(grid: Grid, state: State) -> tuple[State, float] | None:
    """TODO B1: one step backward but keep heading unchanged; add penalty."""
    raise NotImplementedError("TODO B1: implement backward_one() in motion_primitives.py")


def rotate_left_45(grid: Grid, state: State) -> tuple[State, float] | None:
    """TODO L45: same cell; new heading is (heading + 1) % 8."""
    raise NotImplementedError("TODO L45: implement rotate_left_45() in motion_primitives.py")


def rotate_right_45(grid: Grid, state: State) -> tuple[State, float] | None:
    """TODO R45: same cell; new heading is (heading - 1) % 8."""
    raise NotImplementedError("TODO R45: implement rotate_right_45() in motion_primitives.py")


def forward_left_45(grid: Grid, state: State) -> tuple[State, float] | None:
    """TODO FL45: rotate left first, then translate safely along new heading."""
    raise NotImplementedError("TODO FL45: implement forward_left_45() in motion_primitives.py")


def forward_right_45(grid: Grid, state: State) -> tuple[State, float] | None:
    """TODO FR45: rotate right first, then translate safely along new heading."""
    raise NotImplementedError("TODO FR45: implement forward_right_45() in motion_primitives.py")


PRIMITIVE_FUNCTIONS: dict[str, Callable[[Grid, State], tuple[State, float] | None]] = {
    "F1": forward_one,
    "F2": forward_two,
    "B1": backward_one,
    "L45": rotate_left_45,
    "R45": rotate_right_45,
    "FL45": forward_left_45,
    "FR45": forward_right_45,
}


def successors(grid: Grid, state: State) -> list[tuple[State, str, float]]:
    """Provided dispatcher; student fills each primitive above.

    Returns (next_state, primitive_name, cost) for every VALID action.
    Return None from a primitive to omit unsafe/out-of-map actions.
    """
    x, y, heading = state
    if not (isinstance(heading, int) and 0 <= heading < 8):
        raise ValueError("Heading must be an integer from 0 to 7.")
    if not grid.can_stand((x, y)):
        return []

    found = []
    for name, function in PRIMITIVE_FUNCTIONS.items():
        result = function(grid, state)
        if result is None:
            continue
        next_state, cost = result
        if (not isinstance(next_state, tuple) or len(next_state) != 3
                or not isinstance(next_state[2], int) or not 0 <= next_state[2] < 8):
            raise ValueError(f"{name}: expected a (x, y, heading) state")
        if not grid.can_stand(next_state[:2]):
            raise ValueError(f"{name}: result lands in a blocked cell")
        if not (isfinite(cost) and cost > 0):
            raise ValueError(f"{name}: action cost must be positive and finite")
        found.append((next_state, name, cost))
    return found
