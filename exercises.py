"""Konrad's four exercises. See README.md for the conventions."""
from model import Cell, Grid, XY


def astar(grid: Grid, start: Cell, goal: Cell) -> list[Cell] | None:
    """Return a path including both endpoints, or None if unreachable.

    grid.neighbors(cell) yields (neighbor_cell, move_cost_in_metres).
    """
    raise NotImplementedError("Implement astar in exercises.py")


def weighted_astar(
    grid: Grid, start: Cell, goal: Cell, weight: float
) -> list[Cell] | None:
    """Use the same moves and costs as A*. Weight only the heuristic."""
    raise NotImplementedError("Implement weighted_astar in exercises.py")


def path_length(points: list[XY]) -> float:
    """Return the total polyline length in metres. One point has length zero."""
    raise NotImplementedError("Implement path_length in exercises.py")


def minimum_gap(grid: Grid, points: list[XY]) -> float:
    """Return the smallest footprint-to-obstacle gap along the whole path.

    Use grid.radius. Include the map boundary. Touching, overlapping,
    or travelling outside the map gives zero. A one-pose path is valid.
    grid.nearest_wall(shape) accepts a Shapely Point or LineString.
    """
    raise NotImplementedError("Implement minimum_gap in exercises.py")
