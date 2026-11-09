"""Shared map loading, footprint geometry and motion rules."""
import csv
from io import BytesIO, StringIO
from math import hypot, isfinite

import numpy as np
from PIL import Image
from shapely.geometry import LineString, Point, box
from shapely.strtree import STRtree


Cell = tuple[int, int]        # (column, row), counted from bottom left
XY = tuple[float, float]      # map-frame metres
HUSKY_RADIUS = hypot(0.660, 0.405)
MAX_MAP_CELLS = 250_000


def read_map(data: bytes) -> np.ndarray:
    with Image.open(BytesIO(data)) as image:
        if image.width * image.height > MAX_MAP_CELLS:
            raise ValueError(
                f"Use a map crop of at most {MAX_MAP_CELLS:,} cells."
            )
        rgba = np.asarray(image.convert("RGBA"))

    free = (rgba[:, :, :3].min(axis=2) >= 250) & (rgba[:, :, 3] == 255)
    # Images count rows downwards. Our maps count rows upwards.
    return np.flipud(~free).copy()


def read_path(data: bytes) -> list[XY]:
    rows = csv.DictReader(StringIO(data.decode("utf-8-sig")))
    if not {"x", "y"}.issubset(rows.fieldnames or []):
        raise ValueError("CSV needs x,y headers in map-frame metres.")

    points = []
    for row in rows:
        try:
            point = float(row["x"]), float(row["y"])
            if not all(map(isfinite, point)):
                raise ValueError
        except (TypeError, ValueError) as error:
            raise ValueError(
                f"Invalid x or y on CSV line {rows.line_num}."
            ) from error
        points.append(point)

    if not points:
        raise ValueError("CSV contains no poses.")
    return points


class Grid:
    def __init__(self, blocked, res, origin, radius):
        self.blocked = np.asarray(blocked, dtype=bool)
        self.h, self.w = self.blocked.shape
        if not (isfinite(res) and res > 0):
            raise ValueError("Resolution must be positive.")
        if not (isfinite(radius) and radius >= 0):
            raise ValueError("Radius must be nonnegative.")

        self.res = res
        self.radius = radius
        self.x0, self.y0 = origin
        self.frame = box(
            self.x0, self.y0,
            self.x0 + self.w * res, self.y0 + self.h * res
        )

        # Each run of occupied pixels is a rectangle covering whole cells.
        # The map boundary is also an obstacle.
        self.walls = [self.frame.boundary]
        for row_index, row in enumerate(self.blocked):
            changes = np.flatnonzero(np.diff(np.r_[False, row, False]))
            for first, stop in changes.reshape(-1, 2):
                self.walls.append(box(
                    self.x0 + first * res,
                    self.y0 + row_index * res,
                    self.x0 + stop * res,
                    self.y0 + (row_index + 1) * res,
                ))

        self._tree = STRtree(self.walls)
        self._node_cache = {}
        self._edge_cache = {}

    def xy(self, cell: Cell) -> XY:
        """Map coordinates of the centre of a grid cell."""
        x, y = cell
        return (
            self.x0 + (x + 0.5) * self.res,
            self.y0 + (y + 0.5) * self.res,
        )

    def nearest_wall(self, shape):
        """Return the closest obstacle geometry to a point or polyline."""
        return self.walls[int(self._tree.nearest(shape))]

    def can_stand(self, cell: Cell) -> bool:
        if cell not in self._node_cache:
            x, y = cell
            inside = 0 <= x < self.w and 0 <= y < self.h
            clear = False
            if inside and not self.blocked[y, x]:
                point = Point(self.xy(cell))
                clear = (
                    point.distance(self.nearest_wall(point))
                    > self.radius + 1e-10
                )
            self._node_cache[cell] = clear

        return self._node_cache[cell]

    def neighbors(self, cell: Cell):
        """Yield legal neighbor cells and travel costs in metres."""
        x, y = cell
        directions = (
            (1, 0), (0, 1), (-1, 0), (0, -1),
            (1, 1), (-1, 1), (-1, -1), (1, -1),
        )
        for dx, dy in directions:
            other = (x + dx, y + dy)
            if not self.can_stand(other):
                continue

            if dx and dy:
                if not (
                    self.can_stand((x + dx, y))
                    and self.can_stand((x, y + dy))
                ):
                    continue

            edge = tuple(sorted((cell, other)))
            if edge not in self._edge_cache:
                segment = LineString([self.xy(cell), self.xy(other)])
                self._edge_cache[edge] = (
                    segment.distance(self.nearest_wall(segment))
                    > self.radius + 1e-10
                )

            if self._edge_cache[edge]:
                yield other, hypot(dx, dy) * self.res
