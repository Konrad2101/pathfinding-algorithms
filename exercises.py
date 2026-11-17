"""Konrad's four exercises. See README.md for the conventions."""
from model import Cell, Grid, XY
from math import sqrt
from heapq import heappush, heappop #priority queue
from shapely.geometry import Point, LineString #for minimum_gap

def _search(grid: Grid, start: Cell, goal: Cell, weight: float) -> list[Cell] | None:
    if not grid.can_stand(start) or not grid.can_stand(goal): #if robot mustn't stand on either start or goal
        return None
    if start == goal:
        return [start]

    def heuristic(cell: Cell) -> float: #octile heuristic
        dx = abs(goal[0] - cell[0])
        dy = abs (goal[1] - cell[1])
        h_n = grid.res * (sqrt(2) * min(dx, dy) + abs(dx - dy)) #grid sparcity times the amount of steps diagonally (sqrt(2)) plus straight
        return h_n

    g_score = {start: 0.0} #dictionary with start as key and 0.0 as value for cost (cost-to-come)
    came_from = {} #dictionary empty since we start from the end (parent links)
    queue = [] #contains candidate cells

    heappush(queue, (g_score[start] + weight * heuristic(start), start)) #puts start in queue in the from of tupel (priority, cell)

    while queue: #not empty
        priority, cell = heappop(queue) #remove cell with smallest priority (lowest cost)
        if priority > g_score[cell] + weight * heuristic(cell): #check if this cells priority is bigger than a priority of this cell we found before
            continue #if better priority for this cell already exists, we skip next steps
        if cell == goal:
            current = goal
            path = [current]
            while current != start: #we fill path with all our cells for shortest path once goal is reached
                current = came_from[current]
                path.append(current)
            path.reverse()
            return path
        for neighbor, move_cost in grid.neighbors(cell): #go through all neighbors of current cell
            new_cost = g_score[cell] + move_cost
            if new_cost < g_score.get(neighbor, float("inf")): #if new cost is less than a prior calculated cost for this neighboring cell
                g_score[neighbor] = new_cost 
                came_from[neighbor] = cell #updates came_from
                heappush(
                    queue,
                    (new_cost + weight * heuristic(neighbor), neighbor)
                )
    return None

def astar(grid: Grid, start: Cell, goal: Cell) -> list[Cell] | None:
    """Return a path including both endpoints, or None if unreachable.

    grid.neighbors(cell) yields (neighbor_cell, move_cost_in_metres).
    """
    
    return _search(grid, start, goal, 1.0)

    #raise NotImplementedError("Implement astar in exercises.py")


def weighted_astar(
    grid: Grid, start: Cell, goal: Cell, weight: float
) -> list[Cell] | None:
    """Use the same moves and costs as A*. Weight only the heuristic."""

    return _search(grid, start, goal, weight)

    #raise NotImplementedError("Implement weighted_astar in exercises.py")


def path_length(points: list[XY]) -> float:
    """Return the total polyline length in metres. One point has length zero."""

    length = 0.0

    for i in range(len(points) - 1):
        length += sqrt(pow(points[i + 1][0] - points[i][0], 2) + pow(points[i+1][1] - points[i][1], 2))
    return length

    #raise NotImplementedError("Implement path_length in exercises.py")


def minimum_gap(grid: Grid, points: list[XY]) -> float:
    """Return the smallest footprint-to-obstacle gap along the whole path.

    Use grid.radius. Include the map boundary. Touching, overlapping,
    or travelling outside the map gives zero. A one-pose path is valid.
    grid.nearest_wall(shape) accepts a Shapely Point or LineString.
    """

    if len(points) == 1: #if robot doesn't move, points only contains one point (or two identical points)
        shape = Point(points[0]) #use the shapely Point class which creates a geometrical object at this point
    else:
        shape = LineString(points) #if multiple points, use shapely LineString class which creates a geometrical line along which the robot moves
    
    if not grid.frame.covers(shape): #if robot moves or is positioned outside the frame
        return 0.0

    wall = grid.nearest_wall(shape)

    gap = max(0.0, shape.distance(wall) - grid.radius)

    return gap

    #raise NotImplementedError("Implement minimum_gap in exercises.py")
