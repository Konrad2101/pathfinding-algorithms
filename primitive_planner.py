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
    
    if not grid.can_stand(start) or not grid.can_stand(goal): 
        return None
    start_state = (start[0], start[1], start_heading)
    if start == goal:
        return MotionPlan(states = [start_state], actions = [])

    def heuristic(cell: Cell) -> float: 
        goal_x = goal[0]
        goal_y = goal[1]
        x = cell[0]
        y = cell[1]
        h_n = grid.res * hypot(goal_x - x, goal_y - y)
        return h_n
    
    g_score = {start_state: 0.0} 
    came_from = {} 
    queue = []
    heappush(queue, (g_score[start_state] + heuristic(start), start_state)) 

    while queue:
        priority, state = heappop(queue) 
        if priority > g_score[state] + heuristic(state[:2]): #slicing: take all elements of state from start to index 2 exclusively (necessary because goal only contains two values)
            continue 
        if state[:2] == goal: 
            current = state
            path = [current]
            actions = []
            while current != start_state: 
                current, action = came_from[current]
                path.append(current)
                actions.append(action)
            path.reverse()
            actions.reverse()
            return MotionPlan(states = path, actions = actions)
        for next_state, action, move_cost in successors(grid, state): 
            new_cost = g_score[state] + move_cost
            if new_cost < g_score.get(next_state, float("inf")): 
                g_score[next_state] = new_cost 
                came_from[next_state] = state, action 
                heappush(
                    queue,
                    (new_cost + heuristic(next_state[:2]), next_state)
                )
    return None

    #raise NotImplementedError("TODO: implement primitive_astar() in primitive_planner.py (Day 3)")
