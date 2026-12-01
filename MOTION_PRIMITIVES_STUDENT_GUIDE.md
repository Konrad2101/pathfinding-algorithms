# Student assignment: Motion Primitive A* (one week)

Hi,

For this week, I want you to extend your existing **Husky path lab** with a simple **orientation-aware motion-primitive planner**. You already have A* and Weighted A* working in `exercises.py`. Please **keep those implementations** and build on them instead of starting over.

I have prepared the Streamlit app for you: when you choose **Run planners**, you can now select **Motion Primitive A*** and choose the robot's **start orientation**. The new option intentionally displays `TODO` until you implement the missing code.

## 1. Implement these seven primitives

| Name | Meaning | Example from `(4, 4, 0)` (heading East) |
|---|---|---|
| `F1` | Forward one cell | `(5, 4, 0)` |
| `F2` | Forward two cells | `(6, 4, 0)` |
| `B1` | Backward one cell, same heading | `(3, 4, 0)` |
| `L45` | Turn left by 45° in place | `(4, 4, 1)` |
| `R45` | Turn right by 45° in place | `(4, 4, 7)` |
| `FL45` | Turn left 45°, then move one cell | `(5, 5, 1)` |
| `FR45` | Turn right 45°, then move one cell | `(5, 3, 7)` |

A robot state is `(column, row, heading)`. Headings are numbered counterclockwise:

`0 E, 1 NE, 2 N, 3 NW, 4 W, 5 SW, 6 S, 7 SE`.

*Important:* `FL45` and `FR45` are a rotation **followed by** a straight step, not smooth vehicle steering arcs. The Husky has a circular collision footprint in this lab, so the footprint is independent of orientation. The heading is needed for the **allowed motion**, not for the collision footprint.

## 2. Where you should write code

I have created two student files:

1. **`motion_primitives.py` — Days 1–2:** Fill in the seven `raise NotImplementedError(...)` functions. You do not need to change the provided `successors()` dispatcher or the `DIRECTIONS` table.
2. **`primitive_planner.py` — Day 3:** Fill in `primitive_astar(grid, start, start_heading, goal)`. Adapt your own A* search, but use states `(x, y, heading)` and call `successors(grid, state)` instead of `grid.neighbors(cell)`.

`MotionPlan` is already provided. Return `MotionPlan(states=[...], actions=[...])`, where `actions[i]` is the move used to go from `states[i]` to `states[i+1]`. Keep in-place turn states in the plan; they are needed to show the robot orientation.

### Motion primitive implementation hints

You can use:

```python
from motion_primitives import DIRECTIONS, step_cost_if_clear

# Example only: given state=(x, y, heading)
# dx, dy = DIRECTIONS[heading]
# destination = (x + dx, y + dy)
# cost = step_cost_if_clear(grid, (x, y), destination)
# if cost is None:   # blocked or outside map
#     return None
```

- The helper `step_cost_if_clear()` is already implemented and reuses `Grid.neighbors()` in `model.py`. It checks the full one-cell motion, including diagonal corner cutting and the Husky radius.
- For `F2`, check **both** one-cell edges. Checking only the final cell is incorrect; you could jump over an obstacle.
- For `B1`, move opposite to `DIRECTIONS[heading]`, but do not change the heading. You can multiply the translation cost by `REVERSE_COST_FACTOR`.
- For `L45`, use `(heading + 1) % 8`, and for `R45`, use `(heading - 1) % 8`. In-place turns need a **positive** cost, e.g. `grid.res * TURN_COST_FACTOR`.
- For `FL45`/`FR45`, turn first, then take one safe step in the **new** heading. Add turning and movement costs.
- Any action that would go through a blocked cell or exit the map should return `None`.

Cost choices: keep distance in **metres** and penalties in equivalent cost units. A simple baseline is forward cost = travelled metres, reverse cost = 1.2 × metres, turn cost = `0.35 × grid.res`, and combined turn-and-forward cost = turn cost + travelled metres. The heuristic in the planner must not overestimate these costs.

### Planner hints

Look at the heap/parent-link structure in `exercises._search()`. In your new planner:

```python
start_state = (start[0], start[1], start_heading)
# g_score uses State keys, e.g. (5, 8, 2)
# for next_state, action, move_cost in successors(grid, current_state):
#     ...
```

Keep `came_from[next_state] = (current_state, action)`. For a heuristic, use Euclidean grid distance in metres: `grid.res * hypot(goal_x - x, goal_y - y)`. Stop when the state reaches the goal **cell**; the final heading is free. A start equal to the goal should give one state and an empty action list. Return `None` if there is no possible route.

## 3. App integration (already prepared)

I have added the new UI plumbing in `app.py`:

- A planner selector with **A***, **Weighted A*** and **Motion Primitive A***.
- A starting orientation selector (eight headings).
- A separate path validator that accepts in-place turns and checks the sequence of action names and next states against `successors()`.
- Visualization of the resulting polyline, small heading arrows, the ordered primitive names, turn count, reverse count and total planning cost.
- Existing map upload, footprint radius, path comparison and the first two planners are preserved.

**Please do not rewrite `app.py` unless you want an extra visualization.** Once your TODO functions are implemented, the new planner appears in the app automatically.

A note about plotting: rotations stay in `MotionPlan.states`, but the app removes consecutive duplicate `(x, y)` positions when calculating geometric path length/clearance. **Total planning cost** includes penalties and is reported separately from **path length**.

## 4. One-week work plan

| Day | Deliverable |
|---|---|
| Monday | Read `exercises.py` and `model.py`; implement `F1`, `B1`, `L45`, `R45` |
| Tuesday | Implement `F2`, `FL45`, `FR45`; test blocked edges and corners |
| Wednesday | Implement `primitive_astar()` using heapq, g_score, parent links, and `successors()` |
| Thursday | Run all three planners in Streamlit; inspect path, arrows, and sequence |
| Friday | Run tests; compare results; explain how motion primitives change the route |

## 5. Testing

Keep the existing working tests passing:

```bash
python -m unittest -v test_lab
```

I have added a **separate** set of student acceptance tests. They **fail intentionally** until you complete the new TODO functions:

```bash
python -m unittest -v test_motion_student
```

The new tests check the seven moves from an easy starting pose, intermediate collision checking for `F2`, diagonal corner cutting, the planner output format, and unreachable goals.

Launch the app with:

```bash
python -m pip install -r requirements.txt
python -m streamlit run app.py
```

## 6. What I want to see on Friday

- A path reaching the goal on an open map.
- A collision-free route around an obstacle.
- No result when an obstacle wall makes the goal unreachable.
- A comparison of normal A* and Motion Primitive A*: **distance**, **number of turns**, **backward moves**, and **planning cost** (cost only applies to the new planner).
- A brief explanation of the seven primitives and how the robot orientation affects planning.

If you finish early, you can try curved motion primitives later. Do **not** add ROS 2 integration or full Hybrid A* this week.

## Optional references

- [Red Blob Games: A* introduction](https://www.redblobgames.com/pathfinding/a-star/introduction.html)
- [Red Blob Games: A* implementation](https://www.redblobgames.com/pathfinding/a-star/implementation.html)
- [PythonRobotics: State Lattice Planning](https://atsushisakai.github.io/PythonRobotics/modules/5_path_planning/state_lattice_planner/state_lattice_planner.html)
- [PythonRobotics source: State Lattice Planner](https://github.com/AtsushiSakai/PythonRobotics/tree/master/PathPlanning/StateLatticePlanner)

The State Lattice reference is much more advanced than your assignment; use it only to understand the idea.
