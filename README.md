# Husky path lab

Use Python 3.10 or newer. From this folder:

    python -m venv .venv
    source .venv/bin/activate
    python -m pip install -r requirements.txt
    python -m streamlit run app.py

On Windows PowerShell, activate with .\.venv\Scripts\Activate.ps1
Open the local address printed by Streamlit.

## First run

Choose "Compare saved paths" and keep "Use the two example paths" selected.
The panel draws both routes immediately. Each unfinished metric displays TODO.
Choose "Run planners" to set the start, goal and heuristic weight.

## Student tasks

Edit exercises.py. The four exercises can be completed and checked individually.

1. Implement astar. Use grid.neighbors(cell), a priority queue, cost-to-come,
   and parent links. Use an octile heuristic in metres on the eight-connected
   grid. Include the start and goal in the result. Return None when unreachable.
2. Implement weighted_astar. Reuse the first search and apply the weight only
   to its heuristic. At weight 1 the two algorithms should give equal cost.
3. Implement path_length. Sum the distances between consecutive poses.
4. Implement minimum_gap. Account for all segments, the footprint radius,
   occupied cell areas and the map boundary. A single pose has a clearance too.

Run the checks with:

    python -m unittest -v test_lab

## New one-week assignment: motion primitive A* (student scaffold)

**See [MOTION_PRIMITIVES_STUDENT_GUIDE.md](MOTION_PRIMITIVES_STUDENT_GUIDE.md)**
for the exact task, examples, hints and Monday–Friday schedule.

The Streamlit **Run planners** panel now includes a selectable **Motion Primitive A***
planner and an eight-heading **Start orientation** control. The plotting,
primitive sequence display and transition validation are already wired up.
The two existing planners continue to run normally.

**Intentionally unfinished (student writes these):**

- `motion_primitives.py`: seven `NotImplementedError` primitive functions,
  already registered in a working `successors()` dispatcher.
- `primitive_planner.py`: `primitive_astar()` with a clearly documented
  `MotionPlan(states, actions)` return contract.

The new planner displays a `TODO` message until implemented. This is expected.
The student-specific tests also fail until it is implemented; run them separately:

    python -m unittest -v test_motion_student

The original working tests still run independently:

    python -m unittest -v test_lab

## Map and path formats

Map: axis-aligned PNG or PGM up to 250,000 cells. Each pixel is one cell.
Opaque white (all colour channels at least 250) is free. Gray, dark and
transparent pixels count as obstacles. Enter the lower-left origin in metres
and the resolution in metres per pixel. Grid cells are (column,row), with
row 0 at the bottom. Grid.xy(cell) returns the cell centre in map metres.

CSV: UTF-8 with x,y column headers, positions in map-frame metres, in travel
order. Extra columns such as yaw are ignored for the circular model. For Husky
exports use the executable poses. Compare routes for the same map and task.

The default circular footprint radius is hypot(0.660,0.405) metres. It encloses
the lab's configured asymmetric planning rectangle about base_footprint.
This model is conservative in narrow passages. The clearance calculation
uses the swept circle along the polyline on the supplied static map.

The example aisle is 12 by 8 metres at 0.25 m/cell, with origin (0,0).
The two example CSV routes pass on opposite sides of its central obstacle.
