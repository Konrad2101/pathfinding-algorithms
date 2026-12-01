# Husky path lab

A Python-based path planning project for the Husky mobile robot, developed in the research environment of the Technical University of Munich (TUM).

The project implements and compares three path planning algorithms: A*, Weighted A*, and Motion Primitive A*. It includes occupancy-grid-based obstacle avoidance, path evaluation, collision checking, and interactive visualization through Streamlit.

## Features

- Implementation of A* and Weighted A* using an eight-connected grid.
- Implementation of orientation-aware Motion Primitive A*.
- Seven motion primitives for forward movement, backward movement, and rotation.
- Collision checking that accounts for the robot's circular footprint.
- Calculation of geometric path length and minimum obstacle clearance.
- Evaluation of movement costs, including turning and reversing penalties.
- Interactive visualization and comparison of planned and imported paths.
- Automated unit tests and additional experimental scenarios.

## Project status

All three planning algorithms and the seven motion primitives have been implemented. All 11 automated tests passed during the completed local evaluation.

The original student assignments and references to unfinished functions or TODO messages are retained below for documentation purposes. They describe the initial project scaffolding rather than the current implementation.

Use Python 3.10 or newer. From this folder:

    python -m venv .venv
    source .venv/bin/activate
    python -m pip install -r requirements.txt
    python -m streamlit run app.py

On Windows PowerShell, activate with `.\.venv\Scripts\Activate.ps1`
Open the local address printed by Streamlit.

## First run

Choose "Compare saved paths" and keep "Use the two example paths" selected.
The panel draws both routes immediately. Each unfinished metric displays TODO.
Choose "Run planners" to set the start, goal and heuristic weight.

## Implemented Algorithms

**A\***

A* searches for a geometrically shortest collision-free path using an eight-connected occupancy grid.

It uses an octile-distance heuristic, a priority queue, accumulated path costs, and parent links to reconstruct the resulting route.

**Weighted A\***

Weighted A* extends A* by multiplying the heuristic by a configurable weight:

f(n) = g(n) + w × h(n)

Higher heuristic weights can prioritize goal-directed exploration, potentially reducing search effort at the expense of path optimality.

**Motion Primitive A\***

Motion Primitive A* extends the search state to include the robot's orientation:

s = (x, y, heading)

Eight discrete headings are supported, separated by 45°.

The planner uses seven motion primitives:

| Primitive | Description |
|-----------|-------------|
| `F1`      | Move forward one cell |
| `F2`      | Move forward two cells |
| `B1`      | Move backward one cell |
| `L45`     | Rotate left by 45° |
| `R45`     | Rotate right by 45° |
| `FL45`    | Rotate left by 45°, then move forward |
| `FR45`    | Rotate right by 45°, then move forward |

The planner minimizes total movement costs, including geometric distance, turning penalties, and reversing penalties.

It returns a sequence of robot states and corresponding motion primitives.

The motion model is discrete: combined rotation-and-translation primitives do not represent continuous curved trajectories.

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
for the exact task, examples, hints and Monday-Friday schedule.

The Streamlit **Run planners** panel now includes a selectable **Motion Primitive A\***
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

## Experimental Evaluation

The algorithms were evaluated using multiple occupancy maps and different planning configurations.

The experiments included:
- Navigation on completely open maps.
- Collision-free navigation around obstacles.
- Comparison of A* and Weighted A* under different heuristic weights.
- Comparison of Motion Primitive A* with different initial orientations.
- Evaluation of backward movement and turning penalties.
- Unreachable-goal scenarios involving continuous obstacle walls.
- Investigation of how robot footprint radius affects path feasibility.
- Comparison of imported paths with respect to geometric length and obstacle clearance.

The experiments demonstrated that Motion Primitive A* can produce different planning costs for routes with identical geometric lengths because the robot's orientation and maneuvering requirements affect the result.

## Testing

The implementation was validated using the original and extended unit test suites.

Run both test suites using:

    python -m unittest -v test_lab test_motion_student

All 11 automated tests passed during the completed local evaluation.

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

## Project Structure

| File | Description |
|------|-------------|
| exercises.py | A*, Weighted A*, path length, and minimum clearance |
| motion_primitives.py | Seven motion primitives and successor generation |
| primitive_planner.py | Orientation-aware Motion Primitive A* |
| model.py | Occupancy grid and collision-checking functionality |
| app.py | Interactive Streamlit interface |
| test_lab.py | Original automated tests |
| test_motion_student.py | Motion primitive and planner tests |
| examples/ | Example occupancy maps and paths |

## Limitations

This project implements a simplified, discrete motion-planning model rather than a complete robot navigation and control system.

The robot is represented by a circular footprint, and the algorithm does not explicitly consider acceleration, continuous vehicle dynamics, or detailed wheel kinematics.

Turning and reversing penalties are predefined planning costs rather than experimentally measured energy consumption or execution times.

Planning time and computational performance were not systematically benchmarked. Consequently, the current experimental results do not establish which planner is computationally fastest.

## Authors and Contributors

- Konrad Seiler - Implementation of A*, Weighted A*, and Motion Primitive A*; development of the seven motion primitives; path evaluation, testing, and experimental analysis.
- Panagiotis Petropoulakis - Project conception and supervision; development and provision of the initial software framework, Streamlit integration, and testing infrastructure; technical guidance and feedback.

## Affiliations

- Chair of Computing in Civil and Building Engineering (CCBE), Technical University of Munich (TUM)
- TUM Georg Nemetschek Institute (GNI), Technical University of Munich (TUM)

## Acknowledgements

We would like to acknowledge Prof. Dr.-Ing. André Borrmann for his academic guidance and institutional support.

The project was developed within the academic and research environment of the Technical University of Munich, with support from the Chair of Computing in Civil and Building Engineering and the TUM Georg Nemetschek Institute.

## Citation

If you use or refer to this repository, please cite:

    @software{seiler_petropoulakis_2026,
      author = {Seiler, Konrad and Petropoulakis, Panagiotis},
      title = {Husky Path Planning Lab: A*, Weighted A*, and Motion Primitive A*},
      year = {2026},
      url = {https://github.com/Konrad2101/pathfinding-algorithms},
      note = {Python-based robot path planning and visualization}
    }

## README Inspiration

The structure and presentation of this README, particularly the sections on authorship, affiliations, acknowledgements, and citations, were informed by the following repositories:

- [VAMP MoveIt Planner Plugin - Anil Zeybek](https://github.com/anilzeybek/vamp-moveit-plunning-plugin)
- [Scale-Aware Monocular Depth Prediction for SLAM in Canonical Space - Panagiotis Petropoulakis](https://github.com/PetropoulakisPanagiotis/thesis)

These repositories served as documentation references and were not used as sources for the path-planning implementations.

## References

- [Red Blob Games - Introduction to A*](https://www.redblobgames.com/pathfinding/a-star/introduction.html)
- [YouTube - Video 1](https://www.youtube.com/watch?v=8Vva0bnMIEI)
- [YouTube - Video 2](https://www.youtube.com/watch?v=bZkzH5x0SKU)
- [YouTube - Video 3](https://www.youtube.com/watch?v=QR3U1dgc5RE)
- [YouTube - Video 4](https://www.youtube.com/watch?v=v_k6CiCWdOQ)
- [Carnegie Mellon University - Robotics Tutorial (PDF)](https://www.cs.cmu.edu/~maxim/files/tutorials/robschooltutorial_oct10.pdf)
- [Carnegie Mellon University Qatar - Path Planning (PDF)](https://web2.qatar.cmu.edu/~gdicaro/16311-Fall17/slides/16311-26-PathPlanning-1.pdf)
