"""Launch with python -m streamlit run app.py.

The Motion Primitive A* UI is intentionally ready before student TODOs are done.
"""
from hashlib import sha256
from math import dist, hypot, isfinite
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.colors import ListedColormap
import streamlit as st

import exercises as ex
from model import Grid, HUSKY_RADIUS, read_map, read_path
from motion_primitives import (
    DIRECTIONS, HEADING_NAMES, MotionPlan, PRIMITIVE_DESCRIPTIONS, successors,
)
from primitive_planner import primitive_astar


EXAMPLES = Path(__file__).resolve().parent / "examples"
PLANNER_NAMES = ("A*", "Weighted A*", "Motion Primitive A*")
PLOT_STYLES = {
    "A*": ("#116aaa", "-"),
    "Weighted A*": ("#cf5315", "--"),
    "Motion Primitive A*": ("#7c3bb0", "-"),
    "Path A": ("#116aaa", "-"),
    "Path B": ("#cf5315", "--"),
}

st.set_page_config(page_title="Husky path lab", layout="wide")
st.title("Husky path lab")
mode = st.radio(
    "Path source", ["Run planners", "Compare saved paths"], horizontal=True
)

with st.sidebar:
    st.header("Occupancy map")
    upload = st.file_uploader("PNG or PGM (white = free)", type=["png", "pgm"])
    if upload is None:
        data = (EXAMPLES / "aisle.pgm").read_bytes()
        res, x0, y0 = 0.25, 0.0, 0.0
        st.caption("Example aisle · 0.25 m/cell · origin (0, 0)")
    else:
        data = upload.getvalue()
        res = st.number_input(
            "Metres per cell", min_value=0.001, value=0.25, format="%.3f"
        )
        x0 = st.number_input("Lower-left x (m)", value=0.0)
        y0 = st.number_input("Lower-left y (m)", value=0.0)

    radius = st.number_input(
        "Circular footprint radius (m)", min_value=0.0,
        value=HUSKY_RADIUS, step=0.01, format="%.4f"
    )
    st.caption(
        "The default circle encloses the configured Husky rectangle. "
        "Unknown cells and the map edge count as obstacles."
    )

map_id = sha256(data).hexdigest()
grid_key = (map_id, res, x0, y0, radius)
if st.session_state.get("grid_key") != grid_key:
    try:
        st.session_state["grid"] = Grid(read_map(data), res, (x0, y0), radius)
    except Exception as error:
        st.error(f"Could not open the map: {error}")
        st.stop()
    st.session_state["grid_key"] = grid_key
grid = st.session_state["grid"]


def run_planner(function, start, goal, *args):
    """Original grid-only planner wrapper (unchanged path contract)."""
    try:
        if not grid.can_stand(start) or not grid.can_stand(goal):
            return None, "Start or goal blocked for this footprint", None

        cells = function(grid, start, goal, *args)
        if cells is None:
            return None, "No path found", None
        if not cells or cells[0] != start or cells[-1] != goal:
            raise ValueError("Include the selected start and goal.")

        for a, b in zip(cells, cells[1:]):
            if b not in dict(grid.neighbors(a)):
                raise ValueError(f"Invalid move from {a} to {b}.")

        return [grid.xy(cell) for cell in cells], "Path found", None
    except NotImplementedError as error:
        return None, str(error), None
    except Exception as error:
        return None, f"Planner error: {error}", None


def run_primitive_planner(start, start_heading, goal):
    """Ready-made UI adapter; student only fills the two new Python modules.

    Unlike run_planner(), validates pose+action transitions (including rotations),
    then converts cell positions to map-frame metres for the existing plot.
    """
    try:
        if not grid.can_stand(start) or not grid.can_stand(goal):
            return None, "Start or goal blocked for this footprint", None

        plan = primitive_astar(grid, start, start_heading, goal)
        if plan is None:
            return None, "No path found", None
        if not isinstance(plan, MotionPlan):
            raise ValueError("Return a MotionPlan(states=[...], actions=[...]).")
        if not plan.states or plan.states[0] != (*start, start_heading):
            raise ValueError("The first state must be (start_x, start_y, start_heading).")
        if plan.states[-1][:2] != goal:
            raise ValueError("The final state must be at the selected goal cell.")
        if len(plan.actions) != len(plan.states) - 1:
            raise ValueError("Need exactly one action per state transition.")

        total_cost = 0.0
        for before, after, action in zip(
            plan.states, plan.states[1:], plan.actions
        ):
            # Unlike the old run_planner, repeated (x,y) cells are legal
            # when the primitive rotates in place.
            options = [cost for candidate, name, cost in successors(grid, before)
                       if candidate == after and name == action]
            if not options:
                raise ValueError(f"Illegal {action} move from {before} to {after}.")
            total_cost += options[0]

        # Remove repeated positions for the geometric path length and clearance.
        points = []
        for x, y, _ in plan.states:
            xy = grid.xy((x, y))
            if not points or points[-1] != xy:
                points.append(xy)

        meta = {
            "states": plan.states,
            "actions": plan.actions,
            "cost": total_cost,
            "turns": sum(a in ("L45", "R45", "FL45", "FR45")
                         for a in plan.actions),
            "backward": plan.actions.count("B1"),
        }
        return points, "Path found", meta
    except NotImplementedError as error:
        return None, str(error), None
    except Exception as error:
        return None, f"Planner error: {error}", None


def show_metric(function, *args):
    try:
        value = float(function(*args))
        if not isfinite(value) or value < 0:
            raise ValueError("Expected a finite nonnegative distance.")
        return f"{value:.3f}"
    except NotImplementedError:
        return "TODO"
    except Exception as error:
        return f"Error: {error}"


def cell_input(column, label, size, default):
    if size == 1:
        column.caption(f"{label}: 0")
        return 0
    return column.number_input(
        label, 0, size - 1, min(max(default, 0), size - 1),
        key=f"{map_id}:{label}"
    )


def draw_heading_arrows(ax, states):
    """Show orientation at a sample of distinct cells, avoiding arrow clutter."""
    last_heading_by_cell = {}
    for x, y, heading in states:
        last_heading_by_cell[(x, y)] = heading

    samples = list(last_heading_by_cell.items())
    stride = max(1, (len(samples) + 23) // 24)
    samples = samples[::stride]
    if not samples:
        return

    xs, ys, us, vs = [], [], [], []
    for (x, y), heading in samples:
        px, py = grid.xy((x, y))
        dx, dy = DIRECTIONS[heading]
        unit = hypot(dx, dy)
        xs.append(px)
        ys.append(py)
        us.append(dx / unit * grid.res * 0.80)
        vs.append(dy / unit * grid.res * 0.80)
    ax.quiver(xs, ys, us, vs, angles="xy", scale_units="xy", scale=1,
              width=0.004, color="#663398", zorder=7, label="Robot heading")


traces = {}  # name -> (points_in_metres, status, optional_motion_metadata)
start = goal = None

if mode == "Run planners":
    st.caption("Select grid cells. Row 0 is at the bottom of the map.")
    fields = st.columns(6)
    start = (
        cell_input(fields[0], "Start column", grid.w, 5),
        cell_input(fields[1], "Start row", grid.h, (grid.h - 1) // 2),
    )
    goal = (
        cell_input(fields[2], "Goal column", grid.w, grid.w - 6),
        cell_input(fields[3], "Goal row", grid.h, (grid.h - 1) // 2),
    )
    weight = fields[4].number_input("Heuristic weight", 1.0, 10.0, 1.5, 0.1)
    start_heading = fields[5].selectbox(
        "Start orientation", options=list(range(8)),
        format_func=lambda index: HEADING_NAMES[index]
    )
    selected = st.multiselect(
        "Planners to run", options=list(PLANNER_NAMES),
        default=list(PLANNER_NAMES),
        help="Motion Primitive A* is a student template and shows TODO until implemented."
    )
    request = (grid_key, start, goal, weight, start_heading, tuple(selected))
    if "Motion Primitive A*" in selected:
        with st.expander("Student task: the seven motion primitives"):
            st.table([
                {"Primitive": name, "Action": description}
                for name, description in PRIMITIVE_DESCRIPTIONS.items()
            ])
            st.caption(
                "Fill the seven TODO functions in motion_primitives.py and "
                "primitive_astar() in primitive_planner.py. See "
                "MOTION_PRIMITIVES_STUDENT_GUIDE.md for daily tasks and tests."
            )

    if st.button("Run selected planners", type="primary", disabled=not selected):
        results = {}
        if "A*" in selected:
            results["A*"] = run_planner(ex.astar, start, goal)
        if "Weighted A*" in selected:
            results["Weighted A*"] = run_planner(
                ex.weighted_astar, start, goal, weight
            )
        if "Motion Primitive A*" in selected:
            results["Motion Primitive A*"] = run_primitive_planner(
                start, start_heading, goal
            )
        st.session_state["last_run"] = (request, results)

    previous = st.session_state.get("last_run")
    if previous and previous[0] == request:
        traces = previous[1]
    else:
        traces = {name: (None, "Ready to run", None) for name in selected}

else:
    example = upload is None and st.checkbox("Use the two example paths", value=True)
    columns = st.columns(2)
    for column, name, filename in zip(
        columns, ("Path A", "Path B"), ("path_a.csv", "path_b.csv")
    ):
        if example:
            raw = (EXAMPLES / filename).read_bytes()
        else:
            selected_file = column.file_uploader(
                f"{name} CSV (x,y in metres)", type="csv", key=name
            )
            raw = None if selected_file is None else selected_file.getvalue()

        try:
            if raw is None:
                traces[name] = None, "Choose a CSV", None
            else:
                traces[name] = read_path(raw), "Loaded", None
        except Exception as error:
            traces[name] = None, f"CSV error: {error}", None

    if all(points for points, _, _ in traces.values()):
        a, b = [points for points, _, _ in traces.values()]
        if dist(a[0], b[0]) > res / 2 or dist(a[-1], b[-1]) > res / 2:
            st.warning(
                "The endpoints differ by more than half a cell. "
                "Check whether the paths use the same map frame and task."
            )

plot, panel = st.columns([3, 2])
panel.subheader("Path comparison")
fig, ax = plt.subplots(figsize=(7, 4.5))

xmin, ymin, xmax, ymax = grid.frame.bounds
ax.imshow(
    grid.blocked, origin="lower", extent=(xmin, xmax, ymin, ymax),
    cmap=ListedColormap(["#f3f5f2", "#313c46"]),
    vmin=0, vmax=1, interpolation="nearest",
)

records = []
for name, (points, status, meta) in traces.items():
    color, style = PLOT_STYLES.get(name, ("#206b6d", "-"))
    length = gap = "—"
    if points is not None:
        xs, ys = zip(*points)
        ax.plot(xs, ys, style, color=color, linewidth=2, label=name)
        ax.plot(xs[0], ys[0], "o", color=color)
        ax.plot(xs[-1], ys[-1], "x", color=color)
        length = show_metric(ex.path_length, points)
        gap = show_metric(ex.minimum_gap, grid, points)
        if meta is not None:
            draw_heading_arrows(ax, meta["states"])

    records.append({
        "Path": name,
        "Length (m)": length,
        "Min gap (m)": gap,
        "Plan cost": f"{meta['cost']:.3f}" if meta is not None else "—",
        "Turns": meta["turns"] if meta is not None else "—",
    })
    panel.caption(f"{name} · {status}")
    if meta is not None:
        panel.caption(
            f"Motion primitives: {len(meta['actions'])} actions · "
            f"{meta['turns']} turns · {meta['backward']} backward moves"
        )
        with panel.expander("Selected primitive sequence"):
            actions = meta["actions"]
            st.code(" → ".join(actions[:120]) + (" → …" if len(actions) > 120 else ""))

if start is not None:
    for cell, marker, label in ((start, "o", "Start"), (goal, "X", "Goal")):
        ax.scatter(
            *grid.xy(cell), marker=marker, s=68, c="#243947",
            edgecolors="white", zorder=5, label=label,
        )

if ax.get_legend_handles_labels()[0]:
    ax.legend(loc="best")
ax.set(
    xlabel="Map x (m)", ylabel="Map y (m)", aspect="equal",
    xlim=(xmin, xmax), ylim=(ymin, ymax),
)
fig.tight_layout()
plot.pyplot(fig)
plt.close(fig)

panel.table(records)
panel.caption(
    "Gap is measured along the entire route. Zero means contact, overlap "
    "or travel outside the map. Motion plan cost includes rotation and reverse "
    "penalties; it is not the same as path length."
)
if any("TODO" in str(value) for row in records for value in row.values()):
    panel.info("Implement the pending metrics in exercises.py.")
if "Motion Primitive A*" in traces and traces["Motion Primitive A*"][1].startswith("TODO"):
    panel.info(
        "Student work: implement the seven functions in motion_primitives.py "
        "and the search in primitive_planner.py. The app integration is ready."
    )
