"""Launch with python -m streamlit run app.py"""
from hashlib import sha256
from math import dist, isfinite
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.colors import ListedColormap
import streamlit as st

import exercises as ex
from model import Grid, HUSKY_RADIUS, read_map, read_path


EXAMPLES = Path(__file__).resolve().parent / "examples"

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
            "Metres per cell", min_value=0.001, value=0.05, format="%.3f"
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
    """Keep the panel usable while the student's functions are unfinished."""
    try:
        if not grid.can_stand(start) or not grid.can_stand(goal):
            return None, "Start or goal blocked for this footprint"

        cells = function(grid, start, goal, *args)
        if cells is None:
            return None, "No path found"
        if not cells or cells[0] != start or cells[-1] != goal:
            raise ValueError("Include the selected start and goal.")

        for a, b in zip(cells, cells[1:]):
            if b not in dict(grid.neighbors(a)):
                raise ValueError(f"Invalid move from {a} to {b}.")

        return [grid.xy(cell) for cell in cells], "Path found"
    except NotImplementedError as error:
        return None, str(error)
    except Exception as error:
        return None, f"Planner error: {error}"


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


traces = {}
start = goal = None

if mode == "Run planners":
    st.caption("Select grid cells. Row 0 is at the bottom of the map.")
    fields = st.columns(5)
    start = (
        cell_input(fields[0], "Start column", grid.w, 5),
        cell_input(fields[1], "Start row", grid.h, (grid.h - 1) // 2),
    )
    goal = (
        cell_input(fields[2], "Goal column", grid.w, grid.w - 6),
        cell_input(fields[3], "Goal row", grid.h, (grid.h - 1) // 2),
    )
    weight = fields[4].number_input("Heuristic weight", 1.0, 10.0, 1.5, 0.1)
    request = (grid_key, start, goal, weight)

    if st.button("Run both planners", type="primary"):
        results = {
            "A*": run_planner(ex.astar, start, goal),
            "Weighted A*": run_planner(ex.weighted_astar, start, goal, weight),
        }
        st.session_state["last_run"] = (request, results)

    previous = st.session_state.get("last_run")
    if previous and previous[0] == request:
        traces = previous[1]
    else:
        traces = {name: (None, "Ready to run") for name in ("A*", "Weighted A*")}

else:
    example = upload is None and st.checkbox("Use the two example paths", value=True)
    columns = st.columns(2)
    for column, name, filename in zip(
        columns, ("Path A", "Path B"), ("path_a.csv", "path_b.csv")
    ):
        if example:
            raw = (EXAMPLES / filename).read_bytes()
        else:
            selected = column.file_uploader(
                f"{name} CSV (x,y in metres)", type="csv", key=name
            )
            raw = None if selected is None else selected.getvalue()

        try:
            if raw is None:
                traces[name] = None, "Choose a CSV"
            else:
                traces[name] = read_path(raw), "Loaded"
        except Exception as error:
            traces[name] = None, f"CSV error: {error}"

    if all(points for points, _ in traces.values()):
        a, b = [points for points, _ in traces.values()]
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
for (name, (points, status)), color, style in zip(
    traces.items(), ("#116aaa", "#cf5315"), ("-", "--")
):
    length = gap = "—"
    if points is not None:
        xs, ys = zip(*points)
        ax.plot(xs, ys, style, color=color, linewidth=2, label=name)
        ax.plot(xs[0], ys[0], "o", color=color)
        ax.plot(xs[-1], ys[-1], "x", color=color)
        length = show_metric(ex.path_length, points)
        gap = show_metric(ex.minimum_gap, grid, points)

    records.append({"Path": name, "Length (m)": length, "Min gap (m)": gap})
    panel.caption(f"{name} · {status}")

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
    "or travel outside the map. Circles mark starts and crosses mark goals."
)
if any("TODO" in row.values() for row in records):
    panel.info("Implement the pending metrics in exercises.py.")
