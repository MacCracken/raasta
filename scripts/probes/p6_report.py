"""P5's and P6's figures from the timed processes: `python3 -I -B scripts/probes/p6_report.py build/probes` (run.sh --timing calls it).

A figure is the least of all processes. A bench is *run* when a loop does the whole of its work but for allocating, *counted* when it is
the price of a loop times how often the oracle's model runs it there, and *part* when that leaves out some of its work. Exit 1 unless
every process gave the model's answers, in each form of the sign.
"""
import json
import re
import sys
from pathlib import Path

HERE = Path(sys.argv[1])
ROOT = Path(__file__).resolve().parents[2]
model = dict(line.split()[1:] for line in (HERE / "p6-model.txt").read_text().splitlines())
counts = json.loads((HERE / "p6-counts.json").read_text())


def timed(name):
    least, seen, calls = {}, {}, {}
    for line in (HERE / name).read_text().splitlines():
        loop, _, ps, _, count, _, digest = line.split()
        if model[loop] != digest:
            sys.exit(f"FAIL: {loop} in {name} does not give the model's answer")
        least[loop] = min(least.get(loop, 1e18), int(ps) / 1000)
        seen.setdefault(loop, []).append(int(ps) / 1000)
        calls[loop] = int(count)
    return least, seen, calls


ns, seen, calls = timed("p6-time.out")
if set(ns) != set(model):
    sys.exit("FAIL: a loop is missing")
floor = ns["floor"]
ns = {k: v - floor if k != "floor" else v for k, v in ns.items()}
forms = {name: {k: v - floor for k, v in timed(f"p6-{name}.out")[0].items()} for name in ("plain", "call", "filter")}


def show(x):
    return f"{x:,.0f}" if x >= 100 else f"{x:.1f}"


print(f"floor {floor:.1f} ns a call, taken off every figure\n")
off = sorted((sorted(v)[len(v) // 2] / min(v), k) for k, v in seen.items() if k != "floor")
print(f"the median process is {off[len(off) // 2][0]:.2f} times the least at the median loop, {off[-1][0]:.2f} at the worst ({off[-1][1]})"
      + (": the host was not quiet, so take these again\n" if off[len(off) // 2][0] > 1.1 else "\n"))

print("| Tier of `orient2d_sign` | ns a call |\n|---|---:|")
for name in ("filter", "certificate", "expansion", "integers"):
    print(f"| {name} | {ns['sign_' + name] / 64:.1f} |")

print("\n| Loop | Signs | Left by the filter | Plain f64 | Filter in the loop, zeros first | Filter in the loop | A call for each |")
print("|---|---:|---:|---:|---:|---:|---:|")
for loop, (n, _, zeros, rest) in counts["signs"].items():
    row = [forms["plain"][loop], ns[loop], forms["filter"][loop], forms["call"][loop]]
    print(f"| {loop} | {n:,} | {zeros + rest} | {show(row[0])} | " + " | ".join(f"{show(x)} ({x / row[0]:.2f})" for x in row[1:]) + " |")

print("\n| D1's conversions | all f32 | f32 data, f64 evaluation | |\n|---|---:|---:|---:|")
for name, a, b in (("A\\*, open 50 × 50", "astar32_50", "astar_50"), ("A\\*, maze 50 × 50", "astar32_maze", "astar_maze"),
                   ("ORCA, 496 pairs of planes", "clip32", "clip_widened"), ("the same from f64 planes, as the port holds them", "clip32", "clip64")):
    print(f"| {name} | {show(ns[a])} | {show(ns[b])} | {ns[b] / ns[a]:.2f} |")

fill = ns["fill_lanes"] / 16
print(f"\na 200 × 200 fill, {show(ns['fill_200'])} ns by words and {show(ns['fill_lanes'])} by lanes; "
      f"a decay of 10,000 cells, {show(ns['decay'])} and {show(ns['decay_lanes'])}; "
      f"the colliders' cells, {show(ns['clear_cells'])} by distance and {show(ns['clear_near'])} by touch")
# A cell costs more where a search runs straight to its goal, as each opens most of its neighbours, than where it floods the grid; and
# less in a small grid, whose heap is not as deep. `cells` is for HPA*'s clusters of 16 × 16.
price = {
    "cells": ns["flow_20"] / 400, "straight": (ns["astar_50"] - fill) / 49,
    "sights": (ns["theta_50"] - ns["astar_50"]) / counts["benches"]["theta_50x50"]["sights"],
    "steps": ns["flow_20"] / 400 / 8, "nodes": ns["mesh_1000"] / 1000, "entered": ns["mesh_1000"] / 1000,
    "signs": ns["holds_round"] / counts["signs"]["holds_round"][0], "parts": ns["raster_scene"] / calls["raster_scene"] / 2,
}
print("\nprices, ns: " + ", ".join(f"{k} {v:.1f}" for k, v in price.items()) + f", a 50 × 50 fill {fill:.0f}")


def count(bench, cells="cells"):
    return sum(price[cells if k == "cells" else k] * n for k, n in counts["benches"][bench].items())


held = {
    "astar_100": 4 * fill + 99 * price["straight"], "astar_batch": 100 * fill + calls["astar_batch"] * price["straight"],
    "flow_50": 2500 * price["cells"], "mesh_100": 100 * price["entered"],
}
print("the prices, held to loops that are run: " + ", ".join(f"{k} {v / ns[k]:.2f}" for k, v in held.items()))


mesh_100, blocks = ns["mesh_100"], ns["regions"] + ns["rectangles"]
RUN = {
    "grid_astar_10x10": "astar_10", "grid_astar_50x50": "astar_50", "grid_astar_100x100": "astar_100", "grid_astar_50x50_obstacles": "astar_maze",
    "jps_50x50": "jps_50", "jps_100x100": "jps_100", "jps_50x50_obstacles": "jps_maze", "theta_50x50": "theta_50", "theta_50x50_obstacles": "theta_maze",
    "flow_field_20x20": "flow_20", "flow_field_50x50": "flow_50", "navmesh_path_10_polys": "mesh_10", "navmesh_path_100_polys": "mesh_100",
    "navmesh_path_500_polys": "mesh_500", "navmesh_path_1000_polys": "mesh_1000", "triangulate_20gon": "ears_round", "funnel_smooth_20_points": "smooth",
    "steer_arrive": "arrive", "avoid_obstacles_10": "avoid", "agent_tick": "tick", "rvo_step_20_agents": "rvo_20", "grid_astar_batch_100": "astar_batch",
    "astar_200x200_batch20": "astar_200", "weighted_astar_50x50_w2": "astar_w2", "connected_components_50x50": "components",
    "query_object_50x50": "astar_50", "dstar_compute_50x50": "dstar", "dstar_replan_50x50": "dstar_wall", "navmesh_path_costs_100": "mesh_100",
    "navmesh_path_filtered_100": "mesh_100", "navmesh_path_carved_100": "mesh_100", "navmesh_to_bytes_100": "to_bytes",
    "navmesh_from_bytes_100": "from_bytes", "rvo_step_100_agents": "rvo_100", "blend_weighted_8": "blend", "formation_slots_20": "slots",
    "influence_stamp_circle": "stamp", "influence_decay_100x100": "decay_lanes",
}
COUNTED = {
    "partial_path_50x50_blocked": (2 * ns["astar_half"], "counted: every cell twice"),
    "lazy_theta_50x50": (fill + count("lazy_theta_50x50", "straight"), "counted: cells, sights"),
    "bidirectional_50x50": (2 * fill + count("bidirectional_50x50", "straight"), "counted: cells"),
    "fringe_50x50": (fill + count("fringe_50x50", "straight"), "counted: cells"),
    "hpa_build_200x200": (count("hpa_build_200x200"), "counted: cells"),
    "hpa_200x200_batch20": (count("hpa_200x200_batch20"), "counted: cells, steps checked, nodes"),
    "tiled_path_8x8_tiles_long": (count("tiled_path_8x8_tiles_long"), "part: polygons and signs; finding a tile is left out"),
    "tiled_path_32x32_tiles_short": (count("tiled_path_32x32_tiles_short"), "part: the same"),
    "crowd_step_20_agents": (ns["rvo_20"], "part: the density cells are left out"),
    "steer_seek": (ns["arrive"], "part: `arrive`, which does more"),
    "navmesh_bake_square": (ns["ears_square"] + count("navmesh_bake_square"), "part: the table of edges is left out"),
    "navmesh_bake_l_shape": (ns["ears_l"] + count("navmesh_bake_l_shape"), "part: the table of edges is left out"),
    "navmesh_random_point": (3 * ns["holds_cells"] / 64, "part: three passes over four corners"),
    "erode_navmesh_20": (count("erode_navmesh_20"), "part: signs and cuts of another method"),
    "collider_nav_20x20": (ns["clear_near"] + blocks, "part: the polygons are left out"),
    "heightfield_bake_20x20": (2 * ns["raster_floor"] + blocks, "part: spans and polygons are left out"),
    "heightfield_bake_obstacles": (2 * ns["raster_scene"] + blocks, "part: spans, erosion and polygons are left out"),
}
print("\n| Bench | Rust 1.1.0 | Forecast | Times Rust | How |\n|---|---:|---:|---:|---|")
ratios = []
table = (ROOT / "docs/benchmarks-rust-v-cyrius.md").read_text(encoding="utf-8")
for bench, mark, rust in re.findall(r"^\| `(\w+)`( [¹²])? \| ([\w.,]+) \|", table, re.M):
    ours, how = (ns[RUN[bench]], "run") if bench in RUN else COUNTED[bench]
    times = "—" if rust == "folded" else f"{ours / float(rust.replace(',', '')):.1f}"
    if times != "—" and not mark:
        ratios.append((ours / float(rust.replace(",", "")), bench, how))
    print(f"| `{bench}`{mark} | {rust} | {show(ours)} | {times} | {how} |")
if len(RUN) + len(COUNTED) != 55:
    sys.exit("FAIL: not the 55 benches")
run = sorted(r for r in ratios if r[2] == "run")
print(f"\nof the {len(run)} run whole that have a Rust time: {run[0][0]:.1f} ({run[0][1]}) to {run[-1][0]:.1f} ({run[-1][1]}), the median {run[len(run) // 2][0]:.1f}")
