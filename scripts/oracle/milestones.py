"""Which milestone carries each item of the spec (port plan §4.1), and which modules have landed.

`LANDED` is the one list that a module's part edits: surface_parity.py then requires the module's whole surface, and
rust_test_ledger.py its tests and benches. What a test or a bench needs is read from the names it uses (rustsrc.py), so an item
that calls a later module waits for that one without being listed anywhere. (falak 2.0.1's script; that rule is raasta's.)
"""
import functools

import rustsrc as R

# The module files whose part has landed, and "M9" for the integration tests, the doc tests and the examples.
LANDED = ["error.rs", "logging.rs", "path.rs", "lib.rs", "grid.rs", "query.rs", "influence.rs", "dstar.rs", "incremental.rs",
          "batch.rs", "hpa.rs", "triangulate.rs", "offmesh.rs", "mesh.rs", "smooth.rs",
          "corridor.rs", "mesh3d.rs", "tiled.rs", "multilayer.rs",
          "region_mesh.rs", "collider_nav.rs", "heightfield.rs", "voxel.rs",
          "steer.rs", "steer3d.rs", "blend.rs", "follow.rs", "agent.rs", "formation.rs", "rvo.rs", "crowd.rs",
          "parallel.rs", "debug_draw.rs", "integration/soorat.rs", "integration/mod.rs", "M9"]

ORDER = ["M1", "M2", "M3", "M4", "M5", "M6", "M7", "M8", "M9", "held"]
OF = {"M1": "error logging path lib", "M2": "grid query influence", "M3": "dstar incremental hpa batch",
      "M4": "triangulate offmesh mesh smooth corridor", "M5": "mesh3d tiled multilayer",
      "M6": "region_mesh collider_nav heightfield voxel", "M7": "steer steer3d blend follow agent formation rvo crowd",
      "M8": "parallel debug_draw integration/soorat integration/mod", "held": "bridge"}      # D19: bridge lands in 2.1.0
FILES = {f"{name}.rs": ms for ms, names in OF.items() for name in names.split()}
HELD = "held until 2.1.0: ADR 005 row 16"
test_names, bench_names = functools.cache(R.test_names_used), functools.cache(R.bench_names_used)


@functools.cache
def homes():
    """{name: its file} of every type and free fn that another module can name and one file alone defines: what tells which modules
    a body needs."""
    seen = {}
    for f in R.FILES:
        for name in [x[0] for x in R.structs(f) + R.enums(f) if x[1]] + [x[2] for x in R.fns(f) if x[3] and not x[0]]:
            seen.setdefault(name, set()).add(f)
    return {name: min(files) for name, files in seen.items() if len(files) == 1}


def latest(files):
    return max((FILES[f] for f in files), key=ORDER.index)


def needs(names):
    return {homes()[n] for n in names if n in homes()}


def of_test(file, test):
    """(milestone, due) of a Rust test: the latest module of its own and those it names; an integration or doc test is M9's."""
    if not file.startswith("src/") or test.startswith("doc "):
        return "M9", "M9" in LANDED
    own = file.removeprefix("src/")
    files = {own} | (needs(test_names()[file][test]) if FILES[own] != "held" else set())
    return latest(files), files <= set(LANDED)


def of_bench(name):
    """(milestone, due) of a criterion bench: the latest module that it names."""
    files = needs(bench_names()[name])
    return latest(files), files <= set(LANDED)
