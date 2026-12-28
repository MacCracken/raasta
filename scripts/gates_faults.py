"""Plants one fault at a time in a copy of the tree, and requires scripts/gates.sh to refuse it by the step that is there for it.

    python3 -I -B scripts/gates_faults.py                 # every fault, five to fifteen minutes; exit 1 if one gets past the gate
    python3 -I -B scripts/gates_faults.py --only suites    # those whose group or name holds this
    python3 -I -B scripts/gates_faults.py --keep           # leave the copies, for a look at their logs

The maintainer's tree is only read, but for build/, which git ignores: there each copy has a folder of its own, with a link to ../hisab
beside it. It runs the one group of the gate that the fault belongs to. A group that refuses its copy with nothing planted would
refuse every fault, so each group first has to pass as it is. In a copy, the truth and sweeps groups are held to a few of theirs: that its
checks see what is wrong in the solvers and the model is `truth_check.py --self-test`'s and `sweep.py --undo`'s to show.
"""
import argparse
import os
import queue
import shutil
import subprocess
import sys
import tempfile
import time
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
MODULE = "# spec: steer.rs\n\n# The area of a square.\nfn raasta_square_area(side: f64): f64 {\n    return side * side;\n}\n"
CALLS = ('# The new module\'s.\nfn test_module() {\n    test_group("module");\n    var a: f64 = raasta_square_area(3.0);\n'
         '    assert_eq(f64_eq(a, 9.0), 1, "a square of side 3");\n    return 0;\n}\n\n# Runs the suite;')
LISTS = ("[lib]\nmodules = [\n", "[lib.parallel]\nmodules = [\n")
BUNDLES = "cyrius distlib --all > /dev/null 2>&1; true"    # it ends with 1, since the bridge's bundle does not compile by itself; the gate looks at what it wrote
FEW = [("scripts/gates.sh", "truth_check.py --self-test", "truth_check.py --self-test --only orca"),
       ("scripts/gates.sh", "sweep.py --jobs", "sweep.py --only clusters --jobs"),
       ("scripts/gates.sh", "sweep.py --undo --first", "sweep.py --undo hpa_walls --first")]
LAST_SUITE = "    test_hisab_orientation();\n"
SUITES = len(list((ROOT / "tests").rglob("*.tcyr")))
# As many functions as src/ has, which halves the coverage however large the library grows.
IDLE = "# idle.cyr — functions that nothing calls.\n" + "".join(
    f"\n# The number {k}.\n#must_use\n#pure\nfn raasta_idle_{k}(): i64 {{\n    return {k};\n}}\n"
    for k in range(sum(p.read_text(encoding="utf-8").count("\nfn raasta_") for p in (ROOT / "src").glob("*.cyr"))))


def module(text=MODULE):
    """The edits that make a copy hold one module more, in its bundles and with a test."""
    return [("src/square.cyr", None, text), *(("cyrius.cyml", of, of + '    "src/square.cyr",\n') for of in LISTS),
            ("tests/raasta.tcyr", "# Runs the suite;", CALLS),
            ("tests/raasta.tcyr", "\n# The stdlib links.", '\ninclude "src/square.cyr"\n\n# The stdlib links.'),
            ("tests/raasta.tcyr", LAST_SUITE, LAST_SUITE + "    test_module();\n")]


def in_suite(code):
    return ("tests/raasta.tcyr", LAST_SUITE, LAST_SUITE + code)


# (group, what is planted, the edits [(file, old text or None for a new file or END for its end, new text)], the step that must fail or
# None where the gate must pass). A command that a copy runs before the gate is an edit whose file is `$`.
END = object()
FAULTS = [
    ("reference", "nothing", [], None),
    ("build", "nothing", [], None),
    ("suites", "nothing", [], None),
    ("hygiene", "nothing", [], None),
    ("last", "nothing", [], None),
    ("truth", "nothing", FEW, None),
    ("sweeps", "nothing", FEW, None),
    ("build", "nothing but a new module", [*module(), ("$", None, BUNDLES)], None),

    ("hygiene", "a vendored file that was edited", [("lib/string.cyr", END, "# edited\n")], "deps-locked"),
    ("reference", "a golden digest that is not the corpus's", [("scripts/oracle/digests.txt", "  tests/golden/math.tsv", "0  tests/golden/math.tsv")], "gen-digests"),
    ("reference", "a table of the corpus that is not the corpus's", [("scripts/oracle/README.md", "| `heap` | 144 | S |", "| `heap` | 145 | S |")], "gen-check"),
    ("reference", "a generator that rounds otherwise", [("scripts/oracle/golden.py", "def h(x): return f\"h:{M.bits32(float(x)):08x}\"",
                                                         "def h(x): return f\"h:{M.bits32(float(x)) ^ 1:08x}\"")], "gen-digests"),
    ("reference", "a recorded fact that is not the spec's", [("scripts/oracle/spec_facts.txt", "'grid_astar_10x10': '1098.9000'",
                                                               "'grid_astar_10x10': '1098.8000'")], "spec-facts"),
    ("reference", "a literal with a zero dropped", module(MODULE.replace("side * side", "side * side * 0.001")), "literals "),
    ("reference", "a function of the spec's that is gone", [("src/bridge.cyr", "fn raasta_slope_to_speed_scale(", "fn raasta_slope_to_speed(")], "surface-parity"),
    ("reference", "a test that nothing ports", [("tests/parallel.tcyr", "# rust src/parallel.rs: parallel_many_requests", "# parallel_many_requests")], "test-ledger "),
    ("reference", "an example that is gone", [("$", None, "rm docs/examples/steering.cyr")], "test-ledger "),
    ("reference", "a ported test that nothing calls", [("tests/steer.tcyr", "    ported_flocks();\n", "")], "test-ledger "),
    ("reference", "a test that ports nothing of the spec", [("tests/raasta.tcyr", "# The stdlib links.", "# rust src/grid.rs: no_such_test")], "test-ledger "),
    ("reference", "a ledger that is not current", [("docs/development/rust-test-ledger.md", "of 744 tests", "of 745 tests")], "test-ledger "),
    ("reference", "a Rust time that was not recorded", [("docs/benchmarks-rust-v-cyrius.md", "| 5,652 |", "| 5,562 |")], "test-ledger "),
    ("reference", "a stand-in whose gap is closed", [("src/main.cyr", "# Entry point", "# UPSTREAM(L1)\n# Entry point")], "upstream-ledger"),
    ("reference", "an open request that is called closed", [("docs/development/raasta-port-plan.md", "marked `UPSTREAM(L4)` | **open,",
                                                             "marked `UPSTREAM(L4)` | **closed,")], "upstream-ledger"),
    ("reference", "a link to no file", [("README.md", END, "\n[gone](docs/gone.md)\n")], "doc-links "),
    ("reference", "a name the library will not have", [("README.md", END, "\n`raasta_nav_grid_knew`\n")], "doc-links "),

    ("build", "an entry that does not compile", [("src/main.cyr", "return 0;", "return nothing_of_the_kind;")], "build-elf"),
    ("build", "a float warning", [("src/main.cyr", "    return 0;", "    var a: f32 = 1.5;\n    var b: f64 = 2.5;\n    var c: f64 = b * a;\n    return 0;")],
     "build-elf (1 warnings)"),
    ("build", "a program that does not run on one target", [("src/main.cyr", "    return 0;", "    #ifdef CYRIUS_TARGET_WIN\n    return 3;\n    #endif\n    return 0;")],
     "runs-pe"),
    ("build", "a bundle that is not the modules'", [*module(), ("$", None, BUNDLES), ("src/square.cyr", "side * side;", "side * side + 0.0;")],
     "distlib-check"),
    ("build", "a bundle that uses what nothing defines", [*module(MODULE.replace("return side", "_raasta_gone();\n    return side")), ("$", None, BUNDLES)],
     "distlib-check"),

    ("build", "a parallel bundle that was edited", [("dist/raasta-parallel.cyr", END, "# edited\n")], "distlib-check"),
    ("build", "a bridge's bundle that was edited", [("dist/raasta-physics.cyr", END, "# edited\n")], "distlib-check"),
    ("build", "a bridge that calls what nobody has", [("src/physics.cyr", "    var c: RaastaOutline;\n", "    var c: RaastaOutline;\n    _raasta_gone();\n"), ("$", None, BUNDLES)], "physics-elf-build"),
    ("build", "a batch that leaves out every second request", [("src/parallel.cyr", "atomic_fetch_add(next, 1)", "atomic_fetch_add(next, 2)"), ("$", None, BUNDLES)],
     "parallel-elf "),
    ("build", "an example that prints something else", [("docs/examples/basic.cyr", "Path found! ", "Path found: ")], "example-basic-elf (its output"),
    ("build", "an example that nothing says the output of", [("docs/examples/extra.cyr", None, "# extra.cyr — does not compile.\n\nraasta_gone();\n")],
     "example-extra (no docs/examples/extra.expected"),
    ("build", "code in a guide that does not hold", [("README.md", "if (path.len != 1) { return 1; }", "if (path.len != 2) { return 1; }")], "doc-code "),
    ("build", "a manifest that brings hisab too late", [("README.md", "modules = [\"dist/hisab.cyr\"]\n\n[deps.raasta]", "modules = [\"dist/hisab.cyr\"]\nscope = \"test\"\n\n[deps.raasta]")], "doc-code "),
    ("build", "a bundle that does not read RAASTA_LOG", [("src/logging.cyr", "getenv(\"RAASTA_LOG\")", "0"), ("$", None, BUNDLES)], "logging-elf "),
    ("build", "a span that stays open", [("src/logging.cyr", "    defer { sakshi_span_exit_at(SK_INFO); }\n    return sakshi_get_level();", "    return sakshi_get_level();"),
                                         ("$", None, BUNDLES)], "logging-elf (2 spans open and 1 close"),

    ("reference", "a constant that is not the generator's", [("src/constants.cyr", "6.283185307179586", "6.283185307179587")], "gen-committed"),
    ("suites", "an answer that is not the reference's", [("src/heap.cyr", "return a.idx < b.idx;", "return a.idx > b.idx;")], "test-elf "),
    ("suites", "a golden module that the replay leaves out", [("tests/parity.tcyr", "if (other == 0)", "if (other == 0 && end - at != 3)")], "test-elf "),
    ("suites", "a reader that writes its record though it refuses", [("src/smooth.cyr", "if (e == RAASTA_ERR_NONE) { *out = read; }", "*out = read;")], "test-elf "),
    ("suites", "a reader that does not say why it refuses", [("src/debug_draw.cyr", "_raasta_json_open(&r, p, n, err)", "_raasta_json_open(&r, p, n, 0)")], "test-elf "),
    ("suites", "a reader that takes half a document for want of memory", [("src/hpa.cyr", "sizeof(RaastaCrossing)) != RAASTA_ERR_NONE) { return _raasta_json_no_room(r); }",
                                                                          "sizeof(RaastaCrossing)) != RAASTA_ERR_NONE) { return 0; }")], "test-elf "),
    ("suites", "a writer that does not say that memory ran out", [("src/voxel.cyr", "    if (e != RAASTA_ERR_NONE) { out.len = before; }\n    return e;",
                                                                   "    if (e != RAASTA_ERR_NONE) { out.len = before; }\n    return RAASTA_ERR_NONE;")], "test-elf "),
    ("suites", "an assertion that does not hold", [("tests/raasta.tcyr", "assert_eq(vec_len(v), 1", "assert_eq(vec_len(v), 2")], "test-elf "),
    ("suites", "a suite that asserts nothing", [("tests/empty.tcyr", None, "alloc_init();\nsys_exit_group(0);\n")], f"test-elf ({SUITES} of {SUITES + 1} suites"),
    ("suites", "a warning in a suite", [in_suite("    var a: f32 = 1.5;\n    var b: f64 = 2.5;\n    var c: f64 = b * a;\n    assert_eq(f64_eq(c, c), 1, \"it is itself\");\n")],
     "test-elf ("),
    ("suites", "an answer that is another on PE", [in_suite("    #ifdef CYRIUS_TARGET_WIN\n    println(\"another\");\n    #endif\n")],
     "test-win (its output differs"),
    ("suites", "an answer that is another on aarch64", [in_suite("    #ifdef CYRIUS_ARCH_AARCH64\n    println(\"another\");\n    #endif\n")],
     "test-aarch64 (its output differs"),
    ("suites", "an answer that is another with the spans", [in_suite("    #ifdef RAASTA_LOGGING\n    println(\"another\");\n    #endif\n")],
     "test-logging (its output differs"),
    ("suites", "a read past the end of an array", [in_suite("    var a: i64[4];\n    var i = 0;\n    while (i <= 4) { var x = a[i]; i = i + 1; }\n")], "test-elf-bounds"),

    ("hygiene", "a file out of format", [("src/main.cyr", "    alloc_init();", "      alloc_init();")], "hygiene"),
    ("hygiene", "a line that is too long", [("src/main.cyr", "# Entry point", "# " + "long " * 30 + "\n# Entry point")], "hygiene"),
    ("hygiene", "a function that no comment explains", [("src/main.cyr", "# Entry point", "fn bare() { return 0; }\n\n# Entry point")], "hygiene"),
    ("hygiene", "an abort path in a module", module(MODULE.replace("    return", "    if (side < 0.0) { panic(\"no\"); }\n    return")), "hygiene"),
    ("hygiene", "the stdlib's own unwrap in a module", module(MODULE.replace("    return", "    if (side < 0.0) { return result_unwrap(Err, 3); }\n    return")), "hygiene"),
    ("hygiene", "a function that calls itself", module(MODULE.replace("    return", "    if (side < 0.0) { return raasta_square_area(-side); }\n    return")), "hygiene"),
    ("hygiene", "a function that calls itself with the bracket on the next line", module(MODULE.replace("    return", "    if (side < 0.0) {\n        return raasta_square_area\n        (-side);\n    }\n    return")), "hygiene"),
    ("hygiene", "two functions that call each other", module(MODULE.replace("side * side", "_raasta_square_of(side)") + "\n# The same.\nfn _raasta_square_of(side: f64): f64 {\n    return raasta_square_area(side);\n}\n"), "hygiene"),
    ("hygiene", "a module that includes another", module('include "src/main.cyr"\n\n' + MODULE), "hygiene"),
    ("hygiene", "a module that one bundle lacks", [("cyrius.cyml", '    "src/bridge.cyr",\n    "src/parallel.cyr",\n', '    "src/parallel.cyr",\n')], "hygiene"),
    ("hygiene", "a module that neither bundle has", [("src/square.cyr", None, MODULE)], "hygiene"),
    ("hygiene", "a reader that no suite and no fuzzer damages documents for", [("tests/documents.cyr", "&raasta_portal_from_json", "&raasta_half_plane_from_json")], "hygiene"),
    ("hygiene", "a table of documents that is not all filled", [("tests/documents.tcyr", "const ROWS = ", "const ROWS = 1")], "hygiene"),
    ("hygiene", "a reader of bytes that no fuzzer calls", [("tests/mesh3d.fcyr", "mesh_3d_from_bytes(", "mesh_3d_from_json(")] * 2, "hygiene"),
    ("hygiene", "a suite that counts blocks with the counting off", [("tests/documents.tcyr", "    fl_poison_enable();\n", "")], "hygiene"),
    ("hygiene", "a platform that no job of CI runs", [(".github/workflows/ci.yml", "build,suites,probes --on pe", "build,suites,probes --on elf")], "hygiene"),
    ("hygiene", "a download that a shell runs as it comes", [(".github/workflows/release.yml", ' -o "$RUNNER_TEMP/install.sh"', ""),
                                                             (".github/workflows/release.yml", 'install.sh\n          CYRIUS_VERSION="$CYRIUS_VERSION" sh "$RUNNER_TEMP/install.sh"',
                                                              'install.sh | CYRIUS_VERSION="$CYRIUS_VERSION" sh')], "hygiene"),
    ("hygiene", "a download that a shell gets as its argument", [(".github/workflows/release.yml", 'curl -sSf --retry 5 --retry-all-errors -o "$RUNNER_TEMP/install.sh"', 'sh -c "$(curl -sSf'),
                                                                 (".github/workflows/release.yml", 'install.sh\n          CYRIUS_VERSION="$CYRIUS_VERSION" sh "$RUNNER_TEMP/install.sh"',
                                                                  'install.sh)"')], "hygiene"),
    ("hygiene", "a download that a shell reads as if it were a file", [(".github/workflows/release.yml", 'curl -sSf --retry 5 --retry-all-errors -o "$RUNNER_TEMP/install.sh"', 'bash <(curl -sSf'),
                                                                       (".github/workflows/release.yml", 'install.sh\n          CYRIUS_VERSION="$CYRIUS_VERSION" sh "$RUNNER_TEMP/install.sh"',
                                                                        'install.sh)')], "hygiene"),
    ("hygiene", "a step that says nothing and exits 0", [("scripts/hygiene.sh", "set -u\n", "exit 0\n")], "hygiene (no verdict"),
    ("hygiene", "a step that writes into lib/", [("scripts/hygiene.sh", "set -u\n", "set -u\necho '# written' >> lib/string.cyr\n")], "lib/ or cyrius.lock changed"),
    ("hygiene", "a step that stages", [("$", None, "git init -q ."), ("scripts/hygiene.sh", "set -u\n", "set -u\ngit add README.md\n")], "the run changed what is staged"),

    ("probes", "a triple whose sign is another", [("scripts/probes/p5_model.py", "tuple(x * 2.0 ** -13 for x in r)", "tuple(x * 2.0 ** -12 for x in r)")], "probes"),
    ("last", "a bench that fails", [("tests/raasta.bcyr", "    return bad > 0;", "    return 1;")], "bench"),
    ("last", "a fuzzer that finds something", [("src/heap.cyr", "return a.idx < b.idx;", "return a.idx > b.idx;")], "fuzz"),
    ("last", "a reader that loses blocks when it refuses", [("src/offmesh.cyr", "raasta_off_mesh_link_registry_drop(&read);", "")], "fuzz"),
    ("last", "public functions that no test runs", [("src/idle.cyr", None, IDLE)], "coverage"),

    ("truth", "a solver that is wrong", [*FEW, ("scripts/oracle/truth/orca.py", "import ", "import nothing_of_the_kind, ")], "truth-check"),
    ("sweeps", "a model without one of its repairs", [*FEW, ("scripts/oracle/model/rules.py", "PORT = Rules()", "PORT = Rules(hpa_scaled=False)")], "sweep "),
    ("sweeps", "a repair that nothing shows to be needed", [*FEW, ("scripts/oracle/model/rules.py", "return replace(PORT, **{name: False})", "return PORT")],
     "sweep-undo"),
]


def edit(tree, file, old, new):
    path = tree / file
    if file == "$":
        done = subprocess.run(new, shell=True, cwd=tree, capture_output=True, text=True)
        return "" if done.returncode == 0 else f"`{new}` failed: {(done.stdout + done.stderr)[-300:]}"
    text = path.read_text(encoding="utf-8") if path.exists() else ""
    if old is None or old is END:
        path.write_text(text + new, encoding="utf-8")
    elif old not in text:
        return f"{file} has no {old!r}"
    else:
        path.write_text(text.replace(old, new, 1), encoding="utf-8")
    return ""


def wine_prefix(folder):
    """A wine prefix for the copies, so that nothing is written into the maintainer's."""
    env = {**os.environ, "WINEPREFIX": str(folder), "WINEDEBUG": "-all", "WINEDLLOVERRIDES": "mscoree=;mshtml="}
    subprocess.run(["wine", "wineboot", "--init"], env=env, capture_output=True, check=True)
    if shutil.which("wineserver"):
        subprocess.run(["wineserver", "-w"], env=env, check=True)


PREFIXES = queue.Queue()        # a wine prefix for each worker: of runs that share one, some lose what they print


def plant(job):
    """(what the gate says is wrong with the fault, or nothing; its failures; seconds)."""
    prefix = PREFIXES.get()
    try:
        return planted(job, prefix)
    finally:
        PREFIXES.put(prefix)


def planted(job, prefix):
    folder, (group, what, edits, step) = job
    tree, began = folder / "raasta", time.time()
    shutil.copytree(ROOT, tree, ignore=shutil.ignore_patterns(".git", "build", "__pycache__", ".claude", "golden"))
    if (ROOT.parent / "hisab").is_dir():
        (folder / "hisab").symlink_to(ROOT.parent / "hisab")
    for e in edits:
        if said := edit(tree, *e):
            return f"it could not be planted: {said}", [], 0
    done = subprocess.run(["bash", "scripts/gates.sh", "--only", group], cwd=tree, capture_output=True, text=True, errors="replace",
                          env={**os.environ, "RAASTA_WINEPREFIX": str(prefix)})
    (folder / "gates.log").write_text(done.stdout + done.stderr, encoding="utf-8")
    failed = [line.removeprefix("=== FAILED: ") for line in done.stdout.splitlines() if line.startswith("=== FAILED: ")]
    seconds = time.time() - began
    if step is None:
        return "" if done.returncode == 0 and not failed else "the gate refuses a copy with nothing wrong", failed, seconds
    if done.returncode != 1 or not any((f + " ").startswith(step) for f in failed):
        return f"no failure of {step.strip()!r} (exit {done.returncode})", failed, seconds
    return "", failed, seconds


def main():
    a = argparse.ArgumentParser()
    a.add_argument("--only", default="")
    a.add_argument("--jobs", type=int, default=6)
    a.add_argument("--keep", action="store_true")
    a = a.parse_args()
    asked = [f for f in FAULTS if a.only in f[0] or a.only in f[1]]
    if not asked:
        print(f"gates_faults: none is named like {a.only!r}")
        return 2
    (ROOT / "build").mkdir(exist_ok=True)                     # not /tmp: the copies and prefixes are gigabytes
    base, began = Path(tempfile.mkdtemp(prefix="faults-", dir=ROOT / "build")), time.time()
    os.environ["GIT_CEILING_DIRECTORIES"] = str(base)         # git in a copy must not find the maintainer's repository
    missed = 0
    try:
        if {f[0] for f in asked} & {"build", "suites", "probes"}:
            wine_prefix(base / "wine0")
            for k in range(1, a.jobs):
                shutil.copytree(base / "wine0", base / f"wine{k}", symlinks=True)
        for k in range(a.jobs):
            PREFIXES.put(base / f"wine{k}")
        jobs = []
        for k, f in enumerate(asked):
            (base / str(k)).mkdir()
            jobs.append((base / str(k), f))
        with ThreadPoolExecutor(a.jobs) as pool:
            for (folder, (group, what, _, step)), (wrong, failed, seconds) in zip(jobs, pool.map(plant, jobs)):
                missed += bool(wrong)
                says = f"MISSED: {wrong}" if wrong else "passes" if step is None else "caught"
                print(f"{group:9} {what}: {says}  [{'; '.join(failed)[:150]}]  ({seconds:.0f} s{', ' + str(folder) if a.keep else ''})", flush=True)
    finally:
        if not a.keep:
            shutil.rmtree(base)
    faults = sum(f[3] is not None for f in asked)
    print(f"gates_faults: {faults} faults and {len(asked) - faults} sound copies, {missed} not as they must be; {time.time() - began:.0f} s")
    return 1 if missed else 0


if __name__ == "__main__":
    sys.exit(main())
