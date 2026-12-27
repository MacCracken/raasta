"""Surface parity (port plan §6.2): every public item of raasta 1.1.0 has its Cyrius name, or a row of ADR 005.

    python3 -I -B scripts/surface_parity.py .             # the gate: every landed module's items
    python3 -I -B scripts/surface_parity.py . --complete  # M9: a module that has not landed fails too, but for what is held
    python3 -I -B scripts/surface_parity.py --list        # every item and the name it gets
    python3 -I -B scripts/surface_parity.py --self-test

The spec is read from its recorded facts, so this runs without rust-old/. D5's names, and ADR 005's rows 1 to 16:

- `pub fn f`                          -> `fn raasta_f(`
- `impl T { pub fn m }`               -> `fn raasta_<t>_m(`; `NavMesh3D` gives `nav_mesh_3d`
- `pub struct T`                      -> `struct RaastaT`, and each public field is a field of the same name
- `pub struct T(pub u32)`             -> the number itself: ADR 005 row 105
- `pub enum T`                        -> `enum RaastaT`, its variants `RAASTA_<T>_<VARIANT>`. Where variants carry values it is a record,
                                         `struct RaastaT`, and the variants' names are its tags
- `NavError`                          -> `RAASTA_ERR_<VARIANT>` codes, and `struct RaastaError` with its `_eq` and `_display` (D8)
- `derive(PartialEq)`                 -> `fn raasta_<t>_eq(` (D16)
- `Serialize` / `Deserialize`         -> `fn raasta_<t>_to_json(` / `fn raasta_<t>_from_json(`, with the checks that 1.1.0 has in its
                                         `From` and `TryFrom` (D7)
- `Default`, derived or written       -> `fn raasta_<t>_default(`
- a type that owns memory             -> `fn raasta_<t>_init(` and `_drop(`, and `_clone(` where 1.1.0 has `Clone` (D11)
- an `#[instrument]` span             -> `_raasta_span(SK_INFO, "raasta::grid::f");` (D14), and on the next line the `defer` that closes it
- a tracing event                     -> the same level, target and message: `SK_WARN, "raasta::heightfield", "…"`

`Debug` and the other derives are not carried (row 14, plan §4.3). RENAMED gives the names these rules do not, and NOT_CARRIED the
items that a row drops; an entry that matches nothing is an error. Milestones and landed modules are scripts/oracle/milestones.py's.
(falak 2.0.1's script, for raasta's surface; the fields, the numbers and the tagged records are new.)
"""
import functools
import re
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE / "oracle"))

import milestones as MS  # noqa: E402
import rustsrc as R  # noqa: E402

RENAMED = {"fn logging.rs::init": "fn raasta_log_init(", "fn logging.rs::init_with_level": "fn raasta_log_init_with_level("}
NOT_CARRIED = {"re-export hisab::Vec2": "ADR 005 row 3", "re-export hisab::Vec3": "ADR 005 row 3"}
ROW_NUMBER = "ADR 005 row 105"                              # a type of one number is that number
OWNS = re.compile(r"\b(Vec|String|HashMap|HashSet|BTreeMap|BTreeSet|BinaryHeap|VecDeque|Box)\b")
CONVERTS = re.compile(r"(?:Try)?From<\w+>")
DERIVES = (("PartialEq", "eq"), ("Serialize", "to_json"), ("Deserialize", "from_json"), ("Default", "default"))


def snake(name):
    """`NavMesh3D` -> nav_mesh_3d. The library's one error is `RaastaError` (D8)."""
    return "error" if name == "NavError" else re.sub(r"(?<=[a-z0-9])(?=[A-Z])", "_", name.replace("3D", "_3d")).lower()


def is_number(fields):
    return [x[0] for x in fields] == ["0"] and fields[0][2] in ("u32", "usize")


def owners():
    """The types that own memory, themselves or through a type they hold."""
    holds = {}
    for f in R.FILES:
        for name, _, _, _, fields in R.structs(f):
            holds[name] = " ".join(x[2] for x in fields)
        for name, _, _, _, variants in R.enums(f):
            holds[name] = " ".join(x[1] for x in variants)
    own = {n for n, text in holds.items() if OWNS.search(text)}
    while more := {n for n, text in holds.items() if n not in own and own & set(re.findall(r"\w+", text))}:
        own |= more
    return own


@functools.cache
def items():
    """[(what, spec file, the Cyrius text wanted, or None and the ADR 005 row)] of the whole public surface."""
    out, own = [("re-export hisab::" + n, "lib.rs", "") for n in R.reexports()["hisab"]], owners()
    for f in R.FILES:
        types = {}
        for name, vis, derives, _, fields in R.structs(f):
            if vis != "pub":
                continue
            if is_number(fields):
                out.append((f"struct {name}", f, None))
                continue
            types[name] = derives
            out.append((f"struct {name}", f, f"struct Raasta{name} "))
            out += [(f"field {name}.{x[0]}", f, f"Raasta{name}.{x[0]}") for x in fields if x[1] == "pub"]
        for name, vis, derives, _, variants in R.enums(f):
            if vis != "pub":
                continue
            types[name] = derives
            if name == "NavError":
                out.append((f"enum {name}", f, "struct RaastaError "))
                out += [(f"{name}::{v}", f, f"RAASTA_ERR_{snake(v).upper()} ") for v, *_ in variants]
                continue
            out.append((f"enum {name}", f, f"{'struct' if any(p for _, p, _ in variants) else 'enum'} Raasta{name} "))
            out += [(f"{name}::{v}", f, f"RAASTA_{snake(name).upper()}_{snake(v).upper()} ") for v, *_ in variants]
        for name, derives in types.items():
            has = {x.rpartition("::")[2] for x in derives}
            for d, suffix in DERIVES:
                if d in has:
                    out.append((f"derive {d} for {name}", f, f"fn raasta_{snake(name)}_{suffix}("))
            if name in own:
                out += [(f"{name} owns memory: {op}", f, f"fn raasta_{snake(name)}_{op}(")
                        for op in ("init", "drop", "clone") if op != "clone" or "Clone" in has]
        for owner, trait, name, vis, *_ in R.fns(f):
            if trait and owner in types:
                want = {"Default": f"fn raasta_{snake(owner)}_default(", "fmt::Display": f"fn raasta_{snake(owner)}_display("}.get(trait, "no rule")
                if CONVERTS.fullmatch(trait):               # serde's way in: its checks are the reader's
                    want = f"fn raasta_{snake(owner)}_from_json("
                out.append((f"impl {trait} for {owner}", f, want))
            elif vis == "pub" and owner in types:
                out.append((f"{owner}::{name}", f, f"fn raasta_{snake(owner)}_{name}("))
            elif vis == "pub" and not owner:
                out.append((f"fn {f}::{name}", f, f"fn raasta_{name}("))
        out += [(f"type {f}::{a[0]}", f, "no rule") for a in R.aliases(f) if a[1] == "pub"]
        out += [(f"const {f}::{c[1]}", f, "no rule") for c in R.consts(f) if c[2] == "pub"]
        target = "raasta::" + f.removesuffix(".rs").replace("/", "::")
        out += [(f"span {f}::{fn}", f, f'_raasta_span(SK_{level.upper()}, "{target}::{fn.rpartition("::")[2]}");') for fn, level, *_ in R.spans(f)]
        out += [(f"event {f}::{fn}", f, f'SK_{level.upper()}, "{target}", "{msg}"') for fn, level, msg, _ in R.events(f)]
    return [(what, f, None if what in NOT_CARRIED else RENAMED.get(what, want)) for what, f, want in out]


def why(what):
    return NOT_CARRIED.get(what, ROW_NUMBER)


def check(src, landed, complete=False):
    """(problems, {milestone: [carried, all]}) against the Cyrius text `src`, for the landed modules."""
    problems, tally, taken = [], {}, {}
    every = items()
    code = re.sub(r"(?m)^\s*#.*$", "", src)                  # an example in a comment is no span
    flat = re.sub(r'" \+ "', "", re.sub(r"\s+", " ", code))    # a text in several pieces is one
    fields = {m[1]: set(re.findall(r"(?m)(?:^|[;,{])\s*(\w+)\s*(?=[:;,}]|$)", re.sub(r"#.*", "", m[2])))
              for m in re.finditer(r"(?m)^\s*(?:public |pub )?struct (\w+)\s*\{([^}]*)\}", code)}

    def has(what, want):
        if what.startswith("field "):
            of, _, field = want.partition(".")
            return field in fields.get(of, ())
        if not what.startswith(("event ", "span ")):
            return re.search(r"(?m)^\s*(?:public |pub )?" + re.escape(want.rstrip(" (")) + r"(?=[\s(<{=;])", src)
        taken[want] = taken.get(want, 0) + 1                # two spans of one module can have one name: each needs its own
        return flat.count(want) >= taken[want]
    for what, f, want in every:
        ms = MS.FILES[f]
        t = tally.setdefault(ms, [0, 0])
        t[1] += 1
        if want is None:                                    # an ADR 005 row
            t[0] += 1
        elif want == "no rule":
            problems.append(f"UNKNOWN: {what}: no naming rule covers it")
        elif has(what, want):
            t[0] += 1
        elif landed(f):
            problems.append(f"MISSING: {what}: no `{want.strip()}` in src/")
        elif complete and ms != "held":
            problems.append(f"NOT LANDED ({ms}): {what}")
    # sakshi holds 16 open spans, so one that is never closed takes a place for good
    for m in re.finditer(r'_raasta_span\((SK_\w+), "([^"]*)"\);(.*\n\s*)(.*)', code):
        if m[4].strip() != f"defer {{ sakshi_span_exit_at({m[1]}); }}":
            problems.append(f"NOT CLOSED: the span {m[2]} has no `defer {{ sakshi_span_exit_at({m[1]}); }}` on the next line")
    whats = {w for w, *_ in every}
    problems += [f"STALE: {k} names no item of the spec" for k in (*RENAMED, *NOT_CARRIED) if k not in whats]
    wanted = {}
    for what, _, want in every:                              # `Default` may be derived or written, and serde's way in is the reader
        if want and not what.startswith(("event ", "span ", "impl ")):
            wanted.setdefault(want, []).append(what)
    problems += [f"CLASH: {' and '.join(w)} both want `{k.strip()}`" for k, w in sorted(wanted.items()) if len(w) > 1]
    return problems, tally


def trait_only(what, every):
    """Whether an `impl` is alone in wanting its name: serde's way in wants the reader that `Deserialize` wants too."""
    want = next(w for x, _, w in every if x == what)
    return sum(w == want for *_, w in every) == 1


def library(every):
    """A made-up library that has all of `every`."""
    out, records = [], {}
    for what, _, want in every:
        if want is None:
            continue
        if what.startswith("field "):
            records[want.partition(".")[0]].append(want.partition(".")[2])
        elif want.startswith("struct "):
            records[want.split()[1]] = []
        elif want.startswith("_raasta_span("):
            out.append(want + f"\n    defer {{ sakshi_span_exit_at({want.split('(')[1].split(',')[0]}); }}")
        elif not what.startswith("impl ") or trait_only(what, every):
            out.append(want + ")" if want.endswith("(") else want + " = 0;")
    return "\n".join([*out, *(f"struct {n} {{\n" + "".join(f"    {x}: f32;\n" for x in xs) + "}" for n, xs in records.items())])


def self_test():
    """The gate on made-up libraries: all of it, one name short, and nothing landed."""
    every = items()
    full = library(every)
    assert check(full, lambda f: True, complete=True)[0] == [], check(full, lambda f: True)[0][:5]
    cases = 1
    for drop in ("fn raasta_nav_grid_find_path_jps(", "RAASTA_PATH_STATUS_PARTIAL ", "fn raasta_nav_mesh_from_json(", "fn raasta_agent_drop(",
                 "RAASTA_ERR_GRID_OVERFLOW ", "fn raasta_log_init(", "fn raasta_grid_pos_eq(", "fn raasta_nav_mesh_3d_to_bytes(",
                 "fn raasta_heightfield_config_default(", "RAASTA_COLLIDER_SHAPE_CONVEX_POLY ", "fn raasta_error_display(",
                 '_raasta_span(SK_INFO, "raasta::mesh::find_path_with_links");', 'SK_WARN, "raasta::heightfield", '):
        line = next(ln for ln in full.split("\n") if ln.startswith(drop))
        got = check(full.replace(line + "\n", "", 1), lambda f: True)[0]
        assert got and all(g.startswith("MISSING") for g in got), (drop, got)
        cases += 1
    for old, new in (("struct RaastaAgent {\n    position: f32;", "struct RaastaAgent {\n    # position: f32;"),    # a field, in a comment
                     ("    max_force: f32;", "    max_forces: f32;"), ("struct RaastaPortal {", "struct RaastaPortals {")):
        assert old in full, old
        got = check(full.replace(old, new, 1), lambda f: True)[0]
        assert got and all(g.startswith("MISSING") for g in got), (old, got)
        cases += 1
    one = '_raasta_span(SK_INFO, "raasta::grid::flow_field");\n    '
    for wrong in (one + "return 0;", one + "defer { sakshi_span_exit_at(SK_TRACE); }", one + "# defer { sakshi_span_exit_at(SK_INFO); }"):
        got = check(wrong + "\n", lambda f: False)[0]
        assert len(got) == 1 and got[0].startswith("NOT CLOSED"), (wrong, got)
        cases += 1
    quoted = "# " + one.strip()                             # a span in a comment is none
    assert check(quoted, lambda f: False)[1] == check("", lambda f: False)[1]
    assert check("", lambda f: False)[0] == []
    alone = [w for w in every if w[1] == "rvo.rs" and w[2] is not None]
    assert len(check("", lambda f: f == "rvo.rs")[0]) == len(alone) > 30
    held = sum(f == "bridge.rs" for _, f, _ in every)
    assert len(check("", lambda f: False, complete=True)[0]) == sum(w is not None for *_, w in every) - held and held == 12, held
    of = {k: sum(w.startswith(k) for w, *_ in every) for k in ("span ", "event ", "fn ", "derive PartialEq")}
    numbers = sum(w is None for *_, w in every) - len(NOT_CARRIED)
    assert of == {"span ": 144, "event ": 1, "fn ": 39, "derive PartialEq": 26 - numbers} and numbers == 7, (of, numbers)
    assert sum(re.match(r"\w+::[a-z]", w) is not None for w, *_ in every) == 277
    print(f"surface_parity --self-test: ok ({cases + 6} cases)")
    return 0


def main(argv):
    if argv[1:] == ["--self-test"]:
        return self_test()
    if argv[1:] == ["--list"]:
        for what, f, want in items():
            print(f"{MS.FILES[f]:4}  {what:60} {'— ' + why(what) if want is None else want.strip(' (')}")
        return 0
    if not argv[1:] or argv[1].startswith("-") or argv[2:] not in ([], ["--complete"]):
        print(__doc__.split("\n\n")[1], file=sys.stderr)
        return 2
    src = "\n".join(p.read_text(encoding="utf-8") for p in sorted((Path(argv[1]) / "src").rglob("*.cyr")))
    problems, tally = check(src, lambda f: f in MS.LANDED, complete=argv[2:] == ["--complete"])
    for p in problems:
        print("  " + p)
    parts = ", ".join(f"{m} {tally[m][0]}/{tally[m][1]}" for m in MS.ORDER if m in tally)
    print(f"surface parity: {sum(t[0] for t in tally.values())} of {sum(t[1] for t in tally.values())} items carried ({parts}); "
          f"{len(problems)} problems")
    return 1 if problems else 0


if __name__ == "__main__":
    sys.exit(main(sys.argv))
