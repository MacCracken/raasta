"""Every float literal in src/ is a literal of its Rust counterpart, to the digit (port plan §5 step 4).

    python3 -I -B scripts/literals.py --check .       # every src/*.cyr against the spec's facts
    python3 -I -B scripts/literals.py --complete .    # also: every literal of a named spec file appears in src/
    python3 -I -B scripts/literals.py --self-test     # the checker catches each kind of slip it is for

Cyrius has no exponent form, so the spec's 11 exponent literals are rewritten positionally, where a dropped or an extra zero
is easy to miss and still compiles. A hand-written module names its spec files in a header line:

    # spec: grid.rs, query.rs

Each of its float literals must then be the same decimal number as a literal of those files: of the Rust fn it ports, when
the Cyrius fn's name ends with that fn's name (`raasta_grid_world_to_grid` ports `world_to_grid`), and otherwise of any fn
or const in the files. The decimals are compared exactly, not their roundings: a constant the spec keeps in f32 may be
evaluated in f64 here (D1), and the check has to hold either way. A literal the port needs and the spec does not spell, as
in a formula ADR 005 repairs, carries `# lit: <reason>` on its line. A module with no Rust text says so instead,
`# own: <reason>`, and each of its literals must be exact: the decimal is the binary64, with nothing rounded. Files gen.py
writes are its own to check. The spec comes from the record (spec_facts.txt). The checker is falak 2.1.1's
scripts/literals.py (tara's before it), adapted.
"""
import re
import sys
from fractions import Fraction
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE / "oracle"))

import gen  # noqa: E402
import mpfr_ref as M  # noqa: E402
import rustsrc as R  # noqa: E402

_FLOAT = re.compile(r"(?<![\w.])\d[\d_]*\.\d[\d_]*(?![\w.])")
_STRING = re.compile(r'"(?:[^"\\]|\\.)*"')


def cyr_literals(text):
    """[(line number, fn name or "", literal text, the line's comment)] of a Cyrius file's float literals."""
    out, fn = [], ""
    for n, line in enumerate(text.splitlines(), 1):
        code = _STRING.sub('""', line)
        code, _, comment = code.partition("#")
        m = re.match(r"\s*(?:public |private |pub )?(?:const )?fn (\w+)", code)
        if m:
            fn = m.group(1)
        out += [(n, fn, t, comment.strip()) for t in _FLOAT.findall(code)]
        if line.startswith("}"):
            fn = ""
    return out


def value(text):
    return Fraction(text.replace("_", "").lstrip("-"))


def spec_literals(files):
    """({fn's last name: the set of its literals' values}, the values of every literal and const of the files)."""
    by_fn, every = {}, set()
    for f in files:
        for owner, texts in R.float_literals(f).items():
            by_fn.setdefault(owner.split("::")[-1], set()).update(map(value, texts))
            every.update(map(value, texts))
        for *_, texts in R.consts(f):
            every.update(map(value, texts or []))
    return by_fn, every


def ported_fn(cyr_fn, names):
    """The Rust fn a Cyrius fn is named after: the longest one its name ends with, after an underscore."""
    hits = [r for r in names if cyr_fn.endswith("_" + r)]
    return max(hits, key=len) if hits else None


def check_module(name, text, spec=None):
    """The problems of one hand-written file, and the literals' values it uses. `spec` stands in for the record in tests."""
    problems = []
    lits = cyr_literals(text)
    used = {value(t) for _, _, t, _ in lits}
    header = re.match(r"(?:#.*\n)*", text)[0]                   # further down, a comment's line may begin with the word
    if re.search(r"^# own: \S", header, re.M):
        for n, _, t, _ in lits:
            if Fraction(t.replace("_", "")) != Fraction(M.from_decimal(t.replace("_", ""))):
                problems.append(f"{name}:{n}: {t} is not a binary64 exactly, in a file of its own literals")
        return problems, used
    m = re.search(r"^# spec: (.+)$", header, re.M)
    files = [f.strip() for f in m.group(1).split(",")] if m else []
    if spec is None and any(f not in R.FILES for f in files):
        return [f"{name}: `# spec:` names a file the spec has not: {files}"], set()
    by_fn, every = spec or spec_literals(files)
    for n, fn, t, comment in lits:
        if re.match(r"lit: \S", comment):
            continue
        if not files:
            problems.append(f"{name}:{n}: {t}, and the file has no `# spec:` or `# own:` line")
            continue
        port = ported_fn(fn, by_fn)
        if value(t) in (by_fn[port] if port else every):
            continue
        where = f"fn {port}" if port else ", ".join(files)
        near = [x for x in every if x and value(t) / x in (10, 100, Fraction(1, 10), Fraction(1, 100))]
        hint = f" ({float(near[0])!r} is: a power of ten off)" if near else ""
        problems.append(f"{name}:{n}: {t} is no literal of the spec's {where}{hint}")
    return problems, used


def self_test():
    spec = ({"edge_overlap": {value("1e-4"), value("0.5")}, "decay": {value("0.9")}},
            {value("1e-4"), value("0.5"), value("0.9"), value("7.25")})
    head = "# spec: mesh.rs\n"
    cases = [  # (text, problems wanted)
        (head + "fn raasta_mesh_edge_overlap(x: f64): f64 {\n    return 0.0001 * x;\n}\n", 0),
        (head + "fn raasta_mesh_edge_overlap(x: f64): f64 {\n    return 0.001 * x;\n}\n", 1),      # a zero dropped
        (head + "fn raasta_mesh_edge_overlap(x: f64): f64 {\n    return 0.00011 * x;\n}\n", 1),    # a digit changed
        (head + "fn raasta_mesh_edge_overlap(x: f64): f64 {\n    return 0.9 * x;\n}\n", 1),        # another fn's literal
        (head + "fn raasta_map_decay(x: f64): f64 {\n    return 0.900000 * x;\n}\n", 0),
        (head + "fn raasta_map_decay(x: f64): f64 {\n    return 0.8999999761581421 * x;\n}\n", 1), # 0.9 as an f32 holds it
        (head + "fn _raasta_other(x: f64): f64 {\n    return 7.25 * x;\n}\n", 0),                  # a const of the file
        (head + "fn raasta_map_decay(x: f64): f64 {\n    return 3.5 * x;   # lit: the port's own\n}\n", 0),
        (head + "fn raasta_map_decay(x: f64): f64 {\n    return 3.5 * x;   # lit:\n}\n", 1),       # no reason given
        (head + 'fn raasta_map_decay(): i64 {\n    return f("9.75");   # 9.75\n}\n', 0),           # strings and comments
        ("fn raasta_map_decay(x: f64): f64 {\n    return 0.9 * x;\n}\n", 1),                       # neither header
        ("# own: a kernel\nfn k(x: f64): f64 {\n    return 2.001953125 * x;\n}\n", 0),
        ("# own: a kernel\nfn k(x: f64): f64 {\n    return 2.002 * x;\n}\n", 1),                   # rounded
        ("# own:\nfn k(x: f64): f64 {\n    return 0.5 * x;\n}\n", 1),                              # no reason given
        (head + "\n# the points are its\n# own: they stay\nfn k(x: f64): f64 {\n    return 3.5 * x;\n}\n", 1)]   # not in the header
    for k, (text, want) in enumerate(cases):
        got, _ = check_module("case", text, spec)
        if len(got) != want:
            raise SystemExit(f"literals --self-test: case {k} gave {got}, wanted {want} problems")
    print(f"literals --self-test: {len(cases)} cases pass")
    return 0


def main(argv):
    if argv[1:] == ["--self-test"]:
        return self_test()
    if len(argv) != 3 or argv[1] not in ("--check", "--complete"):
        print(__doc__.split("\n\n")[1], file=sys.stderr)
        return 2
    root = Path(argv[2])
    problems, used, count, hand = [], {}, 0, 0
    for path in sorted((root / "src").rglob("*.cyr")):
        rel, text = str(path.relative_to(root)), path.read_text(encoding="utf-8")
        lits = cyr_literals(text)
        count += len(lits)
        if rel in gen.COMMITTED or not lits:
            continue
        hand += 1
        found, bits = check_module(rel, text)
        problems += found
        m = re.search(r"^# spec: (.+)$", text, re.M)
        for f in (x.strip() for x in m.group(1).split(",")) if m else ():
            used.setdefault(f, set()).update(bits)
    if argv[1] == "--complete":
        for f in sorted(used):
            for owner, texts in R.float_literals(f).items():
                problems += [f"{f}: fn {owner}'s literal {t} appears in no ported file" for t in texts if value(t) not in used[f]]
    for p in problems:
        print("  " + p)
    print(f"literals {argv[1]}: {count} float literals in src/ ({hand} hand-written files with any), {len(problems)} problems")
    return 1 if problems else 0


if __name__ == "__main__":
    sys.exit(main(sys.argv))
