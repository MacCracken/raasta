"""The Rust test ledger (port plan §6.2): every test, bench and example of raasta 1.1.0 is accounted for, and nothing is deferred
silently.

    python3 -I -B scripts/rust_test_ledger.py .             # write docs/development/rust-test-ledger.md
    python3 -I -B scripts/rust_test_ledger.py . --check     # the gate: the ledger is current, and nothing due is unported
    python3 -I -B scripts/rust_test_ledger.py . --complete  # M9: everything is ported or held, or an ADR 005 row drops it
    python3 -I -B scripts/rust_test_ledger.py --self-test

The names come from the spec's recorded facts: each `#[test]`, each fenced doc block as `doc <line>`, each criterion bench and
each example. A Cyrius test names the Rust tests it ports in its comment, golden rows that replace a test are named the same
way where they are replayed, and a bench names its twin:

    # rust <file under rust-old/>: <test>, <test>, ...
    # rust benches/benchmarks.rs: <bench>, <bench>, ...

The comment stands over a function or in it, and one that the program never calls is an error: a test that does not run ports nothing.
An example's counterpart is docs/examples/<its name>.cyr. The table in docs/benchmarks-rust-v-cyrius.md lists the spec's benches,
name for name, with the Rust time as it was recorded. An item is due when the modules it needs have landed
(scripts/oracle/milestones.py). Due and unported is an error; so is a marker that names nothing of the spec. The bridge's tests are
held (D19). NOT_CARRIED names what an ADR 005 row drops. (falak 2.0.1's script, with what is held and the recorded times added.)
"""
import re
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE / "oracle"))

import milestones as MS  # noqa: E402
import rustsrc as R  # noqa: E402

LEDGER = Path("docs/development/rust-test-ledger.md")
RECORD = Path("docs/benchmarks-rust-v-cyrius.md")
BENCHES = "benches/benchmarks.rs"
NOT_CARRIED = {}
MARK = re.compile(r"^\s*# rust (\S+): (.+)$")
FUNCTION = re.compile(r"^fn (\w+)\(")
CALL = re.compile(r"\b(\w+)\s*\(|&(\w+)")
INCLUDE = re.compile(r'(?m)^include "(tests/[^"]+)"')
KINDS = ("tests", "benches", "examples")


def spec_items():
    """[(file, name, milestone, due)], in the spec's order: the tests, the doc tests, the benches, the examples."""
    out = [(f, t, *MS.of_test(f, t)) for f, t in R.tests()]
    out += [(f, f"doc {n}", *MS.of_test(f, f"doc {n}")) for f, n, _ in R.doc_tests()]
    out += [(BENCHES, b, *MS.of_bench(b)) for b in R.benches()]
    return out + [(f"examples/{e}.rs", "main", "M9", "M9" in MS.LANDED) for e in R.examples()]


def kind(file):
    return "benches" if file == BENCHES else "examples" if file.startswith("examples/") else "tests"


def markers(texts):
    """{(file, name): "suite:line"} of every marker in {suite: text}. A bench is marked in a .bcyr file, and a test outside one."""
    found = {}
    for suite, text in sorted(texts.items()):
        for n, line in enumerate(text.split("\n"), 1):
            m = MARK.match(line)
            for name in (x.strip() for x in m[2].split(", ")) if m else ():
                if (m[1] == BENCHES) == suite.endswith(".bcyr"):
                    found.setdefault((m[1], name), f"{suite}:{n}")
                else:
                    found.setdefault((m[1], f"{name} (marked in the wrong kind of file)"), f"{suite}:{n}")
    return found


def calls_of(text):
    """({function: the names that it calls or takes the address of}, those of the code outside the functions, [the function that a line
    belongs to, from line 1 on]). A comment over a function is the function's, and "" stands for the code outside."""
    calls, owner, fn, waiting = {"": set()}, [""], "", 0
    for line in text.split("\n"):
        if m := FUNCTION.match(line):
            fn = m[1]
            calls[fn] = set()
            owner[len(owner) - waiting:] = [fn] * waiting
        owner.append(fn)
        code = FUNCTION.sub("", re.sub(r'"(?:[^"\\]|\\.)*"', '""', line)).split("#")[0]
        calls[fn] |= {a or b for a, b in CALL.findall(code)}
        waiting = waiting + 1 if not fn and line.startswith("#") else 0
        if fn and (line == "}" or FUNCTION.match(line) and line.endswith("}")):
            fn = ""
    return calls, calls.pop(""), owner


def never_run(texts):
    """What is wrong with the markers of {suite: text} whose functions no program calls, however indirectly. A shared .cyr file runs with the
    programs that include it."""
    parsed = {suite: calls_of(text) for suite, text in texts.items()}
    runs = {suite: set() for suite in texts}
    for program in texts:
        if program.endswith(".cyr"):
            continue
        files, todo = [], [program]
        while todo:
            f = todo.pop()
            if f in parsed and f not in files:
                files.append(f)
                todo += INCLUDE.findall(texts[f])
        calls = {fn: names for f in files for fn, names in parsed[f][0].items()}
        reached, todo = set(), [name for f in files for name in parsed[f][1]]
        while todo:
            name = todo.pop()
            if name in calls and name not in reached:
                reached.add(name)
                todo += calls[name]
        for f in files:
            runs[f] |= reached
    return [f"{suite}:{n} ports {m[1]}: {m[2]}, and nothing calls {parsed[suite][2][n] or 'what it stands over'}"
            for suite, text in sorted(texts.items()) for n, line in enumerate(text.split("\n"), 1)
            if (m := MARK.match(line)) and parsed[suite][2][n] not in runs[suite]]


def as_shown(ns):
    """A recorded time as the document writes it: a call under 1 ns was folded away."""
    x = float(ns)
    return "folded" if x < 1 else f"{x:.1f}" if x < 100 else f"{x:,.0f}"


def record_problems(text, record):
    """What the document's table has that the record has not, or the other way round, and each time that differs."""
    rows = re.findall(r"(?m)^\| `([^`]+)`[^|]*\| ([^|]+) \|", text)
    names = [b for b, _ in rows]
    out = [f"{RECORD}: {b} is {'twice in the table' if names.count(b) > 1 else 'in the table and no bench of the spec' if b in names else 'missing'}"
           for b in sorted(set(names) ^ set(record) | {b for b in names if names.count(b) > 1})]
    return out + [f"{RECORD}: {b} took {as_shown(record[b])} in Rust's record, and the table says {t}"
                  for b, t in rows if b in record and t != as_shown(record[b])]


def account(items, marks, complete=False):
    """(problems, the ledger's text)."""
    known = {(f, t) for f, t, _, _ in items}
    problems = [f"{where} names {f}: {t}, nothing of the spec" for (f, t), where in marks.items() if (f, t) not in known]
    per, done, total, held, rows = {}, {}, {}, 0, []
    for f, t, ms, due in items:
        k, mark = kind(f), marks.get((f, t))
        c = per.setdefault(ms, {}).setdefault(k, [0, 0])
        c[0] += 1
        c[1] += mark is not None
        total[k] = total.get(k, 0) + 1
        done[k] = done.get(k, 0) + (mark is not None)
        waits = ms == "held" and mark is None
        held += waits
        if mark is None and not waits and (due or complete):
            problems.append(f"{f}: {t} ({ms}) is due, and nothing ports it")
        shown = MS.HELD if waits else "—" if mark is None else mark if mark.startswith("not carried") else f"`{mark}`"
        rows.append(f"| `{f}` | `{t}` | {ms} | {shown} |")
    dropped = sum(v.startswith("not carried") for v in marks.values())

    def cell(ms, k):
        a, b = per[ms].get(k, (0, 0))
        return f"{b} of {a}" if a else ""
    md = ["# Rust test ledger", "",
          "> Generated by `python3 -I -B scripts/rust_test_ledger.py .`, and gated by `--check` (port plan §6.2). Every test of",
          "> raasta 1.1.0 ports to a Cyrius test or to golden rows, whose comment names it: `# rust <file>: <test>`. Every bench",
          "> gets a twin named the same way, and every example a counterpart in `docs/examples/`. Each is due when the modules it",
          "> needs have landed. The bridge's tests are held until 2.1.0 (D19).", "",
          "**" + ", ".join(f"{done.get(k, 0)} of {total.get(k, 0)} {k}" for k in KINDS) + " ported**"
          + (f", {dropped} of them as not carried, by an ADR 005 row" if dropped else "") + (f"; {held} tests are held." if held else "."), "",
          "| Milestone | Tests | Benches | Examples |", "|---|---:|---:|---:|",
          *(f"| {m} | " + " | ".join(cell(m, k) for k in KINDS) + " |" for m in MS.ORDER if m in per), "",
          "| File | Name | Milestone | Ported by |", "|---|---|---|---|", *rows]
    return problems, "\n".join(md) + "\n"


def self_test():
    items = [("src/a.rs", "one", "M1", True), ("src/a.rs", "two", "M1", True), ("src/b.rs", "three", "M2", False),
             (BENCHES, "f_10", "M1", True), ("src/c.rs", "four", "held", False)]
    twin = {(BENCHES, "f_10"): "tests/a.bcyr:1"}
    both = markers({"tests/a.tcyr": "# rust src/a.rs: one, two\nfn f() {}\n", "tests/a.bcyr": f"# rust {BENCHES}: f_10"})
    assert both.items() >= twin.items() and account(items, both)[0] == [], both
    assert len(account(items, both, complete=True)[0]) == 1                                             # `three`; `four` is held
    assert len(account(items, markers({"tests/a.tcyr": "    # rust src/a.rs: one\n"}) | twin)[0]) == 1
    assert len(account(items, both | {("src/a.rs", "five"): "tests/a.tcyr:9"})[0]) == 1
    assert len(account(items, {k: v for k, v in both.items() if k not in twin})[0]) == 1
    wrong = markers({"tests/a.tcyr": f"# rust src/a.rs: one, two\n# rust {BENCHES}: f_10"})            # a bench in a test file
    assert len(account(items, wrong)[0]) == 2, account(items, wrong)[0]
    text = account(items, both)[1]
    assert "| `src/a.rs` | `two` | M1 | `tests/a.tcyr:1` |" in text and f"| `src/c.rs` | `four` | held | {MS.HELD} |" in text
    dropped = account(items, markers({"tests/a.tcyr": "# rust src/a.rs: one\n"}) | twin | {("src/a.rs", "two"): "not carried: row 3"})
    assert dropped[0] == [] and "| `src/a.rs` | `two` | M1 | not carried: row 3 |" in dropped[1]
    table, record = "| `f_10` | 1,235 | — |\n| `g` ¹ | folded | 2 |\n| `h` | 8.2 | — |\n", {"f_10": "1234.5600", "g": "0.2684", "h": "8.2454"}
    assert record_problems(table, record) == [], record_problems(table, record)
    for bad in (table.replace("1,235", "1,234"), table.replace("`g`", "`k`"), table + "| `h` | 8.2 | 3 |\n", table.replace("folded", "0.3"),
                table.replace("| `h` | 8.2 | — |\n", "")):
        assert record_problems(bad, record), bad
    suite = "# rust src/a.rs: one\n#must_use\nfn a(x) {\n    return x;\n}\n\nfn b() {\n    # rust src/a.rs: two\n    return c(&a);\n}\n"
    suite += "fn main() { return b(); }\nmain();\n"
    shared = '# rust src/b.rs: three\nfn c(f) { return 0; }\n'
    both = {"tests/a.tcyr": 'include "tests/b.cyr"\n' + suite, "tests/b.cyr": shared}
    assert never_run(both) == [], never_run(both)
    for bad, lost in ((both | {"tests/a.tcyr": both["tests/a.tcyr"].replace("return b();", "return 0; # b()")}, 3),
                      (both | {"tests/a.tcyr": both["tests/a.tcyr"].replace("(&a)", '("a()")')}, 1), (both | {"tests/a.tcyr": suite}, 1)):
        assert len(never_run(bad)) == lost, never_run(bad)
    real = spec_items()
    count = {k: sum(kind(f) == k for f, *_ in real) for k in KINDS}
    assert count == {"tests": 744, "benches": 55, "examples": 4}, count
    assert len({(f, t) for f, t, *_ in real}) == len(real) and {m for _, _, m, _ in real} == set(MS.ORDER), "milestones"
    units = {m: sum(f.startswith("src/") and not t.startswith("doc ") and ms == m for f, t, ms, _ in real) for m in MS.ORDER}
    assert units == {"M1": 14, "M2": 156, "M3": 77, "M4": 160, "M5": 62, "M6": 72, "M7": 145, "M8": 32, "M9": 0, "held": 14}, units  # plan §4.1
    assert not any(due for *_, due in real) or MS.LANDED, "nothing is due before a module lands"
    print("rust_test_ledger --self-test: ok (19 cases)")
    return 0


def main(argv):
    if argv[1:] == ["--self-test"]:
        return self_test()
    if not argv[1:] or argv[1].startswith("-") or argv[2:] not in ([], ["--check"], ["--complete"]):
        print(__doc__.split("\n\n")[1], file=sys.stderr)
        return 2
    root = Path(argv[1])
    suites = [p for p in sorted((root / "tests").rglob("*")) if p.suffix in (".tcyr", ".cyr", ".fcyr", ".bcyr")]
    items = spec_items()
    texts = {str(p.relative_to(root)): p.read_text(encoding="utf-8") for p in suites}
    marks = markers(texts)
    marks |= {(f"examples/{p.stem}.rs", "main"): str(p.relative_to(root)) for p in (root / "docs" / "examples").glob("*.cyr")
              if p.stem in R.examples()}
    marks |= {k: f"not carried: {row}" for k, row in NOT_CARRIED.items() if k not in marks}
    problems, text = account(items, marks, complete=argv[2:] == ["--complete"])
    problems += never_run(texts)
    problems += record_problems((root / RECORD).read_text(encoding="utf-8"), R.bench_record())
    if argv[2:]:
        if not (root / LEDGER).exists() or (root / LEDGER).read_text(encoding="utf-8") != text:
            problems.append(f"{LEDGER} is not current (python3 -I -B scripts/rust_test_ledger.py .)")
    else:
        (root / LEDGER).write_text(text, encoding="utf-8")
    for p in problems:
        print("  " + p)
    due = sum(d for *_, d in items)
    ported = sum((f, t) in marks for f, t, _, _ in items)
    held = sum(ms == "held" and (f, t) not in marks for f, t, ms, _ in items)
    print(f"rust test ledger: {len(items)} tests, benches and examples, {ported} ported or not carried, {held} held, {due} due; "
          f"{len(problems)} problems")
    return 1 if problems else 0


if __name__ == "__main__":
    sys.exit(main(sys.argv))
