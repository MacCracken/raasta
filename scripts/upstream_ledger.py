"""The upstream ledger (port plan §10) against the code and the upstream repositories.

    python3 -I -B scripts/upstream_ledger.py [--check]
    python3 -I -B scripts/upstream_ledger.py --self-test

§10's table has one row a gap: | Ln | upstream | request | existing issue | stand-in | status |. A status begins with `open`,
`closed` or `not filed`, in bold or not. An issue is named by its path from the folder that holds the repositories:
`hisab/docs/development/issues/2026-01-01-an-issue.md`. The rules:

1. every `UPSTREAM(Ln)` note in src/ names an open row, so no stand-in outlives its gap or goes unrecorded;
2. every open row names an issue, and the issue is still open there: one moved to `archived/` is closed, and its row must say so;
3. a closed row's issue is not back among the open ones;
4. no row is listed twice.

Without the upstream repository beside this one (CI) an issue is reported as unverified. (falak 2.0.1's script, for this table.)
"""
import re
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
PLAN = ROOT / "docs" / "development" / "raasta-port-plan.md"
NOTE = re.compile(r"UPSTREAM\((L\d+)\)")
ISSUE = re.compile(r"`([a-z][a-z0-9-]*)/([a-z/]+?)/(?:archived/)?(\d{4}-\d{2}-\d{2}-[a-z0-9-]+)\.md`")
STATUSES = ("open", "closed", "not filed")


def rows_of(plan):
    """({id: (status, [(repository, folder, name)])}, problems)."""
    rows, problems = {}, []
    section = plan[plan.index("## 10. "):plan.index("## 11. ")]
    for line in section.splitlines():
        m = re.match(r"\| (L\d+) \|", line)
        if not m:
            continue
        cells = [c.strip() for c in line.strip("|").split("|")]
        status = next((s for s in STATUSES if cells[-1].lstrip("*").startswith(s)), None)
        if m[1] in rows:
            problems.append(f"{m[1]} is listed twice")
        if status is None or len(cells) != 6:
            problems.append(f"{m[1]}: its status is none of {', '.join(STATUSES)}, or it has not six columns")
        rows[m[1]] = (status, ISSUE.findall(cells[3]) if len(cells) > 3 else [])
    return rows, problems


def check(plan, src, state):
    """The problems of a plan's text, {src file: text} and `state(repository, folder, name)`: "open", "archived", "missing", or
    None where there is no checkout."""
    rows, problems = rows_of(plan)
    if not rows:
        problems.append("§10 has no row")
    for path, text in sorted(src.items()):
        for n, line in enumerate(text.splitlines(), 1):
            problems += [f"{path}:{n}: UPSTREAM({r}) names no open row" for r in NOTE.findall(line) if rows.get(r, (None,))[0] != "open"]
    unverified = 0
    for rid, (status, issues) in rows.items():
        if status in ("open", "closed") and not issues:
            problems.append(f"{rid} is {status} and names no issue")
        for issue in issues:
            where = state(*issue)
            unverified += where is None
            if where == "missing":
                problems.append(f"{rid}: no {issue[2]} in {issue[0]}")
            elif status == "open" and where == "archived":
                problems.append(f"{rid}: {issue[2]} is archived in {issue[0]}: closed, so the row and its stand-in are due a look")
            elif status == "closed" and where == "open":
                problems.append(f"{rid} is closed, and {issue[2]} is among {issue[0]}'s open issues")
    return rows, problems, unverified


def upstream(repo, folder, name):
    d = ROOT.parent / repo / folder
    if not d.is_dir():
        return None
    return "open" if (d / f"{name}.md").exists() else "archived" if (d / "archived" / f"{name}.md").exists() else "missing"


def self_test():
    def plan(*rows): return "## 10. Ledger\n" + "\n".join(rows) + "\n## 11. Risks\n"
    a = "| L1 | hisab | an ask | `hisab/docs/issues/2026-01-01-an-issue.md`, ours | a stand-in | **open, for later** |"
    b = "| L2 | cyrius | another | none | none | not filed: no need |"
    c = "| L3 | hisab | a third | `hisab/docs/issues/archived/2026-01-02-done.md` | none | **closed in 3.6.0**: done |"
    states = {"2026-01-01-an-issue": "open", "2026-01-02-done": "archived"}
    here = lambda repo, folder, name: states[name]                                  # noqa: E731
    cases = [((plan(a, b, c), {"src/x.cyr": "# UPSTREAM(L1)"}, here), 0),
             ((plan(a, b, c), {"src/x.cyr": "# UPSTREAM(L2)"}, here), 1),            # a note on a row that is not open
             ((plan(a, b, c), {"src/x.cyr": "# UPSTREAM(L3)"}, here), 1),            # a stand-in that outlived its gap
             ((plan(a, b, c), {"src/x.cyr": "# UPSTREAM(L9)"}, here), 1),
             ((plan(a, a), {}, here), 1), ((plan(a.replace("**open, ", "**maybe, ")), {}, here), 1),
             ((plan(a.replace("`hisab/docs/issues/2026-01-01-an-issue.md`", "none")), {}, here), 1), ((plan(), {}, here), 1),
             ((plan(a), {}, lambda *x: "archived"), 1), ((plan(a), {}, lambda *x: "missing"), 1), ((plan(c), {}, lambda *x: "open"), 1),
             ((plan(a, c), {}, lambda *x: None), 0)]
    for k, (args, want) in enumerate(cases):
        got = check(*args)[1]
        assert len(got) == want, (k, got)
    assert rows_of(plan(a, c))[0]["L3"] == ("closed", [("hisab", "docs/issues", "2026-01-02-done")])
    print(f"upstream_ledger --self-test: ok ({len(cases) + 1} cases)")
    return 0


def main(argv):
    if argv[1:] == ["--self-test"]:
        return self_test()
    if argv[1:] not in ([], ["--check"]):
        print(__doc__.split("\n\n")[1], file=sys.stderr)
        return 2
    src = {str(p.relative_to(ROOT)): p.read_text(encoding="utf-8") for p in (ROOT / "src").rglob("*.cyr")}
    rows, problems, unverified = check(PLAN.read_text(encoding="utf-8"), src, upstream)
    for rid, (status, issues) in rows.items():
        notes = sum(len(re.findall(rf"UPSTREAM\({rid}\)", t)) for t in src.values())
        print(f"  {rid} {status}: {', '.join(n for *_, n in issues) or 'no issue'}; {notes} notes in src/")
    for p in problems:
        print("  PROBLEM: " + p)
    print(f"upstream ledger: {len(rows)} rows, {len(problems)} problems"
          + (f"; {unverified} issues unverified (no checkout beside this one)" if unverified else ""))
    return 1 if problems and argv[1:] == ["--check"] else 0


if __name__ == "__main__":
    sys.exit(main(sys.argv))
