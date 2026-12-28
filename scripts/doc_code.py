"""Every piece of Cyrius in the README and the guides builds on the bundles without a warning, runs and returns 0: what `cargo test`
did for 1.1.0's documentation.

    python3 -I -B scripts/doc_code.py .              # each ```cyrius block and each manifest, in build/doc_code/
    python3 -I -B scripts/doc_code.py . --self-test  # a wrong name, a warning, a failed return and a manifest out of order are each found

A block that has a `main` is a program. Of any other, its functions, structures and constants stand by themselves and the rest is
the body of one. A block runs as it is printed: where it can fail, it returns its code. One that names a batch on several threads is
built on the parallel bundle, and one that names the bridge to impetus has that bundle and impetus's too. A ```toml block with [deps.raasta] is the manifest of a project that finds a path, with this tree in
the place of the tag that it names. (falak 2.1.1's script; the manifests are raasta's.)
"""
import re
import shutil
import subprocess
import sys
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

END = "\nvar exit_code = main();\nsys_exit_group(exit_code);\n"
WALK = """fn main(): i64 {
    alloc_init();
    var grid: RaastaNavGrid;
    var path: RaastaBuf;
    raasta_nav_grid_init(&grid, 0);
    raasta_buf_init(&path, 0);
    var start = RaastaGridPos { 0, 0 };
    var goal = RaastaGridPos { 8, 3 };
    if (raasta_nav_grid_new(&grid, 9, 9, 1.0) != RAASTA_ERR_NONE) { return 1; }
    if (raasta_nav_grid_find_path(&grid, &start, &goal, &path, 0) != RAASTA_ERR_NONE) { return 2; }
    return path.len - 9;
}
"""


def blocks(text, kind="cyrius"):
    return re.findall(rf"(?ms)^[ ]*```{kind}\n(.*?)^[ ]*```$", text)


def program(block):
    """The whole source of a block."""
    head = f'include "dist/raasta{"-parallel" if "_parallel(" in block else ""}.cyr"\n\n'
    if "raasta_physics_" in block:
        head = 'include "lib/impetus-3d.cyr"\n' + head.rstrip("\n") + '\ninclude "dist/raasta-physics.cyr"\n\n'
    if "fn main(" in block:
        return head + re.sub(r'(?m)^include "dist/.*\n', "", block) + ("" if "sys_exit_group(" in block else END)
    top, body, inside = [], [], False
    for line in block.split("\n"):
        starts = re.match(r"(fn|struct|const) ", line)
        (top if inside or starts else body).append(line)
        inside = (inside or bool(starts)) and line != "}" and not (starts and line.split("#")[0].rstrip().endswith((";", "}")))
    return head + "\n".join(top) + "\n\nfn main(): i64 {\n    alloc_init();\n" + "\n".join(f"    {x}" if x else x for x in body) \
        + "\n    return 0;\n}\n" + END


def wrong(root, name, block):
    """Why a block is refused, or nothing."""
    out = root / "build" / "doc_code"
    out.mkdir(parents=True, exist_ok=True)
    (out / f"{name}.cyr").write_text(program(block), encoding="utf-8")
    exe = f"build/doc_code/{name}"
    made = subprocess.run(["cyrius", "build", f"{exe}.cyr", exe], cwd=root, capture_output=True, text=True)
    said = made.stdout + made.stderr
    if made.returncode or re.search(r"warning|error", said):
        return "does not build cleanly:\n" + said
    ran = subprocess.run([f"./{exe}"], cwd=root, capture_output=True, text=True, timeout=60)
    return f"returned {ran.returncode}" if ran.returncode else ""


def refused(root, name, manifest):
    """Why a manifest is refused, or nothing."""
    here = root / "build" / "doc_code" / name
    shutil.rmtree(here, ignore_errors=True)
    (here / "src").mkdir(parents=True)
    (here / "src" / "main.cyr").write_text(WALK + END, encoding="utf-8")
    own = re.sub(r'(?m)(^\[deps\.raasta\]\n)git = .*\ntag = .*\n', lambda m: f'{m[1]}path = "{root}"\n', manifest)
    if own == manifest:
        return "names no tag of raasta"
    pin = re.search(r'(?m)^cyrius = ".*"$', (root / "cyrius.cyml").read_text(encoding="utf-8"))[0]
    head = f'[package]\nname = "walk"\nversion = "0.1.0"\nlanguage = "cyrius"\n{pin}\n\n'
    build = 'entry = "src/main.cyr"\noutput = "build/walk"\n'
    own = own.replace("[build]\n", "[build]\n" + build, 1) if "[build]\n" in own else f"[build]\n{build}\n" + own
    if "[deps]\n" not in own:
        own = own.replace("[deps.", '[deps]\nstdlib = ["alloc", "fmt", "string", "syscalls"]\n\n[deps.', 1)
    (here / "cyrius.cyml").write_text(head + own, encoding="utf-8")
    for step in (["cyrius", "deps"], ["cyrius", "build"], ["./build/walk"]):
        done = subprocess.run(step, cwd=here, capture_output=True, text=True)
        said = done.stdout + done.stderr
        if done.returncode or re.search(r"warning|error", said):
            return f"`{' '.join(step)}` returned {done.returncode}:\n" + said[:800]
    return ""


def main(argv):
    root = Path(argv[1] if len(argv) > 1 else ".").resolve()
    if "--self-test" in argv:
        cases = {"good": ("var g: RaastaNavGrid;\nraasta_nav_grid_init(&g, 0);\nreturn raasta_nav_grid_drop(&g);", True), "name": ("var g: RaastaNavGrid;\nraasta_nav_grid_innit(&g, 0);", False),
                 "warned": ("var at = 0;\nvar v: *HVec2f = at;", False), "failed": ("return 1;", False),
                 "split": ("const TWO = 2;     # said so\nfn two(): i64 {\n    return TWO;\n}\nreturn two() - 2;", True),
                 "threads": ("var g: RaastaNavGrid;\nvar paths: RaastaBuf;\nraasta_nav_grid_init(&g, 0);\nraasta_buf_init(&paths, 0);\nreturn raasta_find_paths_parallel(&g, 0, 0, 2, &paths, 0);", True)}
        bad = [n for n, (b, good) in cases.items() if bool(wrong(root, f"self-{n}", b)) == good]
        hisab = "[deps.hisab]" + re.search(r"(?ms)^\[deps\.hisab\](.*?\n)(?=\n|\Z)", (root / "cyrius.cyml").read_text(encoding="utf-8"))[1]
        ours = '[deps.raasta]\ngit = "x"\ntag = "y"\nmodules = ["dist/raasta.cyr"]\n'
        manifests = {"in order": (hisab + "\n" + ours, True), "out of order": (ours + "\n" + hisab, False)}
        bad += [n for n, (m, good) in manifests.items() if bool(refused(root, "self-manifest", m)) == good]
        cases |= manifests
        print(f"doc_code --self-test: {len(cases) - len(bad)} of {len(cases)} cases pass" + "".join(f"; not {n}" for n in bad))
        return 1 if bad else 0
    texts = [(f, f.read_text(encoding="utf-8")) for f in (root / "README.md", *sorted((root / "docs" / "guides").glob("*.md")))]
    jobs = [(f, f"block {k}", wrong, f"{f.stem}-{k}", re.sub(r"(?m)^" + re.match(r" *", block)[0], "", block))
            for f, text in texts for k, block in enumerate(blocks(text), 1)]
    many = len(jobs)
    jobs += [(f, f"manifest {k}", refused, f"{f.stem}-manifest-{k}", block) for f, text in texts for k, block in enumerate(blocks(text, "toml"), 1) if "[deps.raasta]" in block]
    with ThreadPoolExecutor(4) as pool:
        why = list(pool.map(lambda j: j[2](root, j[3], j[4]), jobs))
    for (f, what, *_), w in zip(jobs, why):
        if w:
            print(f"  {f.relative_to(root)}, {what}: {w}")
    problems = sum(map(bool, why))
    print(f"doc code: {many} blocks and {len(jobs) - many} manifests, {problems} problems")
    return 1 if problems or not jobs else 0


if __name__ == "__main__":
    sys.exit(main(sys.argv))
