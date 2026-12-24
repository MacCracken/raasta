"""Every relative link in the documentation names a file that exists, and every name of raasta's that a reader is told to use is
one the library has or will have.

    python3 -I -B scripts/doc_links.py .
    python3 -I -B scripts/doc_links.py --self-test

Reads the Markdown files at the root and under docs/ and scripts/; links to other sites and to headings are not followed. The
names are those in the README and the guides, read against src/ and the names the surface gate asks for. (falak 2.0.1's script.)
"""
import re
import sys
import tempfile
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))

import surface_parity  # noqa: E402

BESIDE = {"RAASTA_LOG", "RAASTA_LOGGING"}                  # a variable of the environment, and a flag of the build


def check(root):
    """(the relative links, the broken ones, the names used, the unknown ones), each as (file, text)."""
    files = [*root.glob("*.md"), *(root / "docs").rglob("*.md"), *(root / "scripts").rglob("*.md")]
    links = [(f, m) for f in sorted(files) for m in re.findall(r"\]\(([^)#\s]+)(?:#[^)]*)?\)", f.read_text(encoding="utf-8"))
             if not re.match(r"[a-z]+:", m)]
    broken = [(f, m) for f, m in links if not (f.parent / m).exists()]
    has = set(re.findall(r"\w+", "\n".join(b.read_text(encoding="utf-8") for b in (root / "src").glob("*.cyr")))) | BESIDE
    has |= set(re.findall(r"\w+", " ".join(want for *_, want in surface_parity.items() if want)))
    # `raasta_*` and `raasta_<type>_new` are patterns, no names
    used = {(f, n) for f in (root / "README.md", *sorted((root / "docs" / "guides").glob("*.md")))
            for n in re.findall(r"\b(?:raasta_|Raasta(?=[A-Z])|RAASTA_)\w+(?![\w*<])", f.read_text(encoding="utf-8"))}
    return links, broken, used, sorted((f, n) for f, n in used if n not in has)


def self_test():
    with tempfile.TemporaryDirectory() as d:
        root = Path(d)
        for p, text in (("README.md", "[a](docs/a.md) [b](docs/a.md#part) [c](https://x.y/z) `raasta_nav_grid_new` `raasta_*` `RAASTA_LOG`"),
                        ("docs/a.md", "[back](../README.md)"), ("docs/guides/g.md", "`RaastaNavGrid`"), ("src/x.cyr", "fn _own() {}")):
            (root / p).parent.mkdir(parents=True, exist_ok=True)
            (root / p).write_text(text, encoding="utf-8")
        links, broken, used, unknown = check(root)
        assert (len(links), broken, len(used), unknown) == (3, [], 3, []), (links, broken, used, unknown)
        (root / "docs/a.md").write_text("[gone](../READ.md)", encoding="utf-8")
        (root / "docs/guides/g.md").write_text("`raasta_nav_grid_knew`", encoding="utf-8")
        _, broken, _, unknown = check(root)
        assert len(broken) == 1 and len(unknown) == 1, (broken, unknown)
    print("doc_links --self-test: ok (2 trees)")
    return 0


def main(argv):
    if argv[1:] == ["--self-test"]:
        return self_test()
    links, broken, used, unknown = check(Path(argv[1] if len(argv) > 1 else "."))
    for f, m in broken:
        print(f"  {f}: {m}")
    for f, n in unknown:
        print(f"  {f}: {n} is no name of the library")
    print(f"doc links: {len(links)} relative links, {len(broken)} broken; {len({n for _, n in used})} names, {len(unknown)} unknown")
    return 1 if broken or unknown or not links else 0


if __name__ == "__main__":
    sys.exit(main(sys.argv))
