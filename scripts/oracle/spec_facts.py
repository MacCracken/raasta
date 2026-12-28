"""The functional spec's facts (D15): raasta 1.1.0's constants, signatures, names, messages and tests, kept as data.

    python3 -I -B scripts/oracle/spec_facts.py --check .     # the record is the one that was frozen
    python3 -I -B scripts/oracle/spec_facts.py --stats       # how many facts it holds, by reader

They were read from the Rust text while it was here, and compared with it by every gate run up to 2.1.0's first part. The record never changes: 1.1.0 is
the last Rust release. spec_facts.txt says where the text and its readers are. (falak 2.1.1's script.)
"""
import ast
import hashlib
import sys
from pathlib import Path

FACTS = Path(__file__).resolve().parent / "spec_facts.txt"
SHA256 = "618ad3e80b67994acf122aac7ce5cc3ac8c6f2ec4cba075ddde646e68283bac5"
_record = {}


def load():
    if not _record:
        for line in FACTS.read_text(encoding="utf-8").splitlines():
            if not line.startswith("#"):
                key, value = line.split("\t", 1)
                _record[key] = value
    return _record


def ask(name, *args):
    """What the reader `name` answered for these arguments; a question that was never asked raises."""
    key = f"{name}({', '.join(map(repr, args))})"
    if key not in load():
        raise KeyError(f"spec fact {key} is not recorded in {FACTS.name}")
    return ast.literal_eval(load()[key])


def main(argv):
    if argv[1:2] == ["--stats"]:
        names = [key.split("(")[0] for key in load()]
        for name in sorted(set(names)):
            print(f"  {name:20} {names.count(name)}")
        print(f"spec_facts: {len(names)} recorded")
        return 0
    if argv[1:2] != ["--check"]:
        print(__doc__.split("\n\n")[1], file=sys.stderr)
        return 2
    same = hashlib.sha256(FACTS.read_bytes()).hexdigest() == SHA256
    for value in load().values():
        ast.literal_eval(value)
    print(f"spec_facts --check: {len(load())} facts, " + ("as they were frozen" if same else "NOT as they were frozen: the record of 1.1.0 does not change"))
    return 0 if same else 1


if __name__ == "__main__":
    sys.exit(main(sys.argv))
