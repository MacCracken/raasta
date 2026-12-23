"""P1's timing report from the processes' output: `python3 -I -B scripts/probes/p1_report.py build/probes/p1-layout.out RUNS`.

For each form: the least time of all processes and the median of their least, then the median over the processes of its
ratio to the raw form, with the range. Exit 1 unless every process found the forms of a shape equal in every bit.
"""
import statistics
import sys

lines = open(sys.argv[1], encoding="utf-8").read().splitlines()
rows = {}
for w in map(str.split, lines):
    if len(w) == 5 and w[1] == "min_ps":
        rows.setdefault(w[0], []).append((int(w[2]) / 1000, int(w[4]) / 1000))
for name, got in rows.items():
    ns, of_raw = zip(*got)
    print(f"{name:15} least {min(ns):8.2f} ns an operation (median process {statistics.median(ns):8.2f})   "
          f"against raw {statistics.median(of_raw):.2f} ({min(of_raw):.2f} to {max(of_raw):.2f})")
if lines.count("every form of a shape gives the same bits") != int(sys.argv[2]):
    sys.exit("FAIL: the forms of a shape differ, or a process is missing")
