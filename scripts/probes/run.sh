#!/usr/bin/env bash
# The M0 probes that gate: P1, the language forms, and P3, the texts and files of 1.x, on x86_64 ELF, aarch64 (qemu) and PE
# (wine), one target at a time. P2 is scripts/oracle/cr_verify.py. Every log is in build/probes/.
#
#   bash scripts/probes/run.sh              # the gated checks
#   bash scripts/probes/run.sh --timing     # P1's costs only: one pinned core, fifteen processes (RUNS=n for another number)
set -u
cd "$(dirname "$0")/../.." || exit 2
OUT=build/probes
mkdir -p "$OUT"
RUNS=${RUNS:-15}
export WINEDEBUG=-all
ulimit -c 0
fail=0

build() { # build <flags> <source> <output>: any warning fails it
    if ! cyrius build $1 "$2" "$OUT/$3" > "$OUT/$3.build" 2>&1 || grep -qi 'warning' "$OUT/$3.build"; then
        cat "$OUT/$3.build"
        echo "FAIL: $2 $1 did not build cleanly"
        return 1
    fi
}

if [ "${1:-}" = "--timing" ]; then
    build "" scripts/probes/p1_layout.cyr p1-layout || exit 1
    uptime
    for i in $(seq "$RUNS"); do taskset -c 10 "$OUT/p1-layout" || exit 1; done > "$OUT/p1-layout.out"
    uptime
    python3 -I -B scripts/probes/p1_report.py "$OUT/p1-layout.out" "$RUNS"
    exit
fi

python3 -I -B scripts/probes/p1_model.py > "$OUT/p1-model.txt" || fail=1
for t in elf aarch64 pe; do
    case $t in
        elf) flags=""; bin=p1; run="" ;;
        aarch64) flags="--aarch64"; bin=p1-aarch64; run="qemu-aarch64" ;;
        pe) flags="--win"; bin=p1.exe; run="wine" ;;
    esac
    build "$flags" scripts/probes/p1_lang.cyr "$bin" || { fail=1; continue; }
    $run "$OUT/$bin" > "$OUT/p1-$t.out" 2> "$OUT/p1-$t.err"
    rc=$?
    tr -d '\r' < "$OUT/p1-$t.out" > "$OUT/p1-$t.txt"
    echo "$t: $(tail -1 "$OUT/p1-$t.txt")"
    if [ "$rc" -ne 0 ] || ! grep -qE '^p1_lang: [1-9][0-9]* checks, 0 failed$' "$OUT/p1-$t.txt"; then
        cat "$OUT/p1-$t.txt"
        echo "FAIL: p1_lang on $t (exit $rc)"
        fail=1
    fi
    grep '^model ' "$OUT/p1-$t.txt" | cmp -s - "$OUT/p1-model.txt" || { echo "FAIL: p1_lang's model lines on $t differ from p1_model.py's"; fail=1; }
    cmp -s "$OUT/p1-elf.txt" "$OUT/p1-$t.txt" || { echo "FAIL: p1_lang's output on $t differs from ELF's"; fail=1; }
done
python3 -I -B scripts/probes/p3_files.py || fail=1
[ "$fail" -eq 0 ] && echo "probes: all pass"
exit "$fail"
