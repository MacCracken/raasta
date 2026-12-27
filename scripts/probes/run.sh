#!/usr/bin/env bash
# The M0 probes that gate: P1, the language forms, P3, the texts and files of 1.x, P5, the exact sign on several threads, and
# the answers of P6's loops, on x86_64 ELF, aarch64 (qemu) and PE (wine). P2 is scripts/oracle/cr_verify.py, P4 is
# scripts/oracle/sweep.py. The builds run one at a time, as each refreshes lib/; the programs side by side. Every log is in
# build/probes/.
#
#   bash scripts/probes/run.sh              # the gated checks (TARGETS="elf pe" for some of the platforms, ELF first: the others are held to it)
#   bash scripts/probes/run.sh --timing     # the costs only, P1's, P5's and P6's: one pinned core, fifteen processes of each
#                                           # (RUNS=n for another number). It wants a quiet host: read the load it prints
set -u
cd "$(dirname "$0")/../.." || exit 2
OUT=build/probes
mkdir -p "$OUT"
RUNS=${RUNS:-15}
TARGETS=${TARGETS:-elf aarch64 pe}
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
    build "-D P6_TIME" scripts/probes/p6_loops.cyr p6-time || exit 1
    for form in plain call filter; do build "-D P6_TIME -D SIGN_${form^^}" scripts/probes/p6_loops.cyr "p6-$form" || exit 1; done
    python3 -I -B scripts/probes/p6_model.py > "$OUT/p6-model.txt" || exit 1
    python3 -I -B scripts/probes/p6_model.py --counts > "$OUT/p6-counts.json" || exit 1
    programs="p1-layout p6-time p6-plain p6-call p6-filter"
    for p in $programs; do : > "$OUT/$p.out"; done
    uptime
    for i in $(seq "$RUNS"); do
        for p in $programs; do taskset -c 10 "$OUT/$p" >> "$OUT/$p.out" || exit 1; done
    done
    uptime
    python3 -I -B scripts/probes/p1_report.py "$OUT/p1-layout.out" "$RUNS" && python3 -I -B scripts/probes/p6_report.py "$OUT"
    exit
fi

for p in p1 p5 p6; do { python3 -I -B scripts/probes/${p}_model.py > "$OUT/$p-model.txt"; echo $? > "$OUT/$p-model.rc"; } & done
checked=""
for p in p1:p1_lang p5:p5_orient p6:p6_loops; do
    for t in $TARGETS; do
        name=${p%%:*}
        case $t in
            elf) flags=""; bin=$name ;;
            aarch64) flags="--aarch64"; bin=$name-aarch64 ;;
            pe) flags="--win"; bin=$name.exe ;;
        esac
        if build "$flags" "scripts/probes/${p##*:}.cyr" "$bin"; then checked="$checked $name:$t:$bin"; else fail=1; fi
    done
done
# A minute is far more than any of them needs: a fault can also make a loop that never ends.
for c in $checked; do
    IFS=: read -r name t bin <<< "$c"
    case $t in elf) run="" ;; aarch64) run="qemu-aarch64" ;; pe) run="wine" ;; esac
    { timeout 60 $run "$OUT/$bin" > "$OUT/$name-$t.out" 2> "$OUT/$name-$t.err"; echo $? > "$OUT/$name-$t.rc"; } &
done
wait
for p in p1 p5 p6; do [ "$(cat "$OUT/$p-model.rc")" -eq 0 ] || { echo "FAIL: ${p}_model.py"; fail=1; }; done
# p1 and p5 end with a count of their own, in which nothing may have failed; p6 prints the model's lines and no others.
for c in $checked; do
    IFS=: read -r name t bin <<< "$c"
    tr -d '\r' < "$OUT/$name-$t.out" > "$OUT/$name-$t.txt"
    case $name in
        p1) ends='^p1_lang: [1-9][0-9]* checks, 0 failed$' ;;
        p5) ends='^p5_orient: 16384 triples alone and 65536 by threads, 0 differ$' ;;
        p6) ends='^model raster_scene [0-9a-f]+$' ;;
    esac
    echo "$t: $(tail -1 "$OUT/$name-$t.txt")"
    if [ "$(cat "$OUT/$name-$t.rc")" -ne 0 ] || ! tail -1 "$OUT/$name-$t.txt" | grep -qE "$ends"; then
        cat "$OUT/$name-$t.txt" "$OUT/$name-$t.err"
        echo "FAIL: $name on $t (exit $(cat "$OUT/$name-$t.rc"))"
        fail=1
    fi
    grep '^model ' "$OUT/$name-$t.txt" | cmp -s - "$OUT/$name-model.txt" || { echo "FAIL: $name's model lines on $t differ from ${name}_model.py's"; fail=1; }
    cmp -s "$OUT/$name-elf.txt" "$OUT/$name-$t.txt" || { echo "FAIL: $name's output on $t differs from ELF's"; fail=1; }
done
python3 -I -B scripts/probes/p3_files.py --targets "${TARGETS// /,}" || fail=1
[ "$fail" -eq 0 ] && echo "probes: all pass"
exit "$fail"
