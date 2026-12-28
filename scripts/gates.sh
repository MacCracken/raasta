#!/usr/bin/env bash
# raasta — the full gate run (port plan §5 step 4, §7): the lock, the reference and its ledgers, the truth gate, the build, the
# suites on three targets, the probes, hygiene, then benches, fuzzing, coverage and the audit. CI runs all of it, a job for each platform
# and for each kind of check (.github/workflows/ci.yml).
#
#   bash scripts/gates.sh                    # everything: about three minutes on 16 threads; logs in build/gates/
#   bash scripts/gates.sh --only suites      # some groups, by comma: reference truth sweeps build suites probes hygiene last
#   bash scripts/gates.sh --without truth,sweeps    # all but some
#   bash scripts/gates.sh --on aarch64       # what runs on a platform, on some of them alone, by comma: elf aarch64 pe
#   bash scripts/gates.sh ... --plan         # say what would run, a line each, and run nothing
#
# `build`, `suites` and `probes` go by platform. What needs no platform but the host's, the bundles' check, the guides' code and the spans,
# goes with elf. A platform by itself runs the plain ELF suites and probes too, since its answers have to equal theirs.
#
# Only a run of everything ends with "every gate passed"; a run of some says which.
#
# Rules (CLAUDE.md, port plan §7), the sibling ports' (falak 2.0.1's gates.sh, which this is made from):
# - the lock is checked first: a build re-vendors lib/, so a later check would pass a lib/ that a build had already repaired;
# - the gate verifies and never repairs: a stale generated file or bundle fails, and stays as it was;
# - cyrius steps run one at a time, since builds share lib/ and build/;
# - the read-only Python checks run beside them, a few at once, and all are joined before anything that benchmarks. A step's
#   order in the log is not its order in time;
# - a wine run can lose its output and still exit 0, so each target's test log must equal ELF's, and every warning counts;
# - what cannot be looked at is SKIPped by name, never passed in silence;
# - everything is written under build/ and tests/golden/; nothing is staged; no Rust is compiled or run.
#
# scripts/gates_faults.py plants faults in copies of the tree, and this script must object to each. Speed is measured, never
# gated: `bash scripts/probes/run.sh --timing`.
set -u
ROOT="$(cd "$(dirname "$0")/.." && pwd)"
cd "$ROOT" || exit 2
GROUPS_ALL="reference truth sweeps build suites probes hygiene last"
TARGETS_ALL="elf aarch64 pe"
usage() {
    echo "usage: bash scripts/gates.sh [--only|--without <group>,...] [--on <platform>,...] [--plan]"
    echo "the groups: $GROUPS_ALL; the platforms: $TARGETS_ALL"
    exit 2
}
CHOSEN=" $GROUPS_ALL "
TARGETS=$TARGETS_ALL
PLAN=0
among() { local x; for x in $1; do [[ " $2 " == *" $x "* ]] || usage; done; } # among <words> <the words there are>
while [ $# -gt 0 ]; do
    if [ "$1" = --plan ]; then PLAN=1; shift; continue; fi
    [ $# -ge 2 ] && [ -n "${2//,/}" ] || usage
    asked=" ${2//,/ } "
    case $1 in
        --only) among "$asked" "$GROUPS_ALL"; CHOSEN=$asked ;;
        --without) among "$asked" "$GROUPS_ALL"; for g in $asked; do CHOSEN=${CHOSEN/ $g / }; done ;;
        --on) among "$asked" "$TARGETS_ALL"; TARGETS=; for t in $TARGETS_ALL; do [[ $asked != *" $t "* ]] || TARGETS="$TARGETS $t"; done; TARGETS=${TARGETS# } ;;
        *) usage ;;
    esac
    shift 2
done
group() { [[ $CHOSEN == *" $1 "* ]]; }
on() { [[ " $TARGETS " == *" $1 "* ]]; }
if [ $PLAN -eq 1 ]; then
    for g in $GROUPS_ALL; do
        group "$g" || continue
        case $g in build | suites | probes) for t in $TARGETS; do echo "$g on $t"; done ;; *) echo "$g" ;; esac
    done
    exit 0
fi

OUT=$ROOT/build/gates
mkdir -p "$OUT"
rm -rf "$OUT/steps"
mkdir -p "$OUT/steps"
export WINEDEBUG=-all
for v in $(compgen -e); do # the gate builds what the manifest says
    case $v in CYRIUS_HOME) ;; CYRIUS_*) unset "$v" ;; esac
done
ulimit -c 0 # a crash under qemu would leave a core of about 270 MB
PY="python3 -I -B"
CORES=$(nproc)
BESIDE=$((CORES / 4 > 1 ? CORES / 4 : 1)) # how many light checks run beside the cyrius chain at once
JOBS=$((CORES * 3 / 4 > 1 ? CORES * 3 / 4 : 1)) # the truth gate's workers; it runs its three checks one after another

FAILED=()
SKIPPED=()
TIMES=()
T0=$(date +%s)
fail() { # fail <what> [its log]
    FAILED+=("$1")
    echo "--- FAILED: $1"
    if [ -n "${2:-}" ] && [ -s "$2" ]; then tail -15 "$2" | sed 's/^/    | /'; fi
}
skip() { SKIPPED+=("$1"); echo "=== SKIP: $1"; }
took() { awk -v a="$1" -v b="$2" 'BEGIN { printf "%.1f", b - a }'; }

report() { # report <name> <pattern that must appear>: the step's verdict, from its log, status and times
    local log=$OUT/steps/$1.out rc start end line
    read -r rc start end < "$OUT/steps/$1.rc"
    echo "=== $1"
    grep -aE "$2" "$log" | tail -3
    echo "--- exit $rc ($(took "$start" "$end") s)"
    TIMES+=("$(printf '%7.1f' "$(took "$start" "$end")") s  $1")
    if [ "$rc" -ne 0 ]; then
        fail "$1 (exit $rc)" "$log"
    elif ! grep -aqE "$2" "$log"; then
        fail "$1 (no verdict: nothing matches /$2/)" "$log"
    elif grep -aq 'Traceback (most recent call last)' "$log"; then
        fail "$1 (a Python traceback)" "$log"
    fi
    while read -r line; do skip "$1, in part: $line"; done < <(grep -aE '(^|: )SKIP |[1-9][0-9]* .*unverified' "$log") # what it could not look at
}
do_step() { # do_step <name> <cmd...>: run it, keeping its log, status and times
    local name=$1 start rc
    shift
    start=$(date +%s.%N)
    "$@" > "$OUT/steps/$name.out" 2>&1
    rc=$?
    echo "$rc $start $(date +%s.%N)" > "$OUT/steps/$name.rc"
}
run() { # run <name> <pattern> <cmd...>
    local name=$1 pat=$2
    shift 2
    do_step "$name" "$@"
    report "$name" "$pat"
}
clean() { # clean <step>: no warning in its log
    local n
    n=$(grep -aci 'warning' "$OUT/steps/$1.out")
    [ "$n" -eq 0 ] || fail "$1 ($n warnings)" "$OUT/steps/$1.out"
}
BG=()
beside() { # beside <name> <pattern> <cmd...>: a read-only step that runs beside the chain; `join` reports it
    local name=$1
    BG+=("$name|$2")
    shift 2
    while [ "$(jobs -rp | wc -l)" -ge $((BESIDE + TRUTH)) ]; do wait -n; done
    do_step "$name" nice -n 5 "$@" &
}
join() {
    local b
    wait
    for b in "${BG[@]}"; do report "${b%%|*}" "${b#*|}"; done
    BG=()
}
lib_digest() { { find lib -type f | LC_ALL=C sort; echo cyrius.lock; } | xargs sha256sum | sha256sum; }
staged() { git diff --cached 2> /dev/null | sha256sum; } # the maintainer may have staged work; a run must not
stop_if_failed() {
    [ "${#FAILED[@]}" -eq 0 ] && return
    wait
    echo "=== stopped: $1"
    printf '=== FAILED: %s\n' "${FAILED[@]}"
    exit 1
}

echo "=== raasta gates at $(git rev-parse --short HEAD 2> /dev/null): $(cyrius version 2>&1 | head -1), $(python3 --version)"
if group build || group suites || group probes; then
    for tool in $(on aarch64 && echo qemu-aarch64) $(on pe && echo wine); do
        command -v "$tool" > /dev/null || { echo "gates.sh: $tool is required (these run on: $TARGETS)"; exit 2; }
    done
    # A wine prefix of the gate's own, made once and kept: two PE runs once died in the one that other work on the host shares.
    export WINEPREFIX=${RAASTA_WINEPREFIX:-$ROOT/build/wine}
    if on pe && [ ! -e "$WINEPREFIX/system.reg" ]; then
        echo "=== making a wine prefix in $WINEPREFIX"
        WINEDLLOVERRIDES='mscoree=;mshtml=' wine wineboot --init > "$OUT/wineboot.log" 2>&1 || { tail -5 "$OUT/wineboot.log"; exit 2; }
        if command -v wineserver > /dev/null; then wineserver -w; fi
    fi
fi

# ── The lock ────────────────────────────────────────────────────────────────────────────────────────────────────────
LIB0=$(lib_digest)
STAGED0=$(staged)
run deps-locked '^--locked: lib/ and cyrius\.lock are exactly what the tags resolve$' cyrius deps --locked --features physics
stop_if_failed "lib/ or cyrius.lock is not what the pin resolves, and a build would write over it"

# ── truth, sweeps: the solvers held to a second method, and the model held to the solvers (plan §3.1) ───────────────
TRUTH=0
if group truth || group sweeps; then
    truth() { # one after another, since each fills the cores it is given
        if group truth; then
            do_step truth-check nice -n 10 $PY scripts/oracle/truth_check.py --self-test --jobs "$JOBS"
        fi
        if group sweeps; then
            do_step sweep nice -n 10 $PY scripts/oracle/sweep.py --jobs "$JOBS"
            do_step sweep-undo nice -n 10 $PY scripts/oracle/sweep.py --undo --first --jobs "$JOBS"
        fi
    }
    TRUTH=1
    truth &
    if group truth; then BG+=('truth-check|^truth_check --self-test: ([1-9][0-9]*) of \1 planted faults caught$'); fi
    if group sweeps; then
        BG+=('sweep|^sweep: [1-9][0-9,]* cases, 0 wrong, 0 errors; ')
        BG+=('sweep-undo|^sweep --undo: ([1-9][0-9]*) of \1 repairs are needed$')
    fi
fi

# ── reference: the spec's record, the corpus, and what is accounted for ─────────────────────────────────────────────
if group reference || group suites || group last; then # tests/parity.tcyr replays the corpus, which is never committed
    run gen-committed '^gen --committed: .* 0 not current$' $PY scripts/oracle/gen.py --committed .
    stop_if_failed "a committed generated file is stale, and writing the corpus would repair it"
    run gen-write '^gen --write: [1-9][0-9]* files, [1-9][0-9]* golden rows$' $PY scripts/oracle/gen.py --write .
fi
if group reference; then
    beside gen-check '^gen --check: .* 0 not current$' $PY scripts/oracle/gen.py --check .
    beside gen-digests 'every digest as recorded$' $PY scripts/oracle/gen.py --digests .
    beside mpfr-self '^mpfr_ref: self-checks pass' $PY scripts/oracle/mpfr_ref.py
    beside mpfr-ref '^mpfr_ref --check: [1-9][0-9]* .* 0 failed' $PY scripts/oracle/mpfr_ref.py --check .
    beside golden-self '^golden: self-checks pass' $PY scripts/oracle/golden.py
    beside spec-facts '^spec_facts --check: [1-9][0-9]* facts, as they were frozen$' $PY scripts/oracle/spec_facts.py --check .
    beside literals-self-test 'cases pass$' $PY scripts/literals.py --self-test
    beside literals '^literals --check: .* 0 problems$' $PY scripts/literals.py --check .
    beside surface-self-test 'ok \(' $PY scripts/surface_parity.py --self-test
    beside surface-parity '^surface parity: .* 0 problems$' $PY scripts/surface_parity.py . --complete
    beside test-ledger-self-test 'ok \(' $PY scripts/rust_test_ledger.py --self-test
    beside test-ledger '^rust test ledger: .* 0 problems$' $PY scripts/rust_test_ledger.py . --complete
    beside upstream-self-test 'ok \(' $PY scripts/upstream_ledger.py --self-test
    beside upstream-ledger '^upstream ledger: [1-9][0-9]* rows, 0 problems' $PY scripts/upstream_ledger.py --check
    beside doc-links-self-test 'ok \(' $PY scripts/doc_links.py --self-test
    beside doc-links '^doc links: [1-9][0-9]* .* 0 broken; [0-9]* names, 0 unknown$' $PY scripts/doc_links.py .
fi

# ── build: the entry on three targets, and the bundle as a consumer takes it ────────────────────────────────────────
for_target() { # sets `flag`, `how` and `exe`
    case $1 in
        elf) flag=() how=() exe=$2 ;;
        aarch64) flag=(--aarch64) how=(qemu-aarch64) exe=$2-aarch64 ;;
        pe) flag=(--win) how=(wine) exe=$2.exe ;;
    esac
}
spans_are() { # <step> [<number>]: its output opens so many spans, and closes as many
    local log=$OUT/steps/$1.out in out
    in=$(grep -ac '\[ENTER\] raasta::' "$log")
    out=$(grep -ac '\[EXIT\] raasta::' "$log")
    [ "$in" -eq "$out" ] && [ "$in" -eq "${2:-$in}" ] || fail "$1 ($in spans open and $out close, not ${2:-as many})" "$log"
}
modules=$(find src -name '*.cyr' ! -name main.cyr | wc -l)
if group build; then
    for t in $TARGETS; do
        for_target $t build/gates/raasta
        run "build-$t" 'OK \(' cyrius build "${flag[@]}" src/main.cyr "$exe"
        clean "build-$t"
        run "runs-$t" '^raasta ready.?$' "${how[@]}" "$exe"
    done
    if [ "$modules" -eq 0 ]; then
        skip "the bundle and its consumer (no module has landed: src/ holds the entry alone)"
    else
        if on elf; then
            run distlib-check '^ +3 bundle\(s\) checked' cyrius distlib --check
            for b in raasta raasta-parallel raasta-physics; do
                grep -aq "current: dist/$b\.cyr" "$OUT/steps/distlib-check.out" || fail "distlib-check (dist/$b.cyr is not current)" "$OUT/steps/distlib-check.out"
            done
            # It only warns of a name that nothing defines, and a consumer would meet it at a call. The two bundles of the library have none. Those of the
            # bridge, which comes last, are the library's and impetus's, and its consumer is built below without a warning.
            ! sed '/current: dist\/raasta-parallel\.cyr/q' "$OUT/steps/distlib-check.out" | grep -aq 'undefined' || fail "distlib-check (the bundle uses a name nothing defines)" "$OUT/steps/distlib-check.out"
        fi
        # The bundle as a consumer takes it: included alone, built without a warning, and run, without spans and with them.
        cat > "$OUT/consumer.cyr" << 'EOF'
include "dist/raasta.cyr"

alloc_init();
#ifdef RAASTA_LOGGING
print_num(raasta_log_init());
println(" is the level");
raasta_log_init();
#endif
println("raasta bundle ready");
sys_exit_group(0);
EOF
        cat > "$OUT/consumer-parallel.cyr" << 'EOF'
include "dist/raasta-parallel.cyr"

fn main() {
    var g: RaastaNavGrid;
    var paths: RaastaBuf;
    var asked: i64[12];
    alloc_init();
    raasta_nav_grid_init(&g, 0);
    raasta_buf_init(&paths, 0);
    var e = raasta_nav_grid_try_new(&g, 9, 9, 1.0, 0);
    for (var k = 0; k < 6; k += 1) {
        asked[2 * k] = 0;
        asked[2 * k + 1] = k;
    }
    e = e | raasta_find_paths_parallel(&g, &asked, 6, 3, &paths, 0);
    print("a batch:", 8);
    for (var k = 0; k < paths.len; k += 1) {
        print(" ", 1);
        print_num(load64(paths.ptr + k * sizeof(RaastaBuf) + offsetof(RaastaBuf, len)));
    }
    println("");
    return e;
}

var r = main();
sys_exit_group(r);
EOF
        cat > "$OUT/consumer-physics.cyr" << 'EOF'
include "lib/impetus-3d.cyr"
include "dist/raasta.cyr"
include "dist/raasta-physics.cyr"

fn main() {
    var out: RaastaColliderShape;
    var body: ImBodyState;
    var blocks = 0;
    alloc_init();
    raasta_collider_shape_init(&out, 0);
    body.position = ImVec3_new(0.0, 0.5, 0.0);
    body.rotation = ImQuat_from_rotation_y(0.5);
    var crate: ImColliderDesc = ImColliderDesc_new(ImColliderShape_box(2.0, 0.5, 0.5));
    var e = raasta_physics_outline(&out, &crate, &body, 0.3, 1.8, &blocks, 0);
    print("a crate:", 8);
    print_num(blocks * out.vertices.len);
    var world: ImPhysicsWorld = ImPhysicsWorld_new(ImWorldConfig_default());
    var walker = world.add_body(ImBodyDesc_default());
    var t, m = world.add_collider(walker, crate);
    var way: HVec2f;
    way.x = 1.5;
    way.y = 0.0;
    for (var k = 0; k < 10; k += 1) {
        e = e | raasta_physics_walk(&world, walker, &way, 60.0, 0);
        world.step();
    }
    var t2, m2 = world.get_body_state(walker, &body);
    var x: f64 = 100.0 * body.position.x + 0.5;
    print(" corners, and one who walks:", 28);
    print_num(f64_to(x));
    println(" cm");
    return e;
}

var r = main();
sys_exit_group(r);
EOF
        for t in $TARGETS; do
            for_target $t build/gates/consumer-physics
            run "physics-$t-build" 'OK \(' cyrius build "${flag[@]}" build/gates/consumer-physics.cyr "$exe"
            clean "physics-$t-build"
            run "physics-$t" '^a crate:4 corners, and one who walks:24 cm.?$' "${how[@]}" "$exe"
            for_target $t build/gates/consumer
            run "consumer-$t-build" 'OK \(' cyrius build "${flag[@]}" build/gates/consumer.cyr "$exe"
            clean "consumer-$t-build"
            run "consumer-$t" '^raasta bundle ready.?$' "${how[@]}" "$exe"
            for_target $t build/gates/consumer-parallel
            run "parallel-$t-build" 'OK \(' cyrius build "${flag[@]}" build/gates/consumer-parallel.cyr "$exe"
            clean "parallel-$t-build"
            run "parallel-$t" '^a batch: 1 2 3 4 5 6.?$' "${how[@]}" "$exe"
            for_target $t build/gates/consumer-logging
            run "logging-$t-build" 'OK \(' cyrius build "${flag[@]}" -D RAASTA_LOGGING build/gates/consumer.cyr "$exe"
            clean "logging-$t-build"
            # RAASTA_LOG is read, a level that shows spans shows the second call's two, and what is not understood is said and leaves warn.
            run "logging-$t" '^4 is the level.?$' env RAASTA_LOG=warn,raasta=debug "${how[@]}" "$exe"
            spans_are "logging-$t" 2
            run "logging-$t-refused" 'RAASTA_LOG not understood' env RAASTA_LOG=raasta::grid=debug "${how[@]}" "$exe"
            grep -aq '^2 is the level' "$OUT/steps/logging-$t-refused.out" || fail "logging-$t-refused (the default does not hold)" "$OUT/steps/logging-$t-refused.out"
            spans_are "logging-$t-refused" 0
            run "logging-$t-off" '^0 is the level.?$' env RAASTA_LOG=off "${how[@]}" "$exe"
            spans_are "logging-$t-off" 0
        done
    fi
    # The examples, on the bundle as a consumer builds them: no warning, and on each target the output that the model gives.
    for e in docs/examples/*.cyr; do # shared.cyr is what the others include
        [ "$e" = docs/examples/shared.cyr ] || [ -s "${e%.cyr}.expected" ] || fail "example-$(basename "$e" .cyr) (no ${e%.cyr}.expected says what it prints)"
    done
    for e in docs/examples/*.expected; do
        e=$(basename "$e" .expected)
        for t in $TARGETS; do
            for_target $t "build/gates/$e"
            run "example-$e-$t-build" 'OK \(' cyrius build "${flag[@]}" "docs/examples/$e.cyr" "$exe"
            clean "example-$e-$t-build"
            run "example-$e-$t" '.' "${how[@]}" "$exe"
            if ! diff <(tr -d '\r' < "$OUT/steps/example-$e-$t.out") "docs/examples/$e.expected" > "$OUT/steps/example-$e-$t.diff"; then
                fail "example-$e-$t (its output is not docs/examples/$e.expected)" "$OUT/steps/example-$e-$t.diff"
            fi
        done
    done
    if on elf; then
        run doc-code-self-test '^doc_code --self-test: ([1-9]) of \1 cases pass$' $PY scripts/doc_code.py . --self-test
        run doc-code '^doc code: [1-9][0-9]* blocks and [1-9][0-9]* manifests, 0 problems$' $PY scripts/doc_code.py .
    fi
fi

# ── suites: ELF, aarch64 (qemu) and PE (wine), each plain and with --bounds ─────────────────────────────────────────
if group suites; then
    suites=$(find tests -name '*.tcyr' | wc -l)
    told() { tr -d '\r' < "$1" | grep -avE '^note:|^ +note:'; } # a log less the compiler's own notes
    kinds=elf # what the others are held to
    if on elf; then kinds="$kinds elf-bounds"; fi
    if on aarch64; then kinds="$kinds aarch64 aarch64-bounds"; fi
    if on pe; then kinds="$kinds win win-bounds"; fi
    for t in $kinds; do
        flag=()
        case $t in aarch64* | win*) flag+=("--${t%-bounds}") ;; esac
        case $t in *-bounds) flag+=(--bounds) ;; esac
        run "test-$t" "^$suites passed, 0 failed\$" cyrius test "${flag[@]}"
        log=$OUT/steps/test-$t.out
        clean "test-$t"
        # Each suite's own summary: one that asserted nothing, or whose output was lost, has none.
        n=$(tr -d '\r' < "$log" | grep -acE '^[1-9][0-9]* passed, 0 failed \([1-9][0-9]* total\)$')
        [ "$n" -eq "$suites" ] || fail "test-$t ($n of $suites suites have a clean summary)" "$log"
        if [ $t != elf ] && ! diff <(told "$OUT/steps/test-elf.out") <(told "$log") > "$OUT/steps/test-$t.diff"; then
            fail "test-$t (its output differs from ELF's)" "$OUT/steps/test-$t.diff"
        fi
    done
    # The suites again with the spans compiled in: each is built, on every way out of its function, and no result changes. What is
    # more than without them are the spans, and 1.1.0's one event.
    if on elf; then
        run test-logging "^$suites passed, 0 failed\$" cyrius test -D RAASTA_LOGGING
        clean test-logging
        spans_are test-logging
        if ! diff <(told "$OUT/steps/test-elf.out") <(told "$OUT/steps/test-logging.out" | grep -avE '\[(ENTER|EXIT)\] raasta::|\[WARN\] raasta::heightfield: no upward-facing') > "$OUT/steps/test-logging.diff"; then
            fail "test-logging (its output differs from ELF's)" "$OUT/steps/test-logging.diff"
        fi
    fi
fi

# ── probes: P1, P3, P5 and P6, and the correctly rounded functions (P2), on three targets ───────────────────────────
if group probes; then
    held=$TARGETS; on elf || held="elf $TARGETS" # what a platform prints is held to ELF's, and its bits to MPFR's too
    run probes '^probes: all pass$' env TARGETS="$held" bash scripts/probes/run.sh
    run cr-verify "^cr_verify: [1-9][0-9,]* arguments on each of $(wc -w <<< "$held") targets, 0 problems\$" $PY scripts/oracle/cr_verify.py --quick --targets "${held// /,}"
    if on elf; then
        run cr-verify-self-test '^cr_verify --self-test: the changed bit was reported in ([1-9]) of \1 functions$' $PY scripts/oracle/cr_verify.py --self-test
    fi
fi
if group hygiene; then
    run hygiene '^hygiene: [1-9][0-9]* files .* 0 failures$' bash scripts/hygiene.sh
fi
join

# ── last, and alone: benches, fuzzing, coverage, the audit ──────────────────────────────────────────────────────────
if group last; then
    run bench '^=== [1-9][0-9]* passed, 0 failed ===$' cyrius bench
    clean bench
    run fuzz '^=== [1-9][0-9]* passed, 0 failed ===$' cyrius fuzz --poison=ab --bounds
    clean fuzz
    if [ "$modules" -eq 0 ]; then
        skip "coverage (no module has landed: there is no function to cover)"
    else
        run coverage 'Functions executed' cyrius coverage --exec --min 80
    fi
    run audit 'ok: lint clean' cyrius audit
fi

# ── What the run must not have changed ──────────────────────────────────────────────────────────────────────────────
[ "$LIB0" = "$(lib_digest)" ] || fail "lib/ or cyrius.lock changed during the run"
[ "$STAGED0" = "$(staged)" ] || fail "the run changed what is staged (the maintainer does all git)"

echo "=== step times"
printf '%s\n' "${TIMES[@]}" | sort -rn | head -12
echo "=== total $(($(date +%s) - T0)) s, ${#TIMES[@]} steps"
[ "${#SKIPPED[@]}" -eq 0 ] || printf '=== SKIPPED: %s\n' "${SKIPPED[@]}"
if [ "${#FAILED[@]}" -gt 0 ]; then
    printf '=== FAILED: %s\n' "${FAILED[@]}"
    exit 1
fi
left=
for g in $GROUPS_ALL; do group "$g" || left="$left $g"; done
if group build || group suites || group probes; then for t in $TARGETS_ALL; do on "$t" || left="$left $t"; done; fi
if [ -n "$left" ]; then echo "=== passed, without:$left"; else echo "=== every gate passed"; fi
