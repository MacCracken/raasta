#!/usr/bin/env bash
# Every Cyrius file formatted, lint-clean and documented, the entry vetted, and each bundle lint-clean and vetted; no abort path in
# src/ and no function that calls itself; every module of src/ in both bundles, and every reader of documents in a fuzzer; no suite that
# counts live blocks with the counting off; and no step of CI that runs a download as it comes. One line a refusal. (falak 2.0.1's
# script, with src/'s rules added.)
#
# `cyrius lint` exits 0 with warnings, so its warning lines are read, not only its status.
set -u
cd "$(dirname "$0")/.." || exit 2
fails=0
files=0
fail() { echo "FAIL $*"; fails=$((fails + 1)); }
lint() { # lint <file>
    local out rc n
    out=$(cyrius lint "$1" 2>&1)
    rc=$?
    n=$(echo "$out" | grep -cE '^ +(warn|deferral) |: warning')
    if [ "$rc" -ne 0 ] || [ "$n" -ne 0 ]; then
        fail "lint $1 (exit $rc, $n warnings)"
        echo "$out" | grep -E '^ +(warn|deferral) |: warning|error' | head -5
    fi
}
while read -r f; do
    files=$((files + 1))
    cyrius fmt --check "$f" > /dev/null 2>&1 || fail "fmt $f"
    out=$(cyrius doc --check "$f" 2>&1)
    rc=$?
    if [ "$rc" -ne 0 ] || echo "$out" | grep -qE '[1-9][0-9]* undocumented'; then
        fail "doc $f (exit $rc: $(echo "$out" | tail -1))"
    fi
    lint "$f"
done < <(find src tests scripts docs/examples -name '*.*cyr' -type f 2> /dev/null | LC_ALL=C sort)
[ "$files" -gt 0 ] || fail "no Cyrius file found"
# CLAUDE.md: no abort path in library code, and no src/ file includes another. The entry is a program and no part of the library.
# What the names stand for ends the process: a panic; the value of a Result that has none; a Vec read past its end; a Vec or a string
# builder without memory, and an arena that is told to; and the exit itself.
aborts='assert_fatal|panic|\w*unwrap|vec_\w+|str_builder_\w+|arena_\w+|sys_exit\w*|syscall'
while read -r f; do
    bad=$(sed 's/#.*//' "$f" | grep -nE '[-+*]\?|\b('"$aborts"')\b|^ *include ' | head -3)
    [ -z "$bad" ] || fail "$f has an abort path or an include: $bad"
done < <(find src -name '*.cyr' ! -name main.cyr -type f | LC_ALL=C sort)
# SECURITY.md: no function of src/ calls itself, by its own name or by way of others. A call through a pointer is not seen.
# A name and its bracket can stand on two lines, so they are put together first.
calls=$(cat src/*.cyr | sed -E 's/"(\\.|[^"\\])*"//g; s/#.*//' | sed -zE 's/[[:space:]]+\(/(/g' | awk '
    /^fn / { f = $2; sub(/\(.*/, "", f); sub(/^fn [A-Za-z0-9_]+\(/, "") }
    /^}/ { f = "" }
    f { while (match($0, /[A-Za-z0-9_]+ *\(/)) { g = substr($0, RSTART, RLENGTH); sub(/ *\(/, "", g); print f, g; $0 = substr($0, RSTART + RLENGTH) } }')
rings=$({ awk '$1 == $2 { print $1 }' <<< "$calls"; tsort <<< "$calls" 2>&1 > /dev/null | sed 's/^tsort: //'; } | LC_ALL=C sort -u | tr '\n' ' ')
[ -n "$calls" ] && [ -z "$rings" ] || fail "src/ has functions that call themselves (or no call was found): $rings"
# fl_live_count is 0 unless poison mode is on, so "no block is left behind" cannot fail without it. doc_judge of tests/documents.cyr calls it.
while read -r f; do
    grep -q 'fl_poison_enable()' "$f" || fail "$f counts blocks by fl_live_count and never calls fl_poison_enable: it counts nothing"
done < <(grep -lE 'fl_live_count\(\)|^include "tests/documents.cyr"' tests/*.tcyr tests/*.fcyr)
# SECURITY.md: the fuzzers damage documents and bytes of every type. tests/json.fcyr takes each row of tests/documents.cyr, as its suite does.
while read -r f; do
    grep -q "&$f," tests/documents.cyr || fail "tests/documents.cyr has no row for $f"
done < <(sed -n 's/^fn \(raasta_[a-z0-9_]*_from_json\)(.*/\1/p' src/*.cyr)
rows=$(grep -cE '^    doc_(add|plain|also)\(' tests/documents.cyr)
grep -q "^const ROWS = $rows;" tests/documents.tcyr || fail "tests/documents.tcyr: ROWS is not $rows, the rows that tests/documents.cyr adds"
while read -r f; do
    grep -q "\b$f(" tests/*.fcyr || fail "no fuzzer calls $f"
done < <(sed -n 's/^fn \(raasta_[a-z0-9_]*_from_bytes\)(.*/\1/p' src/*.cyr)
cyrius vet src/main.cyr > /dev/null 2>&1 || fail "vet src/main.cyr"
# The jobs of CI are together the whole gate: each group, and each platform of those that go by one.
planned=$(sed -n 's/^ *gates: "\(.*\)"$/\1/p' .github/workflows/ci.yml | while read -r args; do
    read -ra words <<< "$args"
    bash scripts/gates.sh "${words[@]}" --plan || echo "gates.sh does not know: $args"
done | LC_ALL=C sort)
[ "$planned" = "$(bash scripts/gates.sh --plan | LC_ALL=C sort)" ] || fail "ci.yml: its jobs are not the whole gate, each part once: $(LC_ALL=C comm -3 <(echo "$planned") <(bash scripts/gates.sh --plan | LC_ALL=C sort) | tr -s '\t\n' ' ')"
# A download that a shell runs as it comes is lost in silence when it fails, and run by half when it breaks off. It comes through a pipe, or
# within a line as sh -c "$(curl ...)" or bash <(curl ...). One that goes into a file or a variable first fails its step by itself.
fetch='\b(curl|wget)\b'
shell='(^|[^.])\b((ba|da|k|z)?sh|eval|source)\b'
piped=$(sed ':a; /\\$/ { N; s/\\\n *//; ba }' .github/workflows/*.yml |
    grep -oE "$fetch"'.*[^|]\|([^|]|$).*|('"$shell"'(.*\$\([^)]*|[^`]*`[^`]*)|<\([^)]*)'"$fetch.*" | head -3)
[ -z "$piped" ] || fail "a step of CI feeds a download to another command: $piped"
# The parallel bundle is the library with one module more (ADR 003).
modules_of() { awk -v "of=$1" '/^\[/ { on = $0 == of } on && /^ +"src\// { print $1 }' cyrius.cyml; }
[ "$(modules_of '[lib.parallel]')" = "$(modules_of '[lib]')"$'\n''"src/parallel.cyr",' ] || fail "cyrius.cyml: [lib.parallel] is not [lib] with src/parallel.cyr"
# src/physics.cyr is a bundle of its own beside them (ADR 010).
absent=$(LC_ALL=C comm -3 <(find src -name '*.cyr' ! -name main.cyr | LC_ALL=C sort) <({ modules_of '[lib.parallel]'; modules_of '[lib.physics]'; } | tr -d '",' | LC_ALL=C sort) | tr -s '\t\n' ' ')
[ -z "$absent" ] || fail "cyrius.cyml: the bundles are not made of the modules in src/: $absent"
shopt -s nullglob
bundles=(dist/*.cyr)
for b in "${bundles[@]}"; do
    lint "$b"
    cyrius vet "$b" > /dev/null 2>&1 || fail "vet $b"
done
echo "hygiene: $files files (fmt, lint, doc) and ${#bundles[@]} bundles (lint, vet): $fails failures"
[ "$fails" -eq 0 ]
