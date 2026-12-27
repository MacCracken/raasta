#!/usr/bin/env bash
# Every Cyrius file formatted, lint-clean and documented, the entry vetted, and each bundle lint-clean and vetted; no abort path in
# src/; and no suite that counts live blocks with the counting off. One line a refusal. (falak 2.0.1's script, with src/'s rules added.)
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
while read -r f; do
    bad=$(sed 's/#.*//' "$f" | grep -nE '[-+*]\?|\b(assert_fatal|panic|unwrap|vec_push)\b|^ *include ' | head -3)
    [ -z "$bad" ] || fail "$f has an abort path or an include: $bad"
done < <(find src -name '*.cyr' ! -name main.cyr -type f | LC_ALL=C sort)
# fl_live_count is 0 unless poison mode is on, so "no block is left behind" cannot fail without it.
while read -r f; do
    grep -q 'fl_poison_enable()' "$f" || fail "$f calls fl_live_count and never fl_poison_enable: it counts nothing"
done < <(grep -l 'fl_live_count()' tests/*.tcyr tests/*.fcyr)
cyrius vet src/main.cyr > /dev/null 2>&1 || fail "vet src/main.cyr"
# The jobs of CI are together the whole gate: each group, and each platform of those that go by one.
planned=$(sed -n 's/^ *gates: "\(.*\)"$/\1/p' .github/workflows/ci.yml | while read -r args; do
    read -ra words <<< "$args"
    bash scripts/gates.sh "${words[@]}" --plan || echo "gates.sh does not know: $args"
done | LC_ALL=C sort)
[ "$planned" = "$(bash scripts/gates.sh --plan | LC_ALL=C sort)" ] || fail "ci.yml: its jobs are not the whole gate, each part once: $(LC_ALL=C comm -3 <(echo "$planned") <(bash scripts/gates.sh --plan | LC_ALL=C sort) | tr -s '\t\n' ' ')"
# The parallel bundle is the library with one module more (ADR 003).
modules_of() { awk -v "of=$1" '/^\[/ { on = $0 == of } on && /^ +"src\// { print $1 }' cyrius.cyml; }
[ "$(modules_of '[lib.parallel]')" = "$(modules_of '[lib]')"$'\n''"src/parallel.cyr",' ] || fail "cyrius.cyml: [lib.parallel] is not [lib] with src/parallel.cyr"
shopt -s nullglob
bundles=(dist/*.cyr)
for b in "${bundles[@]}"; do
    lint "$b"
    cyrius vet "$b" > /dev/null 2>&1 || fail "vet $b"
done
echo "hygiene: $files files (fmt, lint, doc) and ${#bundles[@]} bundles (lint, vet): $fails failures"
[ "$fails" -eq 0 ]
