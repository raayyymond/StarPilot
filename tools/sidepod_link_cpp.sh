#!/bin/bash
# tools/sidepod_link_cpp.sh -- builds and runs the link program's own C++ tests (openpilot/starpilot/sidepod/link/tests, virtual clocks) from this checkout:
# a normal build and an AddressSanitizer + UBSan build. Used by the merge proof (step clink). Output: one `LINK_CPP <build>: SUMMARY ...` line per build and a last
# line `LINK_CPP tests <n>` (the smaller count of the two) when both ran with 0 failures; exit 0 only then.
set -u
REPO="$(cd "$(dirname "$(readlink -f "$0")")/.." && pwd)"
LINK="$REPO/openpilot/starpilot/sidepod/link"
OUT="$(mktemp -d)"; trap 'rm -rf "$OUT"' EXIT
cd "$LINK/tests" || exit 2
SRCS="$(ls *.cpp | grep -v -e fakepod -e vecgen | tr '\n' ' ')"
# comma-only tests (they need comma-only headers such as podlinkd/times.h, so they cannot live in the vendored, byte-identical link/tests)
EXTRA="$(ls "$REPO"/openpilot/starpilot/sidepod/podlinkd/tests/*.cpp 2>/dev/null | tr '\n' ' ')"
CXX="${CXX:-g++}"; J=$(nproc); [ "$J" -le 4 ] || J=4;   # at most 4 parallel compile jobs
   rc=0; MIN=
for kind in normal san; do
  if [ "$kind" = san ]; then F="-O1 -g -fsanitize=address,undefined -fno-omit-frame-pointer -fno-sanitize-recover=undefined"; else F="-O2"; fi
  # one object per source, built in parallel, then linked
  for s in $SRCS $EXTRA; do echo "$s"; done | xargs -P "$J" -I{} sh -c "$CXX -std=c++17 $F -pthread -Wall -Wextra -c {} -o \"$OUT/$kind.\$(basename {}).o\"" || { echo "LINK_CPP $kind: BUILD FAILED"; rc=1; continue; }
  $CXX $F -pthread -o "$OUT/t_$kind" "$OUT"/$kind.*.o || { echo "LINK_CPP $kind: LINK FAILED"; rc=1; continue; }
  (cd "$LINK" && "$OUT/t_$kind" > "$OUT/run_$kind.log" 2>&1); r=$?
  grep -E '^(FAIL|  FAIL)' "$OUT/run_$kind.log" | head -20
  line="$(grep '^SUMMARY:' "$OUT/run_$kind.log" | tail -1)"
  echo "LINK_CPP $kind: $line (exit $r)"
  [ "$r" = 0 ] || rc=1
  n="$(echo "$line" | sed -n 's/^SUMMARY: \([0-9]*\) tests.*/\1/p')"
  [ -n "$n" ] && { [ -z "$MIN" ] || [ "$n" -lt "$MIN" ]; } && MIN=$n
done
[ "$rc" = 0 ] && echo "LINK_CPP tests ${MIN:-0}"
exit $rc
