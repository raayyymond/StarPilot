#!/bin/bash
# tools/sidepod_merge_proof.sh -- the merge proof of the comma side: ONE command, a fixed set of steps, one result file, one last line.
#   tools/sidepod_merge_proof.sh            (from any directory; it works on the checkout the script is in)
# Output: $PROOF_DIR/proof_<head>.txt (default PROOF_DIR = <checkout>/../sidepod_proofs); the LAST line is `PROOF PASS <head>` or `PROOF FAIL <head> <steps>`;
# a run on busy CPUs (PROOF_ALLOW_LOADED=1, see below) that did not fail ends with `PROOF LOADED <head>`, never PASS;
# the exit status of such a run is 6, and 0 only for PASS (or PARTIAL).  A failed step is NEVER rerun.  Test knob (never used for a merge): PROOF_STEPS="a,b" runs only those steps and ends
# with `PROOF PARTIAL <head> <steps>` (or FAIL), never PASS.
# Every step runs inside tools/sidepod_test_ns.sh (own user+PID+mount namespace, private /tmp and /dev/shm): NO lock is taken, other agents' runs do not see
# this one.  What a namespace does not isolate is CPU: the timing-sensitive steps (review_fixes, link files) run FIRST and ALONE, after a load check whose
# figure is written to the proof.
# TERM / INT stop the running step (its whole process group) and end the result file with `PROOF FAIL <head> interrupted`.
# Disk: podlogd records nothing below its free-space floor, so the proof does not start, and no step that writes much or runs worlds starts, with less than
# that floor + 10 GiB free (exit 4 at the start).
# Load: it does not start either when its OWN CPUs stay busy (exit 5; PROOF_ALLOW_LOADED=1 overrides).
# A refused start (dirty tree: exit 3; disk: exit 4; load: exit 5) writes PROOF REFUSED into the result file, so an older PASS of the commit does not stay.
set -u
SELF="$(readlink -f "$0")"
REPO="$(cd "$(dirname "$SELF")/.." && pwd)"
if [ -z "${MPROOF_CLEAN:-}" ]; then            # no debug variable of the caller (PODTRACK_SLOW, PODTRACK_LIB, LD_PRELOAD, PYTHONPATH ...) gets into the proof
  exec env -i HOME="$HOME" USER="${USER:-$(id -un)}" LOGNAME="${LOGNAME:-$(id -un)}" LANG=C.UTF-8 TERM=dumb \
    PATH="/usr/local/sbin:/usr/local/bin:/usr/sbin:/usr/bin:/sbin:/bin${PROOF_EXTRA_PATH:+:$PROOF_EXTRA_PATH}" \
    PROOF_DIR="${PROOF_DIR:-}" PROOF_STEPS="${PROOF_STEPS:-}" PROOF_WORKERS="${PROOF_WORKERS:-}" PROOF_ALLOW_LOADED="${PROOF_ALLOW_LOADED:-}" MPROOF_CLEAN=1 bash "$SELF" "$@"
fi
cd "$REPO" || exit 2
HEAD_SHA="$(git rev-parse --short=10 HEAD)"
PROOF_DIR="${PROOF_DIR:-$(dirname "$REPO")/sidepod_proofs}"
WORK="$PROOF_DIR/work_$HEAD_SHA"; OUT="$PROOF_DIR/proof_$HEAD_SHA.txt"
# a refused start replaces the result file of this commit: an older PASS must not be found there
refuse_file() { mkdir -p "$PROOF_DIR"; printf '%s\n' "$@" > "$OUT"; }
if [ -n "$(git status --porcelain --untracked-files=all)" ]; then
  echo "PROOF REFUSED: the working tree is not clean (commit or remove):" >&2; git status --short | head -20 >&2
  refuse_file "PROOF REFUSED $HEAD_SHA dirty"; exit 3
fi
# free space of the disk of $HOME (the worlds' pod logs) against podlogd's own yield_floor() and constants, parsed out of the checked-out podlogd.py (no build needed)
diskcheck() {
  python3 -I - "$REPO/openpilot/starpilot/sidepod/podlog/podlogd.py" 2>&1 <<'PY'
import ast, os, sys
ns = {}
for n in ast.parse(open(sys.argv[1]).read()).body:
  if (isinstance(n, ast.Assign) and getattr(n.targets[0], "id", "") in ("STOCK_ALERT_PERCENT", "MIN_FREE_BYTES")) or (isinstance(n, ast.FunctionDef) and n.name == "yield_floor"):
    exec(compile(ast.Module([n], []), "podlogd", "exec"), ns)
st = os.statvfs(os.path.expanduser("~"))
free, floor = st.f_bavail * st.f_frsize, ns["yield_floor"](st.f_blocks * st.f_frsize)
ok = free >= floor + 10 * 2**30
print(f"free {free / 2**30:.1f} GiB, podlogd floor {floor / 2**30:.1f} GiB, needed {floor / 2**30 + 10:.1f} GiB: {'ok' if ok else 'TOO LITTLE'}")
sys.exit(not ok)
PY
}
DISK_START="$(diskcheck)" || {
  echo "PROOF REFUSED: $DISK_START" >&2
  refuse_file "$DISK_START" "PROOF REFUSED $HEAD_SHA disk"; exit 4; }
# ---- quiet CPUs: the timing-sensitive steps need the CPUs THIS proof may use (the caller's pinning) to be free; load on other CPUs is no reason to
# refuse. Wait (at most 180 s, one sample of SAMPLE_S after the other) until those CPUs together are at most BUSY_LIMIT per cent busy and none of them
# alone more than CORE_LIMIT; still busier: the proof does not start. PROOF_ALLOW_LOADED=1 runs it anyway; the last line is then LOADED.
loadnow() { cut -d' ' -f1 /proc/loadavg; }
statnow() { cat /proc/stat; }
SAMPLE_S=5; BUSY_LIMIT=25; CORE_LIMIT=50
CPUS="$(python3 -I -c 'import os; print(",".join(map(str, sorted(os.sched_getaffinity(0)))))')"
busynow() {   # two figures, per cent of the time not idle (nor waiting for the disk) over SAMPLE_S s: of CPUS together, of the busiest one; 100 100 when not read
  local a b; a="$(statnow)"; sleep "$SAMPLE_S"; b="$(statnow)"
  python3 -I -c '
import sys
cpus = {"cpu" + c for c in sys.argv[1].split(",")}
def read(text):
  rows = {f[0]: [int(x) for x in f[1:9]] for f in (line.split() for line in text.splitlines()) if f and f[0] in cpus}
  assert set(rows) == cpus
  return {c: (sum(r), r[3] + r[4]) for c, r in rows.items()}
try:
  a, b = read(sys.argv[2]), read(sys.argv[3])
  each = [(b[c][0] - a[c][0], b[c][1] - a[c][1]) for c in a]
  assert all(t > 0 for t, _ in each)
  share = lambda t, i: 100 * (1 - i / t)
  print(f"{share(sum(t for t, _ in each), sum(i for _, i in each)):.1f} {max(share(t, i) for t, i in each):.1f}")
except Exception:
  print("100.0 100.0")
' "$CPUS" "$a" "$b"
}
is_quiet() { awk "BEGIN{exit !($1 <= $BUSY_LIMIT && $2 <= $CORE_LIMIT)}"; }   # together, busiest
LOAD_START=$(loadnow); BUSY="$(busynow)"
for i in $(seq 1 36); do is_quiet $BUSY && break; BUSY="$(busynow)"; done
FIGURE="CPUs $CPUS busy ${BUSY% *} % over ${SAMPLE_S} s, limit $BUSY_LIMIT %; busiest of them ${BUSY#* } %, limit $CORE_LIMIT %"
LOADED=""
QUIET="yes ($FIGURE)"
if ! is_quiet $BUSY; then
  if [ "${PROOF_ALLOW_LOADED:-}" != 1 ]; then
    MSG="the proof's own $FIGURE, after 180 s: stop what runs there, pin the proof elsewhere (taskset), or set PROOF_ALLOW_LOADED=1"
    echo "PROOF REFUSED: $MSG" >&2
    refuse_file "$MSG" "PROOF REFUSED $HEAD_SHA load"; exit 5
  fi
  QUIET="NO ($FIGURE; run because PROOF_ALLOW_LOADED=1)"; LOADED=1
fi
mkdir -p "$PROOF_DIR"; : > "$OUT"       # from here on the result file is this run's
say() { echo "$*" >> "$OUT"; }
STEP=""
# a step still running is killed: its process group is timeout's, and the namespaces of a step die with their unshare. Then the dry build's /tmp (several GB).
cleanup() {
  [ -n "$STEP" ] && { kill -KILL -- "-$STEP" "$STEP" 2>/dev/null; wait "$STEP" 2>/dev/null; STEP=""; }
  chmod -R u+w "$WORK/disktmp" 2>/dev/null; rm -rf "$WORK/disktmp"
}
interrupted() {   # interrupted <exit status>
  trap '' INT TERM
  cleanup
  say ""; say "PROOF FAIL $HEAD_SHA interrupted"
  exit "$1"
}
trap cleanup EXIT
trap 'interrupted 130' INT; trap 'interrupted 143' TERM
rm -rf "$WORK"; mkdir -p "$WORK"
NS="$REPO/tools/sidepod_test_ns.sh"
T=openpilot/starpilot/sidepod/tests
U=openpilot/starpilot/ui/tests
PFX="prf$$"
# world and gate bring their own namespaces and share ~/.cache/sidepod_gate with every other gate of the user, whose stale-run sweep (mutations.clear_stale_runs) deletes the folder of a gate whose pid it cannot see in its own PID namespace: so they run OUTSIDE the wrapper, under the old locks
LOCKED="flock /tmp/sidepod_link.lock flock /tmp/sidepod_world.lock"
LINKS="$(ls $T/test_podlinkd_*.py | grep -v test_podlinkd_review_fixes | grep -v test_podlinkd_util | tr '\n' ' ')"
# step `full` runs as two parts, one after the other, both cut from this ONE list of test files (so no file can fall between them): part 1 = the world
# test files, part 2 = every other one. The set check counts both parts together against the baseline of `full`.
FULL="$(find $T -path $T/isolation -prune -o \( -name 'test_*.py' -o -name '*_test.py' \) -print | grep -v test_podlinkd_ | sort
  printf '%s\n' $U/test_pod_gateway.py $U/test_pod_gateway_faults.py $U/test_sidepod_settings.py $U/test_onroad_pod_calibration.py $U/test_pod_identity.py $U/test_pod_identity_base_tree.py openpilot/starpilot/system/starport/tests/test_birds_eye_hud_pods.py)"
PART1="$(grep '/test_world[^/]*$' <<< "$FULL" | tr '\n' ' ')"
PART2="$(grep -v '/test_world[^/]*$' <<< "$FULL" | tr '\n' ' ')"
FORK_BASE="$(git rev-parse origin/dev 2>/dev/null || git rev-parse HEAD~0)"
T0=$(date +%s)
# worker counts: ONE place. Default min(6, cores this process may use per nproc), so a CPU pinning is followed and a lifted limit goes back to 6.
NC=$(nproc); W=${PROOF_WORKERS:-$(( NC < 6 ? NC : 6 ))}; [ "$W" -ge 1 ] || W=1
W3=$(( W < 3 ? W : 3 ))

# ---- steps: each writes $WORK/<name>.{log,rc,wall,count,load}
stepcmd() {
  case "$1" in
    build)    echo "$NS env OPENPILOT_PREFIX=$PFX ./dev python -c 'print(\"built\")'" ;;
    full1|full2)
      local files="$PART1"; [ "$1" = full2 ] && files="$PART2"
      if [ -n "$files" ]; then echo "$NS env OPENPILOT_PREFIX=$PFX PODTRACK_SLOW=1 ./dev pytest -p no:cacheprovider -q -n $W -rs --junitxml=$WORK/$1.xml $files"
      else echo "echo 'error: no test file for $1'; false"; fi ;;      # pytest without a file argument would collect the whole tree
    link)     echo "$NS env OPENPILOT_PREFIX=$PFX ./dev pytest -p no:cacheprovider -q -n $W3 -rs --junitxml=$WORK/link.xml $LINKS" ;;
    clink)    echo "$NS bash $REPO/tools/sidepod_link_cpp.sh" ;;
    rf)       echo "$NS env OPENPILOT_PREFIX=$PFX ./dev pytest -p no:cacheprovider -q -n 0 -rs --junitxml=$WORK/rf.xml $T/test_podlinkd_review_fixes.py" ;;
    release)  echo "$NS env OPENPILOT_PREFIX=$PFX ./dev pytest -p no:cacheprovider -q -n $W3 -rs --junitxml=$WORK/release.xml $T/isolation/test_release_content.py $T/isolation/test_release_switch.py tools/release/tests" ;;
    drybuild) echo "mkdir -m 1777 $WORK/disktmp && NSWRAP_DISKTMP=$WORK/disktmp $NS env OPENPILOT_PREFIX=$PFX FORK_BASE=$FORK_BASE REPO=$REPO bash $REPO/tools/sidepod_proof_drybuild.sh" ;;
    isolation) echo "$NS env OPENPILOT_PREFIX=$PFX ./dev pytest -p no:cacheprovider -q -n 0 -rs --junitxml=$WORK/isolation.xml $T/isolation --ignore=$T/isolation/test_world.py" ;;
    world1|world2) echo "$LOCKED env OPENPILOT_PREFIX=$PFX ./dev shell -c 'cd $T/isolation && python -m pytest test_world.py -q -p no:cacheprovider -rs --junitxml=$WORK/$1.xml --basetemp=$WORK/bt_$1'" ;;
    gate)     echo "$LOCKED env OPENPILOT_PREFIX=$PFX ./dev python -m openpilot.starpilot.sidepod.tests.isolation.mutations --jobs $W" ;;
  esac
}
want() { [ -z "$PROOF_STEPS" ] && return 0; case ",$PROOF_STEPS," in *",$1,"*) return 0;; esac; return 1; }
BASE=tools/sidepod_proof_baseline.json; CNT="python3 $REPO/tools/sidepod_proof_count.py"
# the set of a step may never shrink silently: files and tests are counted from the step's own result file and compared with the committed baseline
setcheck() {
  local n=$1 f t
  case "$n" in
    rf|link|full|release|isolation|world1|world2)
      if [ -f "$WORK/$n.xml" ]; then
        read -r f t < <($CNT count "$WORK/$n.xml"); echo "$f files, $t tests" > "$WORK/$n.set"
        $CNT check "$BASE" "$n" "$WORK/$n.xml" > "$WORK/$n.setbad" 2>&1 || echo 1 > "$WORK/$n.setfail"
      else echo "no result file" > "$WORK/$n.set"; echo "$n: no junit result file, the set cannot be counted" > "$WORK/$n.setbad"; echo 1 > "$WORK/$n.setfail"; fi ;;
    clink)
      t=$(grep -oE 'LINK_CPP tests [0-9]+' "$WORK/clink.log" | tail -1 | awk '{print $3}'); echo "${t:-0} C++ tests (normal and sanitiser builds)" > "$WORK/clink.set"
      $CNT checkn "$BASE" clink "${t:-0}" > "$WORK/clink.setbad" 2>&1 || echo 1 > "$WORK/clink.setfail" ;;
    gate)
      t=$(grep -oE '[0-9]+ of [0-9]+ behave' "$WORK/gate.log" | tail -1 | awk '{print $3}'); echo "${t:-0} cases" > "$WORK/gate.set"
      $CNT checkn "$BASE" gate "${t:-0}" > "$WORK/gate.setbad" 2>&1 || echo 1 > "$WORK/gate.setfail" ;;
  esac
}
runstep() {   # runstep <name> <timeout s>
  local n=$1 to=$2 t0 c step=$1
  case "$n" in full1|full2) step=full ;; esac
  want "$step" || return 0
  echo "$(loadnow)" > "$WORK/$n.load"; t0=$(date +%s)
  case "$n" in drybuild|world1|world2|gate)
    if ! diskcheck > "$WORK/$n.disk"; then
      echo 1 > "$WORK/$n.rc"; echo 0 > "$WORK/$n.wall"; echo "NOT STARTED: disk" | tee "$WORK/$n.log" > "$WORK/$n.count"; return 0
    fi ;;
  esac
  c="$(stepcmd "$n")"
  timeout "$to" bash -c "$c" > "$WORK/$n.log" 2>&1 & STEP=$!    # in the background: TERM / INT reach the script at once (see interrupted)
  wait "$STEP"; echo $? > "$WORK/$n.rc"; STEP=""
  echo $(( $(date +%s) - t0 )) > "$WORK/$n.wall"
  [ "$n" = drybuild ] && cleanup
  case "$n" in world1|world2)     # a world run counts only when the factory record reached the pod log in every world with pods
    python3 -I "$REPO/tools/sidepod_proof_worldcheck.py" "$WORK/bt_$n" > "$WORK/$n.podlog" 2>&1 || echo 1 > "$WORK/$n.rc"
    local w
    for w in "$WORK/bt_$n"/world_*; do [ -f "$w/worker.log" ] && mkdir -p "$WORK/keep_$n/$(basename "$w")" && cp "$w/worker.log" "$WORK/keep_$n/$(basename "$w")/"; done
    [ "$(cat "$WORK/$n.rc")" = 0 ] && rm -rf "$WORK/bt_$n" ;;     # hundreds of MB; kept when the step failed
  esac
  case "$n" in
    build) grep -q '^built' "$WORK/$n.log" && echo built > "$WORK/$n.count" || echo "no build" > "$WORK/$n.count" ;;
    gate) grep -E 'behave as expected' "$WORK/$n.log" | tail -1 > "$WORK/$n.count" ;;
    clink) grep -E '^LINK_CPP' "$WORK/$n.log" | tail -3 | tr '\n' ' ' > "$WORK/$n.count" ;;
    *) grep -E '[0-9]+ passed|[0-9]+ failed|no tests ran|error' "$WORK/$n.log" | tail -1 > "$WORK/$n.count" ;;
  esac
  [ "$(cat "$WORK/$n.rc")" = 0 ] && setcheck "$n"
}
runfull() {   # runfull <time limit of each part, s>: `full` passes only when both parts pass
  want full || return 0
  local a b
  runstep full1 "$1"; runstep full2 "$1"
  a=$(cat "$WORK/full1.rc"); b=$(cat "$WORK/full2.rc")
  cp "$WORK/full1.load" "$WORK/full.load"
  cat "$WORK/full1.log" "$WORK/full2.log" > "$WORK/full.log"
  echo $(( $(cat "$WORK/full1.wall") + $(cat "$WORK/full2.wall") )) > "$WORK/full.wall"
  echo "part 1 (rc $a, $(cat "$WORK/full1.wall") s): $(cat "$WORK/full1.count") | part 2 (rc $b, $(cat "$WORK/full2.wall") s): $(cat "$WORK/full2.count")" > "$WORK/full.count"
  if [ "$a" != 0 ] || [ "$b" != 0 ]; then echo 1 > "$WORK/full.rc"; return 0; fi
  echo 0 > "$WORK/full.rc"
  python3 -I - "$WORK" <<'PY'    # one result file of both parts, for the set check
import sys, xml.etree.ElementTree as ET
out = ET.Element("testsuites")
for part in ("full1", "full2"):
  try:
    root = ET.parse(f"{sys.argv[1]}/{part}.xml").getroot()
  except (OSError, ET.ParseError) as e:
    sys.exit(f"{part}: no result file ({e})")     # no full.xml: the set check fails
  out.extend([root] if root.tag == "testsuite" else list(root))
ET.ElementTree(out).write(sys.argv[1] + "/full.xml")
PY
  setcheck full
}

runstep build 1800
if [ "$(cat "$WORK/build.rc" 2>/dev/null || echo 0)" = 0 ]; then
  # phase 1, alone: the timing-sensitive files
  runstep rf 1800
  runstep link 1800
  runstep clink 1800   # the link program's own C++ tests, normal and sanitiser builds (tools/sidepod_link_cpp.sh)
  # phase 2, one after the other 
  # one CPU job at a time (owner rule 2026-12-16: 2 cores); steps run one after the other
  runfull 7200; runstep release 1800; runstep drybuild 1800
  # phase 3, alone: isolation tests are timing-sensitive too (two named flaky tests under load)
  runstep isolation 1800
  runstep world1 3000
  runstep world2 3000
  runstep gate 3300
fi
# generated files the build rewrites (known, listed): restored; anything else dirty is a failure of the proof
for f in openpilot/selfdrive/controls/lib/longitudinal_mpc_lib/acados_ocp_long.json openpilot/selfdrive/controls/lib/longitudinal_mpc_lib/c_generated_code/Makefile; do
  git diff --quiet -- "$f" || { git checkout -- "$f"; echo "restored build-rewritten $f" >> "$WORK/tree.note"; }
done
if [ -n "$(git status --porcelain --untracked-files=all)" ]; then echo 1 > "$WORK/tree.rc"; git status --short > "$WORK/tree.log"; echo "dirty after the run" > "$WORK/tree.count"; else echo 0 > "$WORK/tree.rc"; echo clean > "$WORK/tree.count"; fi
echo 0 > "$WORK/tree.wall"

# ---- report
ORDER="build rf link clink full release drybuild isolation world1 world2 gate tree"
FAILED=""; RAN=""
say "merge proof of $(git rev-parse HEAD)  ($(git log -1 --format=%s | cut -c1-90))"
say "started $(date -d "@$T0" '+%F %T'), load at start $LOAD_START (1 min average), quiet before timing steps: $QUIET, nproc $(nproc), workers $W (link/release $W3), free $(free -g | awk 'NR==2{print $7}') GB"
say "disk at start: $DISK_START"
say "environment: env -i + HOME USER LOGNAME LANG TERM PATH only; every step in tools/sidepod_test_ns.sh (no lock); PODTRACK_SLOW=1 only for step full"
say ""
for n in $ORDER; do
  want "$n" || [ "$n" = tree ] || continue
  if [ ! -f "$WORK/$n.rc" ]; then say "$(printf '%-10s' $n) NOT RUN (an earlier step failed)"; FAILED="$FAILED $n"; continue; fi
  rc=$(cat "$WORK/$n.rc"); RAN="$RAN $n"
  [ "$rc" = 0 ] || FAILED="$FAILED $n"
  say "$(printf '%-10s' $n) rc=$rc wall $(printf '%5s' "$(cat "$WORK/$n.wall")") s  load@start $(cat "$WORK/$n.load" 2>/dev/null)  $(cat "$WORK/$n.count" 2>/dev/null)  [set: $(cat "$WORK/$n.set" 2>/dev/null)]"
  [ -f "$WORK/$n.disk" ] && sed 's/^/    disk before the step: /' "$WORK/$n.disk" >> "$OUT"
  [ -f "$WORK/$n.podlog" ] && sed 's/^/    /' "$WORK/$n.podlog" >> "$OUT"
  if [ -f "$WORK/$n.setfail" ]; then FAILED="$FAILED $n:set"; sed 's/^/    SET SHRUNK: /' "$WORK/$n.setbad" >> "$OUT"; fi
done
[ -f "$WORK/tree.note" ] && cat "$WORK/tree.note" >> "$OUT"
say ""
say "baseline tools/sidepod_proof_baseline.json: its change against sidepod (a lowered set is only legitimate when it is visible here):"
if git rev-parse -q --verify sidepod >/dev/null; then git diff "$(git merge-base HEAD sidepod)" -- "$BASE" | sed 's/^/    /' >> "$OUT"; [ -n "$(git diff "$(git merge-base HEAD sidepod)" --stat -- "$BASE")" ] || say "    (unchanged)"; else say "    (no sidepod ref here)"; fi
say ""
say "total wall $(( $(date +%s) - T0 )) s; logs in $WORK"
# a PASS needs EVERY step of the fixed set to have run and succeeded (a step missing from the files is a failure, whatever the cause)
if [ -z "$PROOF_STEPS" ]; then for n in $ORDER; do [ -f "$WORK/$n.rc" ] || case " $FAILED " in *" $n "*) ;; *) FAILED="$FAILED $n";; esac; done; fi
if [ -n "$FAILED" ]; then say "PROOF FAIL $HEAD_SHA$FAILED"; RES=1
elif [ -n "$LOADED" ]; then say "PROOF LOADED $HEAD_SHA"; RES=6     # busy CPUs: nothing a pre-push check may take for a PASS
elif [ -n "$PROOF_STEPS" ]; then say "PROOF PARTIAL $HEAD_SHA $PROOF_STEPS"; RES=0
else say "PROOF PASS $HEAD_SHA"; RES=0; fi
tail -n 27 "$OUT"
exit $RES
