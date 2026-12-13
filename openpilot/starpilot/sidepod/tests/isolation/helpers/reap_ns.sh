#!/bin/bash
# Runs as PID 1 of a fresh PID namespace (`unshare --pid --fork --mount-proc`), so the children below have parent pid 1, as the orphans of a killed
# supervisor do. Prints "KILLED <n>" and then "<label> alive|dead" for each child. $1 = python.
PY=$1
/bin/true; /bin/true; /bin/true                                          # move past pid 2 (the old rule treated pid 2 as a kernel thread)
env -i /bin/sleep 100 & EMPTY=$!                                              # a stock process with an EMPTY environment
$PY -c "import setproctitle, time; setproctitle.setproctitle('x' * 600); time.sleep(100)" & TITLED=$!    # a long title overwrites the environ memory
SIDEPOD_PROC=1 /bin/sleep 100 & POD=$!                                         # a real orphaned pod process
/bin/sleep 1.0
$PY -c "from openpilot.starpilot.sidepod.supervisor import reap_orphans; print('KILLED', reap_orphans())"
/bin/sleep 0.3
for pair in "empty:$EMPTY" "titled:$TITLED" "pod:$POD"; do
  label=${pair%%:*}; p=${pair##*:}
  state=$(awk '{print $3}' /proc/$p/stat 2>/dev/null)
  if [ -n "$state" ] && [ "$state" != Z ]; then echo "$label alive"; else echo "$label dead"; fi
done
kill $EMPTY $TITLED $POD 2>/dev/null
