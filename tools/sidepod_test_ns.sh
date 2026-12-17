#!/bin/bash
# tools/sidepod_test_ns.sh <command...>
# Runs the command in its OWN user + PID + mount namespace with a private /tmp and /dev/shm, so that a pod test sees only its own processes and files
# (the reasons for /tmp/sidepod_link.lock: supervisor.reap_orphans kills pod orphans machine-wide, test_podlinkd_grant compares /dev/shm, fixed /tmp paths).
# Everything inside dies with the wrapper (--kill-child); the mounts live in the namespace and vanish with it. No lock is needed around a wrapped run.
# The command runs as the caller's own uid (not root: permission tests need that) unless SIDEPOD_NS_ROOT=1.  The PATH is cleaned of /mnt/* entries
# (each probe of them costs seconds on WSL).  Needs unprivileged user namespaces (util-linux unshare, kernel.unprivileged_userns_clone).
# CPU is NOT isolated: timing-sensitive tests still want a quiet machine (see tools/sidepod_merge_proof.sh).
set -u
[ $# -ge 1 ] || { echo "usage: $0 <command...>" >&2; exit 2; }
PATH="$(printf %s "$PATH" | tr ':' '\n' | grep -v '^/mnt/' | paste -sd:)"
export PATH
UID_NOW=$(id -u); GID_NOW=$(id -g)
inner='
mount -t tmpfs -o mode=1777 tmpfs /tmp && mount -t tmpfs -o mode=1777 tmpfs /dev/shm || { echo "sidepod_test_ns: cannot mount private /tmp and /dev/shm" >&2; exit 125; }
if [ "${SIDEPOD_NS_ROOT:-0}" = 1 ]; then exec "$@"; fi
exec unshare --user --map-user="$SIDEPOD_NS_UID" --map-group="$SIDEPOD_NS_GID" -- "$@"
'
SIDEPOD_NS_UID=$UID_NOW SIDEPOD_NS_GID=$GID_NOW SIDEPOD_IN_NS=1 \
  exec unshare --user --map-root-user --pid --mount --fork --kill-child --mount-proc bash -c "$inner" sidepod_test_ns "$@"
