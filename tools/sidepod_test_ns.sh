#!/bin/bash
# tools/sidepod_test_ns.sh <command...>
# Runs the command in its OWN user + PID + mount namespace with a private /tmp and /dev/shm, so that a pod test sees only its own processes and files
# (the reasons for /tmp/sidepod_link.lock: supervisor.reap_orphans kills pod orphans machine-wide, test_podlinkd_grant compares /dev/shm, fixed /tmp paths).
# Everything inside dies with the wrapper (--kill-child); the mounts live in the namespace and vanish with it. No lock is needed around a wrapped run.
# The command runs as the caller's own uid (not root: permission tests need that) unless NSWRAP_ROOT=1.  The PATH is cleaned of /mnt/* entries
# (each probe of them costs seconds on WSL).  Needs unprivileged user namespaces (util-linux unshare, kernel.unprivileged_userns_clone).
# NSWRAP_DISKTMP=<dir>: that directory (on disk) is the private /tmp instead of a tmpfs, for a step that writes more than the memory cap holds.
# CPU is NOT isolated: timing-sensitive tests still want a quiet machine (see tools/sidepod_merge_proof.sh).
set -u
[ $# -ge 1 ] || { echo "usage: $0 <command...>" >&2; exit 2; }
PATH="$(printf %s "$PATH" | tr ':' '\n' | grep -v '^/mnt/' | paste -sd:)"
export PATH
UID_NOW=$(id -u); GID_NOW=$(id -g)
inner='
if [ -n "${NSWRAP_DISKTMP:-}" ]; then mount --bind "$NSWRAP_DISKTMP" /tmp; else mount -t tmpfs -o mode=1777 tmpfs /tmp; fi && mount -t tmpfs -o mode=1777 tmpfs /dev/shm || { echo "sidepod_test_ns: cannot mount private /tmp and /dev/shm" >&2; exit 125; }
unset NSWRAP_DISKTMP    # a wrapper started inside this one gets a private /tmp of its own
if [ "${NSWRAP_ROOT:-0}" = 1 ]; then exec "$@"; fi
exec unshare --user --map-user="$NSWRAP_UID" --map-group="$NSWRAP_GID" -- "$@"
'
NSWRAP_UID=$UID_NOW NSWRAP_GID=$GID_NOW NSWRAP_ACTIVE=1 \
  exec unshare --user --map-root-user --pid --mount --fork --kill-child --mount-proc bash -c "$inner" sidepod_test_ns "$@"
