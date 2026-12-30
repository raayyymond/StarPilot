#!/bin/bash
# The dry release build of tools/sidepod_merge_proof.sh: in a scratch clone (inside the private /tmp of the namespace, on disk: NSWRAP_DISKTMP), the tag only in the clone.
set -u
S=/tmp/scratch; rm -rf "$S" /tmp/rel_out
git clone -q "$REPO" "$S" || exit 1
cd "$S" && git checkout -q -b scratch HEAD 2>/dev/null; git tag -f sidepod-v0.0.1 HEAD >/dev/null
python3 tools/release/build_sidepod_release.py --tag sidepod-v0.0.1 --out /tmp/rel_out --dry --fork-base "$FORK_BASE" --jobs "${PROOF_WORKERS:-$(( $(nproc) < 4 ? $(nproc) : 4 ))}"
rc=$?
echo "dry build rc=$rc"; exit $rc
