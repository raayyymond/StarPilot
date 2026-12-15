#!/usr/bin/env bash
# Prebuilt sidepod release from a tag (package R8). See build_sidepod_release.py --help.
#   bench comma:  tools/release/build_sidepod_release.sh --tag sidepod-v0.1.0 --out /data/sidepod-wt/release/out
#   any machine:  tools/release/build_sidepod_release.sh --dry --tag sidepod-v0.1.0 --out /tmp/out
set -euo pipefail
DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" >/dev/null && pwd)"
exec python3 "$DIR/build_sidepod_release.py" "$@"
