#!/bin/bash
# The world test runs the real proclogd, which reports EVERY process of the machine, and the real manager, which logs its environment. On a shared
# developer machine that includes other jobs whose command lines mention this package (harness noise, not a leak), and the pytest process itself
# (its command line names the test file). So the world runs in its own PID namespace, started from inside the tests folder with a bare file name:
#   cd openpilot/starpilot/sidepod/tests/isolation && ./run_world.sh <python> -m pytest test_world.py -q
exec unshare --user --map-root-user --pid --fork --mount-proc "$@"
