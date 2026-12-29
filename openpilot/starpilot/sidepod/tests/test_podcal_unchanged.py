"""A pod with nothing special about it behaves as it did before the calibrator could read a per-pod record.  The values were taken from the
tree of the commit before that work (podcal_fingerprint.py on the same scenarios); they are not to be re-taken to make a failure go away.

One value was re-taken for a decided change of behaviour: the published output of the right-hand drive, with the static lean limit of 20 deg
and the roll of a preliminary estimate judged without its sigma.  Compared field by field with the value before: only `mountBand` (reduced ->
full) and the reason `rolled` (gone) differ, in the preliminary phase of that drive; what is stored is the same.

All four values were re-taken again when the left / right check from lane lines was repaired (it had never run on a car): the
simulator now delivers lane lines late, as a car does, and the check compares the lines of the same moment.  The new delivery times alone
change what is published and stored.  Compared field by field with the calibrator before the repair on the SAME late deliveries: what is
stored is the same, and in what is published only the `sideCheck` row's counts differ (the lane check now counts).

Three values were re-taken because the simulator's pods now take their pictures at their own seeded phase after the comma's instead of
1 ms after it, so their lane frames come from other moments of the drive.  With the earlier simulator the calibrator of that change gives
all four earlier values."""
import platform

import pytest

from openpilot.starpilot.sidepod.tests import podcal_fingerprint as fp

INPUTS = {"left": "a12e2a47cdac1d7d", "right": "22d374ccfaa80ef8"}
DAEMON = {"left": ("0dc7d158bea563a4", "a29a538820426c37"), "right": ("7a355f7d0bc1f7f8", "8197ef18eb440752")}

# the simulated drives branch on floating point comparisons, so the values hold for the architecture they were taken on
pytestmark = pytest.mark.skipif(platform.machine() != "x86_64", reason="fingerprints were taken on x86_64")


@pytest.mark.parametrize("side", ["left", "right"])
def test_the_simulators_default_pod_gives_the_same_inputs(side):
  assert fp.inputs(side) == INPUTS[side]


@pytest.mark.parametrize("side", ["left", "right"])
def test_the_daemon_publishes_and_stores_the_same_for_a_pod_with_nothing_special(side):
  published, stored, statuses = fp.daemon_run(side)
  assert "calibrated" in statuses                                  # the drive is long enough to say something
  assert (published, stored) == DAEMON[side]
