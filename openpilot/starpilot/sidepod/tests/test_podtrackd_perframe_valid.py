"""podtrackd per-frame mode: the snapshot goes through `valid_output()` like the cycle path's output (review rti1 finding 2).  A core that returns a
NaN or indefinite covariance (finite-looking garbage the zone code would read as `no car`) is a fault: both sides unknown / fault, nothing of it
published, the core dropped; a later good frame warms the sides up again.  Both cores (the corruption is injected into the converted snapshot)."""
import dataclasses

import numpy as np
import pytest

from openpilot.starpilot.sidepod import podtrackd
from openpilot.starpilot.sidepod.tests import test_podtrackd_threads as TT
from openpilot.starpilot.sidepod.tests import test_track_frame_parity as FPAR

CORES = TT.CORES


class Corrupt(TT.Proxy):
  """the first snapshot with tracks after `armed` is returned with its first track corrupted by `how`."""

  def __init__(self, core, how):
    super().__init__(core)
    object.__setattr__(self, "how", how)
    object.__setattr__(self, "armed", False)
    object.__setattr__(self, "hit", 0)

  def snapshot(self, **kw):
    out = self._core.snapshot(**kw)
    if out is not None and self.armed and out.tracks:
      t = out.tracks[0]
      if self.how == "nan":
        bad = dataclasses.replace(t, point_cov=np.full((4, 4), np.nan))
      else:                                           # finite and symmetric but indefinite
        bad = dataclasses.replace(t, cov=np.diag([1.0, 1.0, -5.0]))
      out.tracks[0] = bad
      object.__setattr__(self, "hit", self.hit + 1)
      object.__setattr__(self, "armed", False)
    return out


@pytest.mark.parametrize("core", CORES)
@pytest.mark.parametrize("how", ["nan", "indefinite"])
def test_a_corrupt_per_frame_snapshot_is_a_fault_not_a_verdict(core, how):
  holder = {}

  def wrap(c):
    holder["c"] = Corrupt(c, how)
    return holder["c"]
  d, _, _, scene = TT.make_daemon(core, wrap=wrap)
  ev = FPAR.ordering("strict", FPAR.frames())[:200]
  for i, (a, f) in enumerate(ev[:150]):
    TT.feed(d, scene, a, f, i)
  assert d.output is not None and d.output.tracks and not d.faulted, "the scene must have published tracks before the corruption"
  holder["c"].armed = True
  for i in range(150, 170):                           # the worker snapshots at most every SNAP_MIN_GAP_NS: the next snapshot hits the corruption
    a, f = ev[i]
    TT.feed(d, scene, a, f, i)
    if holder["c"].hit:
      break
  assert holder["c"].hit == 1
  assert d.faulted and d.counters.core_errors == 1 and d.core is None and d.output is None
  full = d.build(int(round(a * 1e9)) + 1)
  msg = full.podTracks
  assert not full.valid and len(msg.tracks) == 0                    # the message says the daemon is not healthy; nothing of the corrupt output in it
  assert str(msg.left.state) == "unknown" and str(msg.right.state) == "unknown"
  assert d.side_reason("left", int(round(a * 1e9)) + 1) in ("fault", "disconnected")


def test_a_per_frame_output_before_both_sides_have_a_verdict_is_still_valid():
  """the stored verdicts of the per-frame path may miss a side before its first frame: that is no fault."""
  class Out:
    tracks, lanes, edges = [], [], []
    zones = {"left": type("Z", (), {"state": "free", "p_occupied": 0.0})()}
  assert podtrackd.valid_output(Out, partial_zones=True) and not podtrackd.valid_output(Out)
