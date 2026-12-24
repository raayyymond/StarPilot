"""Whole runs through the pipes, C++ against the frozen Python reference (port-plan section 9, item 1): every named scene, each also mirrored to the
other pod, long mixed traffic with one and two pods, time gaps and clock restarts.  Zone answers, causes, ids and track numbers must be equal and
every number within 1e-6 (world_compare mode "exact").  PW_PARITY_SECONDS: length of the long drives (default 120 s each).  Owner: package 8."""
import os

import numpy as np
import pytest

from openpilot.starpilot.sidepod.tests import world_compare as WC, world_scenes as S
from openpilot.starpilot.sidepod.track.native.world import NativeWorldPipe
from openpilot.starpilot.sidepod.track.world import wiring

SECONDS = float(os.environ.get("PW_PARITY_SECONDS", "120"))


def check(make, what):
  """make() -> a new copy of the stream (lazy streams are read once)."""
  rep = WC.compare_stream(make, wiring.WorldPipe(), NativeWorldPipe(), mode="exact")
  print(f"PARITY {what}: {rep.steps} steps, {rep.answered} answered, {rep.bad_steps} differ, worst {rep.worst:.3g} m, "
        f"states {sorted(rep.states)}")
  assert rep.ok, str(rep)
  assert rep.answered > 0 and rep.worst <= WC.POS_TOL
  return rep


def faulted(stream, seed):
  """time gaps (cycles that never arrive), late and wild picture stamps, the clock stepping forward and back."""
  head, cycles = stream
  rng = np.random.default_rng([seed, 9])
  faults = [(k, str(rng.choice(["late", "late", "wild", "jump"])), float(rng.choice([0.05, 0.3, 1.0, 5.0, 100.0]))) for k in range(40, 3000, 97)]
  faults = [(k, kind, -v if kind == "jump" and k % 2 else v) for k, kind, v in faults]

  def gaps(cs):
    skip = 0
    for k, c in enumerate(cs):
      if k % 211 == 100:
        skip = int(rng.integers(1, 60))       # up to 6 s without input
      if skip:
        skip -= 1
        continue
      yield c

  return head, gaps(S.clock_faults(cycles, faults))


@pytest.mark.parametrize("name", list(S.SCENES))
def test_scene(name):
  check(lambda: S.scene(name), name)


@pytest.mark.parametrize("name", [n for n in S.SCENES if n != "both_pods"])
def test_scene_mirrored(name):
  check(lambda: S.mirror(S.scene(name)), f"{name} mirrored")


@pytest.mark.parametrize("sides,seed", [(("left",), 11), (("left",), 12), (("right",), 13), (("left", "right"), 14)],
                         ids=["left", "left2", "right", "both"])
def test_long_traffic(sides, seed):
  if sides == ("right",):
    make = lambda: S.mirror(S.traffic(seed, SECONDS))
  else:
    make = lambda: S.traffic(seed, SECONDS, sides=sides)
  rep = check(make, f"traffic {'+'.join(sides)} seed {seed}")
  assert rep.states >= {"free", "occupied"}


@pytest.mark.parametrize("sides,seed", [(("left",), 21), (("left", "right"), 22)], ids=["left", "both"])
def test_long_traffic_with_time_faults(sides, seed):
  check(lambda: faulted(S.traffic(seed, SECONDS, sides=sides), seed), f"traffic with time faults {'+'.join(sides)} seed {seed}")
