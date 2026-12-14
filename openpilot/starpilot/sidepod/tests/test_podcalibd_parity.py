"""podcalibd against the library: the daemon fed MESSAGE BY MESSAGE from the library's own simulator scenarios publishes the same calibration,
status sequence, trustedRangeM and events as the library driven directly (design 8.1).  Discrete fields exactly, floats within 1e-9.
This proves the daemon adds no behaviour: it only turns messages into feeds, steps at the same instants and sets the peers and the applied side.

How: the simulator's `drive` runs against recording calibrators (podcalibd_util.RecCal) and yields the list of every external input.  That list is
(a) fed straight to fresh calibrators with the times quantised to ns exactly as the daemon quantises them, and (b) turned into messages (float64
doubles: the wire's float32 would change the inputs) and handed to the daemon.  The two series of 4 Hz outputs are compared."""
import dataclasses
import enum
import functools
import math

import numpy as np
import pytest

from openpilot.starpilot.sidepod.podcal import msg as pm
from openpilot.starpilot.sidepod.tests import podcal_sim as ps
from openpilot.starpilot.sidepod.tests import podcalibd_util as u


def same(a, b, path="pod"):
  """-> "" when equal, else where they differ"""
  if isinstance(a, enum.Enum) or isinstance(b, enum.Enum):
    return "" if a == b else f"{path}: {a} != {b}"
  if dataclasses.is_dataclass(a):
    for f in dataclasses.fields(a):
      r = same(getattr(a, f.name), getattr(b, f.name), f"{path}.{f.name}")
      if r:
        return r
    return ""
  if isinstance(a, (list, tuple)):
    if len(a) != len(b):
      return f"{path}: length {len(a)} != {len(b)}"
    for i, (x, y) in enumerate(zip(a, b, strict=True)):
      r = same(x, y, f"{path}[{i}]")
      if r:
        return r
    return ""
  if isinstance(a, float) or isinstance(b, float):
    if isinstance(a, float) and isinstance(b, float) and math.isnan(a) and math.isnan(b):
      return ""
    return "" if math.isclose(a, b, rel_tol=1e-9, abs_tol=1e-9) else f"{path}: {a} != {b}"
  return "" if a == b else f"{path}: {a!r} != {b!r}"


def compare(direct, daemon):
  assert len(direct) == len(daemon) and len(direct) > 0
  for (ta, oa), (tb, ob) in zip(direct, daemon, strict=True):
    assert ta == tb
    assert oa.keys() == ob.keys()
    for s in oa:
      r = same(oa[s], ob[s], f"t={ta} {s}")
      assert not r, r


@functools.lru_cache(maxsize=None)
def run(name):
  scn, extra = SCENARIOS[name]()
  log, serials = u.record(scn)
  if extra:
    log = extra(log, serials)
  direct = u.replay_direct(log, serials)
  daemon, d = u.replay_daemon(log, serials)
  return direct, daemon, d, log


def town(**kw):
  return ps.Scenario(profile=kw.pop("profile", "town"), duration_s=kw.pop("duration_s", 150.0), seed=kw.pop("seed", 3),
                     pods=kw.pop("pods", (ps.PodSpec("P0", "left", dev_deg=(1.0, 2.0, 3.0)),)), **kw)


def with_redo(at_s, target, gen="g7"):
  """inserts a redo of `target` (a serial or 'all') before the first step at or after `at_s`"""
  def add(log, serials):
    i = next(i for i, e in enumerate(log) if e[0] == "step" and e[1] >= at_s)
    return log[:i] + [("redo", e_t(log, i), target, gen, e_t(log, i))] + log[i:]
  return add


def e_t(log, i):
  return log[i][1]


SCENARIOS = {
  "clean_drive": lambda: (town(), None),
  "knock": lambda: (ps.Scenario(profile="straight", duration_s=200.0, seed=1, inject=ps.Inject(knocks=((KNOCK_T, (0.0, 0.7, 0.0)),)),
                                pods=(ps.PodSpec("P0", "right", dev_deg=(2.0, -3.0, -4.0)),)), None),
  "reseat": lambda: (town(duration_s=200.0, inject=ps.Inject(removals=(ps.Removal(100.0, "cable_in", dev_deg=(0.0, 1.0, 2.5)),))), None),
  "side_swap": lambda: (town(duration_s=200.0, inject=ps.Inject(remounts=((110.0, 180.0),))), None),
  "unplug_replug": lambda: (town(duration_s=200.0, inject=ps.Inject(removals=(ps.Removal(100.0, "unplug", dur_s=15.0, dev_deg=(0.0, 1.0, 3.0)),))), None),
  "stop_and_go": lambda: (town(profile="stopgo", duration_s=180.0), None),
  "redo_one_of_two": lambda: (town(duration_s=150.0, pods=(ps.PodSpec("P0", "left", dev_deg=(1.0, 2.0, 3.0)), ps.PodSpec("P1", "right", dev_deg=(-1.0, -2.0, -3.0)))),
                              with_redo(80.0, "P1")),
  "redo_all_while_driving": lambda: (town(duration_s=150.0, pods=(ps.PodSpec("P0", "left", dev_deg=(1.0, 2.0, 3.0)), ps.PodSpec("P1", "right"))), with_redo(90.0, "all")),
}
KNOCK_T = ps.steady_moments(ps.Scenario(profile="straight", duration_s=200, seed=1), start=100.0)[0]


@pytest.mark.parametrize("name", list(SCENARIOS))
def test_daemon_equals_the_library_driven_directly(name):
  direct, daemon, d, log = run(name)
  compare(direct, daemon)
  # the scenario really exercised something: more than one status over the run is not required, a published pod with a side is
  pods = [o for _, out in daemon for o in out.values()]
  assert any(p.side != "unknown" for p in pods), name


def test_the_scenarios_cover_what_they_claim():
  """the parity would be empty if a scenario never reached calibrated / an event: the facts the comparison stands on"""
  seen = {}
  for name in SCENARIOS:
    direct, _, d, _ = run(name)
    pods = [o for _, out in direct for o in out.values()]
    seen[name] = dict(calibrated=any(p.status == pm.Status.calibrated for p in pods), range=max(c.trustedRangeM for p in pods for c in p.cameras),
                      events=max(p.mountEvents for p in pods), recal=any(p.status == pm.Status.recalibrating for p in pods),
                      reasons={r.name for p in pods for r in p.reasons})
  assert seen["clean_drive"]["calibrated"] and seen["clean_drive"]["range"] > 0
  assert seen["stop_and_go"]["calibrated"]
  assert seen["unplug_replug"]["recal"] or seen["unplug_replug"]["events"] > 0
  assert "redoRequested" in seen["redo_one_of_two"]["reasons"] and "redoRequested" in seen["redo_all_while_driving"]["reasons"]
  assert np.isfinite(seen["knock"]["range"])
