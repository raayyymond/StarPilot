"""A made-up drive with stored answers (nothing from any recording): a car that comes up, stays beside us, is seen only by boxes on our own body,
is lost by the detector and drops back, and a standing car we pass.  The C++ port must give the same zone answers and positions within 5 cm
(track numbers may differ).  After a deliberate change of a rule: run this file as a script to rewrite the answers and say so in the commit."""
import json
import math
from pathlib import Path

import pytest

from openpilot.starpilot.sidepod.ownmask import PARTIAL
from openpilot.starpilot.sidepod.tests.world_util import EGO_V, World, standing
from openpilot.starpilot.sidepod.track.world.rules import ZoneRules

ANSWERS = Path(__file__).with_name("world_synthetic_answers.json")


def mate(t):
  """another car: 14 m behind, closes, stays beside us from 6 s to 12 s, drops back."""
  x = -14.0 + 2.5 * min(t, 6.0) - 2.0 * max(t - 12.0, 0.0)
  return (EGO_V * t + x, 3.2, 0.0)


# (seconds, cars seen, options of the pictures)
PHASES = [
  (8.0, {"a": mate, "p": standing(95.0, 3.6)}, {"rays": True}),
  (1.0, {"a": mate, "p": standing(95.0, 3.6)}, {"a": {"own": PARTIAL}}),
  (1.0, {"p": standing(95.0, 3.6)}, {}),
  (2.0, {"a": mate, "p": standing(95.0, 3.6)}, {"a": {"factor": 0.85}}),
  (6.0, {"a": mate, "p": standing(95.0, 3.6)}, {"rays": True}),
]


def play(rules=None):
  """rules: None = the reference's default set.  -> per 0.1 s: [state, cause, [[x, y] of every published track]]."""
  w, out = World(rules=rules), []
  for seconds, cars, opts in PHASES:
    end = w.t + seconds
    while w.t < end - 1e-9:
      w.run(0.1, cars, **opts)
      views = w.trk.publish(w.t, w.pose(w.t))
      a = w.trk.published.get("left")
      assert a is None or set(a.ids) <= {v.id for v in views}
      out.append(["unknown", "warmup", []] if a is None else [a.state, a.cause, [[round(float(v.x), 3), round(float(v.y), 3)] for v in views]])
  return out


@pytest.mark.parametrize("name, rules", [("default", ZoneRules()), ("as_ported", ZoneRules.as_ported())], ids=["default", "as_ported"])
def test_made_up_drive_gives_the_stored_answers(name, rules):
  """`default`: what the C++ must give once it has the safety rules.  `as_ported`: what it must give today (never rewritten with the rules)."""
  want = json.loads(ANSWERS.read_text())[name]
  got = play(rules)
  assert [g[:2] for g in got] == [w[:2] for w in want]
  for i, (g, w) in enumerate(zip(got, want, strict=True)):
    assert len(g[2]) == len(w[2]), i
    for x, y in w[2]:
      assert any(math.hypot(x - a, y - b) <= 0.05 for a, b in g[2]), (i, x, y)
  assert {w[0] for w in want} >= {"occupied", "free"}


if __name__ == "__main__":
  ANSWERS.write_text(json.dumps({"default": play(), "as_ported": play(ZoneRules.as_ported())}, separators=(",", ":")) + "\n")
