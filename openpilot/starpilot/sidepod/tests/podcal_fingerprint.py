"""Fingerprints of what a pod with nothing special about it produces: the simulator's inputs, and what the daemon publishes and stores for
them.  `test_podcal_unchanged.py` holds the values taken before the calibrator learned to read a pod record; they must not move.

Numbers are rounded to 6 decimals before hashing, so a last-bit difference of another maths library is not a failure.

The outline fields of a published camera came after the values were taken: they are left out of the digest, and must be at their defaults
(there is no learned outline yet).

So did `laneMount` of a pod.  It has no default to stay at: it is judged whenever the pod is calibrated.  It is left out of the digest after
a check of what these pods must read: `inRange` when calibrated (they are mounted close to the design), else its default `notJudged`.
"""
import dataclasses
import enum
import hashlib
import json
import math

import numpy as np

from openpilot.starpilot.sidepod.tests import podcal_sim as ps
from openpilot.starpilot.sidepod.tests import podcalibd_util as u


OUTLINE = {"outlineState": "off", "outlineProgress": 0, "outlineId": 0}


def _plain(x):
  if isinstance(x, enum.Enum):
    return x.name
  if dataclasses.is_dataclass(x):
    d = {f.name: _plain(getattr(x, f.name)) for f in dataclasses.fields(x)}
    for name, value in OUTLINE.items():
      assert d.pop(name, value) == value
    if "laneMount" in d:
      assert d.pop("laneMount") == ("inRange" if d["status"] == "calibrated" else "notJudged")
    for name in ("cameraAnglesMeasured", "cameraAnglesRefused"):
      if name in d:
        assert d.pop(name) is False                      # no measured camera angles anywhere in these drives
    return d
  if isinstance(x, dict):
    return {str(k): _plain(v) for k, v in x.items()}
  if isinstance(x, (list, tuple, np.ndarray)):
    return [_plain(v) for v in x]
  if isinstance(x, (bool, str, int, np.integer)) or x is None:
    return int(x) if isinstance(x, np.integer) else x
  v = float(x)
  return "nan" if math.isnan(v) else round(v, 6) + 0.0


def digest(x):
  return hashlib.sha256(json.dumps(_plain(x), sort_keys=True).encode()).hexdigest()[:16]


def inputs(side):
  """the simulator's sensor streams and lane frames of one short drive"""
  scn = ps.Scenario(profile="town", duration_s=60.0, seed=7, pods=(ps.PodSpec("P0", side, dev_deg=(1.0, 2.0, 3.0)),))
  world = ps.World(scn)
  spec = scn.pods[0]
  state = dict(rng=np.random.default_rng(1), bias={r: [np.zeros(2) for _ in range(scn.inject.n_lines)] for r in (0, 1)}, slope={0: 0.002, 1: -0.002})
  lanes = [[ln.pts for ln in ps.lane_frame(world, spec, phys, k, state)] for k in range(0, world.n, 260) for phys in (0, 1)]
  return digest([world.comma_stream(), world.device_motion_stream(), world.pod_stream(spec), lanes])


DRIVE = dict(left=dict(seed=1, side="left"), right=dict(seed=1, side="right"))
DRIVE_S = 130.0


def daemon_run(side):
  """-> (digest of every published pod, digest of the stored records, the statuses seen) of one drive through the daemon"""
  r = DRIVE[side]
  scn = ps.Scenario(profile="straight", duration_s=DRIVE_S, seed=r["seed"], pods=(ps.PodSpec("P0", r["side"], dev_deg=(1.0, 2.0, 3.0)),))
  log, serials = u.record(scn)
  steps, d = u.replay_daemon(log, serials)
  d.shutdown(u.ns_of(steps[-1][0]))
  docs = [json.loads(v) for _, v in d.params.puts]
  for doc in docs:
    doc.pop("crc")                                  # it covers the unrounded numbers
  return digest(steps), digest(docs), sorted({o["P0"].status.name for _, o in steps})
