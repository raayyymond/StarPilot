"""podtrackd's calibration handling fed with the REAL output of podcalibd (no mock of the message): the daemon of podcalibd is driven message by
message from the library's simulator (a clean drive; a drive with a re-seat of the pod's cable), every 4 Hz `podCalibration` it publishes (built by
its own `fill_message`, the capnp wire type) goes into `PodTrackDaemon.on_pod_calibration`.  The cores' cameras must come out as designed:
a clean drive = two ADDs when the pod is first `calibrated`, then REFINEs (a step above the design's 1.0 deg / 5 cm without a mount event is a RESEAT
and counted as an unannounced jump: the expected sequence is computed by hand from the raw messages and compared with the core calls); a re-seat
(mount event + recalibrating) = RESEAT of both cameras, announced by the mount event, the side reading unknown meanwhile.  The lens comes from the pod's
calibration file, so the simulator's pod is given the serial of the rig's left pod."""
# ruff: noqa: C408
import functools

import numpy as np

from openpilot.cereal import messaging
from openpilot.starpilot.sidepod import podcalibd
from openpilot.starpilot.sidepod.tests import handover_rig as H
from openpilot.starpilot.sidepod.tests import podcal_sim as ps
from openpilot.starpilot.sidepod.tests import podcalibd_util as pu
from openpilot.starpilot.sidepod.tests import test_podtrackd_util as U

SERIAL = "LSER"


def scenario(kind):
  pods = (ps.PodSpec(SERIAL, "left", dev_deg=(1.0, 2.0, 3.0)),)
  if kind.startswith("clean"):
    return ps.Scenario(profile="town", duration_s=300.0 if kind == "clean_long" else 150.0, seed=3, pods=pods)
  return ps.Scenario(profile="town", duration_s=340.0 if kind == "reseat_long" else 200.0, seed=3, pods=pods,
                     inject=ps.Inject(removals=(ps.Removal(100.0, "cable_in", dev_deg=(0.0, 1.0, 2.5)),)))


@functools.lru_cache(maxsize=None)
def published(kind, factory=("design", 0)):
  """-> [(ns, podCalibration message)] at 4 Hz, as podcalibd publishes them for the scenario"""
  log, serials = pu.record(scenario(kind))
  cd = pu.new_daemon(t0=0, factory=factory)
  out = []
  orig = cd.step_pods

  def wrap(n):
    r = orig(n)
    m = messaging.new_message("podCalibration")
    podcalibd.fill_message(m.podCalibration, r)
    m.valid = True
    out.append((n, m))
    return r
  cd.step_pods = wrap
  pu.replay_daemon(log, serials, daemon=cd)
  return out


def run(kind, factory=("design", 0)):
  """feed every message to the tracker daemon (the worker's `_sync_core` after each); -> (daemon, log of core calls, per-message record)"""
  d = H.make_daemon("python", False)
  calls = []
  rec = []
  for n, m in published(kind, factory):
    d.on_pod_calibration(m, n)
    d._ensure_core()
    if d.core is not None:
      if not hasattr(d.core, "_h4_logged"):
        orig = d.core.set_camera
        d.core.set_camera = lambda calib, mode, _o=orig: (calls.append((calib.name, mode)) if calib.name[0] == "l" else None, _o(calib, mode))[1]
        d.core._h4_logged = True
      d._sync_core(d.core, d.snap)
    p = m.podCalibration.pods[0]
    rec.append((n, str(p.status), int(p.mountEvents), len(calls), d.snap.side.get("left"), sorted(k for k in d.applied if k[0] == "l"), d._range_covers("left"), {k: round(sp.trusted or 0.0, 2) for k, sp in d.snap.cams.items() if k[0] == "l"}, {k: round(sp.reach_m, 2) for k, sp in d.snap.cams.items() if k[0] == "l"}))
  return d, calls, rec


def test_the_fields_the_daemon_reads_are_the_ones_podcalibd_fills():
  msgs = published("clean")
  pod = [p for n, m in msgs for p in m.podCalibration.pods if str(p.status) == "calibrated"][-1]
  assert str(pod.side) == "left" and pod.sideConfirmed and len(list(pod.position)) == 3 and all(0.0 < v < 5.0 for v in list(pod.position)[:2])
  assert sorted((c.role, c.physical) for c in pod.cameras) == [(0, 0), (1, 1)]            # role 0 forward / physical cam 0, role 1 rear / cam 1: calsnap's reading
  assert all(len(c.vehicleFromCamera) == 9 and 0.0 < c.trustedRangeM <= 15.0 and c.mountBand in (0, 1) for c in pod.cameras)
  d, calls, rec = run("clean")
  last = [p for p in msgs[-1][1].podCalibration.pods][0]
  assert abs(d.snap.cams["l0"].trusted - float(last.cameras[0].trustedRangeM)) < 1e-4 and d.snap.cams["l0"].trusted > 1.0     # the range in the message is the range in force


def expected(kind):
  """the design's rule (HANDOVER 3.2: rotation <= 1.0 deg and position <= 5 cm without a new mount event = refine, else re-seat) applied by hand to the
  raw messages: -> [(camera, mode, unannounced)] in the order the daemon must call the core, only from `calibrated` messages"""
  seen, out = {}, []
  for _, m in published(kind):
    p = m.podCalibration.pods[0]
    if str(p.status) != "calibrated":
      continue
    pos = np.array(list(p.position))
    for c in sorted(p.cameras, key=lambda c: c.physical):
      name, R = f"l{c.physical}", np.array(list(c.vehicleFromCamera)).reshape(3, 3)
      old = seen.get(name)
      if old is None:
        out.append((name, "add", False))
      elif old[2] != int(p.mountEvents):
        out.append((name, "reseat", False))
      else:
        ang = np.degrees(np.arccos(np.clip((np.trace(old[0].T @ R) - 1) / 2, -1, 1)))
        if ang > 1.0 or np.abs(pos - old[1]).max() > 0.05:
          out.append((name, "reseat", True))
        elif not (np.array_equal(old[0], R) and np.array_equal(old[1], pos)):          # bytes of the mounting differ: the core is told (an arccos of a trace would read float32 noise as 0.03 deg)
          out.append((name, "refine", False))
      seen[name] = (R, pos, int(p.mountEvents))
  return out


def check(kind):
  d, calls, rec = run(kind)
  exp = expected(kind)
  assert calls == [(n, "reseat" if mode == "add" else mode) for n, mode, _ in exp]       # the daemon calls the core as the rule says, camera by camera
  c = d.counters
  assert c.calib_jump_unannounced == sum(1 for e in exp if e[2]) and c.reseat_count == sum(1 for e in exp if e[1] == "reseat")
  assert c.refine_count == sum(1 for e in exp if e[1] == "refine") and c.calib_rejected == 0
  return d, calls, rec, exp


def test_a_clean_drive_gives_two_adds_when_calibrated_then_refinements_as_the_design_says():
  d, calls, rec, exp = check("clean")
  first = next(i for i, r in enumerate(rec) if r[1] == "calibrated")
  assert all(r[5] == [] and r[3] == 0 for r in rec[:first])             # nothing is applied before the pod is calibrated; its side reads uncalibrated
  assert all(r[4] == "uncalibrated" for r in rec[:first])
  assert [e[:2] for e in exp[:2]] == [("l0", "add"), ("l1", "add")] and sum(1 for e in exp if e[1] == "refine") >= 10
  assert d.snap.side["left"] is None and sorted(k for k in d.applied if k[0] == "l") == ["l0", "l1"]
  big = [e for e in exp[2:] if e[1] == "reseat"]
  unannounced = sum(1 for e in exp if e[2])
  print(f"clean drive: {len(rec)} messages, {sum(1 for e in exp if e[1] == 'refine')} refinements, {len(big)} re-seat calls without a mount event, "
        f"{unannounced} unannounced jumps (revision 4.5: the published rotation is slewed at 0.2 deg per message; the R4e library gave one jump here, 2 camera calls: a step over the 1.0 deg refine limit)")
  assert len(big) == 0 and unannounced == 0                               # [4.5 F1] no RESEAT call after the two ADDs, calibJumpUnannounced = 0


def test_a_reseat_of_the_pod_is_a_reseat_of_both_cameras_announced_by_the_mount_event():
  d, calls, rec, exp = check("reseat")
  ev = next(i for i, r in enumerate(rec) if r[2] == 1)
  assert rec[ev][1] == "recalibrating" and rec[ev][4] == "uncalibrated"          # the side is unknown from the first message that says so
  back = next(i for i, r in enumerate(rec) if i > ev and r[1] == "calibrated")
  assert all(r[4] == "uncalibrated" for r in rec[ev:back])                        # and for the whole recalibration
  announced = [e for e in exp if e[1] == "reseat" and not e[2]]
  assert [e[0] for e in announced] == ["l0", "l1"]                                 # both cameras, once, at the first calibrated message after the mount event
  first_call_after = rec[back - 1][3]
  assert calls[first_call_after:first_call_after + 2] == [("l0", "reseat"), ("l1", "reseat")]
  print(f"re-seat: both cameras re-seated at the first calibrated message after the mount event; the side read unknown for {back - ev} messages (4 Hz)")


def test_how_long_the_side_stays_yellow_after_a_cold_start_and_after_a_reseat():
  """measured on podcalibd's real range: the time from the first `calibrated` message (the pod trusted) until the trusted range of both cameras reaches
  the whole zone (`_range_covers`: green may show from then on)"""
  out = {}
  for factory in (("design", 0), ("jig", 1)):                 # no factory record (the design stub lens) / a factory record
   for kind in ("clean_long", "reseat_long"):
    d, calls, rec = run(kind, factory)
    cal = [i for i, r in enumerate(rec) if r[1] == "calibrated"]
    ev = next((i for i, r in enumerate(rec) if r[2] == 1), None)
    starts = {"cold start": cal[0]}
    if ev is not None:
      starts["after re-seat"] = next(i for i in cal if i > ev)
    for what, i in starts.items():
      j = next((k for k in range(i, len(rec)) if rec[k][6]), None)
      out[(factory[0], kind, what)] = (rec[i][0] / 1e9, None if j is None else (rec[j][0] - rec[i][0]) / 1e9, rec[i][7], rec[i][8], rec[-1][7], (rec[-1][0] - rec[i][0]) / 1e9)
  for (fac, kind, what), (t, dur, r0, reach, rend, span) in out.items():
    print(f"{what} ({kind}, factory {fac}): calibrated at {t:.1f} s, trusted range {r0}, zone needs {reach}; "
          + (f"covers after {dur:.0f} s" if dur is not None else f"NOT covered within the {span:.0f} s left of the drive (range then {rend})"))
  cold = out[("design", "clean_long", "cold start")]
  assert cold[1] is None or cold[1] > 0
