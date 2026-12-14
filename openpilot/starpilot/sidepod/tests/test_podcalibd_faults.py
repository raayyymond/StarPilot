"""podcalibd fail-safe: bad input is refused before the library and counted, an exception puts the pod to `invalid` for the hold and counts, a stalled
input is reported (`unsynced` / `imuDead`), the output is checked, the process never dies, nothing is ever `calibrated` on bad data."""
# ruff: noqa: C408
import dataclasses
import math

import pytest

from openpilot.starpilot.sidepod import podcalibd as pc
from openpilot.starpilot.sidepod.podcal import msg as pm
from openpilot.starpilot.sidepod.tests import podcalibd_util as u

NAN, INF = float("nan"), float("inf")
G = 9.80665


class Boom:
  """an enum value this schema does not know: str() raises, as a capnp enum with an unknown wire number does"""
  def __str__(self):
    raise ValueError("unknown enumerant")


def world(serials=("P0",), seconds=1.0, real=False):
  d = u.new_daemon()
  f = u.Feeder(d, serials, real=real)
  f.run(seconds)
  return d, f


def lib_clean(d):
  """the library never saw garbage: the daemon refused first"""
  return all(not {"garbage", "absurd"} & set(p.cal.stats) for p in d.pods.values())


# ---------------------------------------------------------------------------------------------------------------- non-finite / absurd values per input
BAD_INPUTS = [
  ("podImu accel NaN", "on_imu", lambda t: u.imu_msg(0, [t], [[NAN, 0, G]], [[0, 0, 0]]), "refusedPodImu"),
  ("podImu gyro inf", "on_imu", lambda t: u.imu_msg(0, [t], [[0, 0, G]], [[0, INF, 0]]), "refusedPodImu"),
  ("podImu accel absurd", "on_imu", lambda t: u.imu_msg(0, [t], [[0, 0, 1e6]], [[0, 0, 0]]), "refusedPodImu"),
  ("podImu gyro absurd", "on_imu", lambda t: u.imu_msg(0, [t], [[0, 0, G]], [[0, 0, 90.0]]), "refusedPodImu"),
  ("podImu shape", "on_imu", lambda t: NS_imu_shape(t), "malformed:podImu"),
  ("podImu unsynced", "on_imu", lambda t: u.imu_msg(0, [t], [[0, 0, G]], [[0, 0, 0]], sync="lost"), "refusedUnsynced:podImu"),
  ("podImu not converted", "on_imu", lambda t: u.imu_msg(0, [t], [[0, 0, G]], [[0, 0, 0]], converted=False), "refusedUnsynced:podImu"),
  ("podImu unknown slot", "on_imu", lambda t: u.imu_msg(5, [t], [[0, 0, G]], [[0, 0, 0]]), "noSerial:podImu"),
  ("podImu future stamp", "on_imu", lambda t: u.imu_msg(0, [t + 5_000 * u.MS], [[0, 0, G]], [[0, 0, 0]]), "refusedStamp:podImu"),
  ("podImu ancient stamp", "on_imu", lambda t: u.imu_msg(0, [t - 5_000 * u.MS], [[0, 0, G]], [[0, 0, 0]]), "refusedStamp:podImu"),
  ("accelerometer NaN", "on_accelerometer", lambda t: u.accel_msg(t, [NAN, 0, 0]), "refusedAccel"),
  ("accelerometer absurd", "on_accelerometer", lambda t: u.accel_msg(t, [1e5, 0, 0]), "refusedAccel"),
  ("gyroscope inf", "on_gyroscope", lambda t: u.gyro_msg(t, [0, INF, 0]), "refusedGyro"),
  ("gyroscope absurd", "on_gyroscope", lambda t: u.gyro_msg(t, [40.0, 0, 0]), "refusedGyro"),
  ("carState NaN speed", "on_car_state", lambda t: u.car_msg(t, v=NAN), "refusedCar"),
  ("carState absurd speed", "on_car_state", lambda t: u.car_msg(t, v=1e4), "refusedCar"),
  ("carState inf steering", "on_car_state", lambda t: u.car_msg(t, steer=INF), "refusedCar"),
  ("carState unknown gear", "on_car_state", lambda t: u.car_msg(t, gear=Boom()), "unknownEnum:gearShifter"),
  ("carState future stamp", "on_car_state", lambda t: u.car_msg(t + 10_000 * u.MS), "refusedStamp:carState"),
  ("carState ancient stamp", "on_car_state", lambda t: u.car_msg(t - 30_000 * u.MS), "refusedStamp:carState"),
  ("modelV2 NaN offset", "on_model", lambda t: u.model_msg(t, y_left=NAN), "refusedModel"),
  ("modelV2 probability out of range", "on_model", lambda t: u.model_msg(t, p_left=1.5), "refusedModel"),
  ("modelV2 NaN probability", "on_model", lambda t: u.model_msg(t, p_right=NAN), "refusedModel"),
  ("modelV2 absurd offset", "on_model", lambda t: u.model_msg(t, y_right=-1e6), "refusedModel"),
  ("modelV2 x not increasing", "on_model", lambda t: u.model_msg(t, xs=(0.0, 50.0, 40.0)), "refusedModel"),
  ("modelV2 too short", "on_model", lambda t: u.model_msg(t, xs=(0.0, 10.0)), "refusedModel"),
  ("deviceMotion NaN", "on_device_motion", lambda t: u.motion_msg(t, (NAN, 0, 0)), "refusedRate"),
  ("deviceMotion absurd", "on_device_motion", lambda t: u.motion_msg(t, (99.0, 0, 0)), "refusedRate"),
  ("podLanes NaN point", "on_lanes", lambda t: u.lanes_msg(0, 0, t, [("lane", 0.9, [100.0, NAN], [200.0, 210.0])]), "malformed:podLanes"),
  ("podLanes absurd pixel", "on_lanes", lambda t: u.lanes_msg(0, 0, t, [("lane", 0.9, [1e9, 5.0], [2.0, 2.0])]), "malformed:podLanes"),
  ("podLanes unequal", "on_lanes", lambda t: u.lanes_msg(0, 0, t, [("lane", 0.9, [1.0, 2.0, 3.0], [1.0, 2.0])]), "malformed:podLanes"),
  ("podLanes NaN score", "on_lanes", lambda t: u.lanes_msg(0, 0, t, [("lane", NAN, [1.0, 2.0], [1.0, 2.0])]), "malformed:podLanes"),
  ("podLanes unknown line kind", "on_lanes", lambda t: u.lanes_msg(0, 0, t, [(Boom(), 0.9, [1.0, 2.0], [1.0, 2.0])]), "unknownEnum:lineKind"),
  ("podLanes unknown side", "on_lanes", lambda t: u.lanes_msg(0, 0, t, [], side=Boom()), "unknownEnum:podLanes"),
  ("podLanes bad camera", "on_lanes", lambda t: u.lanes_msg(0, 7, t, []), "noPhysical"),
  ("podLanes unsynced", "on_lanes", lambda t: u.lanes_msg(0, 0, t, [], sync="lost"), "refusedUnsynced:podLanes"),
  ("podLanes no mid-exposure", "on_lanes", lambda t: u.lanes_msg(0, 0, t, [], valid=False), "refusedUnsynced:podLanes"),
  ("podLanes unknown slot", "on_lanes", lambda t: u.lanes_msg(4, 0, t, []), "noSerial:podLanes"),
  ("extrinsics NaN", "on_extrinsics", lambda t: u.extrinsics_msg((NAN, 0, 0)), "badCalibration"),
  ("extrinsics absurd", "on_extrinsics", lambda t: u.extrinsics_msg((9.0, 0, 0)), "badCalibration"),
  ("extrinsics unknown status", "on_extrinsics", lambda t: u.extrinsics_msg((0, 0, 0), status=Boom()), "badCalibration"),
  ("link state bad serial", "on_link_state", lambda t: u.link_msg([dict(serial="bad serial!")]), "refusedLinkPod"),
  ("link state bad slot", "on_link_state", lambda t: u.link_msg([dict(serial="PX", slot=99)]), "refusedLinkPod"),
  ("link state unknown enum", "on_link_state", lambda t: u.link_msg([dict(serial="P0", state=Boom())]), "unknownEnum:link"),
]


def NS_imu_shape(t):
  m = u.imu_msg(0, [t, t + 1], [[0, 0, G]], [[0, 0, 0]])           # two stamps, one sample
  return m


@pytest.mark.parametrize("name,handler,make,counter", BAD_INPUTS, ids=[b[0] for b in BAD_INPUTS])
def test_bad_input_is_refused_before_the_library_and_counted(name, handler, make, counter):
  d, f = world()
  before = d.stats.get(counter, 0)
  faults = d.stats.get("fault:handler", 0)
  d.ingest(getattr(d, handler), make(f.t), f.t)
  assert d.stats.get(counter, 0) == before + 1, (name, d.stats)
  assert d.stats.get("fault:handler", 0) == faults, "a refusal is not a handler fault"
  assert lib_clean(d)
  out = d.step_pods(f.t)
  assert all(p.status != pm.Status.calibrated for p in out.pods) and all(c.trustedRangeM == 0 for p in out.pods for c in p.cameras)


def test_bad_input_changes_nothing_the_library_knows():
  """a refused sample leaves the library exactly where it was (compared on its published state and counters)"""
  d, f = world()
  a = d.step_pods(f.t)
  stats_before = dict(d.pods["P0"].cal.stats)
  for name, handler, make, _ in BAD_INPUTS:
    if handler != "on_link_state":
      d.ingest(getattr(d, handler), make(f.t), f.t)
  assert dict(d.pods["P0"].cal.stats) == stats_before
  assert d.step_pods(f.t + 250 * u.MS).pods[0].status == a.pods[0].status


def test_an_exception_in_a_handler_is_counted_and_pods_read_invalid_for_the_hold():
  d, f = world(("P0", "P1"))
  assert all(p.status != pm.Status.invalid for p in d.step_pods(f.t).pods)
  d.ingest(d.on_car_state, object(), f.t)                                          # no carState attribute: raises inside the handler
  assert d.stats["fault:handler"] == 1
  out = d.step_pods(f.t + 500 * u.MS)
  assert all(p.status == pm.Status.invalid and p.progress < 100 and all(c.trustedRangeM == 0 for c in p.cameras) for p in out.pods)
  later = d.step_pods(f.t + pc.FAULT_HOLD_NS + 500 * u.MS)
  assert all(p.status != pm.Status.invalid for p in later.pods), "the hold ends"


def test_an_exception_in_the_library_faults_that_pod_only_and_rebuilds_it():
  d, f = world(("P0", "P1"))
  old = d.pods["P0"].cal
  def boom(*a, **k): raise RuntimeError("library bug")      # noqa: E704
  old.feed_pod_imu = boom
  f.run(0.2)
  assert d.stats["fault:feed"] >= 1
  out = {p.serial: p for p in d.step_pods(f.t).pods}
  assert out["P0"].status == pm.Status.invalid and out["P1"].status != pm.Status.invalid
  t_end = f.t + pc.FAULT_HOLD_NS + 300 * u.MS
  f.t = t_end
  out = {p.serial: p for p in d.step_pods(t_end).pods}
  assert d.pods["P0"].cal is not old and out["P0"].status != pm.Status.invalid, "rebuilt after the hold"


def test_an_exception_in_step_is_a_fault_not_a_crash():
  d, f = world()
  d.pods["P0"].cal.step = lambda t: (_ for _ in ()).throw(ZeroDivisionError("x"))
  out = d.step_pods(f.t)
  assert d.stats["fault:step"] == 1 and out.pods[0].status == pm.Status.invalid and not out.pods[0].sideConfirmed


@pytest.mark.parametrize("name,edit", [
  ("attitude", lambda p: dataclasses.replace(p, rpy=(NAN, 0.0, 0.0))),
  ("sigma", lambda p: dataclasses.replace(p, rpyStd=(0.0, 0.0, 0.0))),
  ("rotation", lambda p: dataclasses.replace(p, cameras=[dataclasses.replace(c, vehicleFromCamera=(0.0,) * 9) for c in p.cameras])),
  ("cameraValue", lambda p: dataclasses.replace(p, cameras=[dataclasses.replace(c, trustedRangeM=99.0) for c in p.cameras])),
  ("progressStatus", lambda p: dataclasses.replace(p, status=pm.Status.calibrated, progress=40)),
])
def test_a_bad_output_is_never_published(name, edit):
  d, f = world()
  real = d.pods["P0"].cal.step
  d.pods["P0"].cal.step = lambda t: edit(real(t))
  out = d.step_pods(f.t)
  assert out.pods[0].status == pm.Status.invalid and all(c.trustedRangeM == 0 for c in out.pods[0].cameras)
  assert d.stats[f"badOutput:{name}"] == 1
  assert pc.validate_pod(out.pods[0]) == ""


def test_a_calibrated_claim_with_bad_data_is_refused():
  """never `calibrated` on a pod whose own numbers are not a calibration: calibrated with sigma 0 / NaN attitude / range 99 is replaced"""
  d, f = world()
  real = d.pods["P0"].cal.step
  def lie(t):
    p = real(t)
    return dataclasses.replace(p, status=pm.Status.calibrated, progress=100, sideConfirmed=True, rpyStd=(0.0, 0.0, 0.0))
  d.pods["P0"].cal.step = lie
  assert d.step_pods(f.t).pods[0].status == pm.Status.invalid


# ---------------------------------------------------------------------------------------------------------------- order, duplicates, clock
def test_duplicated_and_out_of_order_messages_are_refused():
  d, f = world()
  t = f.t
  d.ingest(d.on_imu, u.imu_msg(0, [t], [[0, 0, G]], [[0, 0, 0]]), t)
  d.ingest(d.on_imu, u.imu_msg(0, [t], [[0, 0, G]], [[0, 0, 0]]), t)             # duplicate
  d.ingest(d.on_imu, u.imu_msg(0, [t - 20 * u.MS], [[0, 0, G]], [[0, 0, 0]]), t)  # older
  assert d.stats["outOfOrder:podImu"] == 2
  d.ingest(d.on_car_state, u.car_msg(t), t)
  d.ingest(d.on_car_state, u.car_msg(t), t)
  d.ingest(d.on_car_state, u.car_msg(t - 10 * u.MS), t)
  assert d.stats["outOfOrder:carState"] == 2
  d.ingest(d.on_accelerometer, u.accel_msg(t, [0, 0, G]), t)
  d.ingest(d.on_gyroscope, u.gyro_msg(t, [0, 0, 0]), t)
  d.ingest(d.on_accelerometer, u.accel_msg(t, [0, 0, G]), t)
  d.ingest(d.on_gyroscope, u.gyro_msg(t, [0, 0, 0]), t)
  assert d.stats["outOfOrder:commaImu"] >= 1 and lib_clean(d)


def test_a_batch_is_fed_in_order_and_a_bad_sample_inside_it_costs_only_itself():
  d, f = world()
  t = f.t
  seen = []
  cal = d.pods["P0"].cal
  real = cal.feed_pod_imu
  cal.feed_pod_imu = lambda tt, a, g: (seen.append(tt), real(tt, a, g))[1]
  d.ingest(d.on_imu, u.imu_msg(0, [t, t + 10 * u.MS, t + 20 * u.MS], [[0, 0, G], [NAN, 0, 0], [0, 0, G]], [[0, 0, 0]] * 3), t + 20 * u.MS)
  assert seen == [t / 1e9, (t + 20 * u.MS) / 1e9] and d.stats["refusedPodImu"] == 1


def test_mono_stamped_inputs_are_moved_to_the_boot_clock_once():
  d, f = world()
  d.mono_offset_ns = 7_000 * u.MS
  t = f.t
  d.ingest(d.on_car_state, u.car_msg(t - d.mono_offset_ns + 10 * u.MS), t + 10 * u.MS)
  assert d.car_t == (t + 10 * u.MS) / 1e9 and "refusedStamp:carState" not in d.stats


def test_a_step_clock_that_goes_backwards_is_survived():
  d, f = world()
  d.step_pods(f.t)
  out = d.step_pods(f.t - 3_000 * u.MS)
  assert out.pods[0].status != pm.Status.calibrated and d.pods["P0"].cal.stats.get("timeBackwards", 0) == 1
  d.step_pods(f.t - 40_000 * u.MS)                                                  # more than 5 s back: re-anchored, no crash


# ---------------------------------------------------------------------------------------------------------------- stalled inputs
def test_a_stalled_comma_imu_reads_unsynced_and_range_zero_then_recovers():
  d, f = world()
  assert pm.Reason.unsynced not in d.step_pods(f.t).pods[0].reasons
  f.run(1.0, comma_imu=False, step=False)
  out = d.step_pods(f.t).pods[0]
  assert pm.Reason.unsynced in out.reasons and all(c.trustedRangeM == 0 for c in out.cameras) and d.stats["stalledStep"] >= 1
  f.run(0.3)
  assert pm.Reason.unsynced not in d.step_pods(f.t).pods[0].reasons


def test_a_stalled_car_state_reads_unsynced():
  d, f = world()
  f.run(1.0, car=False, step=False)
  assert pm.Reason.unsynced in d.step_pods(f.t).pods[0].reasons
  f.run(0.3, car=True)
  assert pm.Reason.unsynced not in d.step_pods(f.t).pods[0].reasons


def test_a_stalled_pod_imu_reads_imudead_and_is_never_extrapolated():
  d, f = world()
  f.run(2.5, pod_imu=False, step=False)
  out = d.step_pods(f.t).pods[0]
  assert pm.Reason.imuDead in out.reasons and all(c.trustedRangeM == 0 for c in out.cameras) and out.status != pm.Status.calibrated


def test_never_seen_inputs_are_a_stall_after_the_grace():
  d = u.new_daemon()
  f = u.Feeder(d, ("P0",), car=False)
  f.run(1.0, comma_imu=False, pod_imu=False, step=False)
  assert pm.Reason.unsynced in d.step_pods(f.t).pods[0].reasons


def test_link_sync_lost_reads_unsynced():
  d, f = world()
  d.ingest(d.on_link_state, u.link_msg([dict(serial="P0", sync="lost")]), f.t)
  assert pm.Reason.unsynced in d.step_pods(f.t).pods[0].reasons
  d.ingest(d.on_link_state, u.link_msg([dict(serial="P0", sync="locked", bound=50_000_000)]), f.t)
  assert pm.Reason.unsynced in d.step_pods(f.t).pods[0].reasons                 # bound too large
  d.ingest(d.on_link_state, u.link_msg([dict(serial="P0")]), f.t)
  assert pm.Reason.unsynced not in d.step_pods(f.t).pods[0].reasons


def test_a_long_run_of_garbage_among_good_data_never_calibrates_and_never_kills_the_process():
  d, f = world()
  for _ in range(40):
    for name, handler, make, _c in BAD_INPUTS:
      d.ingest(getattr(d, handler), make(f.t), f.t)
    f.run(0.5)
  out = d.step_pods(f.t).pods[0]
  assert out.status != pm.Status.calibrated and math.isfinite(out.rpy[0]) and d.stats.get("fault:handler", 0) == 0
  assert d.build(f.t).valid


# ---------------------------------------------------------------------------------------------------------------- real capnp on the same paths
def test_the_real_wire_messages_reach_the_library():
  d = u.new_daemon()
  f = u.Feeder(d, ("P0",), real=True)
  f.run(2.0)
  cal = d.pods["P0"].cal
  assert cal.last_pod_imu_t is not None and cal.clock is not None and cal.comma_ready and cal.stats.get("garbage", 0) == 0
  d.ingest(d.on_model, u.model_msg(f.t, 1.8, 0.9, -1.8, 0.9, 0.01, real=True), f.t)
  d.ingest(d.on_device_motion, u.motion_msg(f.t, (0.0, 0.0, 0.01), real=True), f.t)
  d.ingest(d.on_lanes, u.lanes_msg(0, 1, f.t, [("lane", 0.5, [100.0, 200.0], [300.0, 310.0])], side="left", real=True), f.t)
  assert d.stats.get("fault:handler", 0) == 0 and cal.comma_lane is not None and abs(cal.comma_lane[5] - 0.01) < 1e-6 and cal.comma_lane[1] == pytest.approx(1.8, abs=1e-5)
  d.ingest(d.on_car_params, u.car_params_msg("HONDA ACCORD", 2.83, real=True), f.t)
  assert d.fingerprint == "HONDA ACCORD" and d.stats["carChanged"] == 1
