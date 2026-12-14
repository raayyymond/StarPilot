"""podtrackd delay compensation (docs/POD_TRACKER_LATENCY_ONE_STATE.md 2.8, package T8, test T-C6).

The daemon gives the core the reference time of every cycle (the newest frame's arrival stamp + T_PROC = 10 ms) and publishes validTimeNs = that
reference time, measTimeNs = the measurement time (the end of the window), a per-track `comp` and a per-side `verdictTimeNs`.  Off (the constructor
default): the message is what it was (validTimeNs = measurement time, measTimeNs 0, no comp).  Health: photonToRxMs per camera with the 100 ms
budget bit, the daemon's own receive-to-output time against T_PROC, the clamp count.  `RefCore` below is a FakeCore that predicts by a fixed speed.
Needs cereal (`./dev pytest`).
"""
# ruff: noqa: C408
import numpy as np
import pytest

from openpilot.starpilot.sidepod import podtrackd
from openpilot.starpilot.sidepod.tests.test_podtrackd_util import MS, T0, FakeCore, feed_stream, new_daemon, zone
from openpilot.starpilot.sidepod.track import TrackerOutput
from openpilot.starpilot.sidepod.track.types import TrackOut

W = 100 * MS
S0 = T0 + 1_000 * MS
SPEED = -14.0          # m/s relative: the track moves back this fast, so comp.x = SPEED * lead


class RefCore(FakeCore):
  """what the real core does with a reference time: the lead clamped to 0..160 ms, the track predicted by SPEED x lead, comp = the difference."""
  clamp_counter = 0

  def __init__(self, *a, **kw):
    super().__init__(*a, **kw)
    self.refs = []
    self.ref = None
    self.stats = {}

  def set_out_ref(self, t_ref):
    self.ref = t_ref

  def step(self, t, meas, ego):
    out = super().step(t, meas, ego)
    ref, self.ref = self.ref, None
    lead = 0.0
    if ref is not None:
      raw = ref - t
      lead = min(max(raw, 0.0), 0.160)
      if lead != raw:
        self.stats["comp_clamped"] = self.stats.get("comp_clamped", 0) + 1
    self.refs.append((t, ref, lead))
    tk = TrackOut(id=3, cls=0, class_probs={0: 1.0}, state="confirmed", p_exist=0.9, x=-3.0 + SPEED * lead, y=3.2, heading=0.0, length=4.5, width=1.8,
                  speed=5.0, cov=np.eye(3), point=np.array([-3.0, 3.2, 0.0, 0.0]), point_cov=np.eye(4), nearest=(-3.0, 3.2), has_rect=True, long=False,
                  rect_withheld=False, in_view=True, occluded=False, seen_by=("l0",), age=10, hits=10, miss=0, n_meas=10, yaw=0.0,
                  comp=(SPEED * lead, 0.0, 0.0) if lead > 0 else None)
    out.tracks = [tk]
    out.health.stats = dict(self.stats)
    out.t_ref = None if ref is None else t + lead
    out.lead_s = lead
    return out


def ref_factory():
  def make(config, calibs, which=None):
    return RefCore(config, calibs), "python"
  return make


def run(d, seconds=3.0, latency_ms=80, **kw):
  arrivals = {}
  on_det = d.on_detections

  def logged(msg, now):
    b = msg.podDetections
    arrivals[int(b.midExposureNs)] = now
    return on_det(msg, now)
  d.on_detections = logged
  t = feed_stream(d, S0, S0 + int(seconds * 1000) * MS, step_ns=MS, latency_ns=latency_ms * MS, **kw)
  return t, arrivals


def test_the_reference_time_is_the_newest_arrival_plus_t_proc():
  d = new_daemon(core_factory=ref_factory(), compensate=True)
  t, arrivals = run(d)
  core = [c for c in FakeCore.instances if isinstance(c, RefCore)][-1]
  assert len(core.refs) > 20
  for t_core, ref, lead in core.refs:
    w = round(t_core * 1e9) // W - 1
    rx = [a for mid, a in arrivals.items() if mid // W == w]
    if not rx:
      continue
    assert round(ref * 1e9) == max(rx) + podtrackd.T_PROC_NS, (t_core, ref, max(rx))
    assert 0.0 < lead <= 0.160
  leads = [lead for _, _, lead in core.refs if lead > 0]
  assert 0.07 <= np.median(leads) <= 0.10          # 80 ms of link + the 5 ms spread of a window + 10 ms


def test_the_message_carries_both_times_the_comp_and_the_verdict_time():
  d = new_daemon(core_factory=ref_factory(), compensate=True)
  t, _ = run(d)
  m = d.build(t)
  p = m.podTracks
  assert int(p.measTimeNs) == d.valid_ns and int(p.measTimeNs) % W == 0
  assert int(p.validTimeNs) == d.valid_ref_ns and 0 < int(p.validTimeNs) - int(p.measTimeNs) <= 160 * MS
  assert len(p.tracks) == 1
  comp = list(p.tracks[0].comp)
  lead = (int(p.validTimeNs) - int(p.measTimeNs)) * 1e-9
  assert comp == pytest.approx([SPEED * lead, 0.0, 0.0], abs=1e-4) and p.tracks[0].x == pytest.approx(-3.0 + comp[0], abs=1e-4)
  assert zone(m, "left")[0] in ("free", "occupied") or zone(m, "left")[1] == "warmup"
  for side in (p.left, p.right):
    assert (int(side.verdictTimeNs) == int(p.validTimeNs)) == (str(side.state) != "unknown")


def test_valid_time_never_goes_back_and_an_empty_cycle_repeats_the_lead():
  d = new_daemon(core_factory=ref_factory(), compensate=True)
  seen = []
  t, _ = run(d, seconds=2.0, on_tick=lambda t: seen.append(d.valid_ref_ns))
  assert seen == sorted(seen)
  n0 = len([c for c in FakeCore.instances if isinstance(c, RefCore)][-1].refs)
  t2 = feed_stream(d, t, t + 600 * MS, step_ns=MS, cameras=(), on_tick=lambda t: seen.append(d.valid_ref_ns))      # silence: empty cycles
  core = [c for c in FakeCore.instances if isinstance(c, RefCore)][-1]
  empty = core.refs[n0:]
  assert empty and all(0.0 < lead <= 0.160 for _, _, lead in empty)
  assert seen == sorted(seen)


def test_off_by_default_the_message_is_what_it_was():
  d = new_daemon()                                       # FakeCore has no set_out_ref
  t, _ = run(d)
  m = d.build(t)
  p = m.podTracks
  assert int(p.measTimeNs) == 0 and int(p.validTimeNs) == d.valid_ns and int(p.validTimeNs) % W == 0
  assert not any(len(tk.comp) for tk in p.tracks)
  d2 = new_daemon(core_factory=ref_factory())            # a core that could compensate, the daemon not asked to
  run(d2)
  core = [c for c in FakeCore.instances if isinstance(c, RefCore)][-1]
  assert core.refs and all(ref is None and lead == 0.0 for _, ref, lead in core.refs)


def test_a_native_library_without_compensation_is_no_fault():
  class Old(FakeCore):
    def set_out_ref(self, t_ref):
      raise RuntimeError("libpodtrack.so has no delay compensation")

  d = new_daemon(core_factory=lambda config, calibs, which=None: (Old(config, calibs), "native"), compensate=True)
  t, _ = run(d)
  assert d.compensate is False and d.counters.core_errors == 0 and not d.faulted
  assert int(d.build(t).podTracks.validTimeNs) == d.valid_ns


@pytest.mark.parametrize("latency_ms,over", [(80, 0), (130, 15)])
def test_photon_to_rx_is_measured_per_camera_with_the_100_ms_bit(latency_ms, over):
  d = new_daemon(core_factory=ref_factory(), compensate=True)
  t, _ = run(d, seconds=3.0, latency_ms=latency_ms)
  h = d.build(t).podTracks.health
  p50, p99 = list(h.photonToRxMsP50), list(h.photonToRxMsP99)
  assert len(p50) == len(p99) == 4
  assert all(latency_ms <= v <= latency_ms + 2 for v in p50) and all(latency_ms <= v <= latency_ms + 2 for v in p99)
  assert int(h.latencyOverMask) == over


@pytest.mark.parametrize("extra_ms,over", [(0, False), (40, True)])
def test_the_daemons_own_time_is_measured_against_t_proc(extra_ms, over):
  now = [0]
  d = new_daemon(core_factory=ref_factory(), compensate=True)
  d.clock = lambda: now[0]

  def work(t):
    now[0] = t + extra_ms * MS
    while d.process_one():
      pass
  t, _ = run(d, seconds=2.0, process=False, on_tick=work)
  h = d.build(t).podTracks.health
  assert bool(h.procOver) is over, (extra_ms, float(h.procRxMsP99))
  assert (float(h.procRxMsP99) <= 10.0) is (not over)


def test_clamped_leads_are_counted_in_health_and_survive_a_core_rebuild():
  d = new_daemon(core_factory=ref_factory(), compensate=True, latency_budget_ms=250)     # a budget that lets a 200 ms link through: leads above 160 ms
  t, _ = run(d, seconds=3.0, latency_ms=200)
  n = int(d.build(t).podTracks.health.compClamped)
  assert n > 15 and n == d.clamped_total
  d._drop_core(clear_input=False)                        # a rebuilt core restarts its own counter (what a fault does)
  t = feed_stream(d, t, t + 1_000 * MS, step_ns=MS, latency_ns=200 * MS)
  assert int(d.build(t).podTracks.health.compClamped) > n


def test_the_cross_pod_residual_statistics_reach_health():
  d = new_daemon(core_factory=ref_factory(), compensate=True)
  t, _ = run(d, seconds=1.0)
  core = [c for c in FakeCore.instances if isinstance(c, RefCore)][-1]
  core.stats.update({"xpod_n_1": 4.0, "xpod_r_1": 1.0, "xpod_n_3": 2.0, "xpod_r_3": -1.0})
  t = feed_stream(d, t, t + 500 * MS, step_ns=MS)
  h = d.build(t).podTracks.health
  assert list(h.crossPodN) == [0, 4, 0, 2, 0] and list(h.crossPodMeanM) == pytest.approx([0.0, 0.25, 0.0, -0.5, 0.0])


def test_main_turns_it_on_unless_the_environment_says_off():
  src = open(podtrackd.__file__).read()
  assert 'PodTrackDaemon(prefs, per_frame=per_frame, compensate=os.environ.get(COMP_ENV, "1") != "0")' in src and podtrackd.COMP_ENV == "PODTRACKD_COMP"
  assert TrackerOutput is not None
