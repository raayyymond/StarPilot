"""podlinkd time conversion against the simulator's truth: offset and drift, asymmetry, clock step, pod restart, sync.bins."""
import statistics
import time

from openpilot.starpilot.sidepod.tests.test_podlinkd_util import make_bench, podlinkd_bin, fakepod_bin, prefs_doc, conversion_errors, check_drift, host_boot_minus_raw_ppb, host_boot_minus_raw_ns, step_timeline, held_messages, HostRate, TF_CLOCK_MODEL_VIOLATED  # noqa: F401

HOUR_NS = 3600 * 10**9


def _behind_offset_ns():
  """PB's offset: its clock BEHIND the comma's by ~25 min. The comma side (CLOCK_MONOTONIC_RAW) counts from boot and the pod clock is unsigned, so on a
  freshly booted PC the full figure would put PB below zero (it then never locks): at most half of the uptime is taken."""
  return -min(1500 * 10**9 + 987654321, time.clock_gettime_ns(time.CLOCK_MONOTONIC_RAW) // 2)


def _run_two_pods(make_bench, seconds=8.0, **extra):
  b = make_bench()
  b.add_pod("PA", offset_ns=3 * HOUR_NS + 123456789, drift_ppm=50.0, delay_us=200, down_delay_us=200, jitter_us=60, **extra)
  b.add_pod("PB", offset_ns=_behind_offset_ns(), drift_ppm=-50.0, delay_us=350, down_delay_us=350, jitter_us=100, beat_us=137)
  b.set_prefs(prefs_doc({"PA": "left", "PB": "right"}, video="off"))
  b.start()
  b.wait_locked("PA")
  b.wait_locked("PB")
  t0 = b.collector.count("podFrame")
  time.sleep(seconds)
  return b, t0


def test_two_pods_with_hours_of_offset_and_drift_stay_inside_the_published_bound(make_bench):
  b, t0 = _run_two_pods(make_bench)
  # the first seconds after lock carry the widest published bound; the check is on every converted message
  for slot, pod in enumerate(b.pods):
    errs = conversion_errors(b, pod.truth, slot, "podFrame", ("sof", "isp", "tx"), t0)
    assert len(errs) > 150, len(errs)
    bad = [(f, e, bd) for f, e, bd in errs if abs(e) > bd]
    assert not bad, (pod.serial, len(bad), len(errs), bad[:3])
    size = sorted(abs(e) for _, e, _ in errs)
    assert size[len(size) // 2] < 150_000, size[len(size) // 2]     # typically tens of us
    assert size[-1] < 1_000_000, size[-1]                           # a sanity ceiling, not a design figure (the design promises a bound per stamp)
    # where the bound is not wider than usual for this run the tighter limit holds; 0.4 ms was seen with a matching wider bound when the machine
    # held one direction up for 2 s
    med_bd = sorted(bd for _, _, bd in errs)[len(errs) // 2]
    tight = [(f, e, bd) for f, e, bd in errs if bd <= 1.25 * med_bd]
    worst = max(tight, key=lambda x: abs(x[1]))
    assert abs(worst[1]) < 300_000, (pod.serial, worst, med_bd, len(tight), len(errs))
    # the pod clock's drift, from the raw bins (the displayed figure is not accurate over a few seconds: see check_drift)
    inj = 50_000 if slot == 0 else -50_000
    measured, shown = check_drift(b, pod.serial, inj, 8_000)
    print(f"drift {pod.serial}: from the bins {measured:.0f} ppb, displayed {shown:.0f} ppb, injected {inj}")


def test_detections_and_lanes_use_the_same_conversion(make_bench):
  b, t0 = _run_two_pods(make_bench, seconds=5.0)
  for svc in ("podDetections", "podLanes"):
    n = 0
    for slot, pod in enumerate(b.pods):
      errs = conversion_errors(b, pod.truth, slot, svc, ("sof",), 0)
      n += len(errs)
      assert all(abs(e) <= bd for _, e, bd in errs), svc
    assert n > 100, (svc, n)


def test_forward_clock_step_is_detected_and_never_published_converted_wrongly(make_bench):
  b = make_bench()
  pod = b.add_pod("PA", offset_ns=HOUR_NS, delay_us=200, down_delay_us=200, jitter_us=50)
  b.set_prefs(prefs_doc({"PA": "left"}, video="off"))
  b.start()
  b.wait_locked("PA")
  time.sleep(3.0)
  n0 = b.collector.count("podFrame")
  # The pod clock jumps forward by 40 ms. Design 5.3: a forward step is caught by the first message after it (the estimate is
  # discarded, clockModelViolated is set), and while the flag is set the estimate is NOT valid: nothing is converted. The flag
  # clears 60 s after the violation, and only then does the stream convert again (what is trusted is one clean 60 s window).
  t_detect, t_resume, evs = step_timeline(b, pod, 40_000_000, n0)
  assert b.pod_state("PA").sync.stepCount >= 1
  assert t_detect is not None and t_detect < 0.25, t_detect                    # detected at the first message after the step
  assert t_resume is not None and 55.0 <= t_resume - t_detect <= 70.0, (t_detect, t_resume)   # not earlier than ~60 s, not much later
  held = held_messages(evs)                                                    # by position: one drained batch shares one receive time
  assert len(held) > 500 and all(not m.timesConverted and m.syncBoundNs == 2**64 - 1 for m in held)   # nothing converted meanwhile
  assert all(m.timeFlags & TF_CLOCK_MODEL_VIOLATED for m in held)             # and every one says why
  errs = conversion_errors(b, pod.truth, 0, "podFrame", ("sof",), n0)
  assert errs                                                                 # converted before the step and again after the resume
  assert all(abs(e) <= bd for _, e, bd in errs), [x for x in errs if abs(x[1]) > x[2]][:3]
  assert evs[-1][1].timesConverted and not evs[-1][1].timeFlags & TF_CLOCK_MODEL_VIOLATED
  # the displayed drift after a window of about 60 s (the fake pod's default is +30 ppm): the median of the last 10 s, because each figure includes
  # the bin that is still open
  shown = [p.sync.driftPpb for _, e in b.collector.events("podLinkState")[-20:] for p in e.podLinkState.pods if p.serial == "PA"]
  assert abs(statistics.median(shown) - 30_000) < 5_000, shown
  print(f"forward 40 ms step: detected {t_detect * 1000:.0f} ms after the command, converted again after {t_resume:.1f} s")


def test_pod_restart_gives_a_new_session_and_a_clean_conversion(make_bench):
  b = make_bench()
  pod = b.add_pod("PA", offset_ns=2 * HOUR_NS, delay_us=200, down_delay_us=200, jitter_us=50)
  b.set_prefs(prefs_doc({"PA": "left"}, video="off"))
  b.start()
  b.wait_locked("PA")
  sid0 = b.pod_state("PA").sessionId
  pod.cmd("restart")
  b.wait_for(lambda: b.pod_state("PA").sessionId != sid0 and b.pod_state("PA").sync.state == "locked", 20, "new session locked")
  n0 = b.collector.count("podFrame")
  time.sleep(4.0)
  errs = conversion_errors(b, pod.truth, 0, "podFrame", ("sof",), n0)
  assert errs and all(abs(e) <= bd for _, e, bd in errs)


def test_sync_bins_are_raw_reported_once_and_consistent(make_bench):
  b = make_bench()
  pod = b.add_pod("PA", offset_ns=HOUR_NS, drift_ppm=20.0, delay_us=300, down_delay_us=300, jitter_us=80)
  b.set_prefs(prefs_doc({"PA": "left"}, video="off"))
  b.start()
  b.wait_locked("PA")
  time.sleep(8.0)
  seen, acc = {}, 0
  raw_off = 0   # the pod clock is the daemon's link clock (CLOCK_MONOTONIC_RAW) plus the injected offset
  for _, e in b.collector.events("podLinkState"):
    for p in e.podLinkState.pods:
      if p.serial != "PA":
        continue
      for bn in p.sync.bins:
        assert bn.tBinNs not in seen, "a bin must be reported once"
        seen[bn.tBinNs] = bn
        acc += bool(bn.accepted)
        if bn.hasDown:
          assert bn.downCount >= 1 and bn.downT1Ns >= bn.tBinNs
          # d = t2 - t1 >= theta; raw (not detrended): offset one hour dominates
          assert bn.downMinNs > HOUR_NS + raw_off - 10_000_000
        if bn.hasUp:
          assert bn.upCount >= 1 and bn.upMaxNs < HOUR_NS + raw_off + 10_000_000
  assert len(seen) >= 8 and acc >= 6, (len(seen), acc)
  keys = sorted(seen)
  assert all(b2 > a for a, b2 in zip(keys, keys[1:], strict=False))
