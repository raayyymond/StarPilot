"""What the height estimator's shadow mode costs inside podcalibd under a simulated town drive (HF2).

    python3 height_shadow_cost.py [--hours 3] [--pod kerb|traffic] [--segment 1800] [--out FILE]

A real PodCalibDaemon with a real HeightShadow (worker thread on) is driven with the simulator's drive as daemon messages: carState at 100 Hz (with the yaw
rate), podDetections for two cameras at 10 Hz (the simulator's rate; the daemon sees 4 cameras at 20 Hz = 80 messages/s: the per-message figures scale),
the pod's calibrated state offered at 4 Hz.  Reported: the daemon handlers' own time per message (this is the real-time path: an enqueue, plus the
detection filtering), the worker thread's CPU (from /proc), the process high-water memory and the shadow's own state, drops, stored stretches per hour.
The feed waits when the queue is half full so that no input is dropped for the harness's sake (a real daemon feeds in real time; the harness runs faster)."""
import argparse
import bisect
import json
import os
import resource
from array import array
import sys
import time

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.abspath(os.path.join(HERE, *[".."] * 5)))
sys.path.insert(0, HERE)
from openpilot.starpilot.sidepod.podcal import height as H  # noqa: E402
from openpilot.starpilot.sidepod.podcal import shadow as SH  # noqa: E402
from openpilot.starpilot.sidepod.tests import podcal_height_sim as S  # noqa: E402
from openpilot.starpilot.sidepod.tests import podcal_shadow_util as U  # noqa: E402
from openpilot.starpilot.sidepod.tests import podcalibd_util as DU  # noqa: E402

PODS = {"kerb": dict(target=32.8 / 60.0, obj_range=(1.5, 5.6)), "traffic": dict(target=18.6 / 60.0, obj_range=(3.0, 6.3))}


def worker_cpu_s(shadow):
  tid = shadow.thread.native_id
  with open("/proc/self/task/%d/stat" % tid) as f:
    fields = f.read().rsplit(")", 1)[1].split()
  return (int(fields[11]) + int(fields[12])) / os.sysconf("SC_CLK_TCK")      # utime + stime


def state_bytes(shadow):
  n = 0
  for p in shadow.pods.values():
    n += sum(c[2].t.nbytes + c[2].ray.nbytes + 5 * c[2].t.nbytes for c in p.cur)
    n += 200 * len(p.stored)
  return n


def main():
  ap = argparse.ArgumentParser()
  ap.add_argument("--hours", type=float, default=3.0)
  ap.add_argument("--pod", default="kerb", choices=sorted(PODS))
  ap.add_argument("--segment", type=float, default=1800.0)
  ap.add_argument("--out")
  ap.add_argument("--shadow", default="on", choices=("on", "off"), help="off = the same daemon and the same inputs without a shadow (the baseline of the comparison)")
  a = ap.parse_args()
  import height_hour as HH
  dens = HH.density_for(a.pod)
  cfg = S.make_cfg(speed_std=0.003)
  emitted = []
  on = a.shadow == "on"
  sh = SH.HeightShadow(emit=emitted.append) if on else SH.HeightShadow(emit=emitted.append, enabled=False)      # off: a daemon without a shadow; `sh` only stands in for the harness
  d = DU.new_daemon(shadow=sh if on else None)
  # the worker's items (one `_handle` each = the longest stretch the worker can hold the interpreter lock without yielding): CPU time of the worker thread
  # (thread_time: what the item itself costs, not the time it waited to be scheduled on a busy machine), wall time as well; aggregated on the fly (no list: the
  # harness's own memory must not show up in the daemon's peak memory)
  edges = [0.01 * 10 ** (i / 10.0) for i in range(61)]                                 # ms, 0.01 ms .. 10 s
  hist, kinds_cpu, kinds_wall, ncount, nsum_cpu = [0] * 62, {}, {}, [0], [0.0]
  if on:
    orig = sh._handle

    def timed(item, orig=orig):
      t0, c0 = time.perf_counter(), time.thread_time()
      orig(item)
      w, c = (time.perf_counter() - t0) * 1e3, (time.thread_time() - c0) * 1e3
      hist[bisect.bisect(edges, c)] += 1
      ncount[0] += 1
      nsum_cpu[0] += c
      k = item[0]
      kinds_cpu[k] = max(kinds_cpu.get(k, 0.0), c)
      kinds_wall[k] = max(kinds_wall.get(k, 0.0), w)
    sh._handle = timed
  d.ingest(d.on_link_state, DU.link_msg([dict(serial="P0", slot=0, connected=True, up=0, applied=1)]), DU.T0)
  if on:
    sh.start()
  cpu0 = time.process_time()
  rss0 = resource.getrusage(resource.RUSAGE_SELF).ru_maxrss
  t_det, t_car = array('d'), array('d')
  nseg = int(round(a.hours * 3600.0 / a.segment))
  rng = np.random.default_rng(4130)
  st = S.Struct.draw(rng)
  max_q, max_state, n_det, n_car = 0, 0, 0, 0
  pc = time.perf_counter
  wall0 = pc()
  for k in range(nseg):
    rec = S.make_scene(rng, cfg, S.Truth(), seconds=a.segment, n_obj=int(dens * a.segment), struct=st, car_kind="town_var", obj_range=PODS[a.pod]["obj_range"])[0]
    rec.t[:] = rec.t + k * a.segment
    frames, (et, ev, ew) = U.frames_from_rec(rec, cfg)
    ei, last_cal = 0, -1.0
    base = DU.T0 + int(k * a.segment * 1e9)
    for t, cam, uv in frames:
      now = DU.T0 + int(t * 1e9)
      if t - last_cal >= 0.25:
        if on:
          sh.offer_cal("P0", *U.pod_args(cfg))
        last_cal = t
      while ei < len(et) and et[ei] <= t + 0.1:
        te = DU.T0 + int(et[ei] * 1e9)
        for j in range(5):                                                       # the 100 Hz carState: 5 messages per 20 Hz ego sample
          tj = te + j * 10_000_000
          m = U.car_msg_yaw(tj, float(ev[ei]), float(ew[ei]))
          t0 = pc()
          d.on_car_state(m, tj)
          t_car.append(pc() - t0)
          n_car += 1
        ei += 1
      m = U.det_msg(0, cam, now, uv)
      t0 = pc()
      d.on_detections(m, now)
      t_det.append(pc() - t0)
      n_det += 1
      if on and len(sh.q) > SH.QUEUE_CAP // 2:
        while len(sh.q) > SH.QUEUE_CAP // 4:
          time.sleep(0.0005)
      max_q = max(max_q, len(sh.q))
      if n_det % 20000 == 0:
        max_state = max(max_state, state_bytes(sh))
    del rec, frames
  while sh.q:
    time.sleep(0.01)
  wall = pc() - wall0
  cpu_w = worker_cpu_s(sh) if on else 0.0
  cpu_proc = time.process_time() - cpu0                                              # the whole process (harness + daemon handlers + worker thread)
  snap = sh.snapshot()
  if on:
    sh.stop()
  hours = nseg * a.segment / 3600.0
  td, tc = np.array(t_det) * 1e6, np.array(t_car) * 1e6
  stored = len(sh.pods["P0"].stored) if on and "P0" in sh.pods else 0
  res = sh.result("P0") if on else None
  cum, quant = 0, {}
  for i, c in enumerate(hist):
    cum += c
    for q in (0.5, 0.99, 0.999):
      if q not in quant and ncount[0] and cum >= q * ncount[0]:
        quant[q] = edges[min(i, 60)]                                                  # upper edge of the bin: an upper bound within 26 %
  over = lambda ms: sum(c for i, c in enumerate(hist) if i > 0 and edges[i - 1] >= ms)
  frames_n = max(1, snap["counters"].get("frames", 0)) if on else n_det
  out = dict(shadow=a.shadow, simulated_hours=hours, pod=a.pod,
             worker_item_cpu_ms=dict(n=ncount[0], mean=round(nsum_cpu[0] / max(1, ncount[0]), 4), p50_le=quant.get(0.5), p99_le=quant.get(0.99), p999_le=quant.get(0.999),
                                     max_by_kind={k: round(v, 2) for k, v in kinds_cpu.items()}, n_at_least_10ms=over(10.0), n_at_least_50ms=over(50.0)),
             worker_item_wall_ms_max_by_kind={k: round(v, 1) for k, v in kinds_wall.items()},
             worker_cpu_ms_per_detection_frame=round(1e3 * cpu_w / max(1, n_det), 5), process_cpu_s=round(cpu_proc, 1), detection_frames=n_det, wall_s=round(wall, 1),
             on_detections_us=dict(n=n_det, mean=round(float(td.mean()), 2), p50=round(float(np.percentile(td, 50)), 2), p99=round(float(np.percentile(td, 99)), 2),
                                   p999=round(float(np.percentile(td, 99.9)), 2), max=round(float(td.max()), 1)),
             on_car_state_us=dict(n=n_car, mean=round(float(tc.mean()), 2), p50=round(float(np.percentile(tc, 50)), 2), p99=round(float(np.percentile(tc, 99)), 2),
                                  p999=round(float(np.percentile(tc, 99.9)), 2), max=round(float(tc.max()), 1)),
             realtime_path_cpu_s_total=round(float(td.sum() + tc.sum()) * 1e-6, 3),
             realtime_path_cpu_percent_of_one_core_at_real_rates=round(100.0 * (td.mean() * 80.0 + tc.mean() * 100.0) * 1e-6, 4),
             worker_cpu_s=round(cpu_w, 2), worker_cpu_percent_of_one_core=round(100.0 * cpu_w / (hours * 3600.0), 4),
             maxrss_mb_before=round(rss0 / 1024.0, 1), maxrss_mb_after=round(resource.getrusage(resource.RUSAGE_SELF).ru_maxrss / 1024.0, 1),
             shadow_open_buffer_peak_mb=round(max_state / 1e6, 2), max_queue=max_q, queue_cap=SH.QUEUE_CAP, input_dropped=snap["counters"]["input_dropped"],
             exceptions=snap["counters"]["exceptions"], stored_stretches=stored, stored_per_hour=round(stored / hours, 1), log_records=len(emitted),
             log_bytes=sum(len(json.dumps(r)) for r in emitted), persisted_json_bytes=len(json.dumps([e.to_dict() for e in sh.pods["P0"].stored])) if on else 0,
             final=dict(median=round(res.height, 4), valid=res.valid, may_rise=res.rise_ok, n=res.n_stretches, sigma_pub=round(res.sigma_pub, 3)) if res else None,
             pod_counters=snap["pods"], shadow_counters=snap["counters"],
             daemon_stats={k: v for k, v in d.stats.items() if "shadow" in k.lower()})
  txt = json.dumps(out, indent=1)
  print(txt)
  if a.out:
    open(a.out, "w").write(txt + "\n")


if __name__ == "__main__":
  main()
