"""podcalibd load: the CPU share of the single thread at the real rates of two pods (the PC, not the comma: the share is printed, the bound is generous).

Rates: comma accelerometer + gyroscope 104 Hz each, pod IMU 104 Hz x 2 pods, carState 100 Hz, modelV2 20 Hz, deviceMotion 20 Hz,
podLanes 20 Hz x 2 cameras x 2 pods (4 lines of 20 points), podLinkState 2 Hz, 4 Hz step of both pods.  Real capnp messages, built before the clock starts."""
import time

from openpilot.starpilot.sidepod.tests import podcalibd_util as u

G = 9.80665
SECONDS = 20
BOUND_SHARE = 0.25                      # of one core; the comma's cores are slower than a PC's, the margin is for that


def lines(k):
  xs = [float(i * 12) for i in range(20)]
  return [("lane", 0.8, xs, [300.0 + 40 * j + 0.2 * i for i in range(20)]) for j in range(4)]


def test_cpu_share_of_the_single_thread_at_the_real_rates_of_two_pods():
  d = u.new_daemon(t0=u.T0)
  f = u.Feeder(d, ("P0", "P1"), real=True)
  events = []                                                 # (t_ns, handler, message)
  t0 = f.t
  for k in range(SECONDS * 104):
    t = t0 + int(k * 1e9 / 104)
    events.append((t, d.on_accelerometer, u.accel_msg(t, [0.0, 0.0, G], real=True)))
    events.append((t, d.on_gyroscope, u.gyro_msg(t, [0.0, 0.0, 0.0], real=True)))
    for i in range(2):
      events.append((t, d.on_imu, u.imu_msg(i, [t], [[0.0, 0.0, G]], [[0.0, 0.0, 0.0]], real=True)))
  for k in range(SECONDS * 100):
    t = t0 + k * 10_000_000
    events.append((t, d.on_car_state, u.car_msg(t, 12.0, False, real=True)))
  for k in range(SECONDS * 20):
    t = t0 + k * 50_000_000
    events.append((t, d.on_model, u.model_msg(t, real=True)))
    events.append((t, d.on_device_motion, u.motion_msg(t, (0.0, 0.0, 0.0), real=True)))
    for i in range(2):
      for cam in range(2):
        events.append((t, d.on_lanes, u.lanes_msg(i, cam, t, lines(cam), side="left" if cam == 0 else "right", real=True)))
  for k in range(SECONDS * 2):
    t = t0 + k * 500_000_000
    events.append((t, d.on_link_state, u.link_msg([dict(serial="P0", slot=0), dict(serial="P1", slot=1)], real=True)))
  events.sort(key=lambda e: e[0])
  n_steps = SECONDS * 4
  step_ts = [t0 + k * 250_000_000 for k in range(n_steps)]
  cpu0 = time.process_time()
  si = 0
  for t, handler, m in events:
    while si < n_steps and step_ts[si] <= t:
      d.tick(step_ts[si])
      si += 1
    d.ingest(handler, m, t)
  cpu = time.process_time() - cpu0
  share = cpu / SECONDS
  print(f"\npodcalibd: {len(events)} messages in {SECONDS} s of data, {cpu:.2f} s CPU = {share * 100:.1f} % of one core (PC)")
  assert not any(k.startswith("fault") for k in d.stats), d.stats
  assert share < BOUND_SHARE, share
