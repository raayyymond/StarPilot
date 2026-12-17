#!/usr/bin/env python3
"""Development-only bench publisher: a STANDING car (speed 0, yaw rate 0) on `carState`, for a bench with the real pod and no car.

Why: under a private OPENPILOT_PREFIX nobody publishes the ego car.  `podtrackd` then keeps every side `unknown` with reason `ego` once everything
else is in order (podtrackd.side_reason: no carState newer than STALE_NS), and `podcalibd` reads `unsynced` without carState.  This publishes the one
message both wait for.  It publishes ONLY `carState` (it is no comma IMU: podcalibd also wants accelerometer + gyroscope to leave `unsynced`).

Safety: it refuses to start unless OPENPILOT_PREFIX names a private message prefix (a non-empty one: the default prefix is the car's own bus on
a device, where a fake standing car would reach the stock stack) and it refuses in a release build.  The release builder strips this folder
(tools/release/sidepod_release_policy.json, forbidden path `bench-tools`).

  python -m openpilot.starpilot.sidepod.tools.bench_ego [--hz 100] [--seconds N]      (N omitted: until stopped with SIGINT / SIGTERM)
"""
import argparse
import os
import signal
import sys
import time

DEFAULT_HZ = 100.0                      # carState's nominal rate (podcalibd.py docstring)
MAX_HZ = 200.0


def private_prefix(env=None) -> bool:
  """OPENPILOT_PREFIX names a private message bus: non-empty, no "/" (the stock bus has no prefix: /dev/shm/msgq_<service>)"""
  prefix = (os.environ if env is None else env).get("OPENPILOT_PREFIX", "")
  return bool(prefix.strip()) and "/" not in prefix


def refusal(env=None) -> str | None:
  """Why this must not start, or None.  The message prefix must be set (a private bus); a release build is refused."""
  if not private_prefix(env):
    return ("bench_ego: refusing to start: OPENPILOT_PREFIX is not set to a private prefix (the default prefix is the car's own message bus, "
            "where a fake standing car must never be published)")
  from openpilot.starpilot.sidepod import release
  if release.is_release() or release.release_file_present():
    return "bench_ego: refusing to start: this is a release build (a development tool)"
  return None


def standing_car():
  """one carState message of a parked car: speed 0, yaw rate 0, standstill, in park; valid"""
  from openpilot.cereal import messaging
  msg = messaging.new_message("carState")
  msg.valid = True
  cs = msg.carState
  cs.vEgo = 0.0
  cs.vEgoRaw = 0.0
  cs.aEgo = 0.0
  cs.yawRate = 0.0
  cs.steeringAngleDeg = 0.0
  cs.standstill = True
  cs.gearShifter = "park"
  return msg


def run(send, hz=DEFAULT_HZ, seconds=None, stop=lambda: False, clock=time.monotonic, sleep=time.sleep) -> int:
  """send(msg) at `hz` for `seconds` (None: until stop()); returns the number sent"""
  period, n = 1.0 / hz, 0
  t0 = clock()
  while not stop() and (seconds is None or clock() - t0 < seconds):
    send(standing_car())
    n += 1
    sleep(max(0.0, t0 + n * period - clock()))
  return n


def main(argv=None, env=None) -> int:
  ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
  ap.add_argument("--hz", type=float, default=DEFAULT_HZ)
  ap.add_argument("--seconds", type=float, default=None)
  args = ap.parse_args(argv)
  why = refusal(env)
  if why:
    sys.stderr.write(why + "\n")
    return 2
  if not 1.0 <= args.hz <= MAX_HZ:
    sys.stderr.write(f"bench_ego: --hz must be 1..{MAX_HZ:g}\n")
    return 2
  from openpilot.cereal import messaging
  pm = messaging.PubMaster(["carState"])
  stopping = []
  for sig in (signal.SIGINT, signal.SIGTERM):
    signal.signal(sig, lambda *_: stopping.append(1))
  n = run(lambda m: pm.send("carState", m), args.hz, args.seconds, stop=lambda: bool(stopping))
  print(f"bench_ego: sent {n} standing-car carState messages (prefix {(env or os.environ).get('OPENPILOT_PREFIX')})", flush=True)
  return 0


if __name__ == "__main__":
  sys.exit(main())
