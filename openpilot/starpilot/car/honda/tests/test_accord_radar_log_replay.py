"""The radar log cannot change what drives the car: one recorded Accord segment through card, radard, plannerd and controlsd
with the setting off, on with an ordinary radar, and on with a radar reporting a car 1 m ahead closing at 60 m/s.

Needs a recorded Accord segment: ACCORD_RADAR_LOG=/path/to/rlog.zst (skipped without it).
The radar is a stand-in inside card: it answers each XCP request the real reader code sends. card is stepped in this
process (see _card), so the reader runs without its I/O thread; the other three are process replays, one after another.
"""
import os
from collections import Counter
from types import SimpleNamespace

import pytest

from opendbc.car import gen_empty_fingerprint
from opendbc.car.car_helpers import interfaces
from openpilot.cereal import log
from openpilot.common.params import Params
from openpilot.common.prefix import OpenpilotPrefix
from openpilot.selfdrive.car import card
from openpilot.selfdrive.test.process_replay.process_replay import get_process_config, replay_process
from openpilot.starpilot.car.honda import array_b_recorder, xcp_radar_log, xcp_radar_logger
from openpilot.tools.lib.logreader import LogReader

RLOG = os.environ.get("ACCORD_RADAR_LOG")
XCP_ID = 0x1EC00079
PROCESSES = ("card", "radard", "plannerd", "controlsd")
# wall-clock measurements, different between any two runs
TIMING = {"carState": ("cumLagMs",), "longitudinalPlan": ("solverExecutionTime", "processingDelay")}


def _stand_in(monkeypatch, tmp_path, name: str, x_m: float, v_rel: float):
  """Turn the reader on inside the replayed card, with a radar whose every slot holds one car at x_m closing at v_rel."""
  published = tmp_path / f"published_{name}"

  class Radar(xcp_radar_logger.XcpRadarLogger):
    def __init__(self, CP, **kwargs):
      kwargs["pm"] = None                       # no I/O thread: requests go out with card's own sendcan, deterministically
      replay = os.environ.pop("REPLAY", None)   # the reader never runs in a replay outside this test
      try:
        super().__init__(CP, **kwargs)
      finally:
        if replay is not None:
          os.environ["REPLAY"] = replay

    def observe_can(self, can_list, now_ns, v_ego=0.0):
      if self.in_flight is not None:
        cmd, _, offset, size, _ = self.in_flight
        if cmd == "F4":
          if offset == self_kin:
            data = int(x_m * 128).to_bytes(2, "big", signed=True) + int(v_rel * 256).to_bytes(2, "big", signed=True) + bytes(2)
          elif offset == 106:
            data = (0xE040).to_bytes(2, "big")
          elif offset == 2:
            data = (50).to_bytes(2, "big") + bytes(2) + (0x0400).to_bytes(2, "big")
          else:
            data = bytes(size)
          reply = b"\xFF" + data[:size]
        else:
          reply = {"CONNECT": b"\xFF" + bytes(7), "STATUS": b"\xFF\x00\x04\x00\x00\x00", "SEED": b"\xFF\x00\x12\x34\x56\x78",
                   "UNLOCK": b"\xFF\x00"}[cmd]
        with self._lock:
          self._process_dto_locked(reply, now_ns)
      super().observe_can(can_list, now_ns, v_ego=v_ego)

  class Recording:
    def __call__(self, now_ns, v_ego, targets):
      if targets:
        with published.open("a") as f:
          f.write(f"{targets[0]['dRel_m']} {targets[0]['vRel_mps']} {len(targets)}\n")

  self_kin = xcp_radar_logger.KIN_OFFSET
  monkeypatch.setattr(xcp_radar_logger, "XcpRadarLogger", Radar)
  monkeypatch.setattr(xcp_radar_logger, "STARTUP_DELAY_NS", 0)
  monkeypatch.setattr(array_b_recorder, "Publisher", Recording)
  monkeypatch.setattr(array_b_recorder, "Ignition", lambda: (lambda now_ns: True))
  # the segment is replayed by fingerprint, without its firmware list
  monkeypatch.setattr(xcp_radar_log, "radar_firmware", lambda cp: xcp_radar_log.FIRMWARE)
  return published


def _card(lr, params):
  """card stepped in this process, one recorded CAN packet per cycle and the log's clock. Under process replay card drains
  its CAN socket, so how many packets a cycle sees depends on the machine's speed and two equal runs differ."""
  outputs, pending, can_packet, clock = [], [], [], [0]
  keep = set(get_process_config("card").subs)

  class Capture:
    sock = {"sendcan": None}

    def send(self, service, msg):
      if service in keep:
        with log.Event.from_bytes(msg if isinstance(msg, bytes) else msg.to_bytes()) as event:
          builder = event.as_builder()
        builder.logMonoTime = clock[0]
        outputs.append(builder.as_reader())

  with OpenpilotPrefix(), pytest.MonkeyPatch.context() as patch:
    saved = Params()
    for key, value in params.items():
      saved.put_bool(key, value, block=True)
    patch.setenv("REPLAY", "1")       # the same environment in every run; process replay leaves it set behind
    patch.setenv("SIMULATION", "1")
    patch.setattr(card, "REPLAY", True)
    patch.setattr(card, "time", SimpleNamespace(monotonic_ns=lambda: clock[0], monotonic=lambda: clock[0] / 1e9,
                                                clock_gettime_ns=lambda _: clock[0], CLOCK_BOOTTIME=0, sleep=lambda _: None))
    interface = interfaces["HONDA_ACCORD"]
    cp = interface.get_params("HONDA_ACCORD", gen_empty_fingerprint(), [], True, False, False)
    owner = card.Car(interface(cp), interface.RadarInterface(cp))
    patch.setattr(card.messaging, "drain_sock_raw", lambda sock, wait_for_one=False: [can_packet[0]])

    def update(timeout=0):
      owner.sm.update_msgs(clock[0] / 1e9, pending)
      pending.clear()

    owner.sm.update = update
    owner.pm = Capture()
    for m in lr:
      if m.which() in ("pandaStates", "carControl", "onroadEvents"):
        pending.append(m)
      elif m.which() == "can":
        clock[0] = m.logMonoTime
        can_packet[:] = [m.as_builder().to_bytes()]
        owner.step()
  return outputs


def _chain(lr, params):
  """card, then radard, plannerd and controlsd, each replayed on its own with the outputs of those before it in place of the
  recorded ones: replayed together, two runs with the same settings differ."""
  current, produced = list(lr), []
  for name in PROCESSES:
    cfg = get_process_config(name)
    outputs = _card(current, params) if name == "card" else       replay_process(cfg, current, fingerprint="HONDA_ACCORD", custom_params=dict(params), disable_progress=True)
    produced += outputs
    current = sorted([m for m in current if m.which() not in cfg.subs] + outputs, key=lambda m: m.logMonoTime)
  return produced


def _normalise(msgs):
  """{service: [bytes]} with timing fields zeroed and the radar requests taken out of sendcan (returned separately)."""
  out: dict[str, list[bytes]] = {}
  requests = []
  for m in msgs:
    which = m.which()
    builder = m.as_builder()
    builder.logMonoTime = 0
    if which == "sendcan":
      frames = [(c.address, bytes(c.dat), c.src) for c in builder.sendcan]
      requests += [f for f in frames if f[0] == XCP_ID]
      out.setdefault(which, []).append(repr((builder.valid, [f for f in frames if f[0] != XCP_ID])).encode())
      continue
    for field in TIMING.get(which, ()):
      setattr(getattr(builder, which), field, 0)
    out.setdefault(which, []).append(builder.to_bytes())
  return out, requests


@pytest.mark.skipif(not RLOG, reason="set ACCORD_RADAR_LOG to a recorded Accord segment")
def test_plan_and_control_outputs_are_byte_identical_with_the_radar_log_off_on_and_absurd(monkeypatch, tmp_path):
  lr = list(LogReader(RLOG, sort_by_time=True))
  assert str(next(m.carParams for m in lr if m.which() == "carParams").carFingerprint) == "HONDA_ACCORD"
  runs = {}
  published = {}
  for name, radar, on in (("off", None, False), ("off_again", None, False), ("on", (40.0, -1.0), True),
                          ("absurd", (1.0, -60.0), True)):
    with monkeypatch.context() as patch:
      if radar is not None:
        published[name] = _stand_in(patch, tmp_path, name, *radar)
      params = {"HondaXcpRadarLog": on, "IsReleaseBranch": False, "OpenpilotEnabledToggle": True,
                "AlphaLongitudinalEnabled": True}
      outputs = _chain(lr, params)
    runs[name] = _normalise(outputs)

  base, base_requests = runs["off"]
  counts = Counter({service: len(rows) for service, rows in base.items()})
  print("messages compared:", dict(counts))
  for service in ("sendcan", "carState", "carOutput", "radarState", "longitudinalPlan", "carControl", "controlsState"):
    assert counts[service] > 100, (service, counts)
  assert not base_requests and not runs["off_again"][1]
  for name in ("on", "absurd"):
    requests = runs[name][1]
    reads = [f for f in requests if f[1][0] == 0xF4]
    rows = published[name].read_text().split("\n")[:-1]
    print(f"{name}: {len(requests)} radar requests ({len(reads)} reads), {len(rows)} records with tracks, last: {rows[-1]}")
    assert len(reads) > 100 and len(rows) > 100
    assert all(xcp_radar_logger.frame_allowed(dat) and src == 1 for _, dat, src in requests)
  assert published["absurd"].read_text().split("\n")[-2].startswith("1.0 -60.0")
  for name in ("off_again", "on", "absurd"):
    outputs, _ = runs[name]
    assert set(outputs) == set(base), name
    for service in base:
      assert len(outputs[service]) == len(base[service]), (name, service, len(outputs[service]), len(base[service]))
      differing = sum(a != b for a, b in zip(base[service], outputs[service]))
      if differing and service != "sendcan":
        import difflib
        i = next(i for i, (a, b) in enumerate(zip(base[service], outputs[service])) if a != b)
        rows = []
        for raw in (base[service][i], outputs[service][i]):
          with log.Event.from_bytes(raw) as event:
            import pprint
            rows.append(pprint.pformat(event.to_dict(), width=60).split("\n"))
        print(name, service, i, "\n".join(difflib.unified_diff(*rows, lineterm="")))
      assert differing == 0, (name, service, differing, len(base[service]))
