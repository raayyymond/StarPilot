"""World helper: publishes every pod service with marker payloads and, with --stock, logs the stock canaries.

usage: stimulus.py <seconds> [--pods] [--stock] [--words]
--pods : the pod services that no real daemon of the world publishes (none now: podcalibd publishes podCalibration), with a serial in the text; the real podlinkd /
         podtrackd / podcalibd publish the others (msgq allows one publisher per service).
--stock: a stock daemon (no marker) logs one line per level, with STOCKCANARY_<level>.
"""
import sys
import time

import openpilot.cereal.messaging as messaging
from openpilot.cereal.services import SERVICE_LIST
from openpilot.common.swaglog import cloudlog
from openpilot.starpilot.sidepod.tests.isolation.tokens import PAYLOAD_MARK, SERIALS, STOCK_CANARY

try:
  from openpilot.cereal.services import POD_SERVICES
except ImportError:                                    # before the design's table exists
  POD_SERVICES = frozenset(s for s in SERVICE_LIST if s.startswith("pod"))


DAEMON_PUBLISHED = frozenset({"podLinkState", "podFrame", "podDetections", "podLanes", "podImu", "podEncodeIdx", "podTracks", "podCalibration"})


def pod_message(name: str):
  msg = messaging.new_message(name)
  body = getattr(msg, name)
  if name == "podLinkState":
    body.init("pods", 1)[0].serial = SERIALS[0]
  elif name == "podCalibration":
    body.init("pods", 1)[0].serial = SERIALS[1]
  else:
    for fname, field in body.schema.fields.items():
      if field.proto.slot.type.which() == "uint64":
        setattr(body, fname, int.from_bytes(PAYLOAD_MARK.encode(), "little"))
        break
    else:
      raise AssertionError(f"{name} has no uint64 field to carry the marker")
  return msg


def main():
  seconds = float(sys.argv[1])
  pods, stock, words = "--pods" in sys.argv, "--stock" in sys.argv, "--words" in sys.argv
  names = sorted(POD_SERVICES - DAEMON_PUBLISHED)      # one publisher per msgq service: the real daemons publish the others
  pm = messaging.PubMaster(names) if pods else None
  t_end = time.monotonic() + seconds
  n = 0
  while time.monotonic() < t_end:
    if pods:
      for name in names:
        pm.send(name, pod_message(name))
    if stock and n % 20 == 0:
      cloudlog.debug(f"{STOCK_CANARY}debug {n}")
      cloudlog.info(f"{STOCK_CANARY}info {n}")
      cloudlog.warning(f"{STOCK_CANARY}warning {n}")
      cloudlog.error(f"{STOCK_CANARY}error {n}")
    if words and n % 20 == 0:                           # stock lines that contain pod words (C-BRANCH): they must reach every stock sink
      cloudlog.warning(f"{STOCK_CANARY}words the sidepod branch; SidePodPreferences is a word; podlinkd is a word too {n}")
    n += 1
    time.sleep(0.05)


if __name__ == "__main__":
  main()
