"""World helper: publishes `deviceState` (hardwared's loop does not run on a PC) with the REAL `get_usb_state` / `set_usb_state` over a fake sysfs tree.

usage: devicestate_pub.py <sysfs dir> <started flag file> <stop file>
`started` is true while the flag file exists. Stops when the stop file exists.
"""
import os
import sys
import time
from pathlib import Path

import openpilot.cereal.messaging as messaging
from openpilot.common.hardware import usb


def main():
  sysfs, started_flag, stop_flag = sys.argv[1:4]
  usb.USB_DEVICES_PATH = Path(sysfs)
  pm = messaging.PubMaster(["deviceState"])
  while not os.path.exists(stop_flag):
    msg = messaging.new_message("deviceState")
    msg.deviceState.started = os.path.exists(started_flag)
    usb.set_usb_state(msg.deviceState, usb.get_usb_state())
    pm.send("deviceState", msg)
    time.sleep(0.05)


if __name__ == "__main__":
  main()
