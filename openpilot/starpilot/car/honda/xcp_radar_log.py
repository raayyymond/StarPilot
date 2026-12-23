"""The setting that lets card read the Accord radar's track list over XCP, to LOG it and for nothing else."""

from openpilot.starpilot.saved_source import read_saved

KEY = "HondaXcpRadarLog"
LABEL = "Log Radar Tracks (Accord)"
REASON = (
  "Asks the factory radar for its track list and records it in the drive log. Nothing uses it for steering, gas or "
  "brakes. Needs openpilot longitudinal control: with factory cruise the radar is not asked. Off sends the radar "
  "nothing. Change while parked; applies on the next drive, so switching it off does not stop a drive already running."
)
FIRMWARE = b"36802-TVA-A170"   # the one radar firmware whose addresses are known and allowed by the panda
RADAR_ADDRESS = 0x18DAB0F1


def radar_firmware(cp) -> bytes | None:
  for fw in getattr(cp, "carFw", ()):
    if str(fw.ecu).rsplit(".", 1)[-1] == "fwdRadar" and int(fw.address) == RADAR_ADDRESS and not bool(fw.logging):
      return bytes(fw.fwVersion).rstrip(b"\x00")
  return None


def capability(cp, params=None) -> tuple | None:
  """A stable vehicle binding when this car's radar can be logged, else None."""
  if cp is None:
    return None
  try:
    from opendbc.car.honda.values import CAR, HondaFlags
    if (
      cp.brand != "honda"
      or cp.carFingerprint != CAR.HONDA_ACCORD
      or not cp.flags & HondaFlags.BOSCH
      or cp.flags & (HondaFlags.BOSCH_RADARLESS | HondaFlags.BOSCH_CANFD | HondaFlags.BOSCH_ALT_RADAR)
      or cp.notCar
      or cp.passive
      or cp.dashcamOnly
      # with factory cruise the radar itself does cruise and braking, and no cruise fault would reach us: never poll then
      or not cp.openpilotLongitudinalControl
      or radar_firmware(cp) != FIRMWARE
    ):
      return None
    if params is not None:
      release, readable = read_saved(params, "IsReleaseBranch", 8)
      if not readable or release not in (None, b"0"):
        return None
    return (str(cp.carFingerprint), str(cp.brand), int(cp.flags), FIRMWARE.decode())
  except (AttributeError, KeyError, TypeError, ValueError, OverflowError):
    return None


def enabled(params, cp) -> bool:
  """Fail-closed: True only on a supported vehicle with an exact saved b'1'."""
  if params is None or capability(cp, params) is None:
    return False
  try:
    raw, readable = read_saved(params, KEY, 8)
  except (OSError, TypeError, ValueError):
    return False
  return bool(readable and raw == b"1")
