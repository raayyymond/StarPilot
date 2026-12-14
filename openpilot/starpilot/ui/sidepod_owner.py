"""Read-only "Side pods" rows of the comma 3X System page (design 3). English text; the redo control is on the Galaxy page only.

Source: the live `podLinkState` / `podCalibration` / `podTracks` messages when fresh; otherwise (parked, which is when settings are
mostly opened) the pods the saved calibration (`SidePodCalibration`) knows, marked "(saved)". Every status, colour and identifier comes
from `starpilot.sidepod.calibration_display`; nothing here is written anywhere.
"""
from openpilot.starpilot.sidepod import calibration_display as display
from openpilot.starpilot.ui.feature_settings_state import HEADING_PREFIX, FeatureRow

HEADING = HEADING_PREFIX + "sidepods"
HEADING_NOTE = "Redo calibration is on the Galaxy Side pods page."
NO_POD = "No pod has been connected"
MOVED_SENTENCE = display.REASON_TEXTS["mountChanged"]
SIDE_LABELS = {"left": "Left pod", "right": "Right pod"}
UNKNOWN_SIDE = "Pod (side not known yet)"


def _value(pod: dict) -> str:
  if not pod["connected"]:
    return "Not connected"
  if pod["colour"] == display.RED:
    return "Cannot be used"
  status = pod["status"]
  if status in display.CALIBRATING:
    return f"{pod['status_text']} {pod['progress']} %"
  return pod["status_text"]


def _reason(pod: dict) -> str:
  if not pod["connected"]:
    return ""
  parts: list[str] = []
  if pod["moved"]:
    parts.append(MOVED_SENTENCE)
  else:
    parts.extend(pod["waiting"])
    parts.extend(r["text"] for r in pod["reasons"] if r["severity"] in ("fault", "hint") or not pod["waiting"])
  identifier = pod.get("identifier")
  if identifier and not pod["moved"]:
    parts.append(identifier if parts else f"{identifier}. {display.LINK_WORDING}")
  if pod["status"] == "calibrated" and pod["colour"] != display.RED:
    parts.append(f"Refining {pod['refinement']} %")
  seen: list[str] = []
  for part in parts:
    if part not in seen:
      seen.append(part)
  return " · ".join(seen)


def rows_from_document(doc: dict, saved: tuple[tuple[str, str], ...] = ()) -> tuple[FeatureRow, ...]:
  """The rows for the System page. `doc` is calibration_display.document(...); `saved` the (serial, side) of pods with a stored calibration."""
  if not doc["enabled"]:
    return ()
  rows = [FeatureRow(HEADING, "Side pods", "", reason=HEADING_NOTE, status=True)]
  pods = doc["pods"]
  if not doc["live"] or not pods:
    known = {p["serial"] for p in pods}
    pods = [*pods, *({"serial": serial, "side": side, "connected": True, "colour": display.GRAY, "status": "calibrated",
                      "status_text": "Calibrated (saved)", "progress": 100, "moved": False, "waiting": [], "reasons": [],
                      "identifier": None, "refinement": 0, "range": "-", "saved": True} for serial, side in saved if serial not in known)]
  if not pods:
    return (*rows, FeatureRow("sidepod:none", NO_POD, "", status=True))
  for pod in pods:
    side = pod["side"] if pod["side"] in SIDE_LABELS else None
    label = SIDE_LABELS.get(side, UNKNOWN_SIDE)
    key = pod["serial"] or label
    if pod.get("saved"):
      rows.append(FeatureRow(f"sidepod:{key}", label, pod["status_text"], reason="", status=True))
      continue
    value = _value(pod)
    if not doc["live"] and pod["connected"]:
      value += " (saved)"
    rows.append(FeatureRow(f"sidepod:{key}", label, value, reason=_reason(pod) if doc["live"] else "", status=True))
    if doc["live"] and pod["connected"]:
      hints = [r["text"] for r in pod["reasons"] if r["severity"] == "hint"]
      rows.append(FeatureRow(f"sidepod:range:{key}", f"{label.removesuffix(' pod')} range" if side else "Range",
                             pod["range"] if pod["status"] == "calibrated" else "-", reason=" ".join(hints), status=True))
  return tuple(rows)


def saved_pods(params) -> tuple[tuple[str, str], ...]:
  """(serial, side) of every pod with a stored calibration; the side comes from the saved preferences, else ''.
  The stored document is checked by its own CRC and layout (not against the car: this page does not know it when parked)."""
  import json
  from openpilot.starpilot.sidepod import preferences
  from openpilot.starpilot.sidepod.podcal import store
  try:
    raw = params.get("SidePodCalibration")
    if not isinstance(raw, (bytes, bytearray)):
      return ()
    records, _ = store.loads(raw, json.loads(bytes(raw).decode()).get("car", ""))
    sides = {serial: entry.side for serial, entry in preferences.effective(params).pods}
  except (OSError, ValueError, TypeError, KeyError, AttributeError):
    return ()
  return tuple((serial, sides.get(serial, "")) for serial in sorted(records))


class SidePodOwner:
  """Builds the rows from the live SubMaster and the saved state. Holds the preference reader only."""

  def __init__(self, ui_state):
    self.ui = ui_state
    self.source = display.LiveSource(ui_state.params)

  def rows(self, now_ns: int) -> tuple[FeatureRow, ...]:
    enabled = self.source.enabled(now_ns)
    if not enabled:
      return ()
    link, calibration, tracks = display.read_sm(self.ui.sm, now_ns)
    doc = display.document(True, link, calibration, tracks, now_ns)
    return rows_from_document(doc, saved_pods(self.ui.params))
