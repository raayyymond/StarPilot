"""Read-only "Side pods" rows of the comma 3X System page (design 3). English text; the redo control is on the Galaxy page only.

Source: the live `podLinkState` / `podCalibration` / `podTracks` messages when fresh; otherwise (parked, which is when settings are
mostly opened) the pods the saved calibration (`SidePodCalibration`) knows, marked "(saved)". Every status, colour and identifier comes
from the pod display code, reached only through `ui/pod_gateway.py`; nothing here is written anywhere.
"""
from openpilot.starpilot.ui import pod_gateway
from openpilot.starpilot.ui.feature_settings_state import HEADING_PREFIX, FeatureRow

HEADING = HEADING_PREFIX + "sidepods"
HEADING_NOTE = "Redo calibration is on the Galaxy Side pods page."
NO_POD = "No pod has been connected"
MAX_PARTS = 2   # the detail is one line on the 3X: the two most useful facts, never a cut-off third
SIDE_LABELS = {"left": "Left pod", "right": "Right pod"}
UNKNOWN_SIDE = "Pod (side not known yet)"


def _value(pod: dict) -> str:
  if not pod["connected"]:
    return "Not connected"
  if pod["colour"] == pod_gateway.texts().get("red"):
    return "Cannot be used"
  status = pod["status"]
  if status in pod_gateway.texts().get("calibrating", ()):
    return f"{pod['status_text']} {pod['progress']} %"
  return pod["status_text"]


def _reason(pod: dict) -> str:
  if not pod["connected"]:
    return ""
  parts: list[str] = []
  if pod["moved"]:
    parts.append(pod_gateway.texts().get("moved_sentence", ""))
  else:
    parts.extend(pod["waiting"])
    parts.extend(r["text"] for r in pod["reasons"] if r["severity"] in ("fault", "hint") or not pod["waiting"])
  identifier = pod.get("identifier")
  if identifier and not pod["moved"]:
    parts.append(identifier if parts else f"{identifier}. {pod_gateway.texts().get('link_wording', '')}")
  if pod["status"] == "calibrated" and pod["colour"] != pod_gateway.texts().get("red"):
    if pod["range"] != "-":
      parts.insert(0, f"Range {pod['range']}")
    if pod["refinement"] < 100:
      parts.append(f"Refining {pod['refinement']} %")
  seen: list[str] = []
  for part in parts:
    if part not in seen:
      seen.append(part)
  return " · ".join(seen[:MAX_PARTS])


def rows_from_document(doc: dict, saved: tuple[tuple[str, str], ...] = ()) -> tuple[FeatureRow, ...]:
  """The rows for the System page. `doc` is calibration_display.document(...); `saved` the (serial, side) of pods with a stored calibration."""
  if not doc["enabled"]:
    return ()
  rows = [FeatureRow(HEADING, "Side pods", "", reason=HEADING_NOTE, status=True)]
  pods = doc["pods"]
  if not doc["live"] or not pods:
    known = {p["serial"] for p in pods}
    pods = [*pods, *({"serial": serial, "side": side, "connected": True, "colour": pod_gateway.texts().get("gray"), "status": "calibrated",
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
  return tuple(rows)


def saved_pods(params) -> tuple[tuple[str, str], ...]:
  """(serial, side) of every pod with a stored calibration (read by the pod code, through the gateway)."""
  return pod_gateway.saved_pods(params)


class SidePodOwner:
  """Builds the rows from the live SubMaster and the saved state. Holds the preference reader only."""

  def __init__(self, ui_state):
    self.ui = ui_state
    self.source = pod_gateway.live_source(ui_state.params)

  def rows(self, now_ns: int) -> tuple[FeatureRow, ...]:
    try:       # a fault in anything the pod code gave is reported and the Side pods rows are simply absent: the System page is stock
      got = pod_gateway.settings_input(self.source, self.ui.sm, self.ui.params, now_ns)
      if got is None:
        return ()
      doc, saved = got
      return rows_from_document(doc, saved)
    except Exception as e:
      pod_gateway.fault("SidePodOwner.rows", e)
      return ()
