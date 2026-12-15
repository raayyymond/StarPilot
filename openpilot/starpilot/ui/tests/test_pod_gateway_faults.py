"""Every fault the pod display code can have (unimportable package, a function that raises, a WRONG RETURN TYPE) meets the three stock drawing surfaces
(the on-road widget, the StarPort pod pair, the 3X System page rows) with: no exception, nothing drawn from the pod, reports at most one per second.
Derived from the reviewer's experiment (rcfix/test_gateway_faults.py)."""
import sys
from types import SimpleNamespace as NS

import pytest

import openpilot.starpilot.sidepod.stock_api as api
from openpilot.common import pod_isolation
from openpilot.starpilot.system.starport import birds_eye_hud as beh
from openpilot.starpilot.ui import onroad_pod_calibration as widget
from openpilot.starpilot.ui import pod_gateway, sidepod_owner
from openpilot.starpilot.ui.tests.test_onroad_pod_calibration import Fonts, Rl, sides_of, state_for

NAMES = ("ui_live_source", "ui_sides", "ui_present", "ui_texts", "ui_saved_pods", "ui_settings_input")
WRONG = {   # a wrong-typed answer per function
  "ui_live_source": 7,
  "ui_sides": [object()],
  "ui_present": "junk",
  "ui_texts": ["not a dict"],
  "ui_saved_pods": [1, 2],
  "ui_settings_input": ({"pods": "x"}, ()),
}


@pytest.fixture(autouse=True)
def clean(monkeypatch):
  sent = []
  monkeypatch.setattr(pod_isolation, "report", lambda t: sent.append(t))
  recorder = Rl()
  monkeypatch.setattr(widget, "rl", recorder)
  pod_gateway._fns.clear()
  pod_gateway._throttles.clear()
  yield NS(sent=sent, rl=recorder)
  pod_gateway._fns.clear()
  pod_gateway._throttles.clear()


def raising(*a, **k):
  raise RuntimeError("pod bug")


def render_onroad(rl):
  fonts = Fonts()
  rl.calls.clear()
  for profile in ("large", "compact"):
    widget.render_pod_calibration(fonts, state_for("calibrating_done", 3.0, profile), profile)
  return len(rl.calls), len(fonts.drawn)


def updater(**ui):
  session = NS(adapter=NS(ui_state=NS(params=object(), sm=object(), **ui)))
  snapshot = NS(onroad=NS(pod_sides=()))
  return session, snapshot


def hud_draw(sides_fn):
  h = beh.BirdsEyeHud.__new__(beh.BirdsEyeHud)
  drawn = []
  h.rl = Rl()
  h.text = NS(measure=lambda t, s: (10, 10), draw=lambda *a: drawn.append(a))
  h._pods = sides_fn
  h._fitted = lambda line, a, b: (10, 10, 10)
  h._draw_pods(None, 1920, 1080, 0)
  return len(h.rl.calls) + len(drawn)


def settings_rows(source=None):
  owner = sidepod_owner.SidePodOwner.__new__(sidepod_owner.SidePodOwner)
  owner.ui = NS(params=object(), sm=object())
  owner.source = source if source is not None else NS(enabled=lambda n: True)
  return owner.rows(0)


def test_baseline_without_faults_draws(clean):
  calls, texts = render_onroad(clean.rl)
  assert calls > 0
  assert hud_draw(lambda sm, now: sides_of("calibrating_done", 3.0)) > 0


@pytest.mark.parametrize("fault", ["raises", "wrong"])
@pytest.mark.parametrize("fn", NAMES)
def test_a_fault_in_one_function_never_raises_into_the_surfaces(monkeypatch, clean, fn, fault):
  monkeypatch.setattr(api, fn, raising if fault == "raises" else (lambda *a, **k: WRONG[fn]))
  render_onroad(clean.rl)                                                  # no exception
  session, snapshot = updater()
  assert widget.update_pod_sides(session, snapshot, onroad=True, now_ns=0) is snapshot
  hud_draw(lambda sm, now: pod_gateway.sides(object(), sm, now) or sides_of("calibrating_done", 3.0))
  settings_rows()
  if fn in ("ui_present", "ui_settings_input", "ui_sides"):                  # the data is gone: nothing at all from the pod
    if fn == "ui_present":
      assert render_onroad(clean.rl) == (0, 0)
      assert hud_draw(lambda sm, now: sides_of("calibrating_done", 3.0)) == 0
    if fn == "ui_settings_input":
      assert settings_rows() == ()
    if fn == "ui_sides":
      assert pod_gateway.sides(object(), None, 0) == ()


@pytest.mark.parametrize("fn", ["ui_sides", "ui_present", "ui_texts"])
def test_a_status_or_presentation_with_a_raising_field_draws_nothing(monkeypatch, clean, fn):
  class Hostile:
    colour, side, mark, number, line = "red", "left", "x", None, None

    def __getattribute__(self, name):
      raise RuntimeError(name)
  monkeypatch.setattr(api, fn, lambda *a, **k: Hostile() if fn != "ui_sides" else (Hostile(), Hostile()))
  render_onroad(clean.rl)
  assert hud_draw(lambda sm, now: pod_gateway.sides(object(), sm, now)) == 0


def test_a_hud_pod_callback_that_raises_draws_nothing(clean):
  assert hud_draw(raising) == 0
  assert hud_draw(lambda sm, now: [NS(side="left")]) == 0                  # a stock-side mistake of shape: same rule


def test_the_settings_rows_survive_a_malformed_document_that_passed_the_gateway_check(monkeypatch, clean):
  monkeypatch.setattr(pod_gateway, "settings_input", lambda *a, **k: ({"enabled": True, "live": True, "pods": [{"serial": "s"}]}, ()))
  assert settings_rows() == ()


def test_the_package_unimportable(monkeypatch, clean):
  for m in [k for k in sys.modules if k.startswith("openpilot.starpilot.sidepod")]:
    monkeypatch.delitem(sys.modules, m)
  monkeypatch.setitem(sys.modules, "openpilot.starpilot.sidepod", None)
  assert render_onroad(clean.rl) == (0, 0)
  assert settings_rows() == ()
  assert hud_draw(lambda sm, now: pod_gateway.sides(object(), sm, now) or [NS(side="left", colour="red")]) == 0


def test_reports_are_at_most_one_per_second_per_function_and_counted(monkeypatch, clean):
  monkeypatch.setattr(api, "ui_present", lambda *a, **k: 1 / 0)
  for _ in range(100):
    render_onroad(clean.rl)
  assert len(clean.sent) == 1, len(clean.sent)
  faults, suppressed = pod_gateway.fault_counts()["ui_present"]
  assert faults >= 200 and suppressed == faults - 1
