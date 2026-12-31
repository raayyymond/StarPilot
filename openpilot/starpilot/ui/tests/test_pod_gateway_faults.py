"""Every fault the pod display code can have (unimportable package, a function that raises, a WRONG RETURN TYPE) meets the three stock drawing surfaces
(the on-road widget, the StarPort pod pair, the 3X System page rows) with: no exception, nothing drawn from the pod, reports at most one per second.
With the side pods switched ON in the settings a broken display draws the fixed "unavailable" pair (gray slashed icons, muted-amber tiles) instead of nothing (a blank side means free);
with them switched off, or never set up, nothing is drawn. The tests above the last section run with no stored preference, so they are the "off" case.
Derived from the reviewer's experiment (rcfix/test_gateway_faults.py)."""
import sys
from dataclasses import dataclass, replace
from types import SimpleNamespace as NS

import pytest

import openpilot.starpilot.sidepod.stock_api as api
from openpilot.common import pod_isolation
from openpilot.starpilot.sidepod import preferences
from openpilot.starpilot.sidepod.tests.test_calibration_display import cal_pod, link_pod, run, tracks_message
from openpilot.starpilot.system.starport import birds_eye_hud as beh
from openpilot.starpilot.ui import onroad_pod_calibration as widget
from openpilot.starpilot.ui import pod_gateway, pod_icon, sidepod_owner
from openpilot.starpilot.ui.onroad_customization import default_document
from openpilot.starpilot.ui.onroad_state import AlertSize, OnroadAlert, OnroadState, SpeedLimitObservation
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
  pod_gateway._budget.clear()
  getattr(pod_gateway, "forget_setting", lambda: None)()
  yield NS(sent=sent, rl=recorder)
  pod_gateway._fns.clear()
  pod_gateway._throttles.clear()
  pod_gateway._budget.clear()
  getattr(pod_gateway, "forget_setting", lambda: None)()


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


@pytest.mark.parametrize("bad", [{"zone": "green"}, {"zone": "free"}, {"zone": None}, {"notice": "words"}, {"notice": (1,)}, {"slot": "green"}, {"slot": None}])
def test_a_presentation_with_a_bad_zone_or_notice_draws_nothing(monkeypatch, clean, bad):
  real = api.ui_present
  monkeypatch.setattr(api, "ui_present", lambda status, screen: replace(real(status, screen), **bad))
  assert render_onroad(clean.rl) == (0, 0)
  assert hud_draw(lambda sm, now: sides_of("calibrating_done", 3.0)) == 0


@pytest.mark.parametrize("zone", ["free", "green", None])
def test_a_status_with_a_bad_zone_is_no_status(monkeypatch, clean, zone):
  left, right = sides_of("calibrating_done", 3.0)
  monkeypatch.setattr(api, "ui_sides", lambda *a: (replace(left, zone=zone), right))
  assert pod_gateway.sides(object(), None, 0) == ()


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


# ---- time budget: pod code must not slow the stock frame
def test_a_slow_pod_function_costs_the_frame_a_bounded_time(monkeypatch, clean):
  import time
  monkeypatch.setattr(pod_gateway, "BUDGET_S", 0.005)
  monkeypatch.setattr(pod_gateway, "BACKOFF_S", 1000.0)          # no probe inside this test, however slowly it runs (the probe: the next test)
  reached = []
  monkeypatch.setattr(api, "ui_present", lambda *a, **k: reached.append(1) or time.sleep(0.05))          # 10 x the budget on every call
  frames = []
  for _ in range(60):
    t0 = time.perf_counter()
    render_onroad(clean.rl)                                                         # 2 profiles x 2 sides = 4 calls per render
    frames.append(time.perf_counter() - t0)
  slow_calls, skipped = pod_gateway.budget_counts()["ui_present"]
  assert slow_calls == pod_gateway.STRIKES and skipped >= 60 * 4 - pod_gateway.STRIKES      # three slow calls, every later one skipped
  assert len(reached) == pod_gateway.STRIKES, len(reached)          # the bound itself: the stalling function ran 3 times, not 240
  # Wall time, against a gateway that is itself slow while skipping: a loaded machine holds up single frames, not a quarter of them.
  assert sorted(frames)[len(frames) * 3 // 4] < 0.05, sorted(frames)[len(frames) * 3 // 4]
  assert sorted(frames)[len(frames) // 2] < 0.005, sorted(frames)[len(frames) // 2]
  assert sum(frames) < 6.0, sum(frames)                             # unbudgeted: 60 x 4 x 50 ms = 12 s
  assert len(clean.sent) <= 2


def test_the_back_off_ends_with_one_probe(monkeypatch, clean):
  now = [100.0]
  monkeypatch.setattr(pod_gateway, "_clock", lambda: now[0])
  calls = []

  def slow_then_fast(*a, **k):
    calls.append(now[0])
    now[0] += 0.05 if len(calls) <= 5 else 0.0001                                   # the fake clock moves by the call's own duration
    return None
  monkeypatch.setattr(api, "ui_present", slow_then_fast)
  st = state_for("calibrating_done", 3.0, "large").pod_sides[0]
  for _ in range(10):
    pod_gateway.present(st, "large")
  assert len(calls) == pod_gateway.STRIKES, "after the strikes the function is not called during the back-off"
  now[0] += pod_gateway.BACKOFF_S + 1
  pod_gateway.present(st, "large")                                                   # the probe: slow again (4th slow call) -> straight back into the back-off
  assert len(calls) == pod_gateway.STRIKES + 1
  pod_gateway.present(st, "large")
  assert len(calls) == pod_gateway.STRIKES + 1
  now[0] += pod_gateway.BACKOFF_S + 1
  pod_gateway.present(st, "large")                                                   # 5th: slow; then the probe after the next back-off is fast
  now[0] += pod_gateway.BACKOFF_S + 1
  pod_gateway.present(st, "large")
  pod_gateway.present(st, "large")
  assert len(calls) == pod_gateway.STRIKES + 4, "a fast probe ends the back-off for good"


def test_normal_calls_stay_far_under_the_budget(monkeypatch, clean):
  import gc
  import time
  st = state_for("calibrating_done", 3.0, "large").pod_sides[0]
  # The gateway's own cost, not the machine's load: the budget runs on this thread's CPU time, so a call during which the scheduler ran something
  # else is not "over budget". Blocking (which costs no CPU time) is what the median of the wall times catches.
  monkeypatch.setattr(pod_gateway, "_clock", time.thread_time)
  wall = []
  gc.collect()
  gc.disable()          # a full collection of the whole test process is not the gateway's cost
  try:
    c0 = time.thread_time()
    for _ in range(2000):
      t0 = time.perf_counter()
      pod_gateway.present(st, "large")
      pod_gateway.texts()
      wall.append((time.perf_counter() - t0) / 2)
    cpu_per_call = (time.thread_time() - c0) / 4000
  finally:
    gc.enable()
  assert cpu_per_call < pod_gateway.BUDGET_S / 20, cpu_per_call
  assert sorted(wall)[len(wall) // 2] < pod_gateway.BUDGET_S / 20, sorted(wall)[len(wall) // 2]
  assert sorted(wall)[len(wall) * 99 // 100] < pod_gateway.BUDGET_S / 5, sorted(wall)[len(wall) * 99 // 100]
  assert pod_gateway.budget_counts()["ui_present"] == (0, 0)
  assert pod_gateway.budget_counts()["ui_texts"] == (0, 0)


# ---- pods switched ON: a broken display reads "unavailable", never blank
class Saved:
  """Params stand-in: the stored side-pod preference is one file."""

  def __init__(self, path):
    self.path = path

  def get_param_path(self, key):
    assert key == "SidePodPreferences"
    return str(self.path)


def saved(tmp_path, enabled):
  path = tmp_path / "SidePodPreferences"
  path.write_bytes(preferences.encode(preferences.Preferences(enabled=enabled)))
  return Saved(path)


AMBER = (204, 150, 56, 255)
GRAY = (140, 140, 140, 255)


def break_display(monkeypatch, how):
  if how == "package unimportable":
    monkeypatch.setattr(pod_isolation, "API_MODULE", "openpilot.starpilot.sidepod.no_such_module")
  elif how in ("live source raises", "sides raises", "present raises"):
    monkeypatch.setattr(api, {"live source raises": "ui_live_source", "sides raises": "ui_sides", "present raises": "ui_present"}[how], raising)
  elif how == "sides wrong type":
    monkeypatch.setattr(api, "ui_sides", lambda *a: [object()])
  elif how == "sides empty while on":
    monkeypatch.setattr(api, "ui_sides", lambda *a: ())
  elif how == "present wrong type":
    monkeypatch.setattr(api, "ui_present", lambda *a: "junk")
  elif how == "present nothing":
    monkeypatch.setattr(api, "ui_present", lambda *a: None)
  else:                                   # too slow: the gateway stops calling after STRIKES slow calls
    import time
    monkeypatch.setattr(pod_gateway, "BUDGET_S", 0.0005)
    monkeypatch.setattr(pod_gateway, "BACKOFF_S", 1000.0)
    real = api.ui_sides
    monkeypatch.setattr(api, "ui_sides", lambda *a: time.sleep(0.005) or real(*a))


BREAKS = ("package unimportable", "live source raises", "sides raises", "sides wrong type", "sides empty while on", "present raises",
          "present wrong type", "present nothing", "too slow")


def surfaces(clean, params, tmp_path, event="preLaneChangeLeft"):
  """The live path of the three drawing surfaces, as the stock code runs it -> {name: draw calls}"""
  sm = NS(seen={}, logMonoTime={})
  ui = NS(params=params, sm=sm, replay_clock=None)
  session = NS(adapter=NS(ui_state=ui))
  source = pod_gateway.live_source(params)
  if source is not None:
    session.pod_source = source
  for _ in range(pod_gateway.STRIKES + 2):
    onroad = widget.update_pod_sides(session, state_snapshot(), onroad=True, now_ns=10**12).onroad
  out = {}
  for profile in ("large", "compact"):
    clean.rl.calls.clear()
    widget.render_pod_calibration(Fonts(), onroad, profile)
    out[profile] = list(clean.rl.calls)
  clean.rl.calls.clear()
  widget.render_lane_change_tile(replace(onroad, alert=OnroadAlert("", "", AlertSize.SMALL, alert_type=f"{event}/warning")), "left")
  out["tile"] = list(clean.rl.calls)
  h = beh.BirdsEyeHud.__new__(beh.BirdsEyeHud)
  h.rl = Rl()
  h.text = NS(measure=lambda t, s: (10, 10), draw=lambda *a: None)
  h._pods = lambda s, now: pod_gateway.sides(source, s, now)
  h._fitted = lambda line, a, b: (10, 10, 10)
  h._draw_pods(sm, 1920, 1080, 10**12)
  out["starport"] = list(h.rl.calls)
  return out


def state_snapshot():
  return Snapshot(OnroadState(False, True, 0, None, SpeedLimitObservation(), customization=default_document()))


@dataclass(frozen=True)
class Snapshot:
  onroad: object


def amber(calls):
  return [c for c in calls if AMBER in c[1]]


def bodies(calls):
  """the fill colour of each icon body (rounded rectangle) drawn"""
  return [c[1][-1] for c in calls if c[0] == "draw_rectangle_rounded"]


def tiles(calls):
  """the muted-amber "unavailable" tiles drawn: a plate with amber lines on it"""
  plates = [c for c in calls if c[0] == "draw_rectangle_rec" and c[1][-1] == pod_icon.ZONE_PLATE]
  return len(plates) if amber(calls) else 0


@pytest.mark.parametrize("how", BREAKS)
def test_with_pods_on_a_broken_display_draws_the_unavailable_pair(monkeypatch, clean, tmp_path, how):
  break_display(monkeypatch, how)
  out = surfaces(clean, saved(tmp_path, True), tmp_path)
  for name in ("large", "compact", "starport"):
    assert bodies(out[name]) == [GRAY, GRAY], (name, how)      # one pair, both halves the gray icon
    assert tiles(out[name]) == 2, (name, how)                  # each with its amber "unavailable" tile
  assert amber(out["tile"]), how                               # the lane-change tile of the signalled side


@pytest.mark.parametrize("how", BREAKS)
@pytest.mark.parametrize("stored", ["off", "absent"])
def test_with_pods_off_a_broken_display_draws_nothing(monkeypatch, clean, tmp_path, how, stored):
  break_display(monkeypatch, how)
  params = saved(tmp_path, False) if stored == "off" else Saved(tmp_path / "nothing")
  if how == "present raises" or how == "present wrong type" or how == "present nothing":
    monkeypatch.setattr(api, "ui_sides", lambda *a: ())           # off: the pod code itself answers no statuses
  out = surfaces(clean, params, tmp_path)
  assert all(calls == [] for calls in out.values()), (how, {k: len(v) for k, v in out.items()})


def test_the_unavailable_pair_is_drawn_without_calling_any_pod_code(monkeypatch, clean, tmp_path):
  reached = []
  for name in NAMES:
    monkeypatch.setattr(api, name, lambda *a, _n=name, **k: reached.append(_n))
  state = replace(state_snapshot().onroad, pod_sides=pod_gateway.UNAVAILABLE)
  for profile in ("large", "compact"):
    clean.rl.calls.clear()
    widget.render_pod_calibration(Fonts(), state, profile)
    assert bodies(clean.rl.calls) == [GRAY, GRAY] and tiles(clean.rl.calls) == 2
  assert hud_draw(lambda s, now: pod_gateway.UNAVAILABLE) > 0
  assert reached == []


@pytest.mark.parametrize("profile", ["large", "compact", "starport"])
def test_the_unavailable_pair_looks_exactly_like_an_unknown_side_of_a_working_pod(clean, profile):
  """no new drawing for a fault (owner: the icon colours are fixed): call for call the same as a calibrated pod whose zones have no verdict"""
  unseen = tracks_message(left="unknown", right="unknown", left_reason="noEvidence", right_reason="noEvidence")
  working = run([link_pod(), link_pod("right", 1)], [cal_pod(), cal_pod("right", 1)], unseen)
  assert [(s.colour, s.row, s.zone) for s in working] == [("gray", 21, "unavailable")] * 2

  def draw(sides):
    if profile == "starport":
      h = beh.BirdsEyeHud.__new__(beh.BirdsEyeHud)
      h.rl = Rl()
      h.text = NS(measure=lambda t, s: (10, 10), draw=lambda *a: None)
      h._pods = lambda s, now: sides
      h._fitted = lambda line, a, b: (10, 10, 10)
      h._draw_pods(None, 1920, 1080, 0)
      return list(h.rl.calls)
    clean.rl.calls.clear()
    widget.render_pod_calibration(Fonts(), replace(state_snapshot().onroad, pod_sides=sides), profile)
    return list(clean.rl.calls)
  assert draw(pod_gateway.UNAVAILABLE) == draw(working) != []


# the outer safety nets: whatever gets past the gateway itself still must not leave a side blank while the pods are on
@pytest.mark.parametrize("enabled", [True, False])
def test_a_starport_source_that_raises_draws_the_unavailable_pair_while_the_pods_are_on(clean, tmp_path, enabled):
  pod_gateway.live_source(saved(tmp_path, enabled))
  expected = hud_draw(lambda sm, now: pod_gateway.UNAVAILABLE) if enabled else 0
  assert hud_draw(raising) == expected
  assert (expected > 0) is enabled
  assert any("birds_eye_hud._draw_pods" in text for text in clean.sent)


@pytest.mark.parametrize("enabled", [True, False])
def test_a_gateway_that_raises_in_the_road_view_shows_unavailable_while_the_pods_are_on(monkeypatch, clean, tmp_path, enabled):
  params = saved(tmp_path, enabled)
  session = NS(adapter=NS(ui_state=NS(params=params, sm=NS(seen={}, logMonoTime={}), replay_clock=None)))
  snapshot = state_snapshot()
  snapshot = replace(snapshot, onroad=replace(snapshot.onroad, pod_sides=sides_of("calibrating_done", 3.0)))     # an older picture
  pod_gateway.live_source(params)
  monkeypatch.setattr(pod_gateway, "sides", raising)
  got = widget.update_pod_sides(session, snapshot, onroad=True, now_ns=10**12)
  if enabled:
    assert got.onroad.pod_sides == pod_gateway.UNAVAILABLE
  else:
    assert got is snapshot
  assert any("update_pod_sides" in text for text in clean.sent)


def test_a_broken_stored_preference_keeps_what_was_last_known(monkeypatch, clean, tmp_path):
  params = saved(tmp_path, True)
  pod_gateway.live_source(params)
  assert pod_gateway.pods_enabled()
  params.path.write_bytes(b"{broken")
  pod_gateway._setting["read_at"] = None
  assert pod_gateway.pods_enabled()
