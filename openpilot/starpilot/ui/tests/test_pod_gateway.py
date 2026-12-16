"""The UI's door to the pod display code gives the declared defaults when the pod code is absent or broken (upload isolation: a pod fault never reaches
a stock UI process)."""
from types import SimpleNamespace

import pytest

from openpilot.common import pod_isolation
from openpilot.starpilot.ui import onroad_pod_calibration, pod_gateway, sidepod_owner


@pytest.fixture(params=["missing", "raises"])
def broken(request, monkeypatch):
  monkeypatch.setattr(pod_isolation, "report", lambda *a, **k: None)
  if request.param == "missing":
    monkeypatch.setattr(pod_isolation, "API_MODULE", "openpilot.starpilot.sidepod.no_such_module")
  else:
    import openpilot.starpilot.sidepod.stock_api as api

    def boom(*a, **k):
      raise RuntimeError("pod bug")
    for name in ("ui_live_source", "ui_sides", "ui_present", "ui_texts", "ui_saved_pods", "ui_settings_input"):
      monkeypatch.setattr(api, name, boom)
  pod_gateway._fns.clear()
  pod_gateway._budget.clear()
  yield
  pod_gateway._fns.clear()
  pod_gateway._budget.clear()


def test_every_gateway_call_answers_its_default(broken):
  assert pod_gateway.live_source(object()) is None
  assert pod_gateway.sides(None, None, 0) == ()
  assert pod_gateway.sides(object(), None, 0) == ()
  assert pod_gateway.present(object(), "compact") is None
  assert pod_gateway.texts() == {}
  assert pod_gateway.saved_pods(object()) == ()
  assert pod_gateway.settings_input(object(), None, None, 0) is None


def test_the_settings_owner_and_the_on_road_updater_survive_a_broken_pod_package(broken):
  ui = SimpleNamespace(params=object(), sm=object())
  assert sidepod_owner.SidePodOwner(ui).rows(0) == ()
  session = SimpleNamespace(adapter=SimpleNamespace(ui_state=ui))
  snapshot = SimpleNamespace(onroad=SimpleNamespace(pod_sides=()))
  assert onroad_pod_calibration.update_pod_sides(session, snapshot, onroad=True, now_ns=0) is snapshot
