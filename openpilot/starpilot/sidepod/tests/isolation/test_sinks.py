"""Fast, in-process proofs of the sink edits (design P4): each stock sink with the pod and without it, no world needed.
The world tests (test_world.py) prove the same cuts end to end with the real processes; these run in seconds and are what the mutation gate runs first.
"""
import re
import subprocess
import sys
import types
from pathlib import Path
from types import SimpleNamespace

import pytest

from openpilot.common import pod_isolation as iso
from openpilot.common.basedir import BASEDIR

OP = Path(BASEDIR) / "openpilot"


# ------------------------------------------------------------------------------------------------------------------ hw.py / hw.h
def test_swaglog_ipc_switches_on_the_marker_python(monkeypatch):
  from openpilot.common.hardware.hw import Paths
  monkeypatch.setenv("OPENPILOT_PREFIX", "-unit")
  monkeypatch.delenv(iso.POD_ENV, raising=False)
  assert Paths.swaglog_ipc() == "/tmp/logmessage-unit"
  monkeypatch.setenv(iso.POD_ENV, "1")
  assert Paths.swaglog_ipc() == "/tmp/podlogmessage-unit" == iso.pod_log_ipc()


def test_swaglog_ipc_switches_on_the_marker_cpp():
  """hw.h cannot be run without a build: it must read the same marker name and base from the generated header, and fall back to the stock socket."""
  text = (OP / "common/hardware/hw.h").read_text()
  body = text[text.index("swaglog_ipc()"):]
  body = body[:body.index("}")]
  assert "pod_isolation_gen::kEnv" in body and "pod_isolation_gen::kLogIpcBase" in body and '"/tmp/logmessage"' in body
  gen = (OP / "common/pod_isolation_gen.h").read_text()
  assert f'kEnv = "{iso.POD_ENV}"' in gen.replace("[]", "") and iso.POD_LOG_IPC_BASE in gen


# ------------------------------------------------------------------------------------------------------------------------ usb.py
def make_usb(tmp_path, devices):
  for name, (vid, pid, mfr, prod) in devices.items():
    d = tmp_path / name
    d.mkdir()
    for fn, val in (("idVendor", f"{vid:04x}"), ("idProduct", f"{pid:04x}"), ("manufacturer", mfr), ("product", prod), ("busnum", "1"),
                    ("devnum", "2"), ("speed", "480")):
      (d / fn).write_text(val + "\n")


@pytest.mark.parametrize("pod", [(0x2207, 0x0020, "x", "y"), (0xBEEF, 0x0001, "pppilot", "pppilot side pod"), (0x2207, 0x0020, "pppilot", "pppilot side pod")])
def test_usb_state_hides_a_pod_by_ids_or_strings(tmp_path, monkeypatch, pod):
  from openpilot.common.hardware import usb
  make_usb(tmp_path, {"1-1": (0x2109, 0x2817, "VIA Labs, Inc.", "USB2.0 Hub"), "1-1.2": pod, "1-1.5": (0xADD1, 0x0001, "comma.ai", "STOCKCANARY_usb")})
  monkeypatch.setattr(usb, "USB_DEVICES_PATH", tmp_path)
  monkeypatch.setattr(usb, "TYPEC_CC_ORIENTATION_PATH", tmp_path / "none")
  products = [d["product"] for d in usb.get_usb_state()]
  assert products == ["USB2.0 Hub", "STOCKCANARY_usb"], products


def test_usb_ids_alone_or_strings_alone_still_hide_the_pod(monkeypatch):
  """The registry must not depend on one of the two (a production device may drop either): removing the ids, or the strings, still hides it."""
  monkeypatch.setattr(iso, "POD_USB_IDS", ())
  assert iso.is_pod_usb(0x2207, 0x0020, "", "pppilot side pod") and not iso.is_pod_usb(0x2207, 0x0020, "", "")
  monkeypatch.setattr(iso, "POD_USB_IDS", ((0x2207, 0x0020),))
  monkeypatch.setattr(iso, "POD_USB_STRINGS", ())
  assert iso.is_pod_usb(0x2207, 0x0020, "", "") and not iso.is_pod_usb(1, 2, "", "pppilot side pod")


# --------------------------------------------------------------------------------------------------------------------- sentry.py
def test_sentry_capture_exception_stores_a_pod_exception_and_sends_nothing(tmp_path, monkeypatch):
  from openpilot.system import sentry
  monkeypatch.setenv("LOG_ROOT", str(tmp_path / "stock"))
  monkeypatch.setenv("POD_LOG_ROOT", str(tmp_path / "pod"))
  calls = []
  monkeypatch.setattr(sentry, "sdk", types.SimpleNamespace(
    new_scope=lambda: _Scope(), capture_exception=lambda e: calls.append(e)))
  monkeypatch.setenv(iso.POD_ENV, "1")
  try:
    raise RuntimeError("pod fault")
  except RuntimeError as e:
    sentry.capture_exception(e)
  assert calls == [] and not (tmp_path / "stock").exists() and len(list((tmp_path / "pod" / "crash").iterdir())) == 1
  monkeypatch.delenv(iso.POD_ENV)
  try:
    exec(compile("raise RuntimeError('stock fault')", "/data/openpilot/openpilot/selfdrive/stock.py", "exec"), {})
  except RuntimeError as e:
    sentry.capture_exception(e.with_traceback(None))
  assert len(calls) == 1 and (tmp_path / "stock" / "crash").exists(), "a stock exception keeps its stock handling"


class _Scope:
  def __enter__(self):
    return self

  def __exit__(self, *a):
    return False

  def add_attachment(self, **kw):
    pass


def test_sentry_init_refuses_a_pod_process(monkeypatch):
  from openpilot.system import sentry
  monkeypatch.setattr(sentry, "PC", False)
  monkeypatch.setenv(iso.POD_ENV, "1")
  monkeypatch.setattr(sentry, "_load_sdk", lambda: pytest.fail("a pod process must not load the SDK"))
  assert sentry.init() is False


# ------------------------------------------------------------------------------------------------------------------------ athenad
def test_athena_get_message_refuses_every_pod_service_and_accepts_the_rest():
  from openpilot.cereal.services import POD_SERVICES, SERVICE_LIST
  from openpilot.system.athena import athenad
  for s in SERVICE_LIST:
    try:
      athenad.dispatcher["getMessage"](s, 0)
      refused = False
    except TypeError:
      refused = True
    except Exception:  # noqa: BLE001 - an accepted service may fail to read from a queue nobody publishes to
      refused = False
    assert refused == (s in POD_SERVICES), s


def test_athena_every_method_is_called_or_exempt():
  from openpilot.system.athena import athenad
  from openpilot.starpilot.sidepod.tests.isolation.test_world import ATHENA_EXEMPT, ATHENA_NO_ARG
  methods = set(athenad.dispatcher)
  assert not methods - set(ATHENA_NO_ARG) - set(ATHENA_EXEMPT), f"new athenad method without a proof entry (S13): {sorted(methods - set(ATHENA_NO_ARG) - set(ATHENA_EXEMPT))}"


# ---------------------------------------------------------------------------------------------------------------- analytics (Q4)
def test_analytics_skips_the_pod_settings_and_keeps_stock_ones():
  from openpilot.starpilot.analytics import settings
  def row(key):
    return SimpleNamespace(key=key, page="", actions=(), choices=("Off", "On"), default_value="Off", value="On", minimum=0.0, maximum=0.0, step=0.0)
  fields = settings._fields([("hub", row("StockToggle")), ("hub", row("SidePodImuOnlyZones"))])
  assert any("StockToggle" in k for k in fields) and not any("SidePod" in k for k in fields)


# ------------------------------------------------------------------------------------------------- the sink edits keep their pod calls
SINK_CALLS = {
  "system/sentry.py": ("pod_isolation.take_exception(exc)", "pod_isolation.is_pod_process()"),
  "system/tombstoned.py": ("pod_isolation.take_tombstone(fn)",),
  "system/proclogd.py": ("pod_isolation.pid_is_pod(",),
  "common/hardware/usb.py": ("pod_isolation.is_pod_usb(",),
  "system/athena/athenad.py": ("s not in POD_SERVICES",),
  "system/loggerd/logger.cc": ("pod_isolation::is_pod_param(",),
  "system/loggerd/bootlog.cc": ("pod_isolation::scrub(kv.second, pod_serials)", "pod_isolation::scrub(util::check_output(", ", pod_serials)", 'pod_isolation::scrub(util::read_file("/tmp/launch_log"), pod_serials)',
                              "pod_isolation::read_known_serials("),   # check 3: the scrub gets the serials the pod side has seen (stronger than the call alone)
  "system/manager/manager.py": ('pod_isolation.call("manager_tick"', 'pod_isolation.call("manager_stop"'),
  "selfdrive/modeld/modeld.py": ('pod_isolation.resolve("blindspot_sample"', "pod_blindspot=pod_blindspot_sample("),   # review 2: resolved at init, not called by name per frame
  "starpilot/analytics/settings.py": ("pod_isolation.is_pod_param(",),
}


@pytest.mark.parametrize("path", sorted(SINK_CALLS))
def test_every_sink_keeps_its_pod_calls(path):
  text = (OP / path).read_text()
  assert [c for c in SINK_CALLS[path] if c not in text] == []


def test_a_sink_edit_is_small_and_marked():
  """Design section 10: every stock edit is at most about 5 lines and carries the SIDEPOD mark; the logic is in the pod module."""
  for path in SINK_CALLS:
    marked = [ln for ln in (OP / path).read_text().splitlines() if "SIDEPOD" in ln]
    assert marked, f"{path}: no SIDEPOD mark"
    assert len(marked) <= 8, f"{path}: {len(marked)} marked lines"
