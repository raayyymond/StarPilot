"""Deterministic frames for the preference-off identity proof. ./dev python this.py KIND OUTDIR  (KIND large|compact|starport; env POD=gray adds an enabled-not-detected pod state)"""
import hashlib, json, os, sys
from dataclasses import replace
from pathlib import Path

os.environ["SCALE"] = "1"      # without it preview_shell opens and closes a 1x1 window for the auto scale and the second init_window segfaults
sys.path.insert(0, os.getcwd())
kind, out = sys.argv[1], Path(sys.argv[2])
out.mkdir(parents=True, exist_ok=True)
pod = os.environ.get("POD")
from openpilot.starpilot.ui.raylib import rl
from openpilot.starpilot.ui.presentation import BitmapFonts, Profile, default_font_directory
report = {}
WALL = 1_700_000_000.0     # the StarPort clock text is drawn from the wall clock: fixed, so a differing frame is never the time


def sides():
  from openpilot.starpilot.sidepod import calibration_display as D
  from openpilot.tools.simhil import pods
  messages = pods.messages_at(pod, 3.0)
  stamp = max((m.logMonoTime for m in messages.values()), default=1)
  observed = {k: D.Observed(getattr(m, k), m.logMonoTime) for k, m in messages.items()}
  return D.sides(pods.SCENES[pod](3.0).enabled, observed.get("podLinkState"), observed.get("podCalibration"), observed.get("podTracks"), stamp,
                 *([D.blindspot.boot_ns()] if pod != "gray" else []))


def grab(name, width, height):
  image = rl.load_image_from_screen()
  rl.image_format(image, rl.PixelFormat.PIXELFORMAT_UNCOMPRESSED_R8G8B8A8)
  rl.export_image(image, str(out / f"{name}.png"))
  report[name] = hashlib.sha256(bytes(image.data[:width * height * 4])).hexdigest()
  rl.unload_image(image)


def lane_change_frames(P, views_of):
  """the comma four's lane-change alerts, on a clock of their own (the arrow blinks and the alert fades in by time)"""
  from types import SimpleNamespace
  from openpilot.selfdrive.ui.mici.onroad import alert_renderer
  from openpilot.system.ui.lib.application import gui_app
  gui_app._load_fonts()                      # the lane-change alert takes its fonts and text scale from the app, as on the device
  gui_app._patch_text_functions()
  from openpilot.starpilot.ui.onroad_state import AlertSize, BorderSignals, OnroadAlert
  clock = [100.0]
  alert_renderer.time = SimpleNamespace(monotonic=lambda: clock[0])
  shown = P.reference_onroad
  for name, event, side, text1, text2 in (("left", "preLaneChangeLeft", "left", "Steer Left", "Confirm Lane Change"),
                                          ("right", "preLaneChangeRight", "right", "Steer Right", "Confirm Lane Change"),
                                          ("blocked", "laneChangeBlocked", "left", "Car Detected in Blindspot", "")):
    alert = OnroadAlert(AlertSize.MID, text1, text2, alert_type=f"{event}/warning")
    signals = BorderSignals(side == "left", side == "right", False, False)
    P.reference_onroad = lambda scene, a=alert, s=signals: replace(shown(scene), alert=a, border_signals=s, observed_ns=1_000_000_000)
    clock[0] = 100.0
    views = views_of()
    for _ in range(30):
      clock[0] += 1 / 60
      rl.begin_drawing()
      rl.clear_background(rl.BLACK)
      views.render("onroad_engaged_no_camera")
      rl.end_drawing()
    grab(f"compact_lane_{name}", W, H)
    views.close()


if kind == "starport":
  from collections import defaultdict
  import inspect
  from openpilot.selfdrive.ui.onroad.birds_eye_renderer import BirdsEyeRenderer, BitmapText
  from openpilot.starpilot.ui.preview_birds_eye import _fake_camera, synthetic_messages, PANEL
  from openpilot.starpilot.system.starport.birds_eye_hud import BirdsEyeHud
  from openpilot.starpilot.ui.torque_feedback import TorqueFeedback
  W, H = 1860, 1080

  class FakeSM:
    def __init__(self):
      self.seen = defaultdict(bool)

    def __getitem__(self, name):
      raise KeyError(name)
  rl.init_window(W, H, "ident")
  fonts = BitmapFonts(Profile.LARGE, default_font_directory())
  text = BitmapText(fonts)
  renderer = BirdsEyeRenderer(text=text)
  renderer.clock = lambda: 0.0
  model, radar, car = synthetic_messages()
  for _ in range(3):
    renderer.ingest(model, radar, car, engaged=True, experimental=False, allow_throttle=True)
  extra = {}
  if pod:
    s = sides()
    extra["pods"] = lambda sm, now_ns: s
  hud = BirdsEyeHud(rl, text, lambda: (FakeSM(), None), feedback=lambda sm, cp: TorqueFeedback(), clock=lambda: 0.0, wall_clock=lambda: WALL, **extra)
  for _ in range(3):
    rl.begin_drawing()
    rl.clear_background(rl.BLACK)
    _fake_camera()
    renderer.panel = True
    renderer.render(rl.Rectangle(*PANEL))
    hud.render(W, H)
    rl.end_drawing()
  grab("starport_birds_eye", W, H)
else:
  from openpilot.starpilot.ui import preview_shell as P
  profile = Profile.LARGE if kind == "large" else Profile.COMPACT
  W, H = profile.size
  rl.init_window(W, H, "ident")
  if pod:
    original = P.reference_onroad
    s = sides()
    P.reference_onroad = lambda scene: replace(original(scene), pod_sides=s)
  assets = Path(os.getcwd()) / "openpilot/selfdrive/assets"
  scenes = ("onroad_engaged_no_camera", "onroad_alert_small", "settings_system") if kind == "large" else ("onroad_engaged_no_camera", "onroad_alert_small", "settings")
  with BitmapFonts(profile, default_font_directory()) as fonts:
    views = P.ShellViews(profile, fonts, assets)
    for scene in scenes:
      for _ in range(18):
        rl.begin_drawing()
        rl.clear_background(rl.BLACK)
        views.render(scene)
        rl.end_drawing()
      grab(f"{kind}_{scene}", W, H)
    views.close()
    if kind == "compact":
      lane_change_frames(P, views_of=lambda: P.ShellViews(profile, fonts, assets))
(out / "report.json").write_text(json.dumps(report, indent=1))
print("done", kind, json.dumps(report), flush=True)
os._exit(0)
