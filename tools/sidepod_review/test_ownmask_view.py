"""The own-car layer of the review tool: the service's own outline and rule (ownmask.py)."""
import os
import sys
from types import SimpleNamespace as NS

sys.dont_write_bytecode = True
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import numpy as np
import layers
import record
import runs
from openpilot.starpilot.sidepod import calibration, ownmask
from test_layers import calibration_doc


def rec():
  cal = calibration.parse(calibration_doc())
  r = object.__new__(record.Rec)
  r.models, r.side, r.ego_front, r.ego_rear, r._own = {"front": cal.cameras[0], "rear": cal.cameras[1]}, "left", 3.60, -1.00, {}
  return r


def pixel(own, x, y):
  d = own.R.T @ (np.array([x, y, 0.0]) - own.p)
  return own.model.ray_to_pixel(d / np.linalg.norm(d))


def box(own, x, y):
  uv = [pixel(own, x + a, y + b) for a, b in ((1, -0.6), (1, 0.6), (-1, 0.6), (-1, -0.6), (0, 0))]
  return [float(u) for u, _ in uv], [float(v) for _, v in uv]


def draw(r, dets):
  c = layers.Canvas()
  layers.layer_own_mask(c, dict(own=r.own_car("rear"), det=dets, circle=None, edge_mask=True), layers.CamView(r.models["rear"]))
  return c.cmds


def test_outline_and_ignored_box_drawn_with_the_services_rule():
  r = rec()
  own = r.own_car("rear")[0]
  assert isinstance(own, ownmask.OwnCar) and own.front_bumper_x is None and own.rear_bumper_x == -1.00
  assert r.own_car("front")[0].front_bumper_x == 3.60 and r.own_car("front")[0].rear_bumper_x is None
  assert r.own_car("rear")[2]                                                              # the rear edge line
  dets = [("car", 0.9, *box(own, -0.5, 1.1)), ("car", 0.9, *box(own, -0.5, 2.9))]
  cmds = draw(r, dets)
  assert any(c[0] == "line" and c[2] == layers.C_OWN and c[3] == 6 for c in cmds)          # the outline
  assert [c[3] for c in cmds if c[0] == "text"].count("ON OUR CAR") == 1
  assert any(c[0] == "text" and c[3].endswith("1 box ignored") for c in cmds)


def test_no_calibration_nothing_drawn():
  r = rec()
  r.models = {}
  c = layers.Canvas()
  layers.layer_own_mask(c, dict(own=r.own_car("rear"), det=[], circle=None, edge_mask=True), NS())
  assert not c.cmds


def test_layer_is_a_toggle_on_the_camera_panes():
  layer = next(x for x in layers.LAYERS if x["name"] == "own_mask")
  assert layer["panes"] == ["front", "rear"] and layer["default"]


def test_stored_run_without_the_setting_is_rule_off():
  r = rec()
  assert layers.own_car_of(r, "rear", None) is not None
  assert layers.own_car_of(r, "rear", {}) is None and layers.own_car_of(r, "rear", {"own_mask": False}) is None
  got = layers.own_car_of(r, "rear", {"own_mask": True, "own_car_bumper_x": 3.70, "own_car_rear_x": -0.95})
  assert got[0].rear_bumper_x == -0.95
  old = {"settings": {"comma_lanes": True, "edge_mask": True, "own_car": True}, "calibration_name": "cal.json"}
  assert "boxes on our car not ignored" in runs.label(old)
