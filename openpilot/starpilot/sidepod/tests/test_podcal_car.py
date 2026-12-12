"""Car table of the pod calibration (design 3.6): shipped file, strict loader, priors, padded zone edges."""
import copy
import json
import math

import pytest

from openpilot.starpilot.sidepod.podcal import car

LISTED = {"frontEdgeFromFrontAxleM": 0.85, "rearEdgeFromRearAxleM": 1.00, "bodyWidthAtPodM": 1.80, "source": "tape", "version": 1}
GENERIC = {"frontEdgeFromFrontAxleM": 0.90, "frontEdgeStdM": 0.12, "rearEdgeFromRearAxleM": 1.05, "rearEdgeStdM": 0.15,
           "bodyWidthAtPodM": 1.84, "bodyWidthStdM": 0.12, "source": "assumed", "version": 1}


def _table(**cars):
  return car.parse({"generic": GENERIC, **cars})


def test_shipped_file_has_generic_and_one_placeholder_with_nulls():
  doc = json.load(open(car.DEFAULT_PATH))
  assert set(doc) == {"generic", "TO_FILL_OWNER_CAR_FINGERPRINT"}
  ph = doc["TO_FILL_OWNER_CAR_FINGERPRINT"]
  assert ph["frontEdgeFromFrontAxleM"] is None and ph["rearEdgeFromRearAxleM"] is None and ph["bodyWidthAtPodM"] is None
  assert ph["source"] == "to fill"
  g = doc["generic"]
  assert (g["frontEdgeFromFrontAxleM"], g["frontEdgeStdM"], g["rearEdgeFromRearAxleM"], g["rearEdgeStdM"], g["bodyWidthAtPodM"],
          g["bodyWidthStdM"]) == (0.90, 0.12, 1.05, 0.15, 1.84, 0.12)


def test_placeholder_loads_as_unlisted_with_a_reason():
  t = car.load()
  assert not t.file_reason and not t.cars and t.reasons == {"TO_FILL_OWNER_CAR_FINGERPRINT": "to fill"}
  p = car.priors(t, "TO_FILL_OWNER_CAR_FINGERPRINT", 2.8)
  assert not p.listed and p.reason == "to fill"
  assert (p.y_half_m, p.y_std_m, p.front_edge_m, p.front_std_m, p.rear_edge_m, p.rear_std_m) == pytest.approx((0.92, 0.06, 0.90, 0.12, 1.05, 0.15))


def test_generic_priors_and_padded_zone_edges():
  p = car.priors(car.load(), "SOME CAR", 2.7)
  assert not p.listed and p.reason == "not in the table"
  assert (p.x_m, p.x_std_m, p.height_m, p.height_std_m) == (2.7, 0.30, 0.90, 0.10)
  z = p.zone_edges()
  assert z.ego_front == pytest.approx(2.7 + 0.90 + 0.12)         # extended by its sigma: errs toward occupied
  assert z.ego_rear == pytest.approx(-(1.05 + 0.15))
  assert z.ego_half_width == pytest.approx(0.92 - 0.06) and z.lat_max_extra == pytest.approx(0.12)


def test_listed_car_gets_small_sigmas_and_less_padding():
  t = _table(CAR=LISTED)
  p = car.priors(t, "CAR", 2.6)
  assert p.listed and p.reason == "" and p.source == "tape"
  assert (p.y_half_m, p.y_std_m, p.front_std_m, p.rear_std_m) == pytest.approx((0.90, 0.03, 0.03, 0.03))
  assert (p.x_m, p.x_std_m, p.height_std_m) == (2.6, 0.30, 0.10)           # position x and height priors do not change
  z = p.zone_edges()
  assert z.ego_front == pytest.approx(2.6 + 0.85 + 0.03) and z.ego_rear == pytest.approx(-1.03) and z.ego_half_width == pytest.approx(0.87)


@pytest.mark.parametrize("mutate", [
  lambda e: e.pop("source"), lambda e: e.update(extra=1), lambda e: e.update(version=2), lambda e: e.update(version=True),
  lambda e: e.update(source=""), lambda e: e.update(frontEdgeFromFrontAxleM=-0.5), lambda e: e.update(rearEdgeFromRearAxleM=99.0),
  lambda e: e.update(bodyWidthAtPodM=float("nan")), lambda e: e.update(bodyWidthAtPodM="1.8"), lambda e: e.update(bodyWidthAtPodM=None),
  lambda e: e.update(frontEdgeFromFrontAxleM=True), lambda e: e.update(rearEdgeFromRearAxleM=math.inf)])
def test_malformed_entry_falls_back_to_generic_with_a_reason(mutate):
  e = copy.deepcopy(LISTED)
  mutate(e)
  t = _table(CAR=e)
  assert "CAR" not in t.cars and "CAR" in t.reasons
  p = car.priors(t, "CAR", 2.7)
  assert not p.listed and p.reason == t.reasons["CAR"] and p.reason
  assert (p.front_edge_m, p.y_half_m) == (0.90, 0.92)


def test_malformed_generic_or_file_uses_the_builtin_generic():
  bad = dict(GENERIC, bodyWidthStdM=-1.0)
  t = car.parse({"generic": bad, "CAR": LISTED})
  assert t.file_reason.startswith("generic entry") and t.generic.width_m == 1.84        # built-in generic stays; the car entry is judged alone
  assert car.priors(t, "OTHER", 2.7).reason == "not in the table"
  for doc in (None, [], "x", 3, {"CAR": LISTED}):
    t = car.parse(doc)
    assert t.file_reason and t.generic.width_m == 1.84
    assert car.priors(t, "CAR", 2.7).reason


def test_load_never_raises(tmp_path):
  assert car.load(str(tmp_path / "missing.json")).file_reason.startswith("unreadable")
  for raw in (b"", b"{", b"\xff\xfe", b"[1]", b"x" * (car.MAX_BYTES + 1)):
    p = tmp_path / "c.json"
    p.write_bytes(raw)
    t = car.load(str(p))
    assert t.file_reason and t.generic.front_edge_m == 0.90


def test_garbage_fingerprint_and_wheelbase():
  t = _table(CAR=LISTED)
  for fp in (None, 3, "", b"CAR"):
    p = car.priors(t, fp, 2.7)
    assert not p.listed and p.reason == "no car fingerprint"
  for wb in (None, float("nan"), -1.0, 0.0, 9.0, "2.7", True):
    p = car.priors(t, "CAR", wb)
    assert p.wheelbase_m == car.GENERIC_WHEELBASE_M and p.x_std_m == car.GENERIC_WHEELBASE_STD_M
    assert math.isfinite(p.zone_edges().ego_front)
