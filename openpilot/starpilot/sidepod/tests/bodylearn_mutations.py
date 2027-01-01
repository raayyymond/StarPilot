"""Break the outline learner on purpose, one change at a time, in a copy of the tree (symlinks; the mutated file is a real copy), run its
tests there (those of the files that use the mutated module) and report which of them failed.  The unchanged tree is run first; when a test
fails there, nothing else is run.  Exit status 1 when a mutation is not caught or a test never fails.

  python openpilot/starpilot/sidepod/tests/bodylearn_mutations.py [name part ...]
"""
import os
from pathlib import Path
import re
import shutil
import subprocess
import sys
import tempfile

ROOT = Path(__file__).resolve().parents[4]
POD = "openpilot/starpilot/sidepod/"
LEARNER, CUT, RECORD, PARAMS = (f"bodylearn/{n}.py" for n in ("learner", "cut", "record", "params"))
TESTS = [f"{POD}tests/test_bodylearn_{n}.py" for n in ("static", "record", "cut", "learner", "daemon", "corners")]
DAEMON, STATUS, PUBLISH, VIDEO, SOURCE = "podoutlined.py", "podcal/outline_status.py", "outline_publish.py", "outline_video.py", "outline_source.py"
USED_BY = {RECORD: 2, CUT: 3, LEARNER: 4, PARAMS: 4, DAEMON: 5, STATUS: 5, PUBLISH: 5, VIDEO: 5, SOURCE: 5,     # how many of TESTS a mutated file needs
           "supervisor.py": 5}

# (name, file under the side-pod folder, old text (exactly once), new text).  old None: `new` is appended to the file, which may be new.
MUTATIONS = [
  # ---- the limits of the cut
  ("degree limit removed", CUT, "(a <= max(0.0, params.limit_deg - error)) & close", "close"),
  ("metre limit removed", CUT, "close = outside <= np.maximum(0.0, params.limit_m - r * math.sin(math.radians(error)))", "close = outside <= 1e9"),
  ("metre limit removed inside the plane", CUT, "car_side = (a <= 0) & ((el >= 0) | close)", "car_side = a <= 0"),
  ("horizon band removed", CUT, "beyond = (el < -params.horizon_deg) &", "beyond = (el < 0) &"),
  ("error not subtracted from the degree limit", CUT, "params.limit_deg - error)", "params.limit_deg)"),
  ("error not subtracted from the metre limit", CUT, "params.limit_m - r * math.sin(math.radians(error))", "params.limit_m"),
  ("range left out", CUT, "outside = sign * lens_y - half_width + r * np.sin", "outside = sign * lens_y - half_width + np.sin"),
  ("limits from the angles first seen", CUT, "a, el, bad, _ = geometry(model, side)",
   "a, el, bad, _ = globals().setdefault('_seen', {}).setdefault((model.cam, side, model.height, model.position), geometry(model, side))"),
  ("error not rounded up", CUT, "return math.ceil(error_deg / params.error_step_deg - 1e-9) * params.error_step_deg", "return error_deg"),
  ("error not checked", CUT, '    raise ValueError("error_deg")\n', "    pass\n"),
  ("margin applied after the limits", CUT, "return grow(region(columns, front == (side == \"left\"), width), params.margin_px) & allowed",
   "return grow(region(columns, front == (side == \"left\"), width) & allowed, params.margin_px)"),
  ("margin wider", CUT, "if SCALE * math.hypot(i, j) <= margin_px:", "if SCALE * math.hypot(i, j) <= margin_px + 4:"),
  ("polygon one cell off", CUT, "u = (columns + (0 if car_right else 1)) * SCALE - 0.5", "u = (columns + (1 if car_right else 0)) * SCALE - 0.5"),
  ("runs of one point kept", CUT, "if i - start >= 2:", "if i - start >= 1:"),
  ("a box method", CUT, "  def _on_body(self, u, v):", "  def box(self):\n    return None\n\n  def _on_body(self, u, v):"),
  ("polygon not reduced", CUT, "if len(kept) + 2 <= POLYGON_CORNERS:", "if True:"),
  ("cells without a ray may be cut", CUT, "return (car_side | beyond) & ~bad", "return car_side | beyond"),
  ("columns not checked", CUT, "raise ValueError(\"columns: one integer per row, inside the picture, expected\")", "pass"),
  # ---- geometry
  ("sides swapped", LEARNER, 'sign = 1.0 if side == "left" else -1.0', 'sign = -1.0 if side == "left" else 1.0'),
  ("front from the camera number", LEARNER, "self.front = bool(R[0, 2] > 0)", "self.front = model.cam == 0"),
  ("grid fixed at 270 rows", LEARNER, "return h // SCALE, w // SCALE", "return 270, w // SCALE"),
  # ---- evidence
  ("fixed noise floor", LEARNER, "c = params.noise * floor", "c = 1.0"),
  ("noise floor from the whole picture", LEARNER, "float(np.median(m[road][::7]))", "float(np.median(m[::7]))"),
  ("mirrored pod sampled in another order", LEARNER, 'if prior.side == "right":', "if False:"),
  ("coherence removed", LEARNER, "return strength * gate,", "return strength,"),
  ("signed coherence", LEARNER, "return np.stack([gx * gx * k, gy * gy * k, gx * gy * k])",
   "return np.stack([gx * gx * k, gy * gy * k, gx * gy * k]) * np.where(gx < 0, -1.0, 1.0).astype(np.float32)"),
  ("evidence not repeatable", LEARNER, "k = 1.0 / (m2 + c * c)", "k = 1.0 / (m2 + c * c) * np.random.uniform(0.3, 1.0, m2.shape).astype(np.float32)"),
  ("edges not followed", LEARNER, "cv = 1 - E * np.maximum(al, nx) + pen", "cv = 1 + pen"),
  # ---- picture gate
  ("standing pictures counted", LEARNER, "if speed <= p.speed_min or self.d - self.last_d < spacing", "if self.d - self.last_d < spacing"),
  ("8 m spacing ignored", LEARNER, "or self.d - self.last_d < spacing or", "or"),
  ("200 m instead of 30 m", PARAMS, "step_learned_m: float = 30.0", "step_learned_m: float = 200.0"),
  ("no fast sampling after a knock", LEARNER, "self.fast_until = self.d + self.params.fast_m", "pass"),
  ("a stop does not end a stretch", LEARNER, "      self.stopped = True\n    spacing", "      pass\n    spacing"),
  ("time step not capped", LEARNER, "self.d += speed * min(t - self.t, p.max_step_s)", "self.d += speed * (t - self.t)"),
  # ---- the gate and the states
  ("stretches not counted", LEARNER, "len(self.stretches) >= p.need_stretches and", "True and"),
  ("metres not needed", LEARNER, "self.metres >= p.need_metres and", "True and"),
  ("half agreement skipped", LEARNER, "gap[0] <= p.half_p90_px and gap[1] <= p.half_max_px and", "True and"),
  ("outermost of the three lines", LEARNER, "return np.max(lines, 0) if self.prior.car_right else np.min(lines, 0)",
   "return np.min(lines, 0) if self.prior.car_right else np.max(lines, 0)"),
  ("bump check removed from the gate", LEARNER, "self.bump <= p.max_bump_deg and", "True and"),
  ("bump measured against one side", LEARNER, "max(a[max(0, r - w):r + 1].min(), a[r:r + w + 1].min())", "a[max(0, r - w):r + 1].min()"),
  ("dark blocks folded in", LEARNER, "if seen < p.dark_support:", "if False:"),
  ("contradiction never counted", LEARNER, "if len(self.off) < p.off_blocks:", "if True:"),
  ("line kept after rejected", LEARNER, 'self.state, self.line = "rejected", None', 'self.state = "learned"'),
  ("road before a rejection counts again", LEARNER, "self.block_from = self.road\n\n  def pause", "self.block_from = 0.0\n\n  def pause"),
  ("pause ignored", LEARNER, "self.paused = bool(flag)", "self.paused = False"),
  ("never gives up", LEARNER, 'self.state = "gaveUp"\n', "pass\n"),
  ("picture not checked", LEARNER, 'raise ValueError(f"picture: uint8 {shape} expected")', "pass"),
  # ---- file and validate
  ("angle-error gate removed", RECORD, 'return "angleError"', "pass"),
  ("gate taken from the cut limit", RECORD, "gates = (params.gate_roll_std_deg,", "gates = (params.limit_deg,"),
  ("pitch gate removed", RECORD, "params.gate_pitch_std_deg, params.gate_yaw_std_deg)", "1e9, params.gate_yaw_std_deg)"),
  ("turned check removed", RECORD, 'return "turned"', "pass"),
  ("angles that are not numbers accepted", RECORD, "np.isfinite(R).all() and ", ""),
  ("bump check removed from validate", RECORD, 'return "bump"', "pass"),
  ("evidence check removed", RECORD, 'return "evidence"', "pass"),
  ("share check removed", RECORD, 'return "share"', "pass"),
  ("role check removed", RECORD, '"rear") != role:\n    return "role"', '"rear") != role:\n    pass'),
  ("size check removed", RECORD, 'c.model.height):\n    return "size"\n  if not _angles_ok', 'c.model.height):\n    pass\n  if not _angles_ok'),
  ("checksum not compared", RECORD, 'return [], "crc"', "pass"),
  ("canonical form not required", RECORD, 'return [], "not canonical"', "pass"),
  ("unknown camera keys allowed", RECORD, "set(c) != _CAM_KEYS or", "not _CAM_KEYS <= set(c) or"),
  ("rotation not checked", RECORD, 'raise ValueError("rotation")', "pass"),
  ("not only regular files", RECORD, 'return [], "not a regular file"', "pass"),
  ("file readable by all", RECORD, "      os.fsync(f.fileno())\n", "      os.fsync(f.fileno())\n      os.fchmod(f.fileno(), 0o644)\n"),
  ("seat not compared", RECORD, '(_differs(c.seat, int, entry["seat"]), "seat")', '(False, "seat")'),
  ("redo not compared", RECORD, '(_differs(c.redo, int, entry["redo"]), "redo")', '(False, "redo")'),
  ("disturbed ignored", RECORD, '(c.disturbed is not False, "disturbed")', '(False, "disturbed")'),
  ("disturbed by truth value", RECORD, "c.disturbed is not False", "c.disturbed"),
  ("invalid band accepted", RECORD, "USABLE_BANDS = (0, 1)", "USABLE_BANDS = (0, 1, 2)"),
  ("reduced band refused", RECORD, "USABLE_BANDS = (0, 1)", "USABLE_BANDS = (0,)"),
  ("band of any type", RECORD, "type(c.mount_band) is not int or ", ""),
  ("disagreeing sources ignored", RECORD, '(c.sources_disagree is not False, "sourcesDisagree")', '(False, "sourcesDisagree")'),
  ("suspect height ignored", RECORD, '(c.height_suspect is not False, "heightSuspect")', '(False, "heightSuspect")'),
  ("disagreeing sources by truth value", RECORD, "c.sources_disagree is not False", "c.sources_disagree"),
  ("suspect height by truth value", RECORD, "c.height_suspect is not False", "c.height_suspect"),
  ("turn not given", RECORD, "return _turn_deg(stored, R) if", "return 0.0 if"),
  ("side confirmed by truth value", RECORD, "c.side_confirmed is not True", "not c.side_confirmed"),
  ("malformed angle uncertainty raises", RECORD, "  if not isinstance(std, (tuple, list))", "  if False and not isinstance(std, (tuple, list))"),
  ("camera model numbers not checked", RECORD, "return R if ok and R.shape == (3, 3) else None", "return R"),
  ("stored numbers not checked", RECORD, "all(math.isfinite(e[k]) for k in _EVIDENCE) and", "True and"),
  ("stored rotation not checked for numbers", RECORD, " and np.isfinite(stored).all() else None", " else None"),
  ("outside refusal removed", RECORD, 'return "outside"', "pass"),
  # ---- each condition of the gate and of losing the line
  ("front check not required", LEARNER, "share <= p.max_share and fits and", "share <= p.max_share and"),
  ("front check searches no farther", LEARNER, "path(T, self.prior, p, p.wide_deg)[0]", "path(T, self.prior, p)[0]"),
  ("visible edge not required", LEARNER, "seen >= p.support and", "True and"),
  ("covered share not required", LEARNER, "share <= p.max_share and", "True and"),
  ("one good judgement enough", LEARNER, "elif self.good >= p.hold:", "elif self.good >= 1:"),
  ("never leaves learned", LEARNER, "elif self.bad >= p.bad_blocks:", "elif False:"),
  ("line follows bad judgements", LEARNER, "      if good:\n        self.line, self.used", "      if True:\n        self.line, self.used"),
  ("evidence cap removed", LEARNER, "m = min(self.n[i], self.params.max_pictures // 2 - n)", "m = self.n[i]"),
  ("hard search limit removed", LEARNER, "b = np.minimum(np.maximum(b, limit), width - 1)", "b = np.minimum(b, width - 1)"),
  ("old support not looked at", LEARNER, " and own < p.off_ratio * seen:", ":"),
  ("largest difference of the halves not required", LEARNER, " and gap[1] <= p.half_max_px and", " and"),
  ("sixty pictures not required", LEARNER, "good = (n >= p.need_pictures and", "good = (True and"),
  ("contradictions need not be in a row", LEARNER, "      self.off = []\n    self._fold", "    self._fold"),
  ("gives up although it had learned", LEARNER, "if not self.ever_learned and self.block_from", "if self.block_from"),
  ("0.9 s between pictures ignored", LEARNER, " or t - self.last_t < p.step_s:", ":"),
  ("cells without a ray are not rim", LEARNER, "self.rim = ~(z >= math.cos(math.radians(params.rim_deg)))",
   "self.rim = z < math.cos(math.radians(params.rim_deg))"),
  ("rim not taken out of the evidence", LEARNER, "  E = np.where(rim, 0, E)\n", ""),
  ("outside refusal skips the top rows", RECORD, "down = prior.el[prior.rows, columns] < 0", "down = prior.road_rows(columns)"),
  ("distortion numbers not counted", RECORD, "numbers.shape == (8,) and", ""),
  ("all evidence in one half", LEARNER, "i = self.blocks % 2", "i = 0"),
  ("outline_id may be 0", RECORD, ".encode()) or 1", ".encode())"),
  ("direct write instead of rename", RECORD, "  raw = dumps(entries)\n", "  raw = dumps(entries)\n  return open(path, \"wb\").write(raw)\n"),
  # ---- what may be in the repository and what is imported
  ("a daemon mentions the package", "podtrackd.py", None, "\n# bodylearn\n"),
  ("the excepted daemon imports more than the record", "podcalibd.py", None,
   "\nif False:\n  from openpilot.starpilot.sidepod.bodylearn import record, learner  # noqa\n"),
  ("the excepted daemon names another module", "podcalibd.py", None, "\n# bodylearn.cut\n"),
  # ---- slice 1b: gates
  ("roll gate back to 1.75", PARAMS, "gate_roll_std_deg: float = 2.25", "gate_roll_std_deg: float = 1.75"),
  ("pitch gate back to 1.5", PARAMS, "gate_pitch_std_deg: float = 2.25", "gate_pitch_std_deg: float = 1.5"),
  ("yaw gate back to 1.5", PARAMS, "gate_yaw_std_deg: float = 2.0", "gate_yaw_std_deg: float = 1.5"),
  ("gate numbers written into the check", RECORD, "gates = (params.gate_roll_std_deg, params.gate_pitch_std_deg, params.gate_yaw_std_deg)",
   "gates = (2.25, 2.25, 2.0)"),
  ("a stated error at the gate refused", RECORD, "0 <= x <= gate", "0 <= x < gate"),
  ("cut's largest error written into the code", CUT, "max(params.gate_roll_std_deg, params.gate_yaw_std_deg)", "2.25"),
  ("cutting limit moved with the gate", PARAMS, "limit_deg: float = 1.0 ", "limit_deg: float = 2.25"),
  # ---- slice 1b: cheap and geometry parts
  ("geometry before the cheap part", RECORD, "check_keys(entry, role, context, params) or check_geometry(entry, role, context, params)",
   "check_geometry(entry, role, context, params) or check_keys(entry, role, context, params)"),
  ("geometry part not called", RECORD, " or check_geometry(entry, role, context, params)\n", "\n"),
  ("cheap part not called", RECORD, "reason = check_keys(entry, role, context, params) or ", "reason = "),
  ("geometry done in the cheap part", RECORD, '    return "evidence"\n  return ""', '    return "evidence"\n  return check_geometry(entry, role, context, params)'),
  ("geometry alone ignores the side", RECORD, '    if _differs(c.side, str, entry["side"]):\n      return "side"\n', ""),
  ("geometry alone ignores the size", RECORD, '      return "size"\n    if _differs', '      pass\n    if _differs'),
  ("geometry errors raise", RECORD, "  except Exception:                                    # a camera model", "  except ValueError:                                    # a camera model"),
  # ---- slice 1b: plain types
  ("any type taken in a context value", RECORD, "return type(value) is not kind or value != stored", "return value != stored"),
  ("subclasses of the plain types taken", RECORD, "return type(value) is not kind or value != stored",
   "return not isinstance(value, kind) or value != stored"),
  ("status of any type", RECORD, "type(c.status) is not str or ", ""),
  ("numpy scalars as angles", RECORD, "all(type(x) in (int, float) for x in std)", "all(isinstance(x, (int, float)) for x in std)"),
  ("picture size of any type", RECORD, "    if not all(isinstance(x, (int, np.integer)) for x in (model.width, model.height)):\n      return None\n", ""),
  ("role of any type", RECORD, 'cam = _camera_of(entry, role) if type(role) is str else None\n  if cam is None or (', 'cam = _camera_of(entry, role)\n  if cam is None or ('),
  # ---- slice 1b: one call, unlimited outline
  ("flag dropped from the one call", CUT, "return Cut(self._pieces(on), unknown, outside, beside, above, False)", "return Cut(self._pieces(on), False, outside, beside, above, False)"),
  ("pieces offered without the flag", CUT, "  def _on_body(self, u, v):", "  def pieces(self, us, vs):\n    return self._pieces([self._on_body(u, v) for u, v in zip(us, vs)])\n\n  def _on_body(self, u, v):"),
  ("points read twice", CUT, "us, vs = list(us), list(vs)", "pass"),
  ("unlimited outline is a sequence again", CUT, "return UnlimitedOutline(tuple((float(x), float(y)) for x, y in [(edge, -0.5), *kept, (edge, height - 0.5)]))",
   "return [(float(x), float(y)) for x, y in [(edge, -0.5), *kept, (edge, height - 0.5)]]"),
  ("imports a daemon", RECORD, "import zlib\n", "import zlib\nfrom openpilot.starpilot.sidepod import podtrackd  # noqa\n"),
  ("imports calibration, which loads the tracker and preferences", RECORD, "import zlib\n",
   "import zlib\nfrom openpilot.starpilot.sidepod import calibration  # noqa\n"),
  ("a long list of numbers", PARAMS, None, "\nTABLE = [" + "1, " * 70 + "]\n"),
  ("an outline file in the folder", "bodylearn_probe.json", None,
   '{"version": 1, "outlines": [{"side": "left", "view": "front", "width": 64, "height": 64, "polygons": [[[1, 1], [9, 1], [9, 9]]]}]}'),
]

MUTATIONS += [
  # ---- slice 1b follow-up: what the review's mutations got through
  ("review: roll ceiling raised to 2.6", PARAMS, "gate_roll_std_deg: float = 2.25", "gate_roll_std_deg: float = 2.6"),
  ("review: roll ceiling lowered to 2.2", PARAMS, "gate_roll_std_deg: float = 2.25", "gate_roll_std_deg: float = 2.2"),
  ("review: pitch ceiling raised to 3.5", PARAMS, "gate_pitch_std_deg: float = 2.25", "gate_pitch_std_deg: float = 3.5"),
  ("review: pitch ceiling lowered to 2.2", PARAMS, "gate_pitch_std_deg: float = 2.25", "gate_pitch_std_deg: float = 2.2"),
  ("review: yaw ceiling raised to 2.5", PARAMS, "gate_yaw_std_deg: float = 2.0", "gate_yaw_std_deg: float = 2.5"),
  ("review: yaw ceiling lowered to 1.95", PARAMS, "gate_yaw_std_deg: float = 2.0", "gate_yaw_std_deg: float = 1.95"),
  ("review: geometry skipped when the band is reduced", RECORD,
   "check_keys(entry, role, context, params) or check_geometry(entry, role, context, params)",
   "check_keys(entry, role, context, params) or (context.mount_band != 1 and check_geometry(entry, role, context, params)) or ''"),
  ("review: parameters not handed on to the geometry part", RECORD, "or check_geometry(entry, role, context, params)\n",
   "or check_geometry(entry, role, context)\n"),
  ("review: largest error from the roll gate only", CUT, "max(params.gate_roll_std_deg, params.gate_yaw_std_deg)", "params.gate_roll_std_deg"),
  ("review: outside limit raised to 2.25", PARAMS, "max_outside_deg: float = 2.0", "max_outside_deg: float = 2.25"),
  ("review: outside limit raised to 2.01", PARAMS, "max_outside_deg: float = 2.0", "max_outside_deg: float = 2.01"),
  ("review: outside limit lowered to 1.99", PARAMS, "max_outside_deg: float = 2.0", "max_outside_deg: float = 1.99"),
  ("review: turn limit raised to 1.15", PARAMS, "max_turn_deg: float = 1.0", "max_turn_deg: float = 1.15"),
  ("review: turn limit lowered to 0.99", PARAMS, "max_turn_deg: float = 1.0", "max_turn_deg: float = 0.99"),
  ("review: rim not taken out in _along", LEARNER, "e = np.where(self.prior.rim, 0, edge_map(T, self.params)[0])",
   "e = edge_map(T, self.params)[0]"),
  # ---- the margin between the ceilings and the calibrator's floor
  ("margin: factor lowered to 1.1", PARAMS, "ceiling_margin: float = 1.2", "ceiling_margin: float = 1.1"),
  ("margin: factor raised to 1.25", PARAMS, "ceiling_margin: float = 1.2", "ceiling_margin: float = 1.25"),
  ("margin: factor written into the check", RECORD, "worst >= params.ceiling_margin", "worst >= 1.2"),
  ("margin: comparison reversed", RECORD, "worst >= params.ceiling_margin", "worst <= params.ceiling_margin"),
  ("margin: exactly the factor refused", RECORD, "worst >= params.ceiling_margin", "worst > params.ceiling_margin"),
  ("margin: best axis taken", RECORD, "worst = min(float(c)", "worst = max(float(c)"),
  ("margin: ratio upside down", RECORD, "float(c) / float(f)", "float(f) / float(c)"),
  ("margin: zero or negative floor taken", RECORD, "math.isfinite(x) and x > 0 for x in values", "math.isfinite(x) for x in values"),
  ("margin: numpy scalars taken", RECORD, "type(x) in (int, float) and math.isfinite(x)", "math.isfinite(x)"),
  ("margin: infinite ratio passes", RECORD, "    if not math.isfinite(worst):\n      return False, 0.0\n", ""),
]

MUTATIONS += [
  # ---- the near-edge flag (finding A of the outside review)
  ("flag: every cut point inside our side passes", CUT, "not float(d @ normal) <= -off", "not float(d @ normal) <= 0.0 * off"),
  ("flag: no side test", CUT, "and not float(d @ normal) <= -off:", "and True:"),
  ("flag: azimuth instead of the ray", CUT, "not float(d @ normal) <= -off", "not float(d @ normal) / math.hypot(d[0], d[1]) <= -off"),
  ("flag: lens offset from our side left out", CUT, "-(sign * self.p[1] - self.half_width)])", "0.0])"),
  ("flag: root sum of squares alone", CUT, "yaw * yaw + 2.0 * roll * yaw * lean)", "yaw * yaw)"),
  ("flag: largest of roll and yaw only", CUT, "math.sqrt(roll * roll + pitch * pitch + yaw * yaw + 2.0 * roll * yaw * lean)", "max(roll, yaw)"),
  ("flag: pitch not counted", CUT, "roll * roll + pitch * pitch + yaw * yaw", "roll * roll + yaw * yaw"),
  ("flag: errors not rounded up", CUT, "return tuple(math.ceil(x / params.error_step_deg - 1e-9) * params.error_step_deg for x in rpy_std_deg)",
   "return tuple(float(x) for x in rpy_std_deg)"),
  ("flag: points above the horizon skipped", CUT, "if not d[2] >= off and", "if not d[2] >= 0.0 and"),
  ("flag: every point above the horizon listed", CUT, "if not d[2] >= off and not float(d @ normal) <= -off:",
   "if d[2] >= 0.0 or not float(d @ normal) <= -off:"),
  ("flag: every cut point listed", CUT, "if not d[2] >= off and not float(d @ normal) <= -off:", "if True:"),
  # ---- the error of the mask against the error at the cut
  ("mask error: not compared", CUT, "if errors is None or rounded_error(", "if errors is None or 0 and rounded_error("),
  ("mask error: refused cut still removes", CUT, "return Cut(self._pieces([False for _ in zip(us, vs, strict=True)]), True, [], [], [], True)",
   "return Cut(self._pieces([self._on_body(u, v) for u, v in zip(us, vs, strict=True)]), True, [], [], [], True)"),
  ("mask error: refused cut leaves the edge known", CUT, "zip(us, vs, strict=True)]), True, [], [], [], True)", "zip(us, vs, strict=True)]), False, [], [], [], True)"),
  ("mask error: mask made without roll", CUT, "self.error_deg = max(rpy_std_deg[0], rpy_std_deg[2])", "self.error_deg = rpy_std_deg[2]"),
  ("mask error: one gate for all axes", CUT, "if not all(0 <= x <= gate for x, gate in zip(rpy_std_deg, gates, strict=True)):",
   "if not all(0 <= x <= max(gates) for x in rpy_std_deg):"),
  # ---- one place for the id; the text check of the import
  ("id: handed out under its old name too", RECORD, "def check_keys(", "outline_id = _outline_id\n\n\ndef check_keys("),
  ("import: several names after the module", "podcalibd.py", None,
   "\nif False:\n  from openpilot.starpilot.sidepod.bodylearn import record as r, learner  # noqa\n"),
  ("import: a name the record only imports", "podcalibd.py", None,
   "\nif False:\n  from openpilot.starpilot.sidepod.bodylearn.record import Prior  # noqa\n"),
]

MUTATIONS += [
  # ---- the counts per line
  ("counts: rear end not used", CUT, "elif self.ends[0] <= self.p[0]", "elif -1e9 <= self.p[0]"),
  ("counts: front end not used", CUT, "<= self.ends[1]:", "<= 1e9:"),
  ("counts: where the lens is, not the road point", CUT, "elif self.ends[0] <= self.p[0] + d[0] * self.p[2] / -d[2] <= self.ends[1]:",
   "elif self.ends[0] <= self.p[0] <= self.ends[1]:"),
  ("counts: above the horizon dropped", CUT, "        above.append(i)\n", "        pass\n"),
  ("counts: above taken as beside", CUT, "        above.append(i)\n", "        beside.append(i)\n"),
  ("counts: every cut point, not only the listed", CUT, "beside, above = self._split(us, vs, outside)",
   "beside, above = self._split(us, vs, [i for i, b in enumerate(on) if b])"),
  ("counts: carried from line to line", CUT, "    beside, above = [], []\n",
   "    beside, above = self.__dict__.setdefault('_beside', []), self.__dict__.setdefault('_above', [])\n"),
  ("counts: listed carried from line to line", CUT, "    out = []\n    for i in cut:\n", "    out = self.__dict__.setdefault('_out', [])\n    for i in cut:\n"),
  ("counts: the two swapped", CUT, "return Cut(self._pieces(on), unknown, outside, beside, above, False)",
   "return Cut(self._pieces(on), unknown, outside, above, beside, False)"),
  ("counts: ends not checked", CUT, '      raise ValueError("ends")\n', "      pass\n"),
]

MUTATIONS += [
  # ---- a refused cut says so
  ("refused: never set", CUT, "True, [], [], [], True)", "True, [], [], [], False)"),
  ("refused: set on every cut", CUT, "outside, beside, above, False)", "outside, beside, above, True)"),
  ("refused: follows the flag", CUT, "outside, beside, above, False)", "outside, beside, above, unknown)"),
]

MUTATIONS += [
  # ---- slice 3: the learner process, its files and the seam in podcalibd
  ('slice3: restored line judged at once', LEARNER, '        return                                                      # a restored line stands until the new evidence can be judged', '        pass'),
  ('slice3: restored line never judged', LEARNER, '      self.restored = False\n', '      return\n'),
  ('slice3: restore takes any columns', LEARNER, 'raise ValueError("columns: one integer per row, inside the picture, expected")', 'pass'),
  ('slice3: picture function called for every picture', LEARNER, '    lazy = callable(grey)\n', '    lazy = callable(grey)\n    if lazy:\n      grey()\n'),
  ('slice3: a missing picture is folded', LEARNER, '      if grey is None:\n        stretch = None', '      if grey is None:\n        pass'),
  ('slice3: status not looked at', DAEMON, 'if s.status != "calibrated":', 'if False:'),
  ('slice3: side not confirmed accepted', DAEMON, 'if not s.confirmed or s.side', 'if s.side'),
  ('slice3: invalid band learned', DAEMON, '    if band not in record.USABLE_BANDS:\n', '    if False:\n'),
  ('slice3: disagreeing sources ignored', DAEMON, 'if pm.Reason.sourcesDisagree in s.reasons:', 'if False:'),
  ('slice3: suspect height ignored', DAEMON, 'if pm.Reason.heightSuspect in s.reasons:', 'if False:'),
  ('slice3: stated errors ignored', DAEMON, 'if not all(0 <= x <= gate for x, gate in zip(std, gates, strict=True)):', 'if False:'),
  ('slice3: seat of the other side', DAEMON, 'if seat is None or seat.side != s.side:', 'if seat is None:'),
  ('slice3: redo ignored', DAEMON, 'if self._redo_pending(serial, seat):', 'if False:'),
  ('slice3: stale calibration used', DAEMON, 'if s is None or now_ns - s.rx_ns > SNAPSHOT_STALE_NS:', 'if s is None:'),
  ('slice3: new seat keeps the outline', DAEMON, '          self.forget(e["serial"])\n', '          pass\n'),
  ('slice3: switch ignored', DAEMON, 'self.on = outline_status.switched_on(self.params.get(KEY_SWITCH))', 'self.on = True'),
  ('slice3: unreadable file overwritten', DAEMON, '      self.count("outlineUnreadable")\n      return None\n', '      self.count("outlineUnreadable")\n      return []\n'),
  ('slice3: faults escape the loop', DAEMON, '    except Exception:\n      self.count("fault")', '    except KeyError:\n      self.count("fault")'),
  ('slice3: status checksum not compared', STATUS, 'or doc["crc"] != zlib.crc32(', 'or 0 and zlib.crc32('),
  ('slice3: off allowed as an entry', STATUS, 'STATES = ("learning",', 'STATES = ("off", "learning",'),
  ('slice3: progress 100 without learned', STATUS, 'or (c["progress"] == 100) != (c["state"] == "learned"):', ':'),
  ('slice3: status readable by all', STATUS, 'os.O_TRUNC, 0o600)', 'os.O_TRUNC, 0o644)'),
  ('slice3: truthy switch', STATUS, 'return value is True or value in (b"1", "1")', 'return bool(value)'),
  ('slice3: stale learning shown', STATUS, 'return (state, progress) if fresh else ("off", 0)', 'return (state, progress)'),
  ('slice3: a stale learned outline believed', STATUS, 'return (state, progress) if fresh else ("off", 0)', 'return (state, progress) if state == "learned" or fresh else ("off", 0)'),
  ('slice3: heartbeat of another boot', STATUS, 'bool(boot) and boot == now_boot and', 'bool(boot) and'),
  ("slice3: the other camera's file read", VIDEO, '      if os.getxattr(fd, CAM_XATTR) != str(cam).encode():', '      if False:'),
  ('slice3: decoder takes any length', VIDEO, '0 < length <= MAX_UNIT_BYTES', '0 < length'),
  ('slice3: files read with the switch off', PUBLISH, '    if not self.on:\n      self._clear()', '    if False:\n      self._clear()'),
  ('slice3: read every step', PUBLISH, '    if now_ns < self.next_read_ns:\n      return\n', ''),
  ('slice3: no back-off', PUBLISH, 'min(max(READ_EVERY_NS, 2 * self.wait_ns), RETRY_MAX_NS)', 'READ_EVERY_NS'),
  ('slice3: any seat', PUBLISH, 'pod["seat"] != seat.seat or ', ''),
  ('slice3: unsettled camera order', PUBLISH, '    if not settled:\n', '    if False:\n'),
  ('slice3: other car', PUBLISH, '(seat.factory_crc, seat.basis, seat.car) != (factory_crc, basis, car) or ', ''),
  ('slice3: id while not learned', PUBLISH, 'if state == "learned":\n            oid, why', 'if True:\n            oid, why'),
  ('slice3: cheap check skipped', PUBLISH, '    if why:\n      return 0, why\n', ''),
  ('slice3: disturbed pod gets an id', PUBLISH, 'bool(disturbed is not False)', 'False'),
  ('slice3: check inside the step', PUBLISH, '      self.executor = ThreadPoolExecutor(max_workers=1, initializer=_lower_priority, thread_name_prefix="outline")', '      from types import SimpleNamespace as N\n      self.executor = N(submit=lambda f, *a: (lambda v: N(done=lambda: True, result=lambda: v))(f(*a)), shutdown=lambda **k: None)'),
  ("slice3: outline file parsed every second", PUBLISH, "if key is None or key != self.outline_key:", "if True:"),
  ('slice3: process runs without the switch', "supervisor.py", '    return switched_on(params.get(KEY_SWITCH))\n', '    return True\n'),
]


USED_BY["podcalibd.py"] = 5
MUTATIONS += [
  ('slice3: a move keeps everything', DAEMON, '        self.count("moved")\n        self.forget(s.serial)\n', '        self.count("moved")\n'),
  ('slice3: invalid band deletes', DAEMON, '      if s.disturbances > self.disturbances', '      if any(band == pm.MOUNT_INVALID for _, _, band in s.cams.values()):\n        self.forget(s.serial)\n      if s.disturbances > self.disturbances'),
  ('slice3: knock ignored', DAEMON, '        self.knock(s.serial)\n', '        pass\n'),
  ('slice3: knock keeps the noted pictures', DAEMON, 'fast again"""\n    self.source.drop(serial)\n', 'fast again"""\n'),
  ('slice3: a turn restarts at once', DAEMON, '      if now_ns - cam.turned_ns < TURN_HOLD_NS:\n        return None\n', ''),
  ('slice3: a turn never restarts', DAEMON, '      if now_ns - cam.turned_ns < TURN_HOLD_NS:', '      if True:'),
  ('slice3: the hold is not reset', DAEMON, '        cam.turned_ns = None\n', ''),
  ('slice3: the stated error not used', DAEMON, '<= max(PARAMS.max_turn_deg, *cond.std):', '<= PARAMS.max_turn_deg:'),
  ('slice3: an unowned learner deletes', DAEMON, 'if not cam.owned or self._put', 'if self._put'),
  ('slice3: nothing persisted', DAEMON, '    part = None\n    if learner.state == "learned":', '    part = None\n    if False:'),
  ('slice3: restored entry rewritten', DAEMON, 'if cam.stored is not None and cam.stored["columns"] == columns', 'if False'),
  ('slice3: old angles kept after judging', DAEMON, 'and (learner.restored or turn_deg', 'and (True or turn_deg'),
  ('slice3: stored line not restored', DAEMON, '    cam.learner.restore(stored["columns"], Evidence(**stored["evidence"]))\n', ''),
  ('slice3: a refused outline not tried again', DAEMON, '        if not cam.owned and self._restore(cam, cond):', '        if False:'),
  ('slice3: the camera number not in the key', DAEMON, '              cam, model.width,', '              0, model.width,'),
  ('slice3: evidence kept after the seat ended', DAEMON, '          del self.cameras[(serial, role)]\n      for serial, pod', '          pass\n      for serial, pod'),
  ('slice3: status kept after the seat ended', DAEMON, '          del self.status[serial]\n', '          pass\n'),
  ('slice3: a failed deletion not retried', DAEMON, '        if self._put(serial, None, None, None):\n          self.unsynced', '        if True:\n          self.unsynced'),
  ('slice3: entries of other pods dropped', DAEMON, 'others = [e for e in entries if e["serial"] != serial]', 'others = []'),
  ('slice3: the other camera dropped', DAEMON, 'cams = [c for c in old["cams"] if c["role"] != role]', 'cams = []'),
  ('slice3: no heartbeat', DAEMON, 'said == self.status_written and now_ns - self.status_ns < HEARTBEAT_NS', 'said == self.status_written'),
  ('slice3: heartbeat synced', DAEMON, 'sync=said != self.status_written', 'sync=True'),
  ('slice3: no reason without a status', PUBLISH, '      return self._say(out, "noStatus")\n', '      return out\n'),
  ('slice3: no reason when unsettled', PUBLISH, '      return self._say(out, "unsettled")\n', '      return out\n'),
  ('slice3: stale not named', PUBLISH, '"stale" if state == "off" else "notLearned"', '"notLearned"'),
  ('slice3: an old answer for ever', PUBLISH, 'now_ns - self.asked_ns[where] > CHECK_TIMEOUT_NS', 'False'),
  ('slice3: a moved lens takes the old answer', PUBLISH, ' <= SAME_POSITION:', ' >= 0:'),
  ('slice3: old id after any turn', PUBLISH, 'moved <= SMALL_MOVE else', 'moved <= 1.0 else'),
  ('slice3: a failed check answers with an id', PUBLISH, 'oid, why = 0, "checkError"', 'oid, why = 1, ""'),
  ('slice3: ceilings checked every step', PUBLISH, '    if key in self.ceiled:\n      return\n', ''),
  ('slice3: ceilings not logged', PUBLISH, '        if self.log is not None:', '        if False:'),
  ('slice3: ceiling hook mark removed', PUBLISH, '  """HOOK(pod-app):', '  """'),
  ('slice3: the daemon never polls', "podcalibd.py", 'self.outline.poll(', '(lambda *a: None)('),
  ('slice3: published unchecked', "podcalibd.py", 'if new is not out and validate_pod(new):', 'if False:'),
  ('slice3: order always settled', "podcalibd.py", 'self._order_settled(p.serial), p.cal.disturbed', 'True, p.cal.disturbed'),
  ('slice3: the seat not asked whether usable', "podcalibd.py", 'seat = self.seats.usable(p.serial)          # the seat', 'seat = self.seats.get(p.serial)             # the seat'),
  ('slice3: the pod\'s factory record not passed', "podcalibd.py", 'int(p.cal.factory_crc), int(p.cal.basis), car)', '0, int(p.cal.basis), car)'),
  ('slice3: a linked status file read', STATUS, ' | os.O_NOFOLLOW', ''),
  ('slice3: a shared status file read', STATUS, 'and not st.st_mode & 0o022', ''),
  ('slice3: a status file of another owner read', STATUS, 'and st.st_uid == os.geteuid() ', ''),
  ('slice3: a linked outline file read', RECORD, ' | os.O_NOFOLLOW)', ')'),
  ('slice3: a shared outline file read', RECORD, ' or st.st_mode & 0o022', ''),
  ('slice3: an outline file of another owner read', RECORD, 'st.st_uid != os.geteuid() or ', ''),
  ('slice3: heartbeat from the future', STATUS, '-1_000_000_000 <= now_ns - t_ns', '-10**18 <= now_ns - t_ns'),
]

MUTATIONS += [
  ('slice3: asked while standing', DAEMON, 'or self.speed <= PARAMS.speed_min:', 'or self.speed < 0:'),
  ('slice3: asked with an old speed', DAEMON, 'not self.on or now_ns - self.speed_ns > SPEED_STALE_NS or', 'not self.on or'),
  ('slice3: asked without road', DAEMON, 'if cam.learner.gate.road is not None and 0 <= odo - cam.road_at < cam.learner.spacing:', 'if False:'),
  ('slice3: a picture of another seat learned', DAEMON, 'or then.key != current.key \\\n', '\\\n'),
  ('slice3: a picture at other angles taken', DAEMON, '         or turn_deg(then.rotation, current.rotation) > PARAMS.max_turn_deg:', '         or False:'),
  ('slice3: speed of the arrival', DAEMON, '    speed, odo, stops = motion\n', '    speed, odo, stops = self.speed, *motion[1:]\n'),
  ('slice3: speed not interpolated', DAEMON, '(a[1] + f * (b[1] - a[1]), a[2] + f * (b[2] - a[2]), a[3])', '(b[1], b[2], a[3])'),
  ('slice3: angles not interpolated', DAEMON, 'tuple(p + f * (q - p) for p, q in zip(x.rotation, y.rotation, strict=True))', 'y.rotation'),
  ('slice3: a hole in the messages bridged', DAEMON, '        if after[0] - sample[0] > gap_ns:\n          return None\n', ''),
  ('slice3: a newer picture not waited for', DAEMON, 'return "wait" if history and', 'return None if history and'),
  ('slice3: the odometer capped short', DAEMON, 'min((now_ns - t) / 1e9, PARAMS.max_step_s)', 'min((now_ns - t) / 1e9, 0.1)'),
  ('slice3: evidence not stored', DAEMON, '      self._save_evidence(cam)\n    pod =', '      pass\n    pod ='),
  ('slice3: evidence not stored at exit', DAEMON, 'cam.learner.blocks > cam.saved_blocks:\n        self._save_evidence(cam)', 'False:\n        self._save_evidence(cam)'),
  ('slice3: evidence not read', DAEMON, '      self._load_evidence(cam, cond)\n', '      pass\n'),
  ('slice3: evidence of another key', DAEMON, 'str(data["key"]) != repr(cam.key) or ', ''),
  ('slice3: evidence at other angles', DAEMON, ' or turn_deg(rotation, cond.rotation) > max(PARAMS.max_turn_deg, *cond.std):', ':'),
  ('slice3: an unsafe evidence file read', DAEMON, 'not outline_status.safe_file(st) or ', ''),
  ('slice3: evidence survives a move', DAEMON, '      self._remove_evidence(serial, role)\n    self.status.pop', '      pass\n    self.status.pop'),
  ('slice3: a knock keeps the held picture', DAEMON, '      del self.held[key]\n    for (s, _), cam', '      pass\n    for (s, _), cam'),
  ('slice3: the recorded source always on', DAEMON, 'if outline_status.switched_on(self.params.get(KEY_RECORDED)) else', 'if True else'),
  ('slice3: a switched source keeps asking', DAEMON, 'if not self.on or source is not self.source:', 'if not self.on:'),
  ('slice3: not pinned', DAEMON, '    (setaffinity or os.sched_setaffinity)(0, SMALL_CORES)\n', ''),
  ('slice3: stretched whatever the header says', SOURCE, 'return from_camera(plane) if form == FORM_CAMERA else plane', 'return from_camera(plane)'),
  ('slice3: never stretched', SOURCE, 'return from_camera(plane) if form == FORM_CAMERA else plane', 'return plane'),
  ('slice3: decoded not stretched', SOURCE, 'return plane if full else from_camera(plane)', 'return plane'),
  ('slice3: the range mark ignored', SOURCE, 'return plane if full else from_camera(plane)', 'return from_camera(plane)'),
  ('slice3: levels outside the range wrap', SOURCE, 'return np.clip((plane.astype(np.float32) - 16.0) * (255.0 / 219.0) + 0.5, 0, 255).astype(np.uint8)', 'return ((plane.astype(np.float32) - 16.0) * (255.0 / 219.0) + 0.5).astype(np.int32).astype(np.uint8)'),
  ('slice3: a full mark never seen', VIDEO, 'b"(pc" in stream or b"yuvj" in stream', 'False'),
  ('slice3: any brightness form', SOURCE, 'if form not in (FORM_CAMERA, FORM_FULL) or ', 'if '),
  ('slice3: checksum ignored', SOURCE, ' or zlib.crc32(pixels) != crc:', ':'),
  ('slice3: a dropped picture used', SOURCE, '    if status != 0:\n', '    if False:\n'),
  ('slice3: the same picture again', SOURCE, ' or t_ns <= self.taken.get(key, -1):', ':'),
  ('slice3: another camera\'s picture', SOURCE, 'or cam != key[1] or t_ns', 'or t_ns'),
  ('slice3: an unsafe picture file read', SOURCE, '      if not outline_status.safe_file(st) or st.st_mode & 0o077:', '      if False:'),
  ('slice3: a picture others may read', SOURCE, ' or st.st_mode & 0o077:', ':'),
  ('slice3: an answered request left behind', SOURCE, '      self.asked[key] = -REQUEST_AGAIN_NS', '      del self.asked[key]'),
  ('slice3: the prefix ignored', SOURCE, 'return f"{GREY_DIR}_{prefix}" if prefix else GREY_DIR', 'return GREY_DIR'),
  ('slice3: an old picture used', SOURCE, '    if now_ns - t_ns > MAX_AGE_NS:\n', '    if False:\n'),
  ('slice3: requests not withdrawn', SOURCE, '    for key in [k for k in self.asked if k not in cameras]:\n      self._remove(key)\n', ''),
  ('slice3: asked every pass', SOURCE, '        continue\n      try:\n        os.makedirs', '        pass\n      try:\n        os.makedirs'),
  ('slice3: request readable by all', SOURCE, 'os.O_TRUNC | os.O_NOFOLLOW, 0o600)', 'os.O_TRUNC | os.O_NOFOLLOW, 0o644)'),
  ('slice3: no decode rate limit', SOURCE, 'if got is None or now_ns < self.next_ns:', 'if got is None:'),
  ('slice3: the recorded source keeps unwanted pictures', SOURCE, '      del self.newest[key]\n\n  def take', '      pass\n\n  def take'),
  ('slice3: dropped units noted', SOURCE, 'if not m.written or ', 'if '),
  ('slice3: any unit noted', SOURCE, 'int(m.flags) & 3 != 3', 'False'),
  ('slice3: cropped video decoded', SOURCE, 'if shot.size[0] * height != shot.size[1] * width:', 'if False:'),
  ('slice3: one camera starves the other', DAEMON, 'for key in sorted(keys, key=lambda k: self.served.get(k, 0)):', 'for key in keys:'),
  ('slice3: missed road counts', LEARNER, 'if not self.ever_learned and self.block_from >= self.params.give_up_m:', 'if not self.ever_learned and self.gate.d >= self.params.give_up_m:'),
  ('slice3: one picture covers any road', LEARNER, 'min(self.gate.d - self.road_at, max(self.params.step_learned_m, speed * self.params.max_step_s))', 'self.gate.d - self.road_at'),
  ('slice3: metres count road without pictures', LEARNER, 'self.road - self.block_from', 'self.gate.d - self.block_from'),
  ('slice3: a silent source not counted', DAEMON, '            self.count("sourceSilent")\n', '            pass\n'),
]

MUTATIONS += [
  ('slice3: knock does not speed up sampling', DAEMON, '        cam.learner.knock()\n', ''),
  ('slice3: every earlier state carried over', DAEMON, 'if v[0] == "learned"}', '}'),
  ('slice3: a bad message keeps the old snapshot', DAEMON, '        self.snaps.pop(str(p.serial), None)\n', ''),
  ('slice3: a redo of one pod taken by all', DAEMON, 'target in ("all", serial)', 'True'),
  ('slice3: status file rewritten in place', STATUS, 'tmp = path + ".tmp"\n  fd', 'tmp = path\n  fd'),
  ('slice3: road of now, not of capture', DAEMON, 'road=odo, stopped=stopped', 'road=self.motion[-1][2], stopped=stopped'),
  ('slice3: stops lost', DAEMON, 'road=odo, stopped=stopped', 'road=odo, stopped=False'),
  ('slice3: angles of now stored', DAEMON, 'self.missed, cam.seen = 0, then.rotation', 'self.missed, cam.seen = 0, current.rotation'),
  ('slice3: the give-up road not kept', LEARNER, 'self.bad, self.block_from,', 'self.bad, 0.0,'),
  ('slice3: a camera that gave up keeps asking', DAEMON, 'if cam.learner.state == "gaveUp" or cam.learner.paused:', 'if cam.learner.paused:'),
  ('slice3: any time step counted as road', DAEMON, 'min((now_ns - t) / 1e9, PARAMS.max_step_s)', '((now_ns - t) / 1e9)'),
  ('slice3: size of a pod picture not compared', SOURCE, 'if shot.size != (width, height):', 'if False:'),
  ('slice3: a linked evidence file read', DAEMON, 'os.O_RDONLY | os.O_NONBLOCK | os.O_NOFOLLOW)\n      with os.fdopen(fd, "rb")', 'os.O_RDONLY | os.O_NONBLOCK)\n      with os.fdopen(fd, "rb")'),
  ('slice3: another mark of the device', DAEMON, 'DEVICE_MARKER = "/AGNOS"', 'DEVICE_MARKER = "/TICI"'),
  ('slice3: a picture from the future remembered', SOURCE, 'if t_ns - now_ns > MAX_AHEAD_NS:    # before', 'if False:    # before'),
  ('slice3: a recorded picture from the future noted', SOURCE, '      self.count("greyFuture")\n      return\n', ''),
  ('slice3: dark road counts towards giving up', LEARNER, 'self.road = self.block_from = self.road - metres', 'pass'),
  ('round3: gives up on an unjudged block', LEARNER, 'self.block_from >= self.params.give_up_m', 'self.road >= self.params.give_up_m'),
  ('slice3: silence never noticed', DAEMON, 'if self.asking[key] >= SILENT_NS:', 'if False:'),
  ('slice3: an answer does not end the silence', DAEMON, '    self.silent.discard((key[0], role))\n', ''),
  ('slice3: no note in the status file', DAEMON, '(*v[:2], self._note(s, r))', '(*v[:2], "")'),
  ('slice3: the seam ignores notes', PUBLISH, '      self._note(out.serial, role, note)\n', ''),
  ('slice3: front fit not named', DAEMON, 'return "frontFit"', 'pass'),
  ('slice3: horizon not named', DAEMON, 'return "horizon"', 'pass'),
  ('round3: horizon edge counts as evidence', LEARNER, 'E = np.where((np.abs(el) < params.horizon_band_deg) & along, 0, E)', 'E = E'),
  ('round3: everything near the horizon dropped', LEARNER, '(np.abs(el) < params.horizon_band_deg) & along', '(np.abs(el) < params.horizon_band_deg)'),
  ('round3: the bulge is not gated', LEARNER, ' and horizon_bulge(b, self.prior, p) <= p.horizon_bulge_deg', ''),
  ('round3: the bulge looks below row 60 only', LEARNER, 'road = (el < 0) & ~prior.rim[prior.rows, columns]', 'road = prior.road_rows(columns) & ~prior.rim[prior.rows, columns]'),
  ('round3: a stored bulge accepted', RECORD, '      return "horizon"\n', '      pass\n'),
  ('round3: the old inward window', PARAMS, 'front_fit_min_deg: float = -4.5', 'front_fit_min_deg: float = -3.0'),
  ('round3: the old outward window', PARAMS, 'front_fit_max_deg: float = 1.4', 'front_fit_max_deg: float = 1.0'),
  ('slice3: a silent learned line keeps its id', PUBLISH, 'state == "learned" and note in outline_status.WITHHOLD', 'False'),
  ('slice3: an unconfirmed line gets its id', DAEMON, 'return "unconfirmed" if learned', 'return "unconfirmed" if False'),
  ('slice3: heard without a picture that loads', DAEMON, '      current = self.condition(*key, now_ns)\n',
   '      self._heard(key, self._role_of(key))\n      current = self.condition(*key, now_ns)\n'),
  ('slice3: future stamp checked after it is remembered', SOURCE, "    if t_ns - now_ns > MAX_AHEAD_NS:    #", "    self.taken[key] = t_ns\n    if t_ns - now_ns > MAX_AHEAD_NS:    #"),
  ('round3: a wide bulge passes', PARAMS, 'horizon_bulge_deg: float = 1.0', 'horizon_bulge_deg: float = 3.0'),
  ('slice3: silent after one minute', DAEMON, 'SILENT_NS = 600_000_000_000', 'SILENT_NS = 60_000_000_000'),
  ('slice3: one answer clears every silence', DAEMON, '    self.silent.discard((key[0], role))\n', '    self.silent.clear()\n'),
  ('slice3: silence counted when not asked', DAEMON, '    for key in wanted:\n      self.asking[key]', '    for key in set(self.asking) | wanted:\n      self.asking[key]'),
  ('slice3: a note from a stale status is shown', PUBLISH, ' and state != "off" else ""', ' else ""'),
  ('slice3: the picture of another pod is taken', SOURCE, 'fd = os.open(self._path(key, "pic"),',
   'fd = os.open(next((os.path.join(self.directory, n) for n in sorted(os.listdir(self.directory)) if n.endswith(f".{key[1]}.pic")), ""),'),
  ('round3: gives up at 10 km', PARAMS, 'give_up_m: float = 20000.0', 'give_up_m: float = 10000.0'),
]


def main(wanted):
  env = {**os.environ, "PYTHONDONTWRITEBYTECODE": "1", "OPENBLAS_NUM_THREADS": "1", "OMP_NUM_THREADS": "1"}
  tmp = Path(tempfile.mkdtemp(prefix="bodylearn-mut-"))
  caught_by, survivors, every = {}, [], set()
  try:
    subprocess.run(["cp", "-as", f"{ROOT}/.", str(tmp)], check=True)
    env["PYTHONPATH"] = str(tmp)
    base = tmp / "openpilot/common/basedir.py"                # it follows links: a real copy, so that the tests read this tree
    base.unlink()
    shutil.copyfile(ROOT / "openpilot/common/basedir.py", base)
    head = tmp / ".git/HEAD"                                  # a tree with its own git folder (the `./dev` copy): git needs a real HEAD
    if head.is_symlink():
      head.unlink()
      shutil.copyfile(ROOT / ".git/HEAD", head)
    # git does not read a `.gitignore` that is a link: real copies, or a built tree shows its build output as new files
    for rel in subprocess.run(["git", "ls-files", "-z", "--", ".gitignore", "*/.gitignore"], cwd=ROOT, capture_output=True, check=True).stdout.decode().split("\0"):
      if rel and (ROOT / rel).is_file():
        (tmp / rel).unlink()
        shutil.copyfile(ROOT / rel, tmp / rel)
    run = [sys.executable, "-m", "pytest", "-q", "-p", "no:cacheprovider", "-n", "0", "--tb=no", "-rf"]
    listed = subprocess.run([*run, *TESTS, "--collect-only"], cwd=tmp, env=env, capture_output=True, text=True, check=True).stdout
    every = {re.sub(r"\[.*", "", line.split("::")[1]) for line in listed.splitlines() if "::" in line}
    clean = subprocess.run([*run, "-n", "3", *TESTS], cwd=tmp, env=env, capture_output=True, text=True, timeout=900)
    if clean.returncode != 0:
      raise SystemExit("the unchanged tree fails, no mutation was run:\n" + clean.stdout[-3000:])
    for name, rel, old, new in MUTATIONS:
      if wanted and not any(w in name for w in wanted):
        continue
      path = tmp / POD / rel
      existed = path.exists()
      text = path.read_text() if existed else ""
      if old is not None and text.count(old) != 1:
        raise SystemExit(f"{name}: the text to change occurs {text.count(old)} times")
      path.unlink(missing_ok=True)
      path.write_text(text + new if old is None else text.replace(old, new))
      try:
        # TESTS is in the order static, record, cut, learner, daemon.  Slice 3's own changes are held against the daemon tests alone
        tests = [TESTS[4]] if name.startswith("slice3") else TESTS[3::2] if name.startswith("round3") else TESTS[:USED_BY.get(rel, 1)]
        out = subprocess.run([*run, "-n", "3", *(["-x"] if wanted else []), *tests], cwd=tmp, env=env, capture_output=True, text=True, timeout=600).stdout
      finally:
        path.unlink()
        if existed:
          path.symlink_to(ROOT / POD / rel)
      failed = sorted({re.sub(r"\[.*", "", m) for m in re.findall(r"^(?:FAILED|ERROR) \S+?::(\S+)", out, re.M)})
      if not failed and re.search(r"\berrors?\b", out.splitlines()[-1] if out else "error"):
        failed = ["(collection error)"]
      caught_by[name] = failed
      if not failed:
        survivors.append(name)
      print(f"{'caught ' if failed else 'SURVIVED'} | {name} | {', '.join(failed)}", flush=True)
  finally:
    shutil.rmtree(tmp, ignore_errors=True)
  never = sorted(every - {t for f in caught_by.values() for t in f})
  print(f"\n{len(caught_by)} mutations, {len(survivors)} survived: {survivors}")
  if not wanted:
    print(f"{len(every)} test functions, {len(never)} never failed: {never}")
  return 1 if survivors or (never and not wanted) else 0


if __name__ == "__main__":
  sys.exit(main(sys.argv[1:]))
