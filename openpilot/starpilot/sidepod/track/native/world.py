"""ctypes binding of the native world tracker (podtrack_world.h) and `NativeWorldPipe`, the pipe behind the SidepodTracker switch.

`NativeWorldPipe` IS a `wiring.WorldPipe`: the ego dead reckoning, the order of the pictures, the time budget and the rebuild rules are the same code.
Only two things differ: a pod's front end is a set of `pw_camera` structs (the C++ side does own-car rule, measurement and rays), and the tracker is a
`pw_tracker` handle.  Pictures therefore carry the raw sensor boxes and lines.

One known difference from the Python pipe: when the SET of pods changes, the handle is made anew and every camera's door-handle memory starts again
(the Python pipe keeps it; the C interface cannot move it).

The zone safety rules (track/world/rules.py) are in the C++ too, and `rules=None` is the reference's default, the strict set.  Two switches that are off
in that set, `inside_margin` and `box_clear_margin`, are not in the C++: a set that uses one is refused.

Importing this module needs no library; making a `NativeWorldPipe` raises `NativeWorldUnavailable` when the library cannot be used."""
import ctypes as C
from dataclasses import fields, replace
import platform
import struct

import numpy as np

from ...ownmask import VIEW_NAMES
from ..world.rules import ZoneRules
from ..world.tracker import TrackView
from ..world.zone import ZoneAnswer
from ..world.wiring import WorldPipe
from .. import native as core
from ..zone import ZoneConfig
from . import NativeTrackerUnavailable, ZoneConfig as ZoneC

ABI = 2                     # PW_ABI of podtrack_world.h this binding was written against
MAX_DETS, MAX_LINES, MAX_LINE_PTS, MAX_OUT, MAX_POLY, MAX_POLY_PTS = 64, 64, 1024, 128, 16, 256
SIDES = ("left", "right")   # PW_LEFT, PW_RIGHT
REFINE, RESEAT = 0, 1
EDGE_NONE, EDGE_SLOT, EDGE_NEAR = 0, 1, 2
STATES = ("unknown", "free", "occupied")
CAUSES = ("", "vehicle", "hold", "noLane", "noEvidence", "warmup")     # 6 = external: the cause is the reason string
EXTERNAL = 6
BLOCKS = ("", "tentative", "maybe", "weakBox", "withheld", "large", "expired", "dwell", "stale", "bodyCap", "mismatch")     # PW_BLOCK_*: ZoneAnswer.block
ERR_ARG, ERR_RANGE, ERR_INTERNAL = -1, -2, -3
STAT_NAMES = ("restart", "refused_time", "refused_future", "refused_ahead", "refused_late", "reattached", "start_inside_ego", "duplicate_start",
              "non_finite_dropped", "capacity", "bad_input")
ELF_MACHINES = {0x3E: "x86_64", 0xB7: "aarch64", 0x28: "arm", 0x03: "x86"}

NOT_IMPLEMENTED_RULES = ("inside_margin", "box_clear_margin")     # ZoneRules fields the C++ takes only as None

D, I = C.c_double, C.c_int


class NativeWorldUnavailable(NativeTrackerUnavailable):
  """the library is missing, is for another processor, does not load, or does not match this binding."""


class NativeWorldFailed(RuntimeError):
  """PT_ERR_INTERNAL: the tracker's state is not to be trusted; the caller resets."""


# ---------------------------------------------------------------- mirror of podtrack_world.h
class LensC(C.Structure):
  _fields_ = [("fx", D), ("fy", D), ("cx", D), ("cy", D), ("k", D * 4), ("width", I), ("height", I)]


class CameraC(C.Structure):
  _fields_ = [("side", I), ("view", I), ("lens", LensC), ("R", D * 9), ("p", D * 3), ("n_poly", I), ("poly_n", I * MAX_POLY),
              ("poly", ((D * 2) * MAX_POLY_PTS) * MAX_POLY), ("has_handle", I), ("handle_box", D * 4), ("handle_max_width", D),
              ("handle_grow_px", D), ("handle_grow_radius", D)]


class DetC(C.Structure):
  _fields_ = [("cls", I), ("score", D), ("kx", D * 5), ("ky", D * 5), ("vis", D * 5)]


class LineC(C.Structure):
  _fields_ = [("n", I), ("xs", C.POINTER(D)), ("ys", C.POINTER(D))]


class EdgeC(C.Structure):
  _fields_ = [("kind", I), ("n", I), ("xs", C.POINTER(D)), ("ys", C.POINTER(D)), ("var", C.POINTER(D)), ("known", C.POINTER(C.c_uint8)),
              ("valid", I), ("line_id", I), ("dist", D), ("sigma", D), ("x_from", D), ("x_to", D), ("age", D)]


class PictureC(C.Structure):
  _fields_ = [("t", D), ("has_now", I), ("now", D), ("side", I), ("view", I), ("pose", D * 3), ("speed", D), ("yaw_rate", D), ("n_dets", I),
              ("dets", C.POINTER(DetC)), ("n_lines", I), ("lines", C.POINTER(LineC)), ("edge", EdgeC * 2), ("reason", I * 2)]


class TrackOutC(C.Structure):
  _fields_ = [("id", C.c_int64), ("cls", I), ("coasting", I), ("x", D), ("y", D), ("heading", D), ("length", D), ("width", D), ("speed", D),
              ("p_exist", D), ("cov", D * 9), ("vcov", D * 4), ("seen_mask", I)]


class ZoneOutC(C.Structure):
  _fields_ = [("has", I), ("state", I), ("cause", I), ("reason", I), ("narrow", I), ("share", D), ("probability", D), ("n_ids", I),
              ("ids", C.c_int64 * MAX_OUT), ("block", I)]


class OutC(C.Structure):
  _fields_ = [("t", D), ("t_ref", D), ("n", I), ("tracks", TrackOutC * MAX_OUT), ("zone", ZoneOutC * 2)]


class StatsC(C.Structure):
  _fields_ = [(n, C.c_int64) for n in STAT_NAMES]


STRUCTS = (CameraC, DetC, LineC, EdgeC, PictureC, TrackOutC, ZoneOutC, OutC, StatsC, LensC)     # the order of pw_sizeof()


# ---------------------------------------------------------------- loading
def check_architecture(path):
  """a clear message for the comma's ARM library on a PC (or the other way round): ctypes alone says 'No such file or directory'."""
  try:
    with open(path, "rb") as f:
      head = f.read(20)
  except OSError as e:
    raise NativeWorldUnavailable(f"{path} cannot be read: {e}") from e
  if len(head) < 20 or head[:4] != b"\x7fELF":
    raise NativeWorldUnavailable(f"{path} is not a shared library (no ELF header): rebuild it")
  got = ELF_MACHINES.get(struct.unpack_from("<H", head, 18)[0], "an unknown processor")
  want = platform.machine()
  if got != want:
    raise NativeWorldUnavailable(f"{path} is built for {got}, this machine is {want}: rebuild it here (make -C track/native, or scons)")


def load():
  """-> libpodtrack.so with the pw_* functions declared.  NativeWorldUnavailable for every reason it cannot be used."""
  try:
    if core._lib is None:
      check_architecture(core._find_lib())
    L = core.lib()
    if not hasattr(L, "pw_abi"):
      raise NativeWorldUnavailable("libpodtrack.so has no pw_abi: it was built before the native world tracker (rebuild it)")
    L.pw_abi.restype = I
    if L.pw_abi() != ABI:
      raise NativeWorldUnavailable(f"pw_abi is {L.pw_abi()}, the binding is for {ABI} (rebuild the library)")
    L.pw_sizeof.argtypes, L.pw_sizeof.restype = [I], I
    for which, s in enumerate(STRUCTS):
      if L.pw_sizeof(which) != C.sizeof(s):
        raise NativeWorldUnavailable(f"sizeof {s.__name__} (#{which}): library {L.pw_sizeof(which)}, binding {C.sizeof(s)} (rebuild the library)")
    L.pw_config_count.restype = I
    L.pw_config_name.argtypes, L.pw_config_name.restype = [I], C.c_char_p
    L.pw_config_default.argtypes, L.pw_config_default.restype = [I], D
    L.pw_rules_count.restype = I
    L.pw_rules_name.argtypes, L.pw_rules_name.restype = [I], C.c_char_p
    L.pw_rules_default.argtypes, L.pw_rules_default.restype = [I], D
    V, pD = C.c_void_p, C.POINTER(D)
    for name, args, res in (("pw_create", [C.POINTER(ZoneC), I, pD, I], V), ("pw_destroy", [V], None), ("pw_reset", [V], I),
                            ("pw_set_zone", [V, C.POINTER(ZoneC)], I), ("pw_set_camera", [V, C.POINTER(CameraC), I], I),
                            ("pw_remove_camera", [V, I, I], I), ("pw_frame", [V, C.POINTER(PictureC)], I),
                            ("pw_create_rules", [C.POINTER(ZoneC), I, pD, I, pD, I], V),
                            ("pw_publish", [V, D, pD, C.POINTER(I), C.POINTER(C.POINTER(OutC))], I), ("pw_get_stats", [V, C.POINTER(StatsC)], I)):
      f = getattr(L, name)
      f.argtypes, f.restype = args, res
    return L
  except NativeWorldUnavailable:
    raise
  except (OSError, AttributeError, ImportError) as e:
    raise NativeWorldUnavailable(f"libpodtrack.so cannot be used: {e}") from e


def check(rc, what):
  if rc in (ERR_ARG, ERR_RANGE):
    raise ValueError(f"{what}: {'bad argument' if rc == ERR_ARG else 'over capacity'}")
  if rc < 0:
    raise NativeWorldFailed(f"{what}: the native tracker failed ({rc})")
  return rc


def config_array(L, cfg):
  """pw_config_count() values: the fields of `cfg` (a WorldConfig) by name; the measurement constants, which follow them, keep the library's.
  A name seen a second time is a measurement constant too (`max_range` is in both, with different values)."""
  out, seen = (D * L.pw_config_count())(), set()
  for i in range(len(out)):
    name = L.pw_config_name(i).decode()
    base, _, index = name.rpartition("_")
    if name in seen:
      out[i] = L.pw_config_default(i)
    elif hasattr(cfg, name):
      out[i] = float(getattr(cfg, name))
    elif index.isdigit() and isinstance(getattr(cfg, base, None), tuple):
      if len(getattr(cfg, base)) <= int(index):
        raise ValueError(f"config: {base} is too short for the native tracker")
      out[i] = float(getattr(cfg, base)[int(index)])
    else:
      out[i] = L.pw_config_default(i)
    seen.add(name)
  if cfg is not None:
    for base in ("gain_scores", "gain_values", "cell_gaps"):
      n = sum(L.pw_config_name(i).decode().startswith(base + "_") for i in range(len(out)))
      if len(getattr(cfg, base)) != n:
        raise ValueError(f"config: {base} needs {n} values")
  return out


def rules_array(L, rules):
  """pw_rules_count() values: the fields of `rules` (a ZoneRules) by name, None as NaN.  ValueError: the library's list is not this dataclass."""
  names = [L.pw_rules_name(i).decode() for i in range(L.pw_rules_count())]
  if names != [f.name for f in fields(rules)]:
    raise ValueError("zone safety rules: the library's list is not rules.py ZoneRules (rebuild it)")
  return (D * len(names))(*[float("nan") if getattr(rules, n) is None else float(getattr(rules, n)) for n in names])


# ---------------------------------------------------------------- Python objects <-> structs
def zone_struct(zone):
  z = ZoneC()
  for f, _ in ZoneC._fields_:
    setattr(z, f, float(getattr(zone, f)))
  return z


def camera_struct(side, view, model, outline):
  """calibration.CameraModel (lens, mounting in force) + ownmask.OutlineView -> pw_camera."""
  c = CameraC(SIDES.index(side), view)
  lens = model.lens
  c.lens = LensC(lens.fx, lens.fy, lens.cx, lens.cy, (D * 4)(*lens.k), model.width, model.height)
  c.R[:] = [float(v) for v in np.asarray(model.rotation(), float).ravel()]
  c.p[:] = [float(v) for v in model.position]
  if len(outline.polygons) > MAX_POLY or any(len(p) > MAX_POLY_PTS for p in outline.polygons):
    raise ValueError("outline: too many polygons or corners for the native tracker")
  c.n_poly = len(outline.polygons)
  for q, poly in enumerate(outline.polygons):
    c.poly_n[q] = len(poly)
    for e, (u, v) in enumerate(poly):
      c.poly[q][e][0], c.poly[q][e][1] = u, v
  h = outline.handle
  if h is not None:
    c.has_handle = 1
    c.handle_box[:] = list(h.box)
    c.handle_max_width, c.handle_grow_px, c.handle_grow_radius = h.max_width, h.grow_px, h.grow_radius
  return c


def det_array(dets):
  """[(cls, score, kx5, ky5, vis5)] -> pw_det array."""
  if len(dets) > MAX_DETS:
    raise ValueError("more detections than a picture can carry")
  a = (DetC * len(dets))()
  for d, (cls, score, kx, ky, vis) in zip(a, dets, strict=True):
    d.cls, d.score = int(cls), float(score)
    d.kx[:], d.ky[:], d.vis[:] = list(kx), list(ky), list(vis)
  return a


def line_array(lines):
  """[(xs, ys)] -> (pw_line array, the point buffers to keep alive)."""
  if len(lines) > MAX_LINES:
    raise ValueError("more lines than a picture can carry")
  a, keep = (LineC * len(lines))(), []
  for o, (xs, ys) in zip(a, lines, strict=True):
    n = min(len(xs), len(ys))
    if n > MAX_LINE_PTS:
      raise ValueError("a line has more points than the wire allows")
    x, y = (D * n)(*xs[:n]), (D * n)(*ys[:n])
    keep += [x, y]
    o.n, o.xs, o.ys = n, x, y
  return a, keep


def fill_edge(o, e, keep):
  """a NearEdge of the line map, or (xs, ys, known, var) of today's edge slot, or None -> pw_edge."""
  if e is None:
    return
  if hasattr(e, "valid"):
    o.kind, o.valid, o.line_id = EDGE_NEAR, int(e.valid), int(e.line_id)
    o.dist, o.sigma, o.x_from, o.x_to, o.age = (float(v) for v in (e.dist, e.sigma, e.x_from, e.x_to, e.age))
    return
  xs, ys, known, var = e
  n = len(xs)
  x, y, k = (D * n)(*[float(v) for v in xs]), (D * n)(*[float(v) for v in ys]), (C.c_uint8 * n)(*[bool(v) for v in known])
  keep += [x, y, k]
  o.kind, o.n, o.xs, o.ys, o.known = EDGE_SLOT, n, x, y, k
  if var is not None:
    v = (D * n)(*[float(q) for q in var])
    keep.append(v)
    o.var = v


def picture_struct(pic, yaw_rate, reason_code=(0, 0), now=None):
  """tracker.Picture whose boxes are raw detections and rays raw lines -> (pw_picture, buffers to keep alive)."""
  p = PictureC()
  p.t = float(pic.t)
  if now is not None:
    p.has_now, p.now = 1, float(now)
  p.side, p.view = SIDES.index(pic.cam[0]), VIEW_NAMES.index(pic.cam[1])
  p.pose[:] = [float(v) for v in pic.pose]
  p.speed, p.yaw_rate = float(pic.speed), float(yaw_rate)
  dets, (lines, keep) = det_array(pic.boxes), line_array(pic.rays)
  keep += [dets, lines]
  p.n_dets, p.dets, p.n_lines, p.lines = len(dets), dets, len(lines), lines
  for i, side in enumerate(SIDES):
    fill_edge(p.edge[i], (pic.edges or {}).get(side), keep)
  p.reason[:] = list(reason_code)
  return p, keep


def decode_tracks(out):
  views = []
  for i in range(out.n):
    t = out.tracks[i]
    seen = tuple((SIDES[b // 2], VIEW_NAMES[b % 2]) for b in range(4) if t.seen_mask >> b & 1)
    views.append(TrackView(int(t.id), t.cls, t.x, t.y, t.heading, t.length, t.width, t.speed, t.p_exist, "coasting" if t.coasting else "confirmed",
                           seen, np.array(t.cov).reshape(3, 3), np.array(t.vcov).reshape(2, 2)))
  return views


def decode_zones(out, reasons=()):
  """-> {side: ZoneAnswer} of the sides answered.  reasons: code -> external reason string (code 0 = usable)."""
  answers = {}
  for i, side in enumerate(SIDES):
    z = out.zone[i]
    if z.has:
      cause = (reasons[z.reason] if z.reason < len(reasons) else f"external{z.reason}") if z.cause == EXTERNAL else CAUSES[z.cause]
      answers[side] = ZoneAnswer(STATES[z.state], cause, bool(z.narrow), z.share, tuple(z.ids[:z.n_ids]), z.probability,
                                 BLOCKS[z.block])
  return answers


# ---------------------------------------------------------------- the handle
class NativeTracker:
  """one pw_tracker, with the calls of tracker.WorldTracker that the pipe uses.  Not thread safe."""

  def __init__(self, zone, sides, cfg=None, library=None, rules=None):
    self.h = None
    self.lib = library or load()
    self.sides = tuple(sides)
    self.cfg_array = config_array(self.lib, cfg)
    mask = sum(1 << SIDES.index(s) for s in set(self.sides))
    values = rules_array(self.lib, ZoneRules() if rules is None else rules)
    self.h = self.lib.pw_create_rules(C.byref(zone_struct(zone)), mask, self.cfg_array, len(self.cfg_array), values, len(values))
    if not self.h:
      raise ValueError("pw_create_rules refused the zone, the configuration or the zone safety rules")
    self.t, self.published, self.cameras = None, {}, {}      # cameras: (side, view number) -> the pw_camera the handle holds

  def close(self):
    if self.h:
      self.lib.pw_destroy(self.h)
      self.h = None

  def __del__(self):
    self.close()

  def set_zone(self, zone):
    check(self.lib.pw_set_zone(self.h, C.byref(zone_struct(zone))), "set_zone")

  def put_camera(self, camera, mode):
    check(self.lib.pw_set_camera(self.h, C.byref(camera), mode), "set_camera")
    self.cameras[(SIDES[camera.side], camera.view)] = camera

  def reseat(self, side, view, camera):
    """the front end of `side` was built anew.  camera: the pw_camera of this view now, or None (no camera, or no outline)."""
    if side not in self.sides:
      return
    if camera is not None:
      self.put_camera(camera, RESEAT)
      return
    old = self.cameras.pop((side, view), None)
    if old is not None:       # the reference's "reseat" also forgets the range error of the tracks of a camera that is gone
      check(self.lib.pw_set_camera(self.h, C.byref(old), RESEAT), "set_camera")
      check(self.lib.pw_remove_camera(self.h, SIDES.index(side), view), "remove_camera")

  def frame(self, pic):
    """-> False when the picture is refused (time guard)."""
    boxes, yaw_rate = pic.boxes
    p, keep = picture_struct(replace(pic, boxes=boxes), yaw_rate)
    rc = check(self.lib.pw_frame(self.h, C.byref(p)), "frame")
    del keep
    if rc == 0:
      self.t = pic.t
    return rc == 0

  def publish(self, t_ref, pose):
    out = C.POINTER(OutC)()
    check(self.lib.pw_publish(self.h, float(t_ref), (D * 3)(*pose), None, C.byref(out)), "publish")
    self.published = decode_zones(out.contents)
    return decode_tracks(out.contents)

  def stats(self):
    s = StatsC()
    check(self.lib.pw_get_stats(self.h, C.byref(s)), "stats")
    return {n: getattr(s, n) for n in STAT_NAMES}


class NativeFront:
  """what the pipe asks of a pod's front end: it hands the raw picture through, the C++ side does the work."""
  views, placer = (None, None), None

  def __init__(self, side, models, outlines):
    """models: (front, rear) CameraModel or None.  ValueError: no outline for a camera that is there, or sizes that differ."""
    self.side, self.cams, self.origins = side, [None, None], [(0.0, 0.0), (0.0, 0.0)]
    for k, (view, m) in enumerate(zip(VIEW_NAMES, models, strict=True)):
      if m is None:
        continue
      outline = outlines.view(side, view)
      if outline is None:
        raise ValueError(f"no body outline for {side} {view}")
      if (outline.width, outline.height) != (m.width, m.height):
        raise ValueError("outline and lens are for different picture sizes")
      self.cams[k] = camera_struct(side, k, m, outline)
      self.origins[k] = (float(m.position[0]), float(m.position[1]))

  def cam_id(self, k):
    return (self.side, VIEW_NAMES[k])

  def origin(self, k):
    return self.origins[k]

  def boxes(self, k, t, detections, speed, yaw_rate):
    return (detections, yaw_rate)

  def rays(self, k, lines):
    return lines


class NativeWorldPipe(WorldPipe):
  def __init__(self, cfg=None, budget_s=None, clock=None, rules=None):
    """rules: None = the reference's default, the strict set.  A set the C++ does not have is refused, it would silently not be applied."""
    rules = ZoneRules() if rules is None else rules
    missing = [n for n in NOT_IMPLEMENTED_RULES if getattr(rules, n) is not None]
    if missing:
      raise NativeWorldUnavailable(f"the C++ tracker does not have these zone safety rules: {', '.join(missing)}")
    self.lib = load()
    super().__init__(cfg, budget_s, rules=rules, **({} if clock is None else {"clock": clock}))
    NativeTracker(ZoneConfig(), ("left",), self.cfg, self.lib, self.rules).close()     # what C++ cannot hold is found now, not on the road

  def reset(self):
    if getattr(self, "trk", None) is not None:
      self.trk.close()
    super().reset()

  def _build_front(self, side, models, zone, outlines):
    return NativeFront(side, models, outlines)

  def _reseat(self, side, fe):
    for view in range(len(VIEW_NAMES)):
      self.trk.reseat(side, view, None if fe is None else fe.cams[view])

  def _new_tracker(self, zone, sides):
    trk = NativeTracker(zone, sides, self.cfg, self.lib, self.rules)
    for side in sides:
      for camera in self.front[side][1].cams:
        if camera is not None:
          trk.put_camera(camera, REFINE)
    if self.trk is not None:
      self.trk.close()
    return trk

