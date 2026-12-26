"""Struct layout, exact round trips of the binding, and every argument check of podtrack_world.h.  Owner: package 7.

The layout and round-trip tests build a small C++ probe against the header itself: it reports the offset of every member and copies every value of a
struct the binding filled, so that a binding that swaps two fields of one type is caught as well as a wrong size."""
import ctypes as C
import dataclasses
import math
import re
import subprocess
from pathlib import Path

import numpy as np
import pytest

from openpilot.starpilot.sidepod import calibration, ownmask
from openpilot.starpilot.sidepod.tests import world_scenes as S
from openpilot.starpilot.sidepod.tests.cxx import cxx_command
from openpilot.starpilot.sidepod.tests.strict import skip_missing_tool
from openpilot.starpilot.sidepod.track import native as core
from openpilot.starpilot.sidepod.track.native import world as N
from openpilot.starpilot.sidepod.track.measure import MeasureConfig
from openpilot.starpilot.sidepod.track.world.config import WorldConfig
from openpilot.starpilot.sidepod.track.world.edge import NearEdge
from openpilot.starpilot.sidepod.track.world.rules import ZoneRules
from openpilot.starpilot.sidepod.track.world.tracker import Picture
from openpilot.starpilot.sidepod.track.zone import ZoneConfig

NATIVE = Path(N.__file__).parent
HEADER = (NATIVE / "podtrack_world.h").read_text()
NAMES = {N.CameraC: "pw_camera", N.DetC: "pw_det", N.LineC: "pw_line", N.EdgeC: "pw_edge", N.PictureC: "pw_picture", N.TrackOutC: "pw_track_out",
         N.ZoneOutC: "pw_zone_out", N.OutC: "pw_out", N.StatsC: "pw_stats", N.LensC: "pw_lens"}

PROBE = r"""
#include <cstddef>
#include "podtrack_world.h"
#define EXPORT extern "C" __attribute__((visibility("default")))
EXPORT long offsets(long* out) {
  long n = 0;
%s
  return n;
}
EXPORT long read_camera(const pw_camera* c, double* out) {
  long n = 0;
  auto put = [&](double v) { out[n++] = v; };
  put(c->side); put(c->view);
  put(c->lens.fx); put(c->lens.fy); put(c->lens.cx); put(c->lens.cy);
  for (double v : c->lens.k) put(v);
  put(c->lens.width); put(c->lens.height);
  for (double v : c->R) put(v);
  for (double v : c->p) put(v);
  put(c->n_poly);
  for (int q = 0; q < c->n_poly; q++) {
    put(c->poly_n[q]);
    for (int e = 0; e < c->poly_n[q]; e++) { put(c->poly[q][e][0]); put(c->poly[q][e][1]); }
  }
  put(c->has_handle);
  for (double v : c->handle_box) put(v);
  put(c->handle_max_width); put(c->handle_grow_px); put(c->handle_grow_radius);
  return n;
}
EXPORT long read_picture(const pw_picture* p, double* out) {
  long n = 0;
  auto put = [&](double v) { out[n++] = v; };
  put(p->t); put(p->has_now); put(p->now); put(p->side); put(p->view);
  for (double v : p->pose) put(v);
  put(p->speed); put(p->yaw_rate); put(p->n_dets);
  for (int i = 0; i < p->n_dets; i++) {
    const pw_det& d = p->dets[i];
    put(d.cls); put(d.score);
    for (double v : d.kx) put(v);
    for (double v : d.ky) put(v);
    for (double v : d.vis) put(v);
  }
  put(p->n_lines);
  for (int i = 0; i < p->n_lines; i++) {
    put(p->lines[i].n);
    for (int k = 0; k < p->lines[i].n; k++) { put(p->lines[i].xs[k]); put(p->lines[i].ys[k]); }
  }
  for (const pw_edge& e : p->edge) {
    put(e.kind);
    if (e.kind == PW_EDGE_SLOT) {
      put(e.n);
      for (int k = 0; k < e.n; k++) { put(e.xs[k]); put(e.ys[k]); put(e.known[k]); if (e.var) put(e.var[k]); }
      put(e.var != nullptr);
    } else if (e.kind == PW_EDGE_NEAR) {
      put(e.valid); put(e.line_id); put(e.dist); put(e.sigma); put(e.x_from); put(e.x_to); put(e.age);
    }
  }
  put(p->reason[0]); put(p->reason[1]);
  return n;
}
EXPORT void write_out(pw_out* o) {
  o->t = 11.25; o->t_ref = 11.375; o->n = 2;
  for (int i = 0; i < 2; i++) {
    pw_track_out& t = o->tracks[i];
    const double b = 100 * (i + 1);
    t.id = (int64_t{1} << 40) + i; t.cls = 1 + i; t.coasting = i;
    t.x = b + 1; t.y = b + 2; t.heading = b + 3; t.length = b + 4; t.width = b + 5; t.speed = b + 6; t.p_exist = b + 7;
    for (int k = 0; k < 9; k++) t.cov[k] = b + 10 + k;
    for (int k = 0; k < 4; k++) t.vcov[k] = b + 20 + k;
    t.seen_mask = i ? 0 : 13;
  }
  for (int s = 0; s < 2; s++) {
    pw_zone_out& z = o->zone[s];
    z.has = 1; z.state = s ? PW_OCCUPIED : PW_UNKNOWN; z.cause = s ? PW_CAUSE_HOLD : PW_CAUSE_EXTERNAL; z.reason = s ? 0 : 2; z.narrow = s;
    z.share = 0.125 + s; z.probability = 0.25 + s; z.n_ids = 2; z.ids[0] = 7 + s; z.ids[1] = (int64_t{1} << 40) + s;
  }
}
EXPORT void write_stats(pw_stats* s) {
  s->restart = 1; s->refused_time = 2; s->refused_future = 3; s->refused_ahead = 4; s->refused_late = 5; s->reattached = 6;
  s->start_inside_ego = 7; s->duplicate_start = 8; s->non_finite_dropped = 9; s->capacity = 10; s->bad_input = 11;
}
"""


def members(struct):
  return [f[0] for f in struct._fields_]


@pytest.fixture(scope="module")
def probe(tmp_path_factory):
  cxx = cxx_command()
  if cxx is None:
    skip_missing_tool("no C++ compiler")
  d = tmp_path_factory.mktemp("probe")
  body = "\n".join(f"  out[n++] = offsetof({c}, {m});" for s, c in NAMES.items() for m in members(s))
  (d / "probe.cpp").write_text(PROBE % body)
  subprocess.run([*cxx, "-std=c++17", "-shared", "-fPIC", "-I", str(NATIVE), str(d / "probe.cpp"), "-o", str(d / "probe.so")], check=True)
  return C.CDLL(str(d / "probe.so"))


def test_every_member_is_at_the_headers_offset(probe):
  out = (C.c_long * 200)()
  probe.offsets.restype = C.c_long
  n = probe.offsets(out)
  want = [(NAMES[s], m, getattr(s, m).offset) for s in NAMES for m in members(s)]
  assert n == len(want) and [(c, m, out[i]) for i, (c, m, _) in enumerate(want)] == want


def test_sizes_match_the_library_and_the_names_the_header():
  lib = N.load()
  assert lib.pw_abi() == N.ABI == int(re.search(r"#define PW_ABI (\d+)", HEADER).group(1))
  assert [lib.pw_sizeof(i) for i in range(10)] == [C.sizeof(s) for s in N.STRUCTS]
  for name in ("PW_MAX_DETS", "PW_MAX_LINES", "PW_MAX_LINE_PTS", "PW_MAX_OUT", "PW_MAX_POLY", "PW_MAX_POLY_PTS"):
    assert getattr(N, name[3:]) == int(re.search(rf"#define {name} (\d+)", HEADER).group(1))


def read(probe, fn, struct):
  out = (C.c_double * 20000)()
  f = getattr(probe, fn)
  f.restype = C.c_long
  return list(out[:f(C.byref(struct), out)])


def outline():
  doc = S.outline_document()
  doc["outlines"][1]["handle"] = dict(box=[11.5, 12.5, 13.5, 14.5], maxWidth=15.5, growPx=16.5, growRadius=17.5)
  return ownmask.parse_outlines(doc).view("left", "rear")


def test_camera_round_trip(probe):
  doc = S.calibration_document("left")
  doc["cameras"][1]["lens"] = dict(fx=561.0, fy=562.0, cx=963.0, cy=541.0, k=[0.011, -0.002, 0.0003, -0.00004])
  m = calibration.parse(doc).cameras[1]
  o = outline()
  got = read(probe, "read_camera", N.camera_struct("left", 1, m, o))
  want = [0, 1, 561.0, 562.0, 963.0, 541.0, 0.011, -0.002, 0.0003, -0.00004, 1920, 1080, *m.rotation().ravel(), *m.position, len(o.polygons)]
  for p in o.polygons:
    want += [len(p), *[v for uv in p for v in uv]]
  want += [1, 11.5, 12.5, 13.5, 14.5, 15.5, 16.5, 17.5]
  assert got == want
  bare = N.camera_struct("right", 0, m, ownmask.OutlineView("right", "front", 1920, 1080, o.polygons))
  assert (bare.side, bare.view, bare.has_handle) == (1, 0, 0)


def picture():
  dets = [(c, 0.5 + c / 16, [c + i + 0.25 for i in range(5)], [c + i + 0.5 for i in range(5)], [c + i + 0.75 for i in range(5)]) for c in (0, 4)]
  lines = [([1.5, 2.5, 3.5], [4.5, 5.5, 6.5]), ([7.5], [8.5])]
  edges = {"left": (np.array([1.0, 2.0]), np.array([3.0, 4.0]), np.array([True, False]), np.array([0.5, 0.25])),
           "right": NearEdge(True, 2.5, 0.125, -1.5, 3.5, 0.0625, 9)}
  return Picture(12.5, ("right", "rear"), (0.0, 0.0), (1.5, -2.5, 0.75), 13.25, dets, None, lines, None, edges)


def test_picture_round_trip(probe):
  pic = picture()
  p, keep = N.picture_struct(pic, -0.125, reason_code=(3, 4), now=12.75)
  want = [12.5, 1, 12.75, 1, 1, 1.5, -2.5, 0.75, 13.25, -0.125, 2]
  for c, score, kx, ky, vis in pic.boxes:
    want += [c, score, *kx, *ky, *vis]
  want += [2, 3, 1.5, 4.5, 2.5, 5.5, 3.5, 6.5, 1, 7.5, 8.5]
  want += [N.EDGE_SLOT, 2, 1.0, 3.0, 1, 0.5, 2.0, 4.0, 0, 0.25, 1]
  want += [N.EDGE_NEAR, 1, 9, 2.5, 0.125, -1.5, 3.5, 0.0625]
  want += [3, 4]
  assert read(probe, "read_picture", p) == want
  pic.edges = {"left": (np.zeros(0), np.zeros(0), np.zeros(0, bool), None)}
  p, keep = N.picture_struct(pic, 0.0)
  assert (p.has_now, p.edge[0].kind, p.edge[0].n, bool(p.edge[0].var), p.edge[1].kind) == (0, N.EDGE_SLOT, 0, False, N.EDGE_NONE)


def test_published_tracks_and_zones_round_trip(probe):
  out = N.OutC()
  probe.write_out(C.byref(out))
  a, b = N.decode_tracks(out)
  for i, v in enumerate((a, b)):
    base = 100 * (i + 1)
    assert (v.id, v.cls, v.x, v.y, v.heading, v.length, v.width, v.speed, v.p_exist) == ((1 << 40) + i, 1 + i, *[base + k for k in range(1, 8)])
    assert np.array_equal(v.cov, base + 10 + np.arange(9.0).reshape(3, 3)) and np.array_equal(v.vcov, base + 20 + np.arange(4.0).reshape(2, 2))
  assert a.state == "confirmed" and a.seen_by == (("left", "front"), ("right", "front"), ("right", "rear"))
  assert b.state == "coasting" and b.seen_by == ()
  z = N.decode_zones(out, (None, "link", "podMoved"))
  left, right = z["left"], z["right"]
  assert (left.state, left.cause, left.narrow, left.share, left.probability, left.ids) == ("unknown", "podMoved", False, 0.125, 0.25, (7, 1 << 40))
  assert (right.state, right.cause, right.narrow, right.share, right.probability, right.ids) == \
    ("occupied", "hold", True, 1.125, 1.25, (8, (1 << 40) + 1))
  assert N.decode_zones(out)["left"].cause == "external2"
  out.zone[0].has = 0
  assert list(N.decode_zones(out)) == ["right"]
  causes = [N.CAUSES[i] for i in range(6)]
  assert causes == ["", "vehicle", "hold", "noLane", "noEvidence", "warmup"]
  enum = re.search(r"enum \{ PW_CAUSE_NONE = 0, ([^}]*)\}", HEADER).group(1).split(",")
  assert [e.strip() for e in enum] == ["PW_CAUSE_VEHICLE", "PW_CAUSE_HOLD", "PW_CAUSE_NO_LANE", "PW_CAUSE_NO_EVIDENCE", "PW_CAUSE_WARMUP",
                                       "PW_CAUSE_EXTERNAL"]


def test_counters_round_trip(probe):
  s = N.StatsC()
  probe.write_stats(C.byref(s))
  assert [getattr(s, n) for n in N.STAT_NAMES] == list(range(1, 12))
  assert N.STAT_NAMES == tuple(n.strip() for n in re.search(r"int64_t ([^;]*);\s*\} pw_stats;", HEADER, re.S).group(1).split(","))


def test_the_configuration_goes_by_name():
  lib = N.load()
  cfg = WorldConfig(acc=2.5, max_tracks=17, gain_values=(1.0, 2.0, 3.0, 4.0, 5.0), cell_gaps=(1.0, 2.0, 3.0), len_on=False)
  a = N.config_array(lib, cfg)
  got = {lib.pw_config_name(i).decode(): a[i] for i in range(len(a))}
  assert (got["acc"], got["max_tracks"], got["gain_values_4"], got["cell_gaps_1"], got["len_on"]) == (2.5, 17, 5.0, 2.0, 0)
  assert got["across_m"] == 0.13 and got["cells_along"] == 11
  for bad in (dict(gain_values=(1.0,)), dict(cell_gaps=(1.0, 2.0, 3.0, 4.0))):
    with pytest.raises(ValueError):
      N.config_array(lib, WorldConfig(**bad))


@pytest.mark.parametrize("cfg", [None, WorldConfig(), WorldConfig(max_range=33.0)])
def test_the_measurement_constants_are_the_measurement_models(cfg):
  """both configurations have a `max_range`, with different values: by name alone the measurement one would get the tracker's."""
  lib = N.load()
  a = N.config_array(lib, cfg)
  names = [lib.pw_config_name(i).decode() for i in range(len(a))]
  first, last = names.index("max_range"), len(names) - 1 - names[::-1].index("max_range")
  assert first != last
  assert a[first] == (cfg or WorldConfig()).max_range and a[last] == MeasureConfig().max_range


# ---------------------------------------------------------------- refusals
def zone(**kw):
  return N.zone_struct(ZoneConfig(**dict(S.ZONE, **kw)))


@pytest.fixture
def lib():
  return N.load()


@pytest.fixture
def handle(lib):
  h = lib.pw_create(C.byref(zone()), 1, None, 0)
  assert h
  yield h
  lib.pw_destroy(h)


def camera(side="left", view=1):
  m = calibration.parse(S.calibration_document(side)).cameras[view]
  return N.camera_struct(side, view, m, ownmask.parse_outlines(S.outline_document((side,))).view(side, N.VIEW_NAMES[view]))


def test_create_accepts_the_defaults(lib):
  a = N.config_array(lib, WorldConfig())
  for args in ((None, 0), (a, len(a))):
    for sides in (1, 2, 3):
      h = lib.pw_create(C.byref(zone()), sides, *args)
      assert h
      lib.pw_destroy(h)
  lib.pw_destroy(None)


@pytest.mark.parametrize("name,value", [("cells_along", 12), ("cells_along", 10), ("cells_along", 33), ("cells_along", 0), ("max_tracks", 65),
                                        ("max_tracks", 0), ("max_tracks", -1), ("n_conf", 2.5), ("twin_n", 3e9), ("acc", math.nan),
                                        ("gate", math.inf)])
def test_create_refuses_a_configuration_it_cannot_hold(lib, name, value):
  a = N.config_array(lib, WorldConfig())
  i = [lib.pw_config_name(k).decode() for k in range(len(a))].index(name)
  a[i] = value
  assert not lib.pw_create(C.byref(zone()), 1, a, len(a))


def test_create_refuses_bad_arguments(lib):
  a = N.config_array(lib, WorldConfig())
  assert not lib.pw_create(None, 1, None, 0)
  for sides in (0, 4, -1):
    assert not lib.pw_create(C.byref(zone()), sides, None, 0)
  for n in (0, len(a) - 1, len(a) + 1):
    assert not lib.pw_create(C.byref(zone()), 1, a, n)
  for kw in bad_zones():
    assert not lib.pw_create(C.byref(zone(**kw)), 1, None, 0), kw


def test_create_with_rules(lib):
  want = ZoneRules()
  for rules in (want, ZoneRules.as_ported()):
    a = N.rules_array(lib, rules)
    h = lib.pw_create_rules(C.byref(zone()), 3, None, 0, a, len(a))
    assert h
    lib.pw_destroy(h)
  h = lib.pw_create_rules(C.byref(zone()), 1, None, 0, None, 0)
  assert h
  lib.pw_destroy(h)


@pytest.mark.parametrize("name,value", [("free_dwell_s", math.nan), ("expired_unknown", math.nan), ("weak_n", math.nan), ("weak_n", 2.5),
                                        ("withheld_n", 3e9), ("free_all_cells", 0.5), ("large_no_release", 2.0), ("free_dwell_s", math.inf),
                                        ("inside_margin", 0.3), ("box_clear_margin", 1.5)])
def test_create_refuses_rules_it_cannot_hold(lib, name, value):
  a = N.rules_array(lib, ZoneRules())
  i = [f.name for f in dataclasses.fields(ZoneRules)].index(name)
  a[i] = value
  assert not lib.pw_create_rules(C.byref(zone()), 1, None, 0, a, len(a))


def test_create_refuses_a_wrong_number_of_rules(lib):
  a = N.rules_array(lib, ZoneRules())
  for n in (0, len(a) - 1, len(a) + 1):
    assert not lib.pw_create_rules(C.byref(zone()), 1, None, 0, a, n)


def bad_zones():
  fields = [f for f, _ in core.ZoneConfig._fields_]
  return [{f: v} for f in fields for v in (math.nan, math.inf)] + [dict(ego_front=-1.0), dict(ego_front=-2.0), dict(ego_half_width=0.0),
                                                                    dict(ego_half_width=-0.9)]


def test_set_zone_refuses_bad_values(lib, handle):
  assert lib.pw_set_zone(handle, C.byref(zone(ego_front=3.6))) == 0
  assert lib.pw_set_zone(None, C.byref(zone())) == N.ERR_ARG and lib.pw_set_zone(handle, None) == N.ERR_ARG
  for kw in bad_zones():
    assert lib.pw_set_zone(handle, C.byref(zone(**kw))) == N.ERR_ARG, kw


def frame(lib, handle, change=None, side="left", view="rear"):
  p, keep = N.picture_struct(Picture(1.0, (side, view), (0.0, 0.0), (0.0, 0.0, 0.0), 5.0, [(0, 0.9, [900] * 5, [700] * 5, [1.0] * 5)], None,
                                     [([10.0, 20.0], [700.0, 710.0])], None, {"left": (np.zeros(3), np.ones(3), np.ones(3, bool), None)}), 0.0)
  if change:
    change(p)
  return lib.pw_frame(handle, C.byref(p))


def put(**kw):
  def change(p):
    for k, v in kw.items():
      setattr(p, k, v)
  return change


def on_line(n=None, xs=True):
  def change(p):
    if n is not None:
      p.lines[0].n = n
    if not xs:
      p.lines[0].xs = None
  return change


def on_edge(**kw):
  def change(p):
    for k, v in kw.items():
      setattr(p.edge[0], k, v)
  return change


def on_det(cls):
  def change(p):
    p.dets[0].cls = cls
  return change


def on_pose(v):
  def change(p):
    p.pose[2] = v
  return change


BAD_PICTURES = [(put(side=2), N.ERR_ARG), (put(side=-1), N.ERR_ARG), (put(view=2), N.ERR_ARG), (put(n_dets=-1), N.ERR_ARG),
                (put(n_lines=-1), N.ERR_ARG), (put(n_dets=65), N.ERR_RANGE), (put(n_lines=65), N.ERR_RANGE), (put(dets=None), N.ERR_ARG),
                (put(lines=None), N.ERR_ARG), (on_pose(math.nan), N.ERR_ARG), (put(speed=math.inf), N.ERR_ARG), (on_det(5), N.ERR_ARG),
                (on_det(-1), N.ERR_ARG), (on_line(n=-1), N.ERR_ARG), (on_line(n=1025), N.ERR_RANGE), (on_line(xs=False), N.ERR_ARG),
                (on_edge(kind=3), N.ERR_ARG), (on_edge(n=-1), N.ERR_ARG), (on_edge(n=257), N.ERR_RANGE), (on_edge(xs=None), N.ERR_ARG),
                (on_edge(known=None), N.ERR_ARG)]


def test_frame_refuses_bad_pictures(lib, handle):
  assert frame(lib, handle) == N.ERR_ARG                         # no camera yet
  assert lib.pw_set_camera(handle, C.byref(camera()), N.REFINE) == 0
  assert frame(lib, handle) in (0, 1)
  for i, (change, code) in enumerate(BAD_PICTURES):
    assert frame(lib, handle, change) == code, i
  assert frame(lib, handle, view="front") == N.ERR_ARG and frame(lib, handle, side="right") == N.ERR_ARG
  assert lib.pw_frame(handle, None) == N.ERR_ARG and lib.pw_frame(None, C.byref(N.PictureC())) == N.ERR_ARG
  assert frame(lib, handle) in (0, 1)


def bad_cameras():
  def lens(**kw):
    def change(c):
      for k, v in kw.items():
        setattr(c.lens, k, v)
    return change

  def item(array, i, v):
    def change(c):
      getattr(c, array)[i] = v
    return change

  def corner(v):
    def change(c):
      c.poly[0][1][0] = v
    return change

  def k(c):
    c.lens.k[3] = math.nan

  return [put(side=2), put(side=-1), put(view=2), put(side=1), lens(width=15), lens(width=8193), lens(height=0), lens(fx=0.0), lens(fy=math.nan),
          lens(cx=math.inf), k, item("R", 4, math.nan), item("p", 2, math.inf), put(n_poly=0), put(n_poly=17), item("poly_n", 0, 2),
          item("poly_n", 0, 257), corner(math.nan), corner(2e5), item("handle_box", 1, math.nan), put(handle_grow_px=math.inf),
          put(handle_max_width=math.nan), put(handle_grow_radius=2e5)]


def test_set_camera_refuses_and_changes_nothing(lib, handle):
  """refused: no camera appears, and a camera that is there stays usable."""
  for have in (False, True):
    for i, change in enumerate(bad_cameras()):
      c = camera()
      c.has_handle = 1
      change(c)
      assert lib.pw_set_camera(handle, C.byref(c), N.RESEAT) == N.ERR_ARG, i
      assert (frame(lib, handle) != N.ERR_ARG) == have, i
    assert lib.pw_set_camera(handle, C.byref(camera()), N.REFINE) == 0
  c = camera()
  assert lib.pw_set_camera(handle, C.byref(c), 2) == N.ERR_ARG and lib.pw_set_camera(handle, None, N.REFINE) == N.ERR_ARG
  assert lib.pw_set_camera(None, C.byref(c), N.REFINE) == N.ERR_ARG
  assert lib.pw_remove_camera(handle, 2, 0) == N.ERR_ARG and lib.pw_remove_camera(handle, 0, -1) == N.ERR_ARG
  assert lib.pw_remove_camera(None, 0, 0) == N.ERR_ARG and frame(lib, handle) != N.ERR_ARG
  assert lib.pw_remove_camera(handle, 0, 1) == 0 and frame(lib, handle) == N.ERR_ARG


def test_publish_stats_and_reset_refuse_bad_arguments(lib, handle):
  out, pose, s = C.POINTER(N.OutC)(), (C.c_double * 3)(), N.StatsC()
  assert lib.pw_publish(handle, 1.0, pose, None, C.byref(out)) == 0 and out.contents.n == 0 and not out.contents.zone[0].has
  assert lib.pw_publish(None, 1.0, pose, None, C.byref(out)) == N.ERR_ARG
  assert lib.pw_publish(handle, 1.0, None, None, C.byref(out)) == N.ERR_ARG and lib.pw_publish(handle, 1.0, pose, None, None) == N.ERR_ARG
  assert lib.pw_publish(handle, 1.0, (C.c_double * 3)(0, math.nan, 0), None, C.byref(out)) == N.ERR_ARG
  assert lib.pw_get_stats(handle, C.byref(s)) == 0 and lib.pw_get_stats(handle, None) == N.ERR_ARG
  assert lib.pw_get_stats(None, C.byref(s)) == N.ERR_ARG and lib.pw_reset(None) == N.ERR_ARG and lib.pw_reset(handle) == 0


# ---------------------------------------------------------------- loading
def test_a_stale_or_foreign_library_is_refused(monkeypatch, tmp_path):
  real = N.load()

  class Changed:
    def __init__(self, **kw):
      self.__dict__.update(kw)

    def __getattr__(self, name):
      return getattr(real, name)

  def refused(lib, match):
    monkeypatch.setattr(core, "lib", lambda: lib)
    with pytest.raises(N.NativeWorldUnavailable, match=match):
      N.load()

  def fn(value):
    def f(*a):
      return value
    return f

  refused(Changed(pw_abi=fn(N.ABI + 1)), f"pw_abi is {N.ABI + 1}")
  for which in range(10):
    size = lambda i, which=which: real.pw_sizeof(i) + (i == which)
    refused(Changed(pw_sizeof=size), rf"#{which}")

  (tmp_path / "old.cpp").write_text('extern "C" int pt_abi_version() { return 5; }\n')
  cxx = cxx_command()
  subprocess.run([*cxx, "-shared", "-fPIC", str(tmp_path / "old.cpp"), "-o", str(tmp_path / "old.so")], check=True)
  refused(C.CDLL(str(tmp_path / "old.so")), "no pw_abi")

  def load_error():
    raise OSError("cannot open shared object file")

  monkeypatch.setattr(core, "lib", load_error)
  with pytest.raises(N.NativeWorldUnavailable, match="cannot open"):
    N.load()


def test_a_file_that_is_no_library_is_refused(tmp_path):
  p = tmp_path / "libpodtrack.so"
  p.write_text("version https://git-lfs.github.com/spec/v1\n")
  with pytest.raises(N.NativeWorldUnavailable, match="not a shared library"):
    N.check_architecture(p)
  with pytest.raises(N.NativeWorldUnavailable, match="cannot be read"):
    N.check_architecture(tmp_path / "gone.so")
