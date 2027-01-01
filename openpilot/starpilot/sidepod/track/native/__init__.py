"""ctypes binding of the native (C++17) tracker core: `NativePodTracker` = `PodTracker` with the same constructor, `step`
signature and output dataclasses (including the `debug` records used by the replay test).

    from openpilot.starpilot.sidepod.track.native import NativePodTracker
    tracker = NativePodTracker(TrackerConfig(), [CameraCalib(...), ...])
    out = tracker.step(t, Measurements(...), ego_samples)

The library `libpodtrack.so` is built by SCons (host + device builds), or standalone with `make` in this directory; the
`PODTRACK_LIB` environment variable names an explicit path.  Importing this module without a built library raises
`NativeTrackerUnavailable` (an ImportError) with the build instructions.
"""
import ctypes as C

from openpilot.starpilot.sidepod.release import dev_env
import dataclasses
import math
import os
from pathlib import Path

import numpy as np

from ..ego import EgoSample  # noqa: F401
from ..nearedge import REASONS as NEAR_REASONS, SOURCES as NEAR_SOURCES, NearEdgeOut
from ..pod_tracker import CameraSlotsFull, kp_box  # noqa: F401
from ..types import Measurements as PyMeasurements
from ..types import (CameraCalib, FrameResult, Health, LaneBoundaryOut, SideZoneOut, TrackerConfig, TrackerOutput, TrackOut)

MAX_CAMERAS, MAX_TRACKS, MAX_STATIONS, MAX_CLASSES, MAX_STATS = 8, 128, 256, 8, 48
NAME_LEN, REASON_LEN = 32, 96
KEYS, EKEYS = ('L2', 'L1', 'R1', 'R2'), ('EL', 'ER')
STATE_NAMES = ('tentative', 'confirmed', 'coasting')
ZONE_STATES = ('occupied', 'free', 'unknown')
KNOWN_VAR = 0.3 ** 2


class NativeTrackerUnavailable(ImportError):
  pass


def _find_lib():
  cands = []
  if dev_env('PODTRACK_LIB'):
    cands.append(Path(dev_env('PODTRACK_LIB')))
  here = Path(__file__).parent
  cands += [here / 'libpodtrack.so', here / 'build' / 'libpodtrack.so']
  for c in cands:
    if c.is_file():
      return c
  raise NativeTrackerUnavailable(
    'libpodtrack.so not found (looked in ' + ', '.join(str(c) for c in cands) + '). Build it with `scons openpilot/starpilot/sidepod/track/native/'
    'libpodtrack.so` (or `./dev python` which builds the host runtime), or standalone: `make -C ' + str(here) + '`; PODTRACK_LIB overrides the path.')


# ======================================================================== ctypes mirror of podtrack.h
D = C.c_double
I = C.c_int


class Params(C.Structure):
  _fields_ = [('HIGH', D), ('LOW', D), ('GATE_D2', D), ('GATE_D2_LOW', D), ('GATE_COAST', D), ('BIAS_STATE', I), ('BIAS_AS_WHITE', I),
              ('V0_EGO_FRAC', D), ('SIG_V0', D * 2), ('Q_OBS', D), ('IOU_RESCUE', D), ('IOU_W', D), ('ACC_GATE', D), ('N_CONFIRM', I),
              ('N_CONFIRM_VEH', I), ('N_CONFIRM_VEH_BELOW', D), ('TENT_MAX_MISS', I), ('P_INIT', D), ('P_HIT', D), ('P_DELETE', D),
              ('P_OUTPUT', D), ('n_tau_inview', I), ('TAU_INVIEW', (D * 2) * 4), ('TAU_OCCLUDED', D), ('TAU_BESIDE', D), ('TAU_OUTVIEW', D),
              ('BESIDE', D * 3), ('MAX_RANGE', D), ('SIG_DELETE_ABS', D), ('SIG_DELETE_REL', D), ('DUP_D2', D), ('MERGE_D2', D),
              ('MERGE_N', I), ('POS_FLOOR', D), ('OUT_POS_FLOOR', D), ('OUT_VEL_SCALE', D)]


class RectKFConfig(C.Structure):
  _fields_ = [('fixed_size', I), ('no_dh', I), ('sig_scale', D), ('size_anchor', D)]


class RectTrackerConfig(C.Structure):
  _fields_ = [('v0_abs', I), ('assoc_rect', I), ('kp_gate', D), ('kp_w', D), ('line2', I), ('pre_m', D), ('pre_rel', D), ('slave', I),
              ('kp_fallback', I), ('longveh', I), ('long_share', D), ('long_extent', D), ('long_n', I), ('dedup_guard', I), ('rect', RectKFConfig),
              ('standing', I), ('st_min_n', I), ('st_confirm_n', I), ('st_exit_min_n', I), ('st_v_ego', D), ('st_window_s', D), ('st_min_span_s', D),
              ('st_se_max', D), ('st_ratio_in', D), ('st_tol_in', D), ('st_exit_window_s', D), ('st_tol_out', D), ('st_lockout_s', D)]


class LaneConfig(C.Structure):
  _fields_ = [('r_max', D), ('sig0', D), ('sig_r', D), ('gate', D), ('edge_gate', D), ('edge_min', D), ('edge_max', D), ('min_score', D),
              ('band_top', D), ('spacing', D), ('carry_info', I), ('confirm', I), ('q_miss', D), ('lane_max_gap', D), ('lane_max_extrap', D),
              ('edge_max_gap', D), ('edge_max_extrap', D), ('edges', I), ('c1', I), ('c1_sig_deg', D), ('c1_gate_deg', D), ('c1_max_r', D),
              ('comma_pmin', D), ('comma_xmin', D), ('comma_cam_x', D), ('comma_p1', D)]


class ZoneConfig(C.Structure):
  _fields_ = [('ego_front', D), ('ego_rear', D), ('ego_half_width', D), ('lat_min', D), ('lat_max', D), ('bsz_behind', D), ('p_on', D),
              ('hold_s', D), ('hold_tol_s', D), ('warmup_s', D), ('scale', D), ('unseen_in_s', D), ('unseen_out_s', D)]


class Config(C.Structure):
  _fields_ = [('params', Params), ('rect', RectTrackerConfig), ('lane', LaneConfig), ('zone', ZoneConfig), ('plane_enabled', I),
              ('plane_imu', I), ('plane_scene', I), ('kconf', D), ('use_rect_img', I), ('min_score', D), ('imu_window_s', D),
              ('has_frame_dt', I), ('frame_dt', D), ('view_max_age_s', D), ('box_guard_n', I)]


class CamCalib(C.Structure):
  _fields_ = [('name', C.c_char * NAME_LEN), ('K', D * 9), ('T_cam_to_vehicle', D * 12), ('width', I), ('height', I), ('has_plane', I), ('group', I),
              ('plane_n', D * 3), ('plane_h', D), ('has_ego_mask_row', I), ('ego_mask_row', D), ('trusted_range_m', D)]


class Detection(C.Structure):
  _fields_ = [('cls', I), ('score', D), ('kp', D * 15), ('has_box', I), ('box', D * 4)]


class LaneLine(C.Structure):
  _fields_ = [('kind', I), ('score', D), ('n_pts', I), ('pts', C.POINTER(D))]


class CameraFrame(C.Structure):
  _fields_ = [('cam', I), ('t', D), ('n_det', I), ('det', C.POINTER(Detection)), ('n_lane', I), ('lanes', C.POINTER(LaneLine)),
              ('has_gravity', I), ('gravity_cam', D * 3), ('has_T', I), ('T_cam_to_vehicle', D * 12), ('has_noise', I),
              ('imu_omega_noise', D * 2)]


class CommaLanes(C.Structure):
  _fields_ = [('n_lines', I), ('n_pts', I * 4), ('x', C.POINTER(D) * 4), ('y', C.POINTER(D) * 4), ('prob', D * 4), ('std', D * 4)]


class Measurements(C.Structure):
  _fields_ = [('n_frames', I), ('frames', C.POINTER(CameraFrame)), ('has_comma', I), ('comma', CommaLanes), ('unknown_left', C.c_char_p),
              ('unknown_right', C.c_char_p)]


class EgoSampleC(C.Structure):
  _fields_ = [('t', D), ('speed', D), ('yaw_rate', D), ('has_accel', I), ('accel', D), ('has_gyro', I), ('gyro', D * 3), ('has_pose', I),
              ('pose', D * 3)]


class TrackOutC(C.Structure):
  _fields_ = [('id', I), ('cls', I), ('n_class_probs', I), ('class_ids', I * MAX_CLASSES), ('class_probs', D * MAX_CLASSES), ('state', I),
              ('p_exist', D), ('x', D), ('y', D), ('heading', D), ('length', D), ('width', D), ('speed', D), ('cov', D * 9), ('point', D * 4),
              ('point_cov', D * 16), ('nearest', D * 2), ('has_rect', I), ('is_long', I), ('in_view', I), ('occluded', I), ('n_seen_by', I),
              ('seen_by', I * MAX_CAMERAS), ('age', I), ('hits', I), ('miss', I), ('n_meas', I), ('has_yaw', I), ('yaw', D), ('t_update', D),
              ('has_rect_state', I), ('rect', D * 7), ('rect_P', D * 9), ('rect_withheld', I), ('gate_d', D), ('gate_thr', D)]


class AliveOutC(C.Structure):
  _fields_ = [('id', I), ('state', I), ('cls', I), ('p_exist', D), ('x', D), ('y', D)]


class BoundaryOutC(C.Structure):
  _fields_ = [('n', I), ('y', D * MAX_STATIONS), ('var', D * MAX_STATIONS)]


class ZoneOutC(C.Structure):
  _fields_ = [('state', I), ('p_occupied', D), ('raw_on', I), ('on_hold', I), ('n_ids', I), ('ids', I * MAX_TRACKS), ('has_reason', I),
              ('unknown_reason', C.c_char * REASON_LEN), ('lane_mode_rect', I), ('lane_occupied', I), ('has_strip', I), ('strip', (D * 3) * 4),
              ('vanished_t', D), ('guarded', I)]


class HealthOutC(C.Structure):
  _fields_ = [('t', D), ('cycle', I), ('n_tracks_alive', I), ('n_tracks_published', I), ('n_frames', I), ('n_camera_age', I),
              ('camera_age_cam', I * MAX_CAMERAS), ('camera_age_s', D * MAX_CAMERAS), ('ego_age_s', D), ('warmup', I), ('n_stats', I),
              ('stat_name', (C.c_char * NAME_LEN) * MAX_STATS), ('stat_value', D * MAX_STATS), ('ref_raise_cases', I), ('dropped_dets', I),
              ('dropped_tracks', I), ('dropped_other', I), ('calib_seq', I), ('reseat_retired', I)]


class OutputC(C.Structure):
  _fields_ = [('t', D), ('n_tracks', I), ('tracks', TrackOutC * MAX_TRACKS), ('n_alive', I), ('alive', AliveOutC * MAX_TRACKS),
              ('n_stations', I), ('stations', D * MAX_STATIONS), ('n_lanes', I), ('lanes', BoundaryOutC * 4), ('n_edges', I),
              ('edges', BoundaryOutC * 2), ('zones', ZoneOutC * 2), ('health', HealthOutC)]


class CompOutC(C.Structure):
  """pt_comp_out of podtrack_comp.h (delay compensation, T7): additive to podtrack.h, probed through pt_comp_abi()."""
  _fields_ = [('has_ref', I), ('t_ref', D), ('lead_s', D), ('n', I), ('has_comp', I * MAX_TRACKS), ('comp', (D * 3) * MAX_TRACKS)]


COMP_ABI = 1


def has_comp():
  """the library carries the delay-compensation entry points of podtrack_comp.h with this binding's layout."""
  L = lib()
  return hasattr(L, 'pt_comp_abi') and L.pt_comp_abi() == COMP_ABI and L.pt_comp_sizeof() == C.sizeof(CompOutC)


class NearEdgeC(C.Structure):
  """pt_near_edge / pt_near_out of podtrack_near.h (the near-edge signal): additive to podtrack.h, probed through pt_near_abi()."""
  _fields_ = [('valid', I), ('reason', I), ('source', I), ('id', I), ('pictures', I), ('dist', D), ('sigma', D), ('x_from', D), ('x_to', D), ('age', D)]


class NearOutC(C.Structure):
  _fields_ = [('side', NearEdgeC * 2)]


NEAR_ABI = 1


def has_near():
  """the library carries the near-edge signal with this binding's layout (without it the signal reads not known / no data)."""
  L = lib()
  return hasattr(L, 'pt_near_abi') and L.pt_near_abi() == NEAR_ABI and L.pt_near_sizeof() == C.sizeof(NearOutC)


MAX_TICK = 128


class FrameResultC(C.Structure):
  _fields_ = [('accepted', I), ('reason', I), ('side', I), ('oos', I), ('changed', I), ('t', D), ('t_core', D), ('has_t_core', I), ('zone', ZoneOutC)]


class TickResultC(C.Structure):
  _fields_ = [('n', I), ('side', I * MAX_TICK), ('changed', I * MAX_TICK), ('zone', ZoneOutC * MAX_TICK)]


class TimingStateC(C.Structure):
  _fields_ = [('has_t_core', I), ('t_core', D), ('cycle', I), ('oos_frames', I), ('refused_by', I * 10), ('lanes_late', I), ('has_bin_closed', I),
              ('bin_closed', C.c_longlong), ('replay_runs', I), ('replay_frames', I), ('replay_closes', I), ('replay_free_to_occupied', I),
              ('replay_occupied_to_free', I), ('replay_other', I), ('ring_events', I), ('snap_bytes', I), ('replay_max', I)]


TIMING_ABI = 1        # PT_TIMING_ABI of podtrack_timing.h: the per-frame entry points are ADDITIVE to ABI_VERSION (probed by symbol, sizes checked)
REASONS = (None, 'camera', 'ego', 'time', 'future', 'age', 'not_newer', 'closed_bin', 'ring', 'replay_cost')
ABI_VERSION = 7       # PT_ABI_VERSION of podtrack.h this binding was written against (2: pt_set_camera / pt_remove_camera, trusted_range_m;
                      # 3: camera group, rect_consistency; 4: pt_track_out.rect_withheld / gate_d / gate_thr; pt_config.rect_consistency removed; 5: pt_set_zone; 6: pt_zone_out.vanished_t; 7: pt_config.box_guard_n, pt_zone_out.guarded)
# pt_sizeof(which) order, all ten exported by the library.  A library that answers -1 (an older build) for any is rejected as stale;
# tests/test_track_native_abi.py checks header-vs-binding for all ten at compile time.
PT_ERR_ARG, PT_ERR_FULL = -1, -4
PT_CAL_REFINE, PT_CAL_RESEAT = 0, 1
ABI_STRUCTS = ('Config', 'CamCalib', 'Detection', 'CameraFrame', 'EgoSampleC', 'OutputC', 'LaneLine', 'CommaLanes', 'Measurements', 'TrackOutC')
_lib = None


def lib():
  global _lib
  if _lib is None:
    L = C.CDLL(str(_find_lib()))
    L.pt_config_default.argtypes = [C.POINTER(Config)]
    L.pt_calib_finish.argtypes = [C.POINTER(CamCalib)]
    L.pt_create.argtypes = [C.POINTER(Config), C.POINTER(CamCalib), I]
    L.pt_create.restype = C.c_void_p
    L.pt_destroy.argtypes = [C.c_void_p]
    L.pt_reset.argtypes = [C.c_void_p]
    L.pt_set_camera.argtypes = [C.c_void_p, C.POINTER(CamCalib), I]
    L.pt_remove_camera.argtypes = [C.c_void_p, C.c_char_p]
    L.pt_set_zone.argtypes = [C.c_void_p, C.POINTER(ZoneConfig)]
    L.pt_step.argtypes = [C.c_void_p, D, C.POINTER(Measurements), C.POINTER(EgoSampleC), I, C.POINTER(C.POINTER(OutputC))]
    L.pt_version.restype = C.c_char_p
    L.pt_last_error.argtypes = [C.c_void_p]
    L.pt_last_error.restype = C.c_char_p
    L.pt_sizeof.argtypes = [I]
    L.pt_abi_version.restype = I
    if L.pt_abi_version() != ABI_VERSION:       # a stale library: the factory falls back to the Python core and health says so
      raise NativeTrackerUnavailable(f'ABI mismatch: pt_abi_version native {L.pt_abi_version()} != binding {ABI_VERSION} (rebuild the library)')
    for which, name in enumerate(ABI_STRUCTS):
      size = L.pt_sizeof(which)
      if size != C.sizeof(globals()[name]):             # -1 (unknown number: a library older than the ten-struct export) is a mismatch too
        raise NativeTrackerUnavailable(f'ABI mismatch: sizeof {name} (#{which}) native {size} != binding {C.sizeof(globals()[name])} (rebuild the library)')
    if hasattr(L, 'pt_set_out_ref'):             # podtrack_comp.h (additive)
      L.pt_set_out_ref.argtypes = [C.c_void_p, D]
      L.pt_clear_out_ref.argtypes = [C.c_void_p]
      L.pt_get_comp.argtypes = [C.c_void_p, C.POINTER(C.POINTER(CompOutC))]
      L.pt_comp_sizeof.restype = I
      L.pt_comp_abi.restype = I
    if hasattr(L, 'pt_get_near'):                # podtrack_near.h (additive)
      L.pt_get_near.argtypes = [C.c_void_p, C.POINTER(NearOutC)]
      L.pt_near_sizeof.restype = I
      L.pt_near_abi.restype = I
    _lib = L
  return _lib


def version():
  return lib().pt_version().decode()


# ======================================================================== configuration
def _fill(dst, src, names):
  for n in names:
    v = getattr(src, n)
    cur = getattr(dst, n)
    setattr(dst, n, int(v) if isinstance(cur, int) else float(v))


def make_config(cfg):
  """TrackerConfig -> pt_config."""
  c = Config()
  lib().pt_config_default(C.byref(c))
  p = cfg.params
  for f, _ in Params._fields_:
    if f in ('SIG_V0', 'TAU_INVIEW', 'BESIDE', 'n_tau_inview', 'N_CONFIRM_VEH'):
      continue
    setattr(c.params, f, type(getattr(c.params, f))(getattr(p, f)))
  for i in range(2):
    c.params.SIG_V0[i] = float(p.SIG_V0[i])
  for i in range(3):
    c.params.BESIDE[i] = float(p.BESIDE[i])
  if not 1 <= len(p.TAU_INVIEW) <= 4:
    raise ValueError('TAU_INVIEW needs 1..4 entries')
  c.params.n_tau_inview = len(p.TAU_INVIEW)
  for i, (a, b) in enumerate(p.TAU_INVIEW):
    c.params.TAU_INVIEW[i][0], c.params.TAU_INVIEW[i][1] = float(a), float(b)
  c.params.N_CONFIRM_VEH = -1 if p.N_CONFIRM_VEH is None else int(p.N_CONFIRM_VEH)
  r = cfg.rect
  if r.v0 not in ('abs', 'old') or r.assoc not in ('rect', 'point'):
    raise ValueError(f'unsupported rect config v0={r.v0!r} assoc={r.assoc!r}')
  c.rect.v0_abs, c.rect.assoc_rect = int(r.v0 == 'abs'), int(r.assoc == 'rect')
  for f in ('kp_gate', 'kp_w', 'line2', 'pre_m', 'pre_rel', 'slave', 'kp_fallback', 'longveh', 'long_share', 'long_extent', 'long_n', 'dedup_guard',
            'standing', 'st_min_n', 'st_confirm_n', 'st_exit_min_n', 'st_v_ego', 'st_window_s', 'st_min_span_s', 'st_se_max', 'st_ratio_in', 'st_tol_in',
            'st_exit_window_s', 'st_tol_out', 'st_lockout_s'):
    setattr(c.rect, f, type(getattr(c.rect, f))(getattr(r, f)))
  for f in ('fixed_size', 'no_dh', 'sig_scale', 'size_anchor'):
    setattr(c.rect.rect, f, type(getattr(c.rect.rect, f))(getattr(r.rect, f)))
  ln = cfg.lane
  if ln.carry not in ('info', 'linear'):
    raise ValueError(f'unsupported lane carry {ln.carry!r}')
  for f, _ in LaneConfig._fields_:
    if f == 'carry_info':
      c.lane.carry_info = int(ln.carry == 'info')
    else:
      setattr(c.lane, f, type(getattr(c.lane, f))(getattr(ln, f)))
  for f, _ in ZoneConfig._fields_:
    setattr(c.zone, f, float(getattr(cfg.zone, f)))
  mode = cfg.plane_mode or ''
  c.plane_enabled, c.plane_imu, c.plane_scene = int(bool(mode)), int('imu' in mode), int('scene' in mode)
  c.kconf, c.use_rect_img, c.min_score, c.imu_window_s = float(cfg.kconf), int(cfg.use_rect_img), float(cfg.min_score), float(cfg.imu_window_s)
  c.has_frame_dt, c.frame_dt = int(cfg.frame_dt is not None), float(cfg.frame_dt or 0.0)
  c.view_max_age_s = float(cfg.view_max_age_s)
  c.box_guard_n = int(cfg.box_guard_n)
  return c


def make_calib(cal):
  c = CamCalib()
  c.name = cal.name.encode()[:NAME_LEN - 1]
  c.K[:] = np.asarray(cal.K, float).ravel()
  c.T_cam_to_vehicle[:] = np.asarray(cal.T_cam_to_vehicle, float).ravel()
  c.width, c.height = int(cal.width), int(cal.height)
  c.has_plane = 1
  c.group = int(cal.group)
  c.plane_n[:] = np.asarray(cal.plane_n, float).ravel()
  c.plane_h = float(cal.plane_h)
  c.has_ego_mask_row = int(cal.ego_mask_row is not None)
  c.ego_mask_row = 0.0 if cal.ego_mask_row is None else float(cal.ego_mask_row)
  c.trusted_range_m = 0.0 if cal.trusted_range_m is None else float(cal.trusted_range_m)       # <= 0 or inf: no limit
  return c


# ======================================================================== the tracker
class NativePodTracker:
  """same interface and outputs as `PodTracker`, run by the C++ core."""

  def __init__(self, config=None, calib=()):
    self.cfg = config or TrackerConfig()
    self.cams = {c.name: c for c in calib}          # same de-duplication as PodTracker
    names = list(self.cams)
    self.slots = {n: i for i, n in enumerate(names)}    # camera name -> slot (= the `cam` index of the C API), as PodTracker.slots
    self._index = self.slots
    self._names = names + [None] * (MAX_CAMERAS - len(names))      # slot -> camera name
    self._cfg_c = make_config(self.cfg)
    arr = (CamCalib * max(1, len(names)))()
    for i, n in enumerate(names):
      arr[i] = make_calib(self.cams[n])
    L = lib()
    self._h = L.pt_create(C.byref(self._cfg_c), arr, len(names))
    if not self._h:
      raise RuntimeError('pt_create failed: ' + (L.pt_last_error(None) or b'').decode())
    self._sub = int(round(4.0 / self.cfg.lane.spacing))
    self._zone_last = {}                             # side name -> SideZoneOut of the newest verdict (per-frame path)
    self.raise_cases = 0                             # published point tracks for which the Python reference would raise (diagnostic)

  def __del__(self):
    h, self._h = getattr(self, '_h', None), None
    if h and _lib is not None:
      _lib.pt_destroy(h)

  def reset(self):
    if lib().pt_reset(self._h) != 0:
      raise RuntimeError(lib().pt_last_error(self._h).decode())
    self._zone_last = {}

  # ------------------------------------------------------------ live reconfiguration (POD_TRACKER_HANDOVER.md 5)
  def set_camera(self, calib, mode='refine'):
    """as `PodTracker.set_camera`: add or replace one camera between two steps -> its slot; ValueError (`CameraSlotsFull` when no slot is
    free) with the tracker unchanged."""
    if mode not in ('refine', 'reseat'):
      raise ValueError("set_camera: mode must be 'refine' or 'reseat'")
    if not isinstance(calib, CameraCalib):
      raise ValueError('set_camera: calibration missing')
    nb = len(calib.name.encode()) if isinstance(calib.name, str) else 0
    if not 1 <= nb < NAME_LEN:
      raise ValueError(f'set_camera: camera name must be 1..{NAME_LEN - 1} bytes')
    c = make_calib(calib)
    L = lib()
    rc = L.pt_set_camera(self._h, C.byref(c), PT_CAL_REFINE if mode == 'refine' else PT_CAL_RESEAT)
    if rc < 0:
      msg = (L.pt_last_error(self._h) or b'').decode()
      if rc == PT_ERR_FULL:
        raise CameraSlotsFull(msg)
      raise (ValueError if rc == PT_ERR_ARG else RuntimeError)(msg)
    self.slots[calib.name] = rc
    self._names[rc] = calib.name
    self.cams[calib.name] = calib
    return rc

  def set_zone(self, zone):
    """as `PodTracker.set_zone`: the zone rule's configuration, between two steps; ValueError (tracker unchanged) for a non-finite value."""
    z = ZoneConfig()
    for f, _ in ZoneConfig._fields_:
      setattr(z, f, float(getattr(zone, f)))
    L = lib()
    rc = L.pt_set_zone(self._h, C.byref(z))
    if rc != 0:
      raise ValueError((L.pt_last_error(self._h) or b'').decode() or 'set_zone refused')
    self.cfg.zone = dataclasses.replace(zone)

  def remove_camera(self, name):
    """as `PodTracker.remove_camera`: ValueError for an unknown name (tracker unchanged)."""
    L = lib()
    rc = L.pt_remove_camera(self._h, str(name).encode())
    if rc != 0:
      raise (ValueError if rc == PT_ERR_ARG else RuntimeError)((L.pt_last_error(self._h) or b'').decode())
    self._names[self.slots.pop(name)] = None
    del self.cams[name]

  # ------------------------------------------------------------ marshalling
  @staticmethod
  def _finite(what, *values):
    """the C++ core assumes finite inputs (a NaN there is silently turned into tracks at NaN and zones 'occupied'): refuse them here,
    so that it fails like the Python reference does."""
    for v in values:
      if not np.all(np.isfinite(np.asarray(v, float))):
        raise ValueError(f'non-finite input: {what}')

  def _marshal(self, meas, ego):
    keep = []                                        # buffers that must outlive the call
    nf = len(meas.frames)
    frames = (CameraFrame * max(1, nf))()
    for i, f in enumerate(meas.frames):
      cf = frames[i]
      cf.cam = self._index.get(f.cam, -1)
      self._finite('frame time', f.t)
      cf.t = float(f.t)
      dets = (Detection * max(1, len(f.detections)))()
      for j, d in enumerate(f.detections):
        dd = dets[j]
        self._finite('detection', d.score, d.kp)
        dd.cls, dd.score = int(d.cls), float(d.score)
        dd.kp[:] = np.asarray(d.kp, float).ravel()
        if d.box is not None:
          self._finite('detection box', d.box)
          dd.has_box = 1
          dd.box[:] = [float(v) for v in d.box]
      keep.append(dets)
      cf.n_det, cf.det = len(f.detections), C.cast(dets, C.POINTER(Detection))
      if f.lanes is None:
        cf.n_lane = -1
      else:
        lines = (LaneLine * max(1, len(f.lanes)))()
        for j, ln in enumerate(f.lanes):
          pts = np.ascontiguousarray(ln.pts, dtype=np.float64).reshape(-1, 2)
          self._finite('lane line', ln.score, pts)
          keep.append(pts)
          lines[j].kind, lines[j].score, lines[j].n_pts = int(ln.kind), float(ln.score), len(pts)
          lines[j].pts = pts.ctypes.data_as(C.POINTER(D))
        keep.append(lines)
        cf.n_lane, cf.lanes = len(f.lanes), C.cast(lines, C.POINTER(LaneLine))
      if f.gravity_cam is not None:
        self._finite('gravity', f.gravity_cam)
        cf.has_gravity = 1
        cf.gravity_cam[:] = np.asarray(f.gravity_cam, float).ravel()
      if f.T_cam_to_vehicle is not None:
        self._finite('extrinsics', f.T_cam_to_vehicle)
        cf.has_T = 1
        cf.T_cam_to_vehicle[:] = np.asarray(f.T_cam_to_vehicle, float).ravel()
      if f.imu_omega_noise is not None:
        self._finite('imu noise', f.imu_omega_noise)
        cf.has_noise = 1
        cf.imu_omega_noise[:] = np.asarray(f.imu_omega_noise, float).ravel()
    keep.append(frames)
    m = Measurements()
    m.n_frames, m.frames = nf, C.cast(frames, C.POINTER(CameraFrame))
    if meas.comma_lanes is not None:
      cl = meas.comma_lanes
      m.has_comma = 1
      n = min(len(cl.lane_lines), len(cl.probs), len(cl.stds), 4)
      m.comma.n_lines = n
      for k in range(n):
        x = np.ascontiguousarray(cl.lane_lines[k]['x'], dtype=np.float64)
        y = np.ascontiguousarray(cl.lane_lines[k]['y'], dtype=np.float64)
        if len(x) != len(y):
          raise ValueError('comma lane line: x and y differ in length')
        # x, y: not checked here: both cores read a NaN y as 'no point' (lanes.comma_consume); the daemon refuses NaN reports before this
        self._finite('comma lane probability / std', cl.probs[k], cl.stds[k])
        keep += [x, y]
        m.comma.n_pts[k] = len(x)
        m.comma.x[k] = x.ctypes.data_as(C.POINTER(D))
        m.comma.y[k] = y.ctypes.data_as(C.POINTER(D))
        m.comma.prob[k], m.comma.std[k] = float(cl.probs[k]), float(cl.stds[k])
    ul, ur = meas.unknown.get('left'), meas.unknown.get('right')
    m.unknown_left = None if ul is None else ul.encode()
    m.unknown_right = None if ur is None else ur.encode()
    es = (EgoSampleC * max(1, len(ego)))()
    for i, s in enumerate(ego):
      e = es[i]
      self._finite('ego sample', s.t, s.speed, s.yaw_rate)
      e.t, e.speed, e.yaw_rate = float(s.t), float(s.speed), float(s.yaw_rate)
      if s.accel is not None:
        self._finite('ego accel', s.accel)
        e.has_accel, e.accel = 1, float(s.accel)
      if s.gyro is not None:
        self._finite('ego gyro', s.gyro)
        e.has_gyro = 1
        e.gyro[:] = [float(v) for v in s.gyro]
      if s.pose is not None:
        self._finite('ego pose', s.pose)
        e.has_pose = 1
        e.pose[:] = [float(v) for v in s.pose]
    return m, es, keep

  def set_out_ref(self, t_ref):
    """as `PodTracker.set_out_ref`: the reference time (the clock of `step`) the NEXT output refers to (delay compensation, 2.8)."""
    L = lib()
    if not has_comp():
      raise RuntimeError('libpodtrack.so has no delay compensation (podtrack_comp.h): rebuild the library')
    if t_ref is None:
      L.pt_clear_out_ref(self._h)
    else:
      L.pt_set_out_ref(self._h, float(t_ref))

  def step(self, t, meas, ego):
    self._finite('step time', t)
    m, es, keep = self._marshal(meas, list(ego))
    out = C.POINTER(OutputC)()
    L = lib()
    rc = L.pt_step(self._h, float(t), C.byref(m), es, len(ego), C.byref(out))
    if rc != 0:
      raise RuntimeError(f'pt_step failed ({rc}): ' + (L.pt_last_error(self._h) or b'').decode())
    del keep
    return self._convert(out.contents, float(t))

  # ------------------------------------------------------------ the per-frame path (podtrack_timing.h; same interface as PodTracker.frame / tick / ...)
  @staticmethod
  def _tlib():
    L = lib()
    if getattr(L, '_timing_ok', None) is None:
      try:
        L.pt_timing_abi.restype = I
        if L.pt_timing_abi() != TIMING_ABI:
          raise NativeTrackerUnavailable(f'timing ABI mismatch: native {L.pt_timing_abi()} != binding {TIMING_ABI}')
        for which, cls in enumerate((FrameResultC, TickResultC, TimingStateC)):
          if L.pt_timing_sizeof(which) != C.sizeof(cls):
            raise NativeTrackerUnavailable(f'timing ABI mismatch: sizeof #{which} native {L.pt_timing_sizeof(which)} != binding {C.sizeof(cls)}')
      except AttributeError as e:
        raise NativeTrackerUnavailable('the library has no per-frame entry points (rebuild it)') from e
      L.pt_add_ego.argtypes = [C.c_void_p, C.POINTER(EgoSampleC), I]
      L.pt_frame.argtypes = [C.c_void_p, C.POINTER(CameraFrame), D, I, C.POINTER(FrameResultC)]
      L.pt_attach_lanes.argtypes = [C.c_void_p, I, D, I, C.POINTER(LaneLine)]
      L.pt_tick.argtypes = [C.c_void_p, D, C.POINTER(CommaLanes), C.POINTER(TickResultC)]
      L.pt_set_unknown.argtypes = [C.c_void_p, I, C.c_char_p]
      L.pt_eval_side.argtypes = [C.c_void_p, I, C.POINTER(ZoneOutC), C.POINTER(I)]
      L.pt_snapshot.argtypes = [C.c_void_p, C.POINTER(C.POINTER(OutputC))]
      L.pt_timing_get_state.argtypes = [C.c_void_p, C.POINTER(TimingStateC)]
      L.pt_set_replay_max.argtypes = [C.c_void_p, I]
      L._timing_ok = True
    return L

  @staticmethod
  def has_timing():
    """True when the loaded library has the per-frame entry points of the expected version."""
    try:
      NativePodTracker._tlib()
      return True
    except (NativeTrackerUnavailable, OSError):
      return False

  def _zone(self, z, side):
    reason = bytes(z.unknown_reason).split(b'\0')[0].decode() if z.has_reason else None
    name = 'left' if side > 0 else 'right'
    return SideZoneOut(side=name, state=ZONE_STATES[z.state], p_occupied=z.p_occupied, raw_on=bool(z.raw_on),
                       occupying_ids=tuple(z.ids[k] for k in range(z.n_ids)), unknown_reason=reason,
                       lane_mode='rect' if z.lane_mode_rect else 'lane', lane_occupied=bool(z.lane_occupied),
                       vanished_t=z.vanished_t if z.vanished_t > 0 else None, guarded=bool(z.guarded))

  def _tstate(self):
    st = TimingStateC()
    self._tlib().pt_timing_get_state(self._h, C.byref(st))
    return st

  @property
  def t_prev(self):
    st = self._tstate()
    return float(st.t_core) if st.has_t_core else None

  @property
  def cycle(self):
    return self._tstate().cycle

  @property
  def oos_frames(self):
    return self._tstate().oos_frames

  @property
  def bin_closed(self):
    st = self._tstate()
    return int(st.bin_closed) if st.has_bin_closed else None

  @property
  def replay(self):
    st = self._tstate()
    return dict(runs=st.replay_runs, frames=st.replay_frames, closes=st.replay_closes, free_to_occupied=st.replay_free_to_occupied,
                occupied_to_free=st.replay_occupied_to_free, other=st.replay_other, ring_events=st.ring_events, snap_bytes=st.snap_bytes)

  @property
  def refused_by(self):
    st = self._tstate()
    d = {name: int(st.refused_by[i]) for i, name in enumerate(REASONS) if i}
    d['lanes_late'] = int(st.lanes_late)
    return d

  @property
  def replay_max_events(self):
    return self._tstate().replay_max

  @replay_max_events.setter
  def replay_max_events(self, n):
    if self._tlib().pt_set_replay_max(self._h, int(n)) != 0:
      raise ValueError('replay_max_events')

  @property
  def zone_last(self):
    return dict(self._zone_last)

  def add_ego(self, samples):
    L = self._tlib()
    samples = list(samples)
    _, es, keep = self._marshal(PyMeasurements([], None, {}), samples)
    rc = L.pt_add_ego(self._h, es, len(samples))
    if rc != 0:
      raise RuntimeError('pt_add_ego failed: ' + (L.pt_last_error(self._h) or b'').decode())

  def frame(self, f, now=None):
    """as `PodTracker.frame` -> `FrameResult`."""
    L = self._tlib()
    t_nonfinite = not math.isfinite(f.t)
    g = f
    if t_nonfinite:                       # refused as 'time' (the Python core's rule): the marshaller itself refuses a non-finite frame time
      from dataclasses import replace
      g = replace(f, t=0.0)
      now = float('nan')
    m, _es, keep = self._marshal(PyMeasurements([g], None, {}), [])
    res = FrameResultC()
    rc = L.pt_frame(self._h, m.frames, float(now if now is not None else 0.0), int(now is not None), C.byref(res))
    if rc != 0:
      raise RuntimeError(f'pt_frame failed ({rc}): ' + (L.pt_last_error(self._h) or b'').decode())
    del keep
    side = res.side
    zo, changed = None, bool(res.changed)
    if res.accepted:
      zo = self._zone(res.zone, side)
      self._zone_last[zo.side] = zo
    return FrameResult(bool(res.accepted), REASONS[res.reason], ('left' if side > 0 else 'right') if side else None, bool(res.oos), float(res.t),
                       float(res.t_core) if res.has_t_core else None, zo, changed)

  def attach_lanes(self, cam, t, lanes):
    L = self._tlib()
    lines = (LaneLine * max(1, len(lanes)))()
    keep = []
    for j, ln in enumerate(lanes):
      pts = np.ascontiguousarray(ln.pts, dtype=np.float64).reshape(-1, 2)
      keep.append(pts)
      lines[j].kind, lines[j].score, lines[j].n_pts = int(ln.kind), float(ln.score), len(pts)
      lines[j].pts = pts.ctypes.data_as(C.POINTER(D))
    return bool(L.pt_attach_lanes(self._h, self._index.get(cam, -1), float(t), len(lanes), lines))

  def tick(self, now, comma_lanes=None):
    """as `PodTracker.tick` -> [(side, SideZoneOut, changed)]."""
    L = self._tlib()
    m, _es, keep = self._marshal(PyMeasurements([], comma_lanes, {}), [])
    res = TickResultC()
    rc = L.pt_tick(self._h, float(now), C.byref(m.comma) if comma_lanes is not None else None, C.byref(res))
    if rc != 0:
      raise RuntimeError(f'pt_tick failed ({rc}): ' + (L.pt_last_error(self._h) or b'').decode())
    del keep
    out = []
    for k in range(res.n):
      zo = self._zone(res.zone[k], res.side[k])
      self._zone_last[zo.side] = zo
      out.append((zo.side, zo, bool(res.changed[k])))
    return out

  def set_unknown(self, side, reason):
    rc = self._tlib().pt_set_unknown(self._h, 1 if side == 'left' else -1, None if reason is None else str(reason).encode())
    if rc != 0:
      raise ValueError('set_unknown: bad side')

  def eval_side(self, side):
    sd = 1 if side == 'left' else -1
    z, ch = ZoneOutC(), I()
    if not self._tlib().pt_eval_side(self._h, sd, C.byref(z), C.byref(ch)):
      return None
    zo = self._zone(z, sd)
    self._zone_last[zo.side] = zo
    return zo, bool(ch.value)

  def snapshot(self, debug=True):
    """the published state (see `PodTracker.snapshot`).  debug=False: the `debug` dict (records, alive list, lane snapshots, raw zone dicts: read by tests
    and tools only) is not built; the daemon's publish path asks for that."""
    out = C.POINTER(OutputC)()
    if not self._tlib().pt_snapshot(self._h, C.byref(out)):
      return None
    o = self._convert(out.contents, self.t_prev, debug)
    if o.t_ref is None:        # a compensated snapshot's verdicts are output only: they are not the core's stored ones
      for name, zo in o.zones.items():
        self._zone_last.setdefault(name, zo)
    return o

  # ------------------------------------------------------------ output conversion
  def _convert(self, O, t, debug=True):
    cam_names = self._names
    outs, tracks = [], []
    for i in range(O.n_tracks):
      o = O.tracks[i]
      state = STATE_NAMES[o.state]
      rect = np.array(o.rect) if o.has_rect_state else None
      rect_P = np.array(o.rect_P).reshape(3, 3) if o.has_rect_state else None
      P4 = np.array(o.point_cov).reshape(4, 4)
      if debug:
        outs.append(dict(id=o.id, cls=o.cls, x=np.array(o.point), yaw=float(o.yaw) if o.has_yaw else None, state=state, age=o.age,
                         p_exist=o.p_exist, rect=rect, rect_P=rect_P, rect_withheld=bool(o.rect_withheld),
                         gate=(o.gate_d, o.gate_thr) if (o.has_rect_state or o.rect_withheld) else None, P2=P4[:2, :2].copy(), long=bool(o.is_long)))
      tracks.append(TrackOut(
        id=o.id, cls=o.cls, class_probs={o.class_ids[k]: o.class_probs[k] for k in range(o.n_class_probs)}, state=state, p_exist=o.p_exist,
        x=o.x, y=o.y, heading=o.heading, length=o.length, width=o.width, speed=o.speed, cov=np.array(o.cov).reshape(3, 3), point=np.array(o.point),
        point_cov=P4, nearest=(o.nearest[0], o.nearest[1]), has_rect=bool(o.has_rect), long=bool(o.is_long), in_view=bool(o.in_view),
        occluded=bool(o.occluded), seen_by=tuple(cam_names[o.seen_by[k]] for k in range(o.n_seen_by)), age=o.age, hits=o.hits, miss=o.miss,
        n_meas=o.n_meas, yaw=float(o.yaw) if o.has_yaw else None, rect_withheld=bool(o.rect_withheld)))
    alive = [(a.id, STATE_NAMES[a.state], a.p_exist, a.x, a.y, a.cls) for a in (O.alive[i] for i in range(O.n_alive))] if debug else []
    ns = O.n_stations
    xs = np.array(O.stations[:ns])
    lanes = [self._boundary(O.lanes[k], xs, key) for k, key in enumerate(KEYS)]
    edges = [self._boundary(O.edges[k], xs, key) for k, key in enumerate(EKEYS)] if O.n_edges else []
    sub = self._sub
    snap = dict(y={k.key: k.y[::sub].astype(np.float32) for k in lanes}, var={k.key: k.var[::sub].astype(np.float32) for k in lanes}) if debug else None
    esnap = dict(y={k.key: k.y[::sub].astype(np.float32) for k in edges}, var={k.key: k.var[::sub].astype(np.float32) for k in edges}) if (debug and edges) else None
    zones, lz, zraw = {}, {}, {}
    for zi, (sd, name) in enumerate(((1, 'left'), (-1, 'right'))):
      z = O.zones[zi]
      reason = bytes(z.unknown_reason).split(b'\0')[0].decode() if z.has_reason else None
      ids = tuple(z.ids[k] for k in range(z.n_ids))
      mode = 'rect' if z.lane_mode_rect else 'lane'
      if debug:
        zraw[sd] = dict(state=ZONE_STATES[z.state], p=z.p_occupied, raw_on=bool(z.raw_on), on_hold=bool(z.on_hold), ids=list(ids), unknown_reason=reason)
        lz[sd] = dict(mode=mode, occ=bool(z.lane_occupied), strip=np.array(z.strip) if z.has_strip else None)
      zones[name] = SideZoneOut(side=name, state=ZONE_STATES[z.state], p_occupied=z.p_occupied, raw_on=bool(z.raw_on), occupying_ids=ids,
                                unknown_reason=reason, lane_mode=mode, lane_occupied=bool(z.lane_occupied),
                                vanished_t=z.vanished_t if z.vanished_t > 0 else None, guarded=bool(z.guarded))
    H = O.health
    stats = {H.stat_name[k].value.decode(): H.stat_value[k] for k in range(H.n_stats)}
    health = Health(t=t, cycle=H.cycle, n_tracks_alive=H.n_tracks_alive, n_tracks_published=H.n_tracks_published, n_frames=H.n_frames,
                    camera_age_s={cam_names[H.camera_age_cam[k]]: H.camera_age_s[k] for k in range(H.n_camera_age)}, ego_age_s=H.ego_age_s,
                    warmup=bool(H.warmup), stats=stats, calib_seq=H.calib_seq, reseat_retired=H.reseat_retired)
    self.raise_cases += H.ref_raise_cases
    t_ref, lead = None, 0.0
    if has_comp():                                   # delay compensation (podtrack_comp.h): the reference time and the per-track `comp`
      co = C.POINTER(CompOutC)()
      if lib().pt_get_comp(self._h, C.byref(co)) == 0 and co.contents.has_ref:
        t_ref, lead = co.contents.t_ref, co.contents.lead_s
        for i, tk in enumerate(tracks):
          if co.contents.has_comp[i]:
            tk.comp = tuple(co.contents.comp[i])
    near = self._near()
    return TrackerOutput(t=t, tracks=tracks, lanes=lanes, edges=edges, zones=zones, health=health, near=near,
                         debug=dict(outs=outs, alive=alive, lane=snap, edge=esnap, lzone=lz, zone=zraw,
                                    native=dict(ref_raise_cases=H.ref_raise_cases, dropped_dets=H.dropped_dets, dropped_tracks=H.dropped_tracks,
                                                dropped_other=H.dropped_other)), t_ref=t_ref, lead_s=lead)

  def _near(self):
    """the near-edge signal (podtrack_near.h; without it: not known / no data).  Information only: nothing here may fail the step, so a value the
    binding cannot read makes THAT side not known (badValue)."""
    out = {name: NearEdgeOut() for name in ('left', 'right')}
    try:
      if not has_near():
        return out
      no = NearOutC()
      if lib().pt_get_near(self._h, C.byref(no)) != 0:
        return out
    except Exception:
      return {name: NearEdgeOut(reason='badValue') for name in out}
    for zi, name in enumerate(('left', 'right')):
      try:
        e = no.side[zi]
        if e.reason < 0 or e.source < 0:
          raise ValueError('near edge: negative code')
        out[name] = NearEdgeOut(bool(e.valid), NEAR_REASONS[e.reason], NEAR_SOURCES[e.source], e.id, e.pictures, e.dist, e.sigma, e.x_from, e.x_to,
                                e.age)
      except Exception:
        out[name] = NearEdgeOut(reason='badValue')
    return out

  @staticmethod
  def _boundary(b, xs, key):
    y, var = np.array(b.y[:b.n]), np.array(b.var[:b.n])
    return LaneBoundaryOut(key=key, x=xs.copy(), y=y, var=var, known=var < KNOWN_VAR)


__all__ = ['NativePodTracker', 'NativeTrackerUnavailable', 'make_config', 'version']
