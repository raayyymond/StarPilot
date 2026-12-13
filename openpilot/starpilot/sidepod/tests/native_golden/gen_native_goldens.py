"""Generate the leaf goldens of the native tracker core from the PYTHON reference.

Replays the parity fixture through `PodTracker` with the leaf functions instrumented (inputs and outputs copied), then keeps a
seeded random sample of each leaf.  The flat input / output layouts are those of `native/src/testapi.cpp`.
    python gen_native_goldens.py [out.npz]          (about 2 minutes: one full Python replay)
Seed 20261212; sample sizes in N_KEEP.  Output is committed as tests/native_golden/native_leaf_goldens.npz.
"""
import sys
from pathlib import Path

import numpy as np

from openpilot.starpilot.sidepod.tests import test_track_parity as TP
from openpilot.starpilot.sidepod.track import measurement as MM
from openpilot.starpilot.sidepod.track import plane_state as PSE
from openpilot.starpilot.sidepod.track import rect_fit as RF
from openpilot.starpilot.sidepod.track import rect_kf as RK
from openpilot.starpilot.sidepod.track import tracker as TK
from openpilot.starpilot.sidepod.track import zone as ZN
from openpilot.starpilot.sidepod.track.kalman import KF

KINDS = ['box', 'centre', 'rect', 'rect_clip', 'rect_img']
N_KEEP = dict(measure=500, rf_fit=500, rectkf_update=300, kf_predict=300, kf_update=400, plane=300, p_overlap=300, published_cov=300)
REC = {k: [] for k in N_KEEP}


def f(*a):
  return np.concatenate([np.asarray(x, float).ravel() for x in a])


def cam_vec(K, n, h, W, H, M, b):
  return f(K, n, h, W, H, M, b)


def install():
  o_measure, o_fit, o_rkf = MM.measure, RF.fit, RK.RectKF.update
  o_kp, o_ku = KF.predict, KF.update
  o_pp, o_po = PSE.CamPlaneEstimator.predict, PSE.CamPlaneEstimator.observe
  o_pov, o_pc = ZN.p_overlap, TK.Tracker.published_cov

  def measure(det, cam, kconf=MM.KCONF, use_rect_img=True, want_size=False):
    r = o_measure(det, cam, kconf, use_rect_img, want_size)
    inp = f(det['box'], det['score'], det['cls'], det['kpts'], cam_vec(cam.K, cam.n, cam.h, cam.W, cam.H, cam.M, cam.b), kconf, use_rect_img, want_size)
    if r is None:
      out = np.zeros(20)
    else:
      cs = r.get('c_size')
      out = f([1.0], r['z'], r['R'], r['P3'], [KINDS.index(r['kind']), r['yaw'] is not None, 0.0 if r['yaw'] is None else r['yaw'], r['n_conf'], r['clipped'],
                                           r['plane'], cs is not None], np.zeros(3) if cs is None else cs)
    REC['measure'].append((inp, out))
    return r
  MM.measure = measure

  def fit(kpts, cls, cam, box, init=None, fixed_size=False, free_dh=True, x_pred=None, P_pred=None, iso=None, sig_scale=1.0, unweighted=False, dh_scale=1.0,
          dh_fixed=None, W=None, H=None, prior=None):
    r = o_fit(kpts, cls, cam, box, init, fixed_size, free_dh, x_pred, P_pred, iso, sig_scale, unweighted, dh_scale, dh_fixed, W, H, prior)
    plain = iso is None and not unweighted and dh_scale == 1.0 and dh_fixed is None and W is None and H is None
    if plain:
      p = RF.PRIOR if prior is None else prior
      has_pred = x_pred is not None
      inp = f(kpts, cls, box, cam_vec(cam['K'], cam['n'], cam['h'], cam['W'], cam['H'], cam['M'], cam['b']), init is not None, [0, 0, 0] if init is None else init,
              fixed_size, free_dh, has_pred, np.zeros(6) if not has_pred else x_pred, np.zeros(36) if not has_pred else P_pred, sig_scale, 2 in p)
      out = np.zeros(47) if r is None else f([1.0], r['s'], r['info'], r['cost'], r['n_corner'], r['n_border'], r['centre'])
      REC['rf_fit'].append((inp, out))
    return r
  RF.fit = fit

  def rkf_update(self, kpts, cls, cam, box):
    x0, P0 = self.x.copy(), self.P.copy()
    ok = o_rkf(self, kpts, cls, cam, box)
    c = self.cfg
    inp = f(x0, P0, kpts, cls, box, cam_vec(cam['K'], cam['n'], cam['h'], cam['W'], cam['H'], cam['M'], cam['b']), c.fixed_size, c.no_dh, c.sig_scale,
            c.size_anchor, 2 in self.prior)
    REC['rectkf_update'].append((inp, f([float(ok)], self.x, self.P)))
    return ok
  RK.RectKF.update = rkf_update

  def kf_predict(self, ego):
    x0, P0, q0 = self.x.copy(), self.P.copy(), self.q_scale
    o_kp(self, ego)
    REC['kf_predict'].append((f(self.cls, x0, P0, q0, [ego.dt, ego.dx, ego.dy, ego.dpsi, ego.speed, ego.yaw_rate, ego.q_d, ego.q_e]), f(self.x, self.P)))
  KF.predict = kf_predict

  def kf_update(self, z, R, hb, robust_d2=9.21, floor=0.0):
    x0, P0 = self.x.copy(), self.P.copy()
    d2 = o_ku(self, z, R, hb, robust_d2, floor)
    if robust_d2 == 9.21:
      REC['kf_update'].append((f(self.cls, x0, P0, z, R, hb, floor), f(self.x, self.P, [d2])))
    return d2
  KF.update = kf_update

  def pe_state(e, op, arg):
    return f(e.n0, e.h, e.rt, e.fw, e.w, e.P, e.omega_imu, e.t is not None, 0.0 if e.t is None else e.t, op, arg)

  def pe_predict(self, t):
    inp = pe_state(self, 0, [t, 0, 0])
    o_pp(self, t)
    REC['plane'].append((inp, f([1.0], self.w, self.P)))
  PSE.CamPlaneEstimator.predict = pe_predict

  def pe_observe(self, c):
    inp = pe_state(self, 1, np.asarray(c, float))
    ok = o_po(self, c)
    REC['plane'].append((inp, f([float(ok)], self.w, self.P)))
    return ok
  PSE.CamPlaneEstimator.observe = pe_observe

  def p_overlap(o, zone, scale, Z=ZN.Z_TABLE, either=False):
    p = o_pov(o, zone, scale, Z)                       # the single-state value: what pt_test_p_overlap computes (either = false)
    has = o.get('rect') is not None
    inp = f([has], np.zeros(7) if not has else o['rect'], np.zeros(9) if not has else o['rect_P'], np.asarray(o['P2'], float), o['x'][:4], [o['yaw'] is not None],
            [0.0 if o['yaw'] is None else o['yaw']], [o['cls']], zone, [scale])
    REC['p_overlap'].append((inp, f([p])))
    return o_pov(o, zone, scale, Z, either) if either else p
  ZN.p_overlap = p_overlap

  def pub_cov(self, tr):
    P = o_pc(self, tr)
    REC['published_cov'].append((f(tr.kf.P, tr.R_last, [self.P.OUT_VEL_SCALE, self.P.OUT_POS_FLOOR]), f(P)))
    return P
  TK.Tracker.published_cov = pub_cov


def main(path):
  install()
  F = TP.load_fixture()
  for _ in TP.replay(F):
    pass
  rng = np.random.default_rng(20261212)
  data = {}
  for name, recs in REC.items():
    idx = np.sort(rng.choice(len(recs), size=min(N_KEEP[name], len(recs)), replace=False))
    data[name + '_in'] = np.stack([recs[i][0] for i in idx])
    data[name + '_out'] = np.stack([recs[i][1] for i in idx])
    data[name + '_total_calls'] = np.array(len(recs))
    print(name, 'calls', len(recs), 'kept', len(idx), 'in', data[name + '_in'].shape, 'out', data[name + '_out'].shape)
  np.savez_compressed(path, **data)
  print('wrote', path, Path(path).stat().st_size, 'bytes')


if __name__ == '__main__':
  main(sys.argv[1] if len(sys.argv) > 1 else str(Path(__file__).with_name('native_leaf_goldens.npz')))
