// Delay compensation of the published output (docs/POD_TRACKER_LATENCY_ONE_STATE.md 2.8, package T7): port of track/compensate.py and the C ABI of
// podtrack_comp.h.  Output only: the filters, the bins and the existence probability never see the reference time.
#include <cmath>
#include <cstring>
#include <new>

#include "internal.hpp"

struct pt_tracker {   // the same definition as capi.cpp
  pt::Core core;
};

namespace pt {

double comp_lead(double t_core, double t_ref, bool& clamped) {
  clamped = false;
  const double raw = t_ref - t_core;
  if (!std::isfinite(raw)) { clamped = true; return 0.0; }
  if (raw < -CLAMP_EPS_S) { clamped = true; return 0.0; }
  if (raw > COMP_MAX_S + CLAMP_EPS_S) { clamped = true; return COMP_MAX_S; }
  return std::min(std::max(raw, 0.0), COMP_MAX_S);
}

void out_predict_track(const RectTracker& tr, const Track& trk, const EgoMotion& ego, PredState& out) {
  out.kf = trk.kf;
  out.kf.predict(ego);
  out.has_rect = trk.has_rect;
  if (trk.has_rect) {
    out.rect = trk.rect;
    const double d[2] = {ego.dx, ego.dy};
    const RectKFConfigI rc{tr.C->rect.fixed_size != 0, tr.C->rect.no_dh != 0, tr.C->rect.sig_scale, tr.C->rect.size_anchor};
    out.rect.predict(ego.dt, d, ego.dpsi, rc);
  }
}

}  // namespace pt

extern "C" {

PT_API int pt_comp_abi(void) { return PT_COMP_ABI; }
PT_API int pt_comp_sizeof(void) { return static_cast<int>(sizeof(pt_comp_out)); }

PT_API int pt_set_out_ref(pt_tracker* t, double t_ref) {
  if (!t) return PT_ERR_ARG;
  t->core.has_out_ref = true;     // a reference that is not a number is counted as a clamp and the lead is 0, like the Python core
  t->core.out_ref = t_ref;
  return PT_OK;
}

PT_API int pt_clear_out_ref(pt_tracker* t) {
  if (!t) return PT_ERR_ARG;
  t->core.has_out_ref = false;
  return PT_OK;
}

PT_API int pt_get_comp(pt_tracker* t, const pt_comp_out** out) {
  if (!t || !out || !t->core.comp_out) return PT_ERR_ARG;
  *out = t->core.comp_out;
  return PT_OK;
}

}  // extern "C"
