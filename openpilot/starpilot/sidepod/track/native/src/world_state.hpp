// Package 6 (test build only).  ONE place that fixes the order of the state exchanged with Python as a flat list of doubles.
// Missing optional = NaN; bool = 0 / 1; a map = count, then id, value, ... ascending.  tests/world_state.py walks the same order.
#pragma once
#include "world_tracker.hpp"
namespace ptw {
template <class A> void visit(A& a, bool& has, double& v) { a.opt(has, v); }
template <class A, class V> void visit(A& a, IdMap<V>& m) { a.map(m); }
template <class A> void visit(A& a, Track& k) {
  a(k.id); a(k.cls); a(k.t0); a(k.t_seen); a(k.t_clear); a(k.t_body); a(k.mis_since); a(k.mis_seen);
  for (double& x : k.cls_w) a(x);
  a(k.stand); a(k.conf); a(k.in_view); a(k.occluded); a(k.p_stand); a(k.az_last);
  for (double& x : k.xS) a(x);
  for (auto& r : k.PS) for (double& x : r) a(x);
  for (double& x : k.xM) a(x);
  for (auto& r : k.PM) for (double& x : r) a(x);
  a(k.cam); for (double& x : k.last_cam_t) a(x);
  a(k.l); a(k.rate); a(k.n_opp); a(k.score_mean); a(k.hits);
  for (double& x : k.hist) a(x);
  a(k.h); a(k.L); a(k.vL); a(k.W); a(k.vW); a(k.n_shape);
  visit(a, k.ov); visit(a, k.twin); visit(a, k.distinct);
}
template <class A> void visit(A& a, Edge& e) { a(e.valid); a(e.dist); a(e.sigma); a(e.x_from); a(e.x_to); a(e.age); a(e.line_id); a(e.slot); }
template <class A> void visit(A& a, SideZone& z) {
  a.views(z.window); visit(a, z.latch); visit(a, z.body);
  a.opt(z.has_released, z.released_t); a.opt(z.has_t0, z.t0); a.opt(z.has_nl, z.nl_since); a.opt(z.has_nl, z.nl_last);
  a.against(z.against); a.opt(z.has_ok, z.ok_since); visit(a, z.kind); visit(a, z.empty_since);
  a.opt(z.has_exp_since, z.exp_since); a.opt(z.has_expired, z.expired);
  visit(a, z.went);
  visit(a, z.body_s); visit(a, z.capped); a.opt(z.has_prev, z.t_prev); a.opt(z.has_clear, z.clear_t); visit(a, z.mis);
}
template <class A> void visit(A& a, EdgeFilter& f) {
  a.opt(f.has_since, f.since); a.opt(f.has_last, f.last.t); a(f.last.dist); a(f.last.sigma); a(f.last.x0); a(f.last.x1);
}
template <class A> void visit(A& a, ZoneAnswer& z) {
  a(z.state); a(z.cause); a(z.reason); a(z.narrow); a(z.share); a(z.probability); a.ids(z.ids); a(z.block);      // ids: count, then each
}
template <class A> void visit(A& a, World& w) {
  a.opt(w.has_t, w.t); for (double& x : w.pose) a(x);
  a(w.speed); a.opt(w.has_still, w.still_since); a.opt(w.has_ahead, w.ahead); a.opt(w.has_back, w.back); a(w.next_id);
  a.tracks(w.tracks);                                  // count, then each track
  for (int s = 0; s < 2; s++) { visit(a, w.zones[s]); visit(a, w.edge_filters[s]); visit(a, w.edges[s]); a.opt(w.has_map[s], w.map_t[s]); visit(a, w.map_edge[s]); }
  a.held(w.held);                                      // count, then id cls pos2 h L W cov4 l car
  for (int s = 0; s < 2; s++) { a(w.reason[s]); a(w.has_answer[s]); visit(a, w.answers[s]); }
  pw_stats& c = w.stats;
  a(c.restart); a(c.refused_time); a(c.refused_future); a(c.refused_ahead); a(c.refused_late); a(c.reattached); a(c.start_inside_ego);
  a(c.duplicate_start); a(c.non_finite_dropped); a(c.capacity); a(c.bad_input);
  // World::failed is not exchanged: it is about one call, not tracker state
}
}  // namespace ptw
