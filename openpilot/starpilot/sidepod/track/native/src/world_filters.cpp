// Package 2 (world_filters.hpp).  SKELETON: every function is a placeholder that does nothing / answers "none".  Owner: W2.
#include "world_filters.hpp"

namespace ptw {
void start_states(const double[2], double, double, double, double, double, double, const WorldCfg&, Track&) {}
void predict(Track&, double, const WorldCfg&) {}
void forget_bias(Track&, double, double) {}
template <int N> Innov<N> innovation(const double[N], const double[N][N], double, double, double, double, const double[2], double) { return Innov<N>{}; }
template <int N> void update(double[N], double[N][N], const Innov<N>&, double) {}
template <int N> double update_scalar(double[N], double[N][N], int, double, double, double) { return NaN; }
template Innov<3> innovation<3>(const double*, const double (*)[3], double, double, double, double, const double*, double);
template Innov<5> innovation<5>(const double*, const double (*)[5], double, double, double, double, const double*, double);
template void update<3>(double*, double (*)[3], const Innov<3>&, double);
template void update<5>(double*, double (*)[5], const Innov<5>&, double);
template double update_scalar<3>(double*, double (*)[3], int, double, double, double);
template double update_scalar<5>(double*, double (*)[5], int, double, double, double);
void shape_init(Track&, double) {}
void shape_update(Track&, const Box&, const double[2], double, const WorldCfg&, const double*) {}
double overlap(const double[2], double, double, double, const double[2], double, double, double) { return NaN; }
double keep_off_ego(double, double, double, double, double, const pt_zone_config&) { return NaN; }
}  // namespace ptw
