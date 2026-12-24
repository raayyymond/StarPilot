// Package 2.  filters.py and shape.py.
#pragma once
#include "world_types.hpp"
namespace ptw {
void start_states(const double O[2], double az, double R, double sa, double sr, double sb, double psi, const WorldCfg& c, Track& k);   // xS PS xM PM
void predict(Track& k, double dt, const WorldCfg& c);
void forget_bias(Track& k, double keep, double sb);
template <int N> struct Innov { double y[2], H[2][N], Rn[2], S[2][2], Si[2][2], d2, det; };     // Rn = diagonal
// N 3: standing (b = x[2], lag ignored)   N 5: moving (b = x[4])
template <int N> Innov<N> innovation(const double x[N], const double P[N][N], double az, double lr, double sa, double sr, const double O[2], double lag);
template <int N> void update(double x[N], double P[N][N], const Innov<N>& n, double gate);
template <int N> double update_scalar(double x[N], double P[N][N], int i, double y, double var, double outlier);
extern template Innov<3> innovation<3>(const double*, const double (*)[3], double, double, double, double, const double*, double);
extern template Innov<5> innovation<5>(const double*, const double (*)[5], double, double, double, double, const double*, double);
extern template void update<3>(double*, double (*)[3], const Innov<3>&, double);
extern template void update<5>(double*, double (*)[5], const Innov<5>&, double);
extern template double update_scalar<3>(double*, double (*)[3], int, double, double, double);
extern template double update_scalar<5>(double*, double (*)[5], int, double, double, double);
void shape_init(Track& k, double psi);
void shape_update(Track& k, const Box& b, const double O[2], double psi, const WorldCfg& c, const double* row_heading);   // NULL = None
double overlap(const double pa[2], double ha, double La, double Wa, const double pb[2], double hb, double Lb, double Wb);
double keep_off_ego(double x, double y, double h, double L, double W, const pt_zone_config& z);
}  // namespace ptw
