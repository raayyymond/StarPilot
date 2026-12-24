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
// false: the reference would raise here (np.linalg.inv of a singular inflated S).  x and P are then unchanged; the caller sets World::failed.
template <int N> [[nodiscard]] bool update(double x[N], double P[N][N], const Innov<N>& n, double gate);
// update_scalar: with finite y, var and P[i][i] a NaN result means the reference would raise (math.log of s <= 0): the caller sets World::failed.
// A NaN that comes from a NaN input is NOT an error (Python carries it on).  Not reachable in the tracker: var > 0 and P[i][i] >= 0.
// innovation returns det as it is: the reference raises in math.log for det <= 0 (not for NaN), so the caller must test `det <= 0`.
template <int N> double update_scalar(double x[N], double P[N][N], int i, double y, double var, double outlier);
extern template Innov<3> innovation<3>(const double*, const double (*)[3], double, double, double, double, const double*, double);
extern template Innov<5> innovation<5>(const double*, const double (*)[5], double, double, double, double, const double*, double);
extern template bool update<3>(double*, double (*)[3], const Innov<3>&, double);
extern template bool update<5>(double*, double (*)[5], const Innov<5>&, double);
extern template double update_scalar<3>(double*, double (*)[3], int, double, double, double);
extern template double update_scalar<5>(double*, double (*)[5], int, double, double, double);
void shape_init(Track& k, double psi);
// false: the reference would raise here (a NaN among the heading scores, or an infinite box.az when all corners are used); the caller sets
// World::failed.  The track is then partly updated, as in Python; the caller resets.
[[nodiscard]] bool shape_update(Track& k, const Box& b, const double O[2], double psi, const WorldCfg& c, const double* row_heading);   // NULL = None
double overlap(const double pa[2], double ha, double La, double Wa, const double pb[2], double hb, double Lb, double Wb);
double keep_off_ego(double x, double y, double h, double L, double W, const pt_zone_config& z);
}  // namespace ptw
