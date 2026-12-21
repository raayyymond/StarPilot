#include "car.h"

namespace {
#define DIM 9
#define EDIM 9
#define MEDIM 9
typedef void (*Hfun)(double *, double *, double *);

double mass;

void set_mass(double x){ mass = x;}

double rotational_inertia;

void set_rotational_inertia(double x){ rotational_inertia = x;}

double center_to_front;

void set_center_to_front(double x){ center_to_front = x;}

double center_to_rear;

void set_center_to_rear(double x){ center_to_rear = x;}

double stiffness_front;

void set_stiffness_front(double x){ stiffness_front = x;}

double stiffness_rear;

void set_stiffness_rear(double x){ stiffness_rear = x;}
const static double MAHA_THRESH_25 = 3.8414588206941227;
const static double MAHA_THRESH_24 = 5.991464547107981;
const static double MAHA_THRESH_30 = 3.8414588206941227;
const static double MAHA_THRESH_26 = 3.8414588206941227;
const static double MAHA_THRESH_27 = 3.8414588206941227;
const static double MAHA_THRESH_29 = 3.8414588206941227;
const static double MAHA_THRESH_28 = 3.8414588206941227;
const static double MAHA_THRESH_31 = 3.8414588206941227;

/******************************************************************************
 *                      Code generated with SymPy 1.14.0                      *
 *                                                                            *
 *              See http://www.sympy.org/ for more information.               *
 *                                                                            *
 *                         This file is part of 'ekf'                         *
 ******************************************************************************/
void err_fun(double *nom_x, double *delta_x, double *out_2909491363824508620) {
   out_2909491363824508620[0] = delta_x[0] + nom_x[0];
   out_2909491363824508620[1] = delta_x[1] + nom_x[1];
   out_2909491363824508620[2] = delta_x[2] + nom_x[2];
   out_2909491363824508620[3] = delta_x[3] + nom_x[3];
   out_2909491363824508620[4] = delta_x[4] + nom_x[4];
   out_2909491363824508620[5] = delta_x[5] + nom_x[5];
   out_2909491363824508620[6] = delta_x[6] + nom_x[6];
   out_2909491363824508620[7] = delta_x[7] + nom_x[7];
   out_2909491363824508620[8] = delta_x[8] + nom_x[8];
}
void inv_err_fun(double *nom_x, double *true_x, double *out_1236520983248334650) {
   out_1236520983248334650[0] = -nom_x[0] + true_x[0];
   out_1236520983248334650[1] = -nom_x[1] + true_x[1];
   out_1236520983248334650[2] = -nom_x[2] + true_x[2];
   out_1236520983248334650[3] = -nom_x[3] + true_x[3];
   out_1236520983248334650[4] = -nom_x[4] + true_x[4];
   out_1236520983248334650[5] = -nom_x[5] + true_x[5];
   out_1236520983248334650[6] = -nom_x[6] + true_x[6];
   out_1236520983248334650[7] = -nom_x[7] + true_x[7];
   out_1236520983248334650[8] = -nom_x[8] + true_x[8];
}
void H_mod_fun(double *state, double *out_1237948060642524784) {
   out_1237948060642524784[0] = 1.0;
   out_1237948060642524784[1] = 0.0;
   out_1237948060642524784[2] = 0.0;
   out_1237948060642524784[3] = 0.0;
   out_1237948060642524784[4] = 0.0;
   out_1237948060642524784[5] = 0.0;
   out_1237948060642524784[6] = 0.0;
   out_1237948060642524784[7] = 0.0;
   out_1237948060642524784[8] = 0.0;
   out_1237948060642524784[9] = 0.0;
   out_1237948060642524784[10] = 1.0;
   out_1237948060642524784[11] = 0.0;
   out_1237948060642524784[12] = 0.0;
   out_1237948060642524784[13] = 0.0;
   out_1237948060642524784[14] = 0.0;
   out_1237948060642524784[15] = 0.0;
   out_1237948060642524784[16] = 0.0;
   out_1237948060642524784[17] = 0.0;
   out_1237948060642524784[18] = 0.0;
   out_1237948060642524784[19] = 0.0;
   out_1237948060642524784[20] = 1.0;
   out_1237948060642524784[21] = 0.0;
   out_1237948060642524784[22] = 0.0;
   out_1237948060642524784[23] = 0.0;
   out_1237948060642524784[24] = 0.0;
   out_1237948060642524784[25] = 0.0;
   out_1237948060642524784[26] = 0.0;
   out_1237948060642524784[27] = 0.0;
   out_1237948060642524784[28] = 0.0;
   out_1237948060642524784[29] = 0.0;
   out_1237948060642524784[30] = 1.0;
   out_1237948060642524784[31] = 0.0;
   out_1237948060642524784[32] = 0.0;
   out_1237948060642524784[33] = 0.0;
   out_1237948060642524784[34] = 0.0;
   out_1237948060642524784[35] = 0.0;
   out_1237948060642524784[36] = 0.0;
   out_1237948060642524784[37] = 0.0;
   out_1237948060642524784[38] = 0.0;
   out_1237948060642524784[39] = 0.0;
   out_1237948060642524784[40] = 1.0;
   out_1237948060642524784[41] = 0.0;
   out_1237948060642524784[42] = 0.0;
   out_1237948060642524784[43] = 0.0;
   out_1237948060642524784[44] = 0.0;
   out_1237948060642524784[45] = 0.0;
   out_1237948060642524784[46] = 0.0;
   out_1237948060642524784[47] = 0.0;
   out_1237948060642524784[48] = 0.0;
   out_1237948060642524784[49] = 0.0;
   out_1237948060642524784[50] = 1.0;
   out_1237948060642524784[51] = 0.0;
   out_1237948060642524784[52] = 0.0;
   out_1237948060642524784[53] = 0.0;
   out_1237948060642524784[54] = 0.0;
   out_1237948060642524784[55] = 0.0;
   out_1237948060642524784[56] = 0.0;
   out_1237948060642524784[57] = 0.0;
   out_1237948060642524784[58] = 0.0;
   out_1237948060642524784[59] = 0.0;
   out_1237948060642524784[60] = 1.0;
   out_1237948060642524784[61] = 0.0;
   out_1237948060642524784[62] = 0.0;
   out_1237948060642524784[63] = 0.0;
   out_1237948060642524784[64] = 0.0;
   out_1237948060642524784[65] = 0.0;
   out_1237948060642524784[66] = 0.0;
   out_1237948060642524784[67] = 0.0;
   out_1237948060642524784[68] = 0.0;
   out_1237948060642524784[69] = 0.0;
   out_1237948060642524784[70] = 1.0;
   out_1237948060642524784[71] = 0.0;
   out_1237948060642524784[72] = 0.0;
   out_1237948060642524784[73] = 0.0;
   out_1237948060642524784[74] = 0.0;
   out_1237948060642524784[75] = 0.0;
   out_1237948060642524784[76] = 0.0;
   out_1237948060642524784[77] = 0.0;
   out_1237948060642524784[78] = 0.0;
   out_1237948060642524784[79] = 0.0;
   out_1237948060642524784[80] = 1.0;
}
void f_fun(double *state, double dt, double *out_409884116971092148) {
   out_409884116971092148[0] = state[0];
   out_409884116971092148[1] = state[1];
   out_409884116971092148[2] = state[2];
   out_409884116971092148[3] = state[3];
   out_409884116971092148[4] = state[4];
   out_409884116971092148[5] = dt*((-state[4] + (-center_to_front*stiffness_front*state[0] + center_to_rear*stiffness_rear*state[0])/(mass*state[4]))*state[6] - 9.8100000000000005*state[8] + stiffness_front*(-state[2] - state[3] + state[7])*state[0]/(mass*state[1]) + (-stiffness_front*state[0] - stiffness_rear*state[0])*state[5]/(mass*state[4])) + state[5];
   out_409884116971092148[6] = dt*(center_to_front*stiffness_front*(-state[2] - state[3] + state[7])*state[0]/(rotational_inertia*state[1]) + (-center_to_front*stiffness_front*state[0] + center_to_rear*stiffness_rear*state[0])*state[5]/(rotational_inertia*state[4]) + (-pow(center_to_front, 2)*stiffness_front*state[0] - pow(center_to_rear, 2)*stiffness_rear*state[0])*state[6]/(rotational_inertia*state[4])) + state[6];
   out_409884116971092148[7] = state[7];
   out_409884116971092148[8] = state[8];
}
void F_fun(double *state, double dt, double *out_2803390406045217634) {
   out_2803390406045217634[0] = 1;
   out_2803390406045217634[1] = 0;
   out_2803390406045217634[2] = 0;
   out_2803390406045217634[3] = 0;
   out_2803390406045217634[4] = 0;
   out_2803390406045217634[5] = 0;
   out_2803390406045217634[6] = 0;
   out_2803390406045217634[7] = 0;
   out_2803390406045217634[8] = 0;
   out_2803390406045217634[9] = 0;
   out_2803390406045217634[10] = 1;
   out_2803390406045217634[11] = 0;
   out_2803390406045217634[12] = 0;
   out_2803390406045217634[13] = 0;
   out_2803390406045217634[14] = 0;
   out_2803390406045217634[15] = 0;
   out_2803390406045217634[16] = 0;
   out_2803390406045217634[17] = 0;
   out_2803390406045217634[18] = 0;
   out_2803390406045217634[19] = 0;
   out_2803390406045217634[20] = 1;
   out_2803390406045217634[21] = 0;
   out_2803390406045217634[22] = 0;
   out_2803390406045217634[23] = 0;
   out_2803390406045217634[24] = 0;
   out_2803390406045217634[25] = 0;
   out_2803390406045217634[26] = 0;
   out_2803390406045217634[27] = 0;
   out_2803390406045217634[28] = 0;
   out_2803390406045217634[29] = 0;
   out_2803390406045217634[30] = 1;
   out_2803390406045217634[31] = 0;
   out_2803390406045217634[32] = 0;
   out_2803390406045217634[33] = 0;
   out_2803390406045217634[34] = 0;
   out_2803390406045217634[35] = 0;
   out_2803390406045217634[36] = 0;
   out_2803390406045217634[37] = 0;
   out_2803390406045217634[38] = 0;
   out_2803390406045217634[39] = 0;
   out_2803390406045217634[40] = 1;
   out_2803390406045217634[41] = 0;
   out_2803390406045217634[42] = 0;
   out_2803390406045217634[43] = 0;
   out_2803390406045217634[44] = 0;
   out_2803390406045217634[45] = dt*(stiffness_front*(-state[2] - state[3] + state[7])/(mass*state[1]) + (-stiffness_front - stiffness_rear)*state[5]/(mass*state[4]) + (-center_to_front*stiffness_front + center_to_rear*stiffness_rear)*state[6]/(mass*state[4]));
   out_2803390406045217634[46] = -dt*stiffness_front*(-state[2] - state[3] + state[7])*state[0]/(mass*pow(state[1], 2));
   out_2803390406045217634[47] = -dt*stiffness_front*state[0]/(mass*state[1]);
   out_2803390406045217634[48] = -dt*stiffness_front*state[0]/(mass*state[1]);
   out_2803390406045217634[49] = dt*((-1 - (-center_to_front*stiffness_front*state[0] + center_to_rear*stiffness_rear*state[0])/(mass*pow(state[4], 2)))*state[6] - (-stiffness_front*state[0] - stiffness_rear*state[0])*state[5]/(mass*pow(state[4], 2)));
   out_2803390406045217634[50] = dt*(-stiffness_front*state[0] - stiffness_rear*state[0])/(mass*state[4]) + 1;
   out_2803390406045217634[51] = dt*(-state[4] + (-center_to_front*stiffness_front*state[0] + center_to_rear*stiffness_rear*state[0])/(mass*state[4]));
   out_2803390406045217634[52] = dt*stiffness_front*state[0]/(mass*state[1]);
   out_2803390406045217634[53] = -9.8100000000000005*dt;
   out_2803390406045217634[54] = dt*(center_to_front*stiffness_front*(-state[2] - state[3] + state[7])/(rotational_inertia*state[1]) + (-center_to_front*stiffness_front + center_to_rear*stiffness_rear)*state[5]/(rotational_inertia*state[4]) + (-pow(center_to_front, 2)*stiffness_front - pow(center_to_rear, 2)*stiffness_rear)*state[6]/(rotational_inertia*state[4]));
   out_2803390406045217634[55] = -center_to_front*dt*stiffness_front*(-state[2] - state[3] + state[7])*state[0]/(rotational_inertia*pow(state[1], 2));
   out_2803390406045217634[56] = -center_to_front*dt*stiffness_front*state[0]/(rotational_inertia*state[1]);
   out_2803390406045217634[57] = -center_to_front*dt*stiffness_front*state[0]/(rotational_inertia*state[1]);
   out_2803390406045217634[58] = dt*(-(-center_to_front*stiffness_front*state[0] + center_to_rear*stiffness_rear*state[0])*state[5]/(rotational_inertia*pow(state[4], 2)) - (-pow(center_to_front, 2)*stiffness_front*state[0] - pow(center_to_rear, 2)*stiffness_rear*state[0])*state[6]/(rotational_inertia*pow(state[4], 2)));
   out_2803390406045217634[59] = dt*(-center_to_front*stiffness_front*state[0] + center_to_rear*stiffness_rear*state[0])/(rotational_inertia*state[4]);
   out_2803390406045217634[60] = dt*(-pow(center_to_front, 2)*stiffness_front*state[0] - pow(center_to_rear, 2)*stiffness_rear*state[0])/(rotational_inertia*state[4]) + 1;
   out_2803390406045217634[61] = center_to_front*dt*stiffness_front*state[0]/(rotational_inertia*state[1]);
   out_2803390406045217634[62] = 0;
   out_2803390406045217634[63] = 0;
   out_2803390406045217634[64] = 0;
   out_2803390406045217634[65] = 0;
   out_2803390406045217634[66] = 0;
   out_2803390406045217634[67] = 0;
   out_2803390406045217634[68] = 0;
   out_2803390406045217634[69] = 0;
   out_2803390406045217634[70] = 1;
   out_2803390406045217634[71] = 0;
   out_2803390406045217634[72] = 0;
   out_2803390406045217634[73] = 0;
   out_2803390406045217634[74] = 0;
   out_2803390406045217634[75] = 0;
   out_2803390406045217634[76] = 0;
   out_2803390406045217634[77] = 0;
   out_2803390406045217634[78] = 0;
   out_2803390406045217634[79] = 0;
   out_2803390406045217634[80] = 1;
}
void h_25(double *state, double *unused, double *out_6328325578979530837) {
   out_6328325578979530837[0] = state[6];
}
void H_25(double *state, double *unused, double *out_6141639885827189624) {
   out_6141639885827189624[0] = 0;
   out_6141639885827189624[1] = 0;
   out_6141639885827189624[2] = 0;
   out_6141639885827189624[3] = 0;
   out_6141639885827189624[4] = 0;
   out_6141639885827189624[5] = 0;
   out_6141639885827189624[6] = 1;
   out_6141639885827189624[7] = 0;
   out_6141639885827189624[8] = 0;
}
void h_24(double *state, double *unused, double *out_8132834868337603034) {
   out_8132834868337603034[0] = state[4];
   out_8132834868337603034[1] = state[5];
}
void H_24(double *state, double *unused, double *out_1272825020799482772) {
   out_1272825020799482772[0] = 0;
   out_1272825020799482772[1] = 0;
   out_1272825020799482772[2] = 0;
   out_1272825020799482772[3] = 0;
   out_1272825020799482772[4] = 1;
   out_1272825020799482772[5] = 0;
   out_1272825020799482772[6] = 0;
   out_1272825020799482772[7] = 0;
   out_1272825020799482772[8] = 0;
   out_1272825020799482772[9] = 0;
   out_1272825020799482772[10] = 0;
   out_1272825020799482772[11] = 0;
   out_1272825020799482772[12] = 0;
   out_1272825020799482772[13] = 0;
   out_1272825020799482772[14] = 1;
   out_1272825020799482772[15] = 0;
   out_1272825020799482772[16] = 0;
   out_1272825020799482772[17] = 0;
}
void h_30(double *state, double *unused, double *out_2311551897739011047) {
   out_2311551897739011047[0] = state[4];
}
void H_30(double *state, double *unused, double *out_1613943555699581426) {
   out_1613943555699581426[0] = 0;
   out_1613943555699581426[1] = 0;
   out_1613943555699581426[2] = 0;
   out_1613943555699581426[3] = 0;
   out_1613943555699581426[4] = 1;
   out_1613943555699581426[5] = 0;
   out_1613943555699581426[6] = 0;
   out_1613943555699581426[7] = 0;
   out_1613943555699581426[8] = 0;
}
void h_26(double *state, double *unused, double *out_725234153705321638) {
   out_725234153705321638[0] = state[7];
}
void H_26(double *state, double *unused, double *out_2400136566953133400) {
   out_2400136566953133400[0] = 0;
   out_2400136566953133400[1] = 0;
   out_2400136566953133400[2] = 0;
   out_2400136566953133400[3] = 0;
   out_2400136566953133400[4] = 0;
   out_2400136566953133400[5] = 0;
   out_2400136566953133400[6] = 0;
   out_2400136566953133400[7] = 1;
   out_2400136566953133400[8] = 0;
}
void h_27(double *state, double *unused, double *out_6892511278894695832) {
   out_6892511278894695832[0] = state[3];
}
void H_27(double *state, double *unused, double *out_560819756100843485) {
   out_560819756100843485[0] = 0;
   out_560819756100843485[1] = 0;
   out_560819756100843485[2] = 0;
   out_560819756100843485[3] = 1;
   out_560819756100843485[4] = 0;
   out_560819756100843485[5] = 0;
   out_560819756100843485[6] = 0;
   out_560819756100843485[7] = 0;
   out_560819756100843485[8] = 0;
}
void h_29(double *state, double *unused, double *out_3255061750640673482) {
   out_3255061750640673482[0] = state[1];
}
void H_29(double *state, double *unused, double *out_2124174900013973610) {
   out_2124174900013973610[0] = 0;
   out_2124174900013973610[1] = 1;
   out_2124174900013973610[2] = 0;
   out_2124174900013973610[3] = 0;
   out_2124174900013973610[4] = 0;
   out_2124174900013973610[5] = 0;
   out_2124174900013973610[6] = 0;
   out_2124174900013973610[7] = 0;
   out_2124174900013973610[8] = 0;
}
void h_28(double *state, double *unused, double *out_8517446743370523099) {
   out_8517446743370523099[0] = state[0];
}
void H_28(double *state, double *unused, double *out_4087805171579299861) {
   out_4087805171579299861[0] = 1;
   out_4087805171579299861[1] = 0;
   out_4087805171579299861[2] = 0;
   out_4087805171579299861[3] = 0;
   out_4087805171579299861[4] = 0;
   out_4087805171579299861[5] = 0;
   out_4087805171579299861[6] = 0;
   out_4087805171579299861[7] = 0;
   out_4087805171579299861[8] = 0;
}
void h_31(double *state, double *unused, double *out_4355153237909348338) {
   out_4355153237909348338[0] = state[8];
}
void H_31(double *state, double *unused, double *out_1773928464719781924) {
   out_1773928464719781924[0] = 0;
   out_1773928464719781924[1] = 0;
   out_1773928464719781924[2] = 0;
   out_1773928464719781924[3] = 0;
   out_1773928464719781924[4] = 0;
   out_1773928464719781924[5] = 0;
   out_1773928464719781924[6] = 0;
   out_1773928464719781924[7] = 0;
   out_1773928464719781924[8] = 1;
}
#include <eigen3/Eigen/Dense>
#include <iostream>

typedef Eigen::Matrix<double, DIM, DIM, Eigen::RowMajor> DDM;
typedef Eigen::Matrix<double, EDIM, EDIM, Eigen::RowMajor> EEM;
typedef Eigen::Matrix<double, DIM, EDIM, Eigen::RowMajor> DEM;

void predict(double *in_x, double *in_P, double *in_Q, double dt) {
  typedef Eigen::Matrix<double, MEDIM, MEDIM, Eigen::RowMajor> RRM;

  double nx[DIM] = {0};
  double in_F[EDIM*EDIM] = {0};

  // functions from sympy
  f_fun(in_x, dt, nx);
  F_fun(in_x, dt, in_F);


  EEM F(in_F);
  EEM P(in_P);
  EEM Q(in_Q);

  RRM F_main = F.topLeftCorner(MEDIM, MEDIM);
  P.topLeftCorner(MEDIM, MEDIM) = (F_main * P.topLeftCorner(MEDIM, MEDIM)) * F_main.transpose();
  P.topRightCorner(MEDIM, EDIM - MEDIM) = F_main * P.topRightCorner(MEDIM, EDIM - MEDIM);
  P.bottomLeftCorner(EDIM - MEDIM, MEDIM) = P.bottomLeftCorner(EDIM - MEDIM, MEDIM) * F_main.transpose();

  P = P + dt*Q;

  // copy out state
  memcpy(in_x, nx, DIM * sizeof(double));
  memcpy(in_P, P.data(), EDIM * EDIM * sizeof(double));
}

// note: extra_args dim only correct when null space projecting
// otherwise 1
template <int ZDIM, int EADIM, bool MAHA_TEST>
void update(double *in_x, double *in_P, Hfun h_fun, Hfun H_fun, Hfun Hea_fun, double *in_z, double *in_R, double *in_ea, double MAHA_THRESHOLD) {
  typedef Eigen::Matrix<double, ZDIM, ZDIM, Eigen::RowMajor> ZZM;
  typedef Eigen::Matrix<double, ZDIM, DIM, Eigen::RowMajor> ZDM;
  typedef Eigen::Matrix<double, Eigen::Dynamic, EDIM, Eigen::RowMajor> XEM;
  //typedef Eigen::Matrix<double, EDIM, ZDIM, Eigen::RowMajor> EZM;
  typedef Eigen::Matrix<double, Eigen::Dynamic, 1> X1M;
  typedef Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic, Eigen::RowMajor> XXM;

  double in_hx[ZDIM] = {0};
  double in_H[ZDIM * DIM] = {0};
  double in_H_mod[EDIM * DIM] = {0};
  double delta_x[EDIM] = {0};
  double x_new[DIM] = {0};


  // state x, P
  Eigen::Matrix<double, ZDIM, 1> z(in_z);
  EEM P(in_P);
  ZZM pre_R(in_R);

  // functions from sympy
  h_fun(in_x, in_ea, in_hx);
  H_fun(in_x, in_ea, in_H);
  ZDM pre_H(in_H);

  // get y (y = z - hx)
  Eigen::Matrix<double, ZDIM, 1> pre_y(in_hx); pre_y = z - pre_y;
  X1M y; XXM H; XXM R;
  if (Hea_fun){
    typedef Eigen::Matrix<double, ZDIM, EADIM, Eigen::RowMajor> ZAM;
    double in_Hea[ZDIM * EADIM] = {0};
    Hea_fun(in_x, in_ea, in_Hea);
    ZAM Hea(in_Hea);
    XXM A = Hea.transpose().fullPivLu().kernel();


    y = A.transpose() * pre_y;
    H = A.transpose() * pre_H;
    R = A.transpose() * pre_R * A;
  } else {
    y = pre_y;
    H = pre_H;
    R = pre_R;
  }
  // get modified H
  H_mod_fun(in_x, in_H_mod);
  DEM H_mod(in_H_mod);
  XEM H_err = H * H_mod;

  // Do mahalobis distance test
  if (MAHA_TEST){
    XXM a = (H_err * P * H_err.transpose() + R).inverse();
    double maha_dist = y.transpose() * a * y;
    if (maha_dist > MAHA_THRESHOLD){
      R = 1.0e16 * R;
    }
  }

  // Outlier resilient weighting
  double weight = 1;//(1.5)/(1 + y.squaredNorm()/R.sum());

  // kalman gains and I_KH
  XXM S = ((H_err * P) * H_err.transpose()) + R/weight;
  XEM KT = S.fullPivLu().solve(H_err * P.transpose());
  //EZM K = KT.transpose(); TODO: WHY DOES THIS NOT COMPILE?
  //EZM K = S.fullPivLu().solve(H_err * P.transpose()).transpose();
  //std::cout << "Here is the matrix rot:\n" << K << std::endl;
  EEM I_KH = Eigen::Matrix<double, EDIM, EDIM>::Identity() - (KT.transpose() * H_err);

  // update state by injecting dx
  Eigen::Matrix<double, EDIM, 1> dx(delta_x);
  dx  = (KT.transpose() * y);
  memcpy(delta_x, dx.data(), EDIM * sizeof(double));
  err_fun(in_x, delta_x, x_new);
  Eigen::Matrix<double, DIM, 1> x(x_new);

  // update cov
  P = ((I_KH * P) * I_KH.transpose()) + ((KT.transpose() * R) * KT);

  // copy out state
  memcpy(in_x, x.data(), DIM * sizeof(double));
  memcpy(in_P, P.data(), EDIM * EDIM * sizeof(double));
  memcpy(in_z, y.data(), y.rows() * sizeof(double));
}




}
extern "C" {

void car_update_25(double *in_x, double *in_P, double *in_z, double *in_R, double *in_ea) {
  update<1, 3, 0>(in_x, in_P, h_25, H_25, NULL, in_z, in_R, in_ea, MAHA_THRESH_25);
}
void car_update_24(double *in_x, double *in_P, double *in_z, double *in_R, double *in_ea) {
  update<2, 3, 0>(in_x, in_P, h_24, H_24, NULL, in_z, in_R, in_ea, MAHA_THRESH_24);
}
void car_update_30(double *in_x, double *in_P, double *in_z, double *in_R, double *in_ea) {
  update<1, 3, 0>(in_x, in_P, h_30, H_30, NULL, in_z, in_R, in_ea, MAHA_THRESH_30);
}
void car_update_26(double *in_x, double *in_P, double *in_z, double *in_R, double *in_ea) {
  update<1, 3, 0>(in_x, in_P, h_26, H_26, NULL, in_z, in_R, in_ea, MAHA_THRESH_26);
}
void car_update_27(double *in_x, double *in_P, double *in_z, double *in_R, double *in_ea) {
  update<1, 3, 0>(in_x, in_P, h_27, H_27, NULL, in_z, in_R, in_ea, MAHA_THRESH_27);
}
void car_update_29(double *in_x, double *in_P, double *in_z, double *in_R, double *in_ea) {
  update<1, 3, 0>(in_x, in_P, h_29, H_29, NULL, in_z, in_R, in_ea, MAHA_THRESH_29);
}
void car_update_28(double *in_x, double *in_P, double *in_z, double *in_R, double *in_ea) {
  update<1, 3, 0>(in_x, in_P, h_28, H_28, NULL, in_z, in_R, in_ea, MAHA_THRESH_28);
}
void car_update_31(double *in_x, double *in_P, double *in_z, double *in_R, double *in_ea) {
  update<1, 3, 0>(in_x, in_P, h_31, H_31, NULL, in_z, in_R, in_ea, MAHA_THRESH_31);
}
void car_err_fun(double *nom_x, double *delta_x, double *out_2909491363824508620) {
  err_fun(nom_x, delta_x, out_2909491363824508620);
}
void car_inv_err_fun(double *nom_x, double *true_x, double *out_1236520983248334650) {
  inv_err_fun(nom_x, true_x, out_1236520983248334650);
}
void car_H_mod_fun(double *state, double *out_1237948060642524784) {
  H_mod_fun(state, out_1237948060642524784);
}
void car_f_fun(double *state, double dt, double *out_409884116971092148) {
  f_fun(state,  dt, out_409884116971092148);
}
void car_F_fun(double *state, double dt, double *out_2803390406045217634) {
  F_fun(state,  dt, out_2803390406045217634);
}
void car_h_25(double *state, double *unused, double *out_6328325578979530837) {
  h_25(state, unused, out_6328325578979530837);
}
void car_H_25(double *state, double *unused, double *out_6141639885827189624) {
  H_25(state, unused, out_6141639885827189624);
}
void car_h_24(double *state, double *unused, double *out_8132834868337603034) {
  h_24(state, unused, out_8132834868337603034);
}
void car_H_24(double *state, double *unused, double *out_1272825020799482772) {
  H_24(state, unused, out_1272825020799482772);
}
void car_h_30(double *state, double *unused, double *out_2311551897739011047) {
  h_30(state, unused, out_2311551897739011047);
}
void car_H_30(double *state, double *unused, double *out_1613943555699581426) {
  H_30(state, unused, out_1613943555699581426);
}
void car_h_26(double *state, double *unused, double *out_725234153705321638) {
  h_26(state, unused, out_725234153705321638);
}
void car_H_26(double *state, double *unused, double *out_2400136566953133400) {
  H_26(state, unused, out_2400136566953133400);
}
void car_h_27(double *state, double *unused, double *out_6892511278894695832) {
  h_27(state, unused, out_6892511278894695832);
}
void car_H_27(double *state, double *unused, double *out_560819756100843485) {
  H_27(state, unused, out_560819756100843485);
}
void car_h_29(double *state, double *unused, double *out_3255061750640673482) {
  h_29(state, unused, out_3255061750640673482);
}
void car_H_29(double *state, double *unused, double *out_2124174900013973610) {
  H_29(state, unused, out_2124174900013973610);
}
void car_h_28(double *state, double *unused, double *out_8517446743370523099) {
  h_28(state, unused, out_8517446743370523099);
}
void car_H_28(double *state, double *unused, double *out_4087805171579299861) {
  H_28(state, unused, out_4087805171579299861);
}
void car_h_31(double *state, double *unused, double *out_4355153237909348338) {
  h_31(state, unused, out_4355153237909348338);
}
void car_H_31(double *state, double *unused, double *out_1773928464719781924) {
  H_31(state, unused, out_1773928464719781924);
}
void car_predict(double *in_x, double *in_P, double *in_Q, double dt) {
  predict(in_x, in_P, in_Q, dt);
}
void car_set_mass(double x) {
  set_mass(x);
}
void car_set_rotational_inertia(double x) {
  set_rotational_inertia(x);
}
void car_set_center_to_front(double x) {
  set_center_to_front(x);
}
void car_set_center_to_rear(double x) {
  set_center_to_rear(x);
}
void car_set_stiffness_front(double x) {
  set_stiffness_front(x);
}
void car_set_stiffness_rear(double x) {
  set_stiffness_rear(x);
}
}

const EKF car = {
  .name = "car",
  .kinds = { 25, 24, 30, 26, 27, 29, 28, 31 },
  .feature_kinds = {  },
  .f_fun = car_f_fun,
  .F_fun = car_F_fun,
  .err_fun = car_err_fun,
  .inv_err_fun = car_inv_err_fun,
  .H_mod_fun = car_H_mod_fun,
  .predict = car_predict,
  .hs = {
    { 25, car_h_25 },
    { 24, car_h_24 },
    { 30, car_h_30 },
    { 26, car_h_26 },
    { 27, car_h_27 },
    { 29, car_h_29 },
    { 28, car_h_28 },
    { 31, car_h_31 },
  },
  .Hs = {
    { 25, car_H_25 },
    { 24, car_H_24 },
    { 30, car_H_30 },
    { 26, car_H_26 },
    { 27, car_H_27 },
    { 29, car_H_29 },
    { 28, car_H_28 },
    { 31, car_H_31 },
  },
  .updates = {
    { 25, car_update_25 },
    { 24, car_update_24 },
    { 30, car_update_30 },
    { 26, car_update_26 },
    { 27, car_update_27 },
    { 29, car_update_29 },
    { 28, car_update_28 },
    { 31, car_update_31 },
  },
  .Hes = {
  },
  .sets = {
    { "mass", car_set_mass },
    { "rotational_inertia", car_set_rotational_inertia },
    { "center_to_front", car_set_center_to_front },
    { "center_to_rear", car_set_center_to_rear },
    { "stiffness_front", car_set_stiffness_front },
    { "stiffness_rear", car_set_stiffness_rear },
  },
  .extra_routines = {
  },
};

ekf_lib_init(car)
