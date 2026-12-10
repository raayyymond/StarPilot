#pragma once
#include "rednose/helpers/ekf.h"
extern "C" {
void pose_update_4(double *in_x, double *in_P, double *in_z, double *in_R, double *in_ea);
void pose_update_10(double *in_x, double *in_P, double *in_z, double *in_R, double *in_ea);
void pose_update_13(double *in_x, double *in_P, double *in_z, double *in_R, double *in_ea);
void pose_update_14(double *in_x, double *in_P, double *in_z, double *in_R, double *in_ea);
void pose_err_fun(double *nom_x, double *delta_x, double *out_8198574160592725610);
void pose_inv_err_fun(double *nom_x, double *true_x, double *out_2192469049641139964);
void pose_H_mod_fun(double *state, double *out_705623894968348114);
void pose_f_fun(double *state, double dt, double *out_5534791010974704998);
void pose_F_fun(double *state, double dt, double *out_437538921835911774);
void pose_h_4(double *state, double *unused, double *out_6602503363047340960);
void pose_H_4(double *state, double *unused, double *out_3235789191674700792);
void pose_h_10(double *state, double *unused, double *out_2886166910953629456);
void pose_H_10(double *state, double *unused, double *out_3548192658639201961);
void pose_h_13(double *state, double *unused, double *out_4011552005284571308);
void pose_H_13(double *state, double *unused, double *out_7600323673718149895);
void pose_h_14(double *state, double *unused, double *out_5149109860736863172);
void pose_H_14(double *state, double *unused, double *out_7199030048014185321);
void pose_predict(double *in_x, double *in_P, double *in_Q, double dt);
}