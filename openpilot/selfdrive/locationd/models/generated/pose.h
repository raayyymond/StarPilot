#pragma once
#include "rednose/helpers/ekf.h"
extern "C" {
void pose_update_4(double *in_x, double *in_P, double *in_z, double *in_R, double *in_ea);
void pose_update_10(double *in_x, double *in_P, double *in_z, double *in_R, double *in_ea);
void pose_update_13(double *in_x, double *in_P, double *in_z, double *in_R, double *in_ea);
void pose_update_14(double *in_x, double *in_P, double *in_z, double *in_R, double *in_ea);
void pose_err_fun(double *nom_x, double *delta_x, double *out_9096075460510264627);
void pose_inv_err_fun(double *nom_x, double *true_x, double *out_6931008979931350533);
void pose_H_mod_fun(double *state, double *out_4862473057776729295);
void pose_f_fun(double *state, double dt, double *out_4804084248980058916);
void pose_F_fun(double *state, double dt, double *out_2086551701482310520);
void pose_h_4(double *state, double *unused, double *out_5862801733171282451);
void pose_H_4(double *state, double *unused, double *out_8431752630893741586);
void pose_h_10(double *state, double *unused, double *out_5952743802245586640);
void pose_H_10(double *state, double *unused, double *out_300779930101673655);
void pose_h_13(double *state, double *unused, double *out_839024016354793001);
void pose_H_13(double *state, double *unused, double *out_5219478805561408785);
void pose_h_14(double *state, double *unused, double *out_3810658213178470878);
void pose_H_14(double *state, double *unused, double *out_6932203010520437734);
void pose_predict(double *in_x, double *in_P, double *in_Q, double dt);
}