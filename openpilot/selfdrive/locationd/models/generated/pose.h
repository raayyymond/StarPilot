#pragma once
#include "rednose/helpers/ekf.h"
extern "C" {
void pose_update_4(double *in_x, double *in_P, double *in_z, double *in_R, double *in_ea);
void pose_update_10(double *in_x, double *in_P, double *in_z, double *in_R, double *in_ea);
void pose_update_13(double *in_x, double *in_P, double *in_z, double *in_R, double *in_ea);
void pose_update_14(double *in_x, double *in_P, double *in_z, double *in_R, double *in_ea);
void pose_err_fun(double *nom_x, double *delta_x, double *out_9124945703870176590);
void pose_inv_err_fun(double *nom_x, double *true_x, double *out_8510780280425767053);
void pose_H_mod_fun(double *state, double *out_1355818779185704618);
void pose_f_fun(double *state, double dt, double *out_1849996851319893504);
void pose_F_fun(double *state, double dt, double *out_8175841084230795547);
void pose_h_4(double *state, double *unused, double *out_7491716434739524676);
void pose_H_4(double *state, double *unused, double *out_4492263027566254103);
void pose_h_10(double *state, double *unused, double *out_1535707997210264753);
void pose_H_10(double *state, double *unused, double *out_536407747524778735);
void pose_h_13(double *state, double *unused, double *out_2689924310301084899);
void pose_H_13(double *state, double *unused, double *out_1279989202233921302);
void pose_h_14(double *state, double *unused, double *out_8244128204268359656);
void pose_H_14(double *state, double *unused, double *out_529022171226769574);
void pose_predict(double *in_x, double *in_P, double *in_Q, double dt);
}