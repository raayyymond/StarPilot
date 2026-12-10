#pragma once
#include "rednose/helpers/ekf.h"
extern "C" {
void car_update_25(double *in_x, double *in_P, double *in_z, double *in_R, double *in_ea);
void car_update_24(double *in_x, double *in_P, double *in_z, double *in_R, double *in_ea);
void car_update_30(double *in_x, double *in_P, double *in_z, double *in_R, double *in_ea);
void car_update_26(double *in_x, double *in_P, double *in_z, double *in_R, double *in_ea);
void car_update_27(double *in_x, double *in_P, double *in_z, double *in_R, double *in_ea);
void car_update_29(double *in_x, double *in_P, double *in_z, double *in_R, double *in_ea);
void car_update_28(double *in_x, double *in_P, double *in_z, double *in_R, double *in_ea);
void car_update_31(double *in_x, double *in_P, double *in_z, double *in_R, double *in_ea);
void car_err_fun(double *nom_x, double *delta_x, double *out_3082987940968123569);
void car_inv_err_fun(double *nom_x, double *true_x, double *out_3524414902061715409);
void car_H_mod_fun(double *state, double *out_8400096575448366536);
void car_f_fun(double *state, double dt, double *out_6817126531934251185);
void car_F_fun(double *state, double dt, double *out_3783250076795559808);
void car_h_25(double *state, double *unused, double *out_2952000622949467673);
void car_H_25(double *state, double *unused, double *out_2125309465287325275);
void car_h_24(double *state, double *unused, double *out_5885371452948287670);
void car_H_24(double *state, double *unused, double *out_1432616133514997861);
void car_h_30(double *state, double *unused, double *out_3818834603400883263);
void car_H_30(double *state, double *unused, double *out_393023493219923352);
void car_h_26(double *state, double *unused, double *out_5831600006042671213);
void car_H_26(double *state, double *unused, double *out_5866812784161381499);
void car_h_27(double *state, double *unused, double *out_7953673890610313318);
void car_H_27(double *state, double *unused, double *out_2616617564403866569);
void car_h_29(double *state, double *unused, double *out_1970740928925077923);
void car_H_29(double *state, double *unused, double *out_903254837534315536);
void car_h_28(double *state, double *unused, double *out_2611806654724282755);
void car_H_28(double *state, double *unused, double *out_4179144179535215038);
void car_h_31(double *state, double *unused, double *out_7731478193939411502);
void car_H_31(double *state, double *unused, double *out_6493020886394732975);
void car_predict(double *in_x, double *in_P, double *in_Q, double dt);
void car_set_mass(double x);
void car_set_rotational_inertia(double x);
void car_set_center_to_front(double x);
void car_set_center_to_rear(double x);
void car_set_stiffness_front(double x);
void car_set_stiffness_rear(double x);
}