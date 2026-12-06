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
void car_err_fun(double *nom_x, double *delta_x, double *out_2918026107279826678);
void car_inv_err_fun(double *nom_x, double *true_x, double *out_2662408125146447706);
void car_H_mod_fun(double *state, double *out_8225216227579466116);
void car_f_fun(double *state, double dt, double *out_2283142590919078117);
void car_F_fun(double *state, double dt, double *out_5486019596723843732);
void car_h_25(double *state, double *unused, double *out_7288015142920509251);
void car_H_25(double *state, double *unused, double *out_5317836020945420660);
void car_h_24(double *state, double *unused, double *out_5724371552260453243);
void car_H_24(double *state, double *unused, double *out_1257735785646097441);
void car_h_30(double *state, double *unused, double *out_7926778566709020053);
void car_H_30(double *state, double *unused, double *out_2799503062438172033);
void car_h_26(double *state, double *unused, double *out_5322373245900322402);
void car_H_26(double *state, double *unused, double *out_9059339339819476884);
void car_h_27(double *state, double *unused, double *out_6449143641766273481);
void car_H_27(double *state, double *unused, double *out_575908991254228816);
void car_h_29(double *state, double *unused, double *out_2011147812975157717);
void car_H_29(double *state, double *unused, double *out_2289271718123779849);
void car_h_28(double *state, double *unused, double *out_3591943612299051482);
void car_H_28(double *state, double *unused, double *out_7371670735193310423);
void car_h_31(double *state, double *unused, double *out_7297045454360540713);
void car_H_31(double *state, double *unused, double *out_5287190059068460232);
void car_predict(double *in_x, double *in_P, double *in_Q, double dt);
void car_set_mass(double x);
void car_set_rotational_inertia(double x);
void car_set_center_to_front(double x);
void car_set_center_to_rear(double x);
void car_set_stiffness_front(double x);
void car_set_stiffness_rear(double x);
}