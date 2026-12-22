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
void car_err_fun(double *nom_x, double *delta_x, double *out_2909491363824508620);
void car_inv_err_fun(double *nom_x, double *true_x, double *out_1236520983248334650);
void car_H_mod_fun(double *state, double *out_1237948060642524784);
void car_f_fun(double *state, double dt, double *out_409884116971092148);
void car_F_fun(double *state, double dt, double *out_2803390406045217634);
void car_h_25(double *state, double *unused, double *out_6328325578979530837);
void car_H_25(double *state, double *unused, double *out_6141639885827189624);
void car_h_24(double *state, double *unused, double *out_8132834868337603034);
void car_H_24(double *state, double *unused, double *out_1272825020799482772);
void car_h_30(double *state, double *unused, double *out_2311551897739011047);
void car_H_30(double *state, double *unused, double *out_1613943555699581426);
void car_h_26(double *state, double *unused, double *out_725234153705321638);
void car_H_26(double *state, double *unused, double *out_2400136566953133400);
void car_h_27(double *state, double *unused, double *out_6892511278894695832);
void car_H_27(double *state, double *unused, double *out_560819756100843485);
void car_h_29(double *state, double *unused, double *out_3255061750640673482);
void car_H_29(double *state, double *unused, double *out_2124174900013973610);
void car_h_28(double *state, double *unused, double *out_8517446743370523099);
void car_H_28(double *state, double *unused, double *out_4087805171579299861);
void car_h_31(double *state, double *unused, double *out_4355153237909348338);
void car_H_31(double *state, double *unused, double *out_1773928464719781924);
void car_predict(double *in_x, double *in_P, double *in_Q, double dt);
void car_set_mass(double x);
void car_set_rotational_inertia(double x);
void car_set_center_to_front(double x);
void car_set_center_to_rear(double x);
void car_set_stiffness_front(double x);
void car_set_stiffness_rear(double x);
}