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
void car_err_fun(double *nom_x, double *delta_x, double *out_4845900720760739465);
void car_inv_err_fun(double *nom_x, double *true_x, double *out_5475171985416511765);
void car_H_mod_fun(double *state, double *out_5772769665891497355);
void car_f_fun(double *state, double dt, double *out_8938810069720096591);
void car_F_fun(double *state, double dt, double *out_1742746765351618386);
void car_h_25(double *state, double *unused, double *out_4188017176300180433);
void car_H_25(double *state, double *unused, double *out_2249789015902005678);
void car_h_24(double *state, double *unused, double *out_6269979591990389546);
void car_H_24(double *state, double *unused, double *out_1308136582900317458);
void car_h_30(double *state, double *unused, double *out_3704922318584342926);
void car_H_30(double *state, double *unused, double *out_2379127963045245748);
void car_h_26(double *state, double *unused, double *out_892370215314489543);
void car_H_26(double *state, double *unused, double *out_5991292334776061902);
void car_h_27(double *state, double *unused, double *out_9189690443961026078);
void car_H_27(double *state, double *unused, double *out_4553891274845670659);
void car_h_29(double *state, double *unused, double *out_6309327639393040577);
void car_H_29(double *state, double *unused, double *out_1868896618730853564);
void car_h_28(double *state, double *unused, double *out_207721271954185313);
void car_H_28(double *state, double *unused, double *out_4303623730149895441);
void car_h_31(double *state, double *unused, double *out_6495461640588698742);
void car_H_31(double *state, double *unused, double *out_2219143054025045250);
void car_predict(double *in_x, double *in_P, double *in_Q, double dt);
void car_set_mass(double x);
void car_set_rotational_inertia(double x);
void car_set_center_to_front(double x);
void car_set_center_to_rear(double x);
void car_set_stiffness_front(double x);
void car_set_stiffness_rear(double x);
}