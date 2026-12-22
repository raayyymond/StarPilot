#pragma once
#include "rednose/helpers/ekf.h"
extern "C" {
void pose_update_4(double *in_x, double *in_P, double *in_z, double *in_R, double *in_ea);
void pose_update_10(double *in_x, double *in_P, double *in_z, double *in_R, double *in_ea);
void pose_update_13(double *in_x, double *in_P, double *in_z, double *in_R, double *in_ea);
void pose_update_14(double *in_x, double *in_P, double *in_z, double *in_R, double *in_ea);
void pose_err_fun(double *nom_x, double *delta_x, double *out_8470346886783248030);
void pose_inv_err_fun(double *nom_x, double *true_x, double *out_1853267637689658084);
void pose_H_mod_fun(double *state, double *out_3922886312063737145);
void pose_f_fun(double *state, double dt, double *out_851770336277560373);
void pose_F_fun(double *state, double dt, double *out_2454454562599937301);
void pose_h_4(double *state, double *unused, double *out_5218676648605783165);
void pose_H_4(double *state, double *unused, double *out_4677047314118449752);
void pose_h_10(double *state, double *unused, double *out_2681696510098882066);
void pose_H_10(double *state, double *unused, double *out_5877655019854627034);
void pose_h_13(double *state, double *unused, double *out_5153037807321630626);
void pose_H_13(double *state, double *unused, double *out_7889321139450782553);
void pose_h_14(double *state, double *unused, double *out_1272830316935458012);
void pose_H_14(double *state, double *unused, double *out_8640288170457934281);
void pose_predict(double *in_x, double *in_P, double *in_Q, double dt);
}