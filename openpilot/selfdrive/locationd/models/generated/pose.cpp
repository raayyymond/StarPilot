#include "pose.h"

namespace {
#define DIM 18
#define EDIM 18
#define MEDIM 18
typedef void (*Hfun)(double *, double *, double *);
const static double MAHA_THRESH_4 = 7.814727903251177;
const static double MAHA_THRESH_10 = 7.814727903251177;
const static double MAHA_THRESH_13 = 7.814727903251177;
const static double MAHA_THRESH_14 = 7.814727903251177;

/******************************************************************************
 *                      Code generated with SymPy 1.14.0                      *
 *                                                                            *
 *              See http://www.sympy.org/ for more information.               *
 *                                                                            *
 *                         This file is part of 'ekf'                         *
 ******************************************************************************/
void err_fun(double *nom_x, double *delta_x, double *out_9124945703870176590) {
   out_9124945703870176590[0] = delta_x[0] + nom_x[0];
   out_9124945703870176590[1] = delta_x[1] + nom_x[1];
   out_9124945703870176590[2] = delta_x[2] + nom_x[2];
   out_9124945703870176590[3] = delta_x[3] + nom_x[3];
   out_9124945703870176590[4] = delta_x[4] + nom_x[4];
   out_9124945703870176590[5] = delta_x[5] + nom_x[5];
   out_9124945703870176590[6] = delta_x[6] + nom_x[6];
   out_9124945703870176590[7] = delta_x[7] + nom_x[7];
   out_9124945703870176590[8] = delta_x[8] + nom_x[8];
   out_9124945703870176590[9] = delta_x[9] + nom_x[9];
   out_9124945703870176590[10] = delta_x[10] + nom_x[10];
   out_9124945703870176590[11] = delta_x[11] + nom_x[11];
   out_9124945703870176590[12] = delta_x[12] + nom_x[12];
   out_9124945703870176590[13] = delta_x[13] + nom_x[13];
   out_9124945703870176590[14] = delta_x[14] + nom_x[14];
   out_9124945703870176590[15] = delta_x[15] + nom_x[15];
   out_9124945703870176590[16] = delta_x[16] + nom_x[16];
   out_9124945703870176590[17] = delta_x[17] + nom_x[17];
}
void inv_err_fun(double *nom_x, double *true_x, double *out_8510780280425767053) {
   out_8510780280425767053[0] = -nom_x[0] + true_x[0];
   out_8510780280425767053[1] = -nom_x[1] + true_x[1];
   out_8510780280425767053[2] = -nom_x[2] + true_x[2];
   out_8510780280425767053[3] = -nom_x[3] + true_x[3];
   out_8510780280425767053[4] = -nom_x[4] + true_x[4];
   out_8510780280425767053[5] = -nom_x[5] + true_x[5];
   out_8510780280425767053[6] = -nom_x[6] + true_x[6];
   out_8510780280425767053[7] = -nom_x[7] + true_x[7];
   out_8510780280425767053[8] = -nom_x[8] + true_x[8];
   out_8510780280425767053[9] = -nom_x[9] + true_x[9];
   out_8510780280425767053[10] = -nom_x[10] + true_x[10];
   out_8510780280425767053[11] = -nom_x[11] + true_x[11];
   out_8510780280425767053[12] = -nom_x[12] + true_x[12];
   out_8510780280425767053[13] = -nom_x[13] + true_x[13];
   out_8510780280425767053[14] = -nom_x[14] + true_x[14];
   out_8510780280425767053[15] = -nom_x[15] + true_x[15];
   out_8510780280425767053[16] = -nom_x[16] + true_x[16];
   out_8510780280425767053[17] = -nom_x[17] + true_x[17];
}
void H_mod_fun(double *state, double *out_1355818779185704618) {
   out_1355818779185704618[0] = 1.0;
   out_1355818779185704618[1] = 0.0;
   out_1355818779185704618[2] = 0.0;
   out_1355818779185704618[3] = 0.0;
   out_1355818779185704618[4] = 0.0;
   out_1355818779185704618[5] = 0.0;
   out_1355818779185704618[6] = 0.0;
   out_1355818779185704618[7] = 0.0;
   out_1355818779185704618[8] = 0.0;
   out_1355818779185704618[9] = 0.0;
   out_1355818779185704618[10] = 0.0;
   out_1355818779185704618[11] = 0.0;
   out_1355818779185704618[12] = 0.0;
   out_1355818779185704618[13] = 0.0;
   out_1355818779185704618[14] = 0.0;
   out_1355818779185704618[15] = 0.0;
   out_1355818779185704618[16] = 0.0;
   out_1355818779185704618[17] = 0.0;
   out_1355818779185704618[18] = 0.0;
   out_1355818779185704618[19] = 1.0;
   out_1355818779185704618[20] = 0.0;
   out_1355818779185704618[21] = 0.0;
   out_1355818779185704618[22] = 0.0;
   out_1355818779185704618[23] = 0.0;
   out_1355818779185704618[24] = 0.0;
   out_1355818779185704618[25] = 0.0;
   out_1355818779185704618[26] = 0.0;
   out_1355818779185704618[27] = 0.0;
   out_1355818779185704618[28] = 0.0;
   out_1355818779185704618[29] = 0.0;
   out_1355818779185704618[30] = 0.0;
   out_1355818779185704618[31] = 0.0;
   out_1355818779185704618[32] = 0.0;
   out_1355818779185704618[33] = 0.0;
   out_1355818779185704618[34] = 0.0;
   out_1355818779185704618[35] = 0.0;
   out_1355818779185704618[36] = 0.0;
   out_1355818779185704618[37] = 0.0;
   out_1355818779185704618[38] = 1.0;
   out_1355818779185704618[39] = 0.0;
   out_1355818779185704618[40] = 0.0;
   out_1355818779185704618[41] = 0.0;
   out_1355818779185704618[42] = 0.0;
   out_1355818779185704618[43] = 0.0;
   out_1355818779185704618[44] = 0.0;
   out_1355818779185704618[45] = 0.0;
   out_1355818779185704618[46] = 0.0;
   out_1355818779185704618[47] = 0.0;
   out_1355818779185704618[48] = 0.0;
   out_1355818779185704618[49] = 0.0;
   out_1355818779185704618[50] = 0.0;
   out_1355818779185704618[51] = 0.0;
   out_1355818779185704618[52] = 0.0;
   out_1355818779185704618[53] = 0.0;
   out_1355818779185704618[54] = 0.0;
   out_1355818779185704618[55] = 0.0;
   out_1355818779185704618[56] = 0.0;
   out_1355818779185704618[57] = 1.0;
   out_1355818779185704618[58] = 0.0;
   out_1355818779185704618[59] = 0.0;
   out_1355818779185704618[60] = 0.0;
   out_1355818779185704618[61] = 0.0;
   out_1355818779185704618[62] = 0.0;
   out_1355818779185704618[63] = 0.0;
   out_1355818779185704618[64] = 0.0;
   out_1355818779185704618[65] = 0.0;
   out_1355818779185704618[66] = 0.0;
   out_1355818779185704618[67] = 0.0;
   out_1355818779185704618[68] = 0.0;
   out_1355818779185704618[69] = 0.0;
   out_1355818779185704618[70] = 0.0;
   out_1355818779185704618[71] = 0.0;
   out_1355818779185704618[72] = 0.0;
   out_1355818779185704618[73] = 0.0;
   out_1355818779185704618[74] = 0.0;
   out_1355818779185704618[75] = 0.0;
   out_1355818779185704618[76] = 1.0;
   out_1355818779185704618[77] = 0.0;
   out_1355818779185704618[78] = 0.0;
   out_1355818779185704618[79] = 0.0;
   out_1355818779185704618[80] = 0.0;
   out_1355818779185704618[81] = 0.0;
   out_1355818779185704618[82] = 0.0;
   out_1355818779185704618[83] = 0.0;
   out_1355818779185704618[84] = 0.0;
   out_1355818779185704618[85] = 0.0;
   out_1355818779185704618[86] = 0.0;
   out_1355818779185704618[87] = 0.0;
   out_1355818779185704618[88] = 0.0;
   out_1355818779185704618[89] = 0.0;
   out_1355818779185704618[90] = 0.0;
   out_1355818779185704618[91] = 0.0;
   out_1355818779185704618[92] = 0.0;
   out_1355818779185704618[93] = 0.0;
   out_1355818779185704618[94] = 0.0;
   out_1355818779185704618[95] = 1.0;
   out_1355818779185704618[96] = 0.0;
   out_1355818779185704618[97] = 0.0;
   out_1355818779185704618[98] = 0.0;
   out_1355818779185704618[99] = 0.0;
   out_1355818779185704618[100] = 0.0;
   out_1355818779185704618[101] = 0.0;
   out_1355818779185704618[102] = 0.0;
   out_1355818779185704618[103] = 0.0;
   out_1355818779185704618[104] = 0.0;
   out_1355818779185704618[105] = 0.0;
   out_1355818779185704618[106] = 0.0;
   out_1355818779185704618[107] = 0.0;
   out_1355818779185704618[108] = 0.0;
   out_1355818779185704618[109] = 0.0;
   out_1355818779185704618[110] = 0.0;
   out_1355818779185704618[111] = 0.0;
   out_1355818779185704618[112] = 0.0;
   out_1355818779185704618[113] = 0.0;
   out_1355818779185704618[114] = 1.0;
   out_1355818779185704618[115] = 0.0;
   out_1355818779185704618[116] = 0.0;
   out_1355818779185704618[117] = 0.0;
   out_1355818779185704618[118] = 0.0;
   out_1355818779185704618[119] = 0.0;
   out_1355818779185704618[120] = 0.0;
   out_1355818779185704618[121] = 0.0;
   out_1355818779185704618[122] = 0.0;
   out_1355818779185704618[123] = 0.0;
   out_1355818779185704618[124] = 0.0;
   out_1355818779185704618[125] = 0.0;
   out_1355818779185704618[126] = 0.0;
   out_1355818779185704618[127] = 0.0;
   out_1355818779185704618[128] = 0.0;
   out_1355818779185704618[129] = 0.0;
   out_1355818779185704618[130] = 0.0;
   out_1355818779185704618[131] = 0.0;
   out_1355818779185704618[132] = 0.0;
   out_1355818779185704618[133] = 1.0;
   out_1355818779185704618[134] = 0.0;
   out_1355818779185704618[135] = 0.0;
   out_1355818779185704618[136] = 0.0;
   out_1355818779185704618[137] = 0.0;
   out_1355818779185704618[138] = 0.0;
   out_1355818779185704618[139] = 0.0;
   out_1355818779185704618[140] = 0.0;
   out_1355818779185704618[141] = 0.0;
   out_1355818779185704618[142] = 0.0;
   out_1355818779185704618[143] = 0.0;
   out_1355818779185704618[144] = 0.0;
   out_1355818779185704618[145] = 0.0;
   out_1355818779185704618[146] = 0.0;
   out_1355818779185704618[147] = 0.0;
   out_1355818779185704618[148] = 0.0;
   out_1355818779185704618[149] = 0.0;
   out_1355818779185704618[150] = 0.0;
   out_1355818779185704618[151] = 0.0;
   out_1355818779185704618[152] = 1.0;
   out_1355818779185704618[153] = 0.0;
   out_1355818779185704618[154] = 0.0;
   out_1355818779185704618[155] = 0.0;
   out_1355818779185704618[156] = 0.0;
   out_1355818779185704618[157] = 0.0;
   out_1355818779185704618[158] = 0.0;
   out_1355818779185704618[159] = 0.0;
   out_1355818779185704618[160] = 0.0;
   out_1355818779185704618[161] = 0.0;
   out_1355818779185704618[162] = 0.0;
   out_1355818779185704618[163] = 0.0;
   out_1355818779185704618[164] = 0.0;
   out_1355818779185704618[165] = 0.0;
   out_1355818779185704618[166] = 0.0;
   out_1355818779185704618[167] = 0.0;
   out_1355818779185704618[168] = 0.0;
   out_1355818779185704618[169] = 0.0;
   out_1355818779185704618[170] = 0.0;
   out_1355818779185704618[171] = 1.0;
   out_1355818779185704618[172] = 0.0;
   out_1355818779185704618[173] = 0.0;
   out_1355818779185704618[174] = 0.0;
   out_1355818779185704618[175] = 0.0;
   out_1355818779185704618[176] = 0.0;
   out_1355818779185704618[177] = 0.0;
   out_1355818779185704618[178] = 0.0;
   out_1355818779185704618[179] = 0.0;
   out_1355818779185704618[180] = 0.0;
   out_1355818779185704618[181] = 0.0;
   out_1355818779185704618[182] = 0.0;
   out_1355818779185704618[183] = 0.0;
   out_1355818779185704618[184] = 0.0;
   out_1355818779185704618[185] = 0.0;
   out_1355818779185704618[186] = 0.0;
   out_1355818779185704618[187] = 0.0;
   out_1355818779185704618[188] = 0.0;
   out_1355818779185704618[189] = 0.0;
   out_1355818779185704618[190] = 1.0;
   out_1355818779185704618[191] = 0.0;
   out_1355818779185704618[192] = 0.0;
   out_1355818779185704618[193] = 0.0;
   out_1355818779185704618[194] = 0.0;
   out_1355818779185704618[195] = 0.0;
   out_1355818779185704618[196] = 0.0;
   out_1355818779185704618[197] = 0.0;
   out_1355818779185704618[198] = 0.0;
   out_1355818779185704618[199] = 0.0;
   out_1355818779185704618[200] = 0.0;
   out_1355818779185704618[201] = 0.0;
   out_1355818779185704618[202] = 0.0;
   out_1355818779185704618[203] = 0.0;
   out_1355818779185704618[204] = 0.0;
   out_1355818779185704618[205] = 0.0;
   out_1355818779185704618[206] = 0.0;
   out_1355818779185704618[207] = 0.0;
   out_1355818779185704618[208] = 0.0;
   out_1355818779185704618[209] = 1.0;
   out_1355818779185704618[210] = 0.0;
   out_1355818779185704618[211] = 0.0;
   out_1355818779185704618[212] = 0.0;
   out_1355818779185704618[213] = 0.0;
   out_1355818779185704618[214] = 0.0;
   out_1355818779185704618[215] = 0.0;
   out_1355818779185704618[216] = 0.0;
   out_1355818779185704618[217] = 0.0;
   out_1355818779185704618[218] = 0.0;
   out_1355818779185704618[219] = 0.0;
   out_1355818779185704618[220] = 0.0;
   out_1355818779185704618[221] = 0.0;
   out_1355818779185704618[222] = 0.0;
   out_1355818779185704618[223] = 0.0;
   out_1355818779185704618[224] = 0.0;
   out_1355818779185704618[225] = 0.0;
   out_1355818779185704618[226] = 0.0;
   out_1355818779185704618[227] = 0.0;
   out_1355818779185704618[228] = 1.0;
   out_1355818779185704618[229] = 0.0;
   out_1355818779185704618[230] = 0.0;
   out_1355818779185704618[231] = 0.0;
   out_1355818779185704618[232] = 0.0;
   out_1355818779185704618[233] = 0.0;
   out_1355818779185704618[234] = 0.0;
   out_1355818779185704618[235] = 0.0;
   out_1355818779185704618[236] = 0.0;
   out_1355818779185704618[237] = 0.0;
   out_1355818779185704618[238] = 0.0;
   out_1355818779185704618[239] = 0.0;
   out_1355818779185704618[240] = 0.0;
   out_1355818779185704618[241] = 0.0;
   out_1355818779185704618[242] = 0.0;
   out_1355818779185704618[243] = 0.0;
   out_1355818779185704618[244] = 0.0;
   out_1355818779185704618[245] = 0.0;
   out_1355818779185704618[246] = 0.0;
   out_1355818779185704618[247] = 1.0;
   out_1355818779185704618[248] = 0.0;
   out_1355818779185704618[249] = 0.0;
   out_1355818779185704618[250] = 0.0;
   out_1355818779185704618[251] = 0.0;
   out_1355818779185704618[252] = 0.0;
   out_1355818779185704618[253] = 0.0;
   out_1355818779185704618[254] = 0.0;
   out_1355818779185704618[255] = 0.0;
   out_1355818779185704618[256] = 0.0;
   out_1355818779185704618[257] = 0.0;
   out_1355818779185704618[258] = 0.0;
   out_1355818779185704618[259] = 0.0;
   out_1355818779185704618[260] = 0.0;
   out_1355818779185704618[261] = 0.0;
   out_1355818779185704618[262] = 0.0;
   out_1355818779185704618[263] = 0.0;
   out_1355818779185704618[264] = 0.0;
   out_1355818779185704618[265] = 0.0;
   out_1355818779185704618[266] = 1.0;
   out_1355818779185704618[267] = 0.0;
   out_1355818779185704618[268] = 0.0;
   out_1355818779185704618[269] = 0.0;
   out_1355818779185704618[270] = 0.0;
   out_1355818779185704618[271] = 0.0;
   out_1355818779185704618[272] = 0.0;
   out_1355818779185704618[273] = 0.0;
   out_1355818779185704618[274] = 0.0;
   out_1355818779185704618[275] = 0.0;
   out_1355818779185704618[276] = 0.0;
   out_1355818779185704618[277] = 0.0;
   out_1355818779185704618[278] = 0.0;
   out_1355818779185704618[279] = 0.0;
   out_1355818779185704618[280] = 0.0;
   out_1355818779185704618[281] = 0.0;
   out_1355818779185704618[282] = 0.0;
   out_1355818779185704618[283] = 0.0;
   out_1355818779185704618[284] = 0.0;
   out_1355818779185704618[285] = 1.0;
   out_1355818779185704618[286] = 0.0;
   out_1355818779185704618[287] = 0.0;
   out_1355818779185704618[288] = 0.0;
   out_1355818779185704618[289] = 0.0;
   out_1355818779185704618[290] = 0.0;
   out_1355818779185704618[291] = 0.0;
   out_1355818779185704618[292] = 0.0;
   out_1355818779185704618[293] = 0.0;
   out_1355818779185704618[294] = 0.0;
   out_1355818779185704618[295] = 0.0;
   out_1355818779185704618[296] = 0.0;
   out_1355818779185704618[297] = 0.0;
   out_1355818779185704618[298] = 0.0;
   out_1355818779185704618[299] = 0.0;
   out_1355818779185704618[300] = 0.0;
   out_1355818779185704618[301] = 0.0;
   out_1355818779185704618[302] = 0.0;
   out_1355818779185704618[303] = 0.0;
   out_1355818779185704618[304] = 1.0;
   out_1355818779185704618[305] = 0.0;
   out_1355818779185704618[306] = 0.0;
   out_1355818779185704618[307] = 0.0;
   out_1355818779185704618[308] = 0.0;
   out_1355818779185704618[309] = 0.0;
   out_1355818779185704618[310] = 0.0;
   out_1355818779185704618[311] = 0.0;
   out_1355818779185704618[312] = 0.0;
   out_1355818779185704618[313] = 0.0;
   out_1355818779185704618[314] = 0.0;
   out_1355818779185704618[315] = 0.0;
   out_1355818779185704618[316] = 0.0;
   out_1355818779185704618[317] = 0.0;
   out_1355818779185704618[318] = 0.0;
   out_1355818779185704618[319] = 0.0;
   out_1355818779185704618[320] = 0.0;
   out_1355818779185704618[321] = 0.0;
   out_1355818779185704618[322] = 0.0;
   out_1355818779185704618[323] = 1.0;
}
void f_fun(double *state, double dt, double *out_1849996851319893504) {
   out_1849996851319893504[0] = atan2((sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) + cos(dt*state[6])*cos(dt*state[8]))*sin(state[0])*cos(state[1]) - (sin(dt*state[6])*sin(dt*state[7])*cos(dt*state[8]) - sin(dt*state[8])*cos(dt*state[6]))*sin(state[1]) + sin(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), -(sin(dt*state[6])*sin(dt*state[8]) + sin(dt*state[7])*cos(dt*state[6])*cos(dt*state[8]))*sin(state[1]) + (-sin(dt*state[6])*cos(dt*state[8]) + sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*sin(state[0])*cos(state[1]) + cos(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]));
   out_1849996851319893504[1] = asin(sin(dt*state[7])*cos(state[0])*cos(state[1]) - sin(dt*state[8])*sin(state[0])*cos(dt*state[7])*cos(state[1]) + sin(state[1])*cos(dt*state[7])*cos(dt*state[8]));
   out_1849996851319893504[2] = atan2(-(-sin(state[0])*cos(state[2]) + sin(state[1])*sin(state[2])*cos(state[0]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*sin(state[2]) + cos(state[0])*cos(state[2]))*sin(dt*state[8])*cos(dt*state[7]) + sin(state[2])*cos(dt*state[7])*cos(dt*state[8])*cos(state[1]), -(sin(state[0])*sin(state[2]) + sin(state[1])*cos(state[0])*cos(state[2]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*sin(dt*state[8])*cos(dt*state[7]) + cos(dt*state[7])*cos(dt*state[8])*cos(state[1])*cos(state[2]));
   out_1849996851319893504[3] = dt*state[12] + state[3];
   out_1849996851319893504[4] = dt*state[13] + state[4];
   out_1849996851319893504[5] = dt*state[14] + state[5];
   out_1849996851319893504[6] = state[6];
   out_1849996851319893504[7] = state[7];
   out_1849996851319893504[8] = state[8];
   out_1849996851319893504[9] = state[9];
   out_1849996851319893504[10] = state[10];
   out_1849996851319893504[11] = state[11];
   out_1849996851319893504[12] = state[12];
   out_1849996851319893504[13] = state[13];
   out_1849996851319893504[14] = state[14];
   out_1849996851319893504[15] = state[15];
   out_1849996851319893504[16] = state[16];
   out_1849996851319893504[17] = state[17];
}
void F_fun(double *state, double dt, double *out_8175841084230795547) {
   out_8175841084230795547[0] = ((-sin(dt*state[6])*cos(dt*state[8]) + sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*cos(state[0])*cos(state[1]) - sin(state[0])*cos(dt*state[6])*cos(dt*state[7])*cos(state[1]))*(-(sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) + cos(dt*state[6])*cos(dt*state[8]))*sin(state[0])*cos(state[1]) + (sin(dt*state[6])*sin(dt*state[7])*cos(dt*state[8]) - sin(dt*state[8])*cos(dt*state[6]))*sin(state[1]) - sin(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]))/(pow(-(sin(dt*state[6])*sin(dt*state[8]) + sin(dt*state[7])*cos(dt*state[6])*cos(dt*state[8]))*sin(state[1]) + (-sin(dt*state[6])*cos(dt*state[8]) + sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*sin(state[0])*cos(state[1]) + cos(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2) + pow((sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) + cos(dt*state[6])*cos(dt*state[8]))*sin(state[0])*cos(state[1]) - (sin(dt*state[6])*sin(dt*state[7])*cos(dt*state[8]) - sin(dt*state[8])*cos(dt*state[6]))*sin(state[1]) + sin(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2)) + ((sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) + cos(dt*state[6])*cos(dt*state[8]))*cos(state[0])*cos(state[1]) - sin(dt*state[6])*sin(state[0])*cos(dt*state[7])*cos(state[1]))*(-(sin(dt*state[6])*sin(dt*state[8]) + sin(dt*state[7])*cos(dt*state[6])*cos(dt*state[8]))*sin(state[1]) + (-sin(dt*state[6])*cos(dt*state[8]) + sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*sin(state[0])*cos(state[1]) + cos(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]))/(pow(-(sin(dt*state[6])*sin(dt*state[8]) + sin(dt*state[7])*cos(dt*state[6])*cos(dt*state[8]))*sin(state[1]) + (-sin(dt*state[6])*cos(dt*state[8]) + sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*sin(state[0])*cos(state[1]) + cos(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2) + pow((sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) + cos(dt*state[6])*cos(dt*state[8]))*sin(state[0])*cos(state[1]) - (sin(dt*state[6])*sin(dt*state[7])*cos(dt*state[8]) - sin(dt*state[8])*cos(dt*state[6]))*sin(state[1]) + sin(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2));
   out_8175841084230795547[1] = ((-sin(dt*state[6])*sin(dt*state[8]) - sin(dt*state[7])*cos(dt*state[6])*cos(dt*state[8]))*cos(state[1]) - (-sin(dt*state[6])*cos(dt*state[8]) + sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*sin(state[0])*sin(state[1]) - sin(state[1])*cos(dt*state[6])*cos(dt*state[7])*cos(state[0]))*(-(sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) + cos(dt*state[6])*cos(dt*state[8]))*sin(state[0])*cos(state[1]) + (sin(dt*state[6])*sin(dt*state[7])*cos(dt*state[8]) - sin(dt*state[8])*cos(dt*state[6]))*sin(state[1]) - sin(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]))/(pow(-(sin(dt*state[6])*sin(dt*state[8]) + sin(dt*state[7])*cos(dt*state[6])*cos(dt*state[8]))*sin(state[1]) + (-sin(dt*state[6])*cos(dt*state[8]) + sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*sin(state[0])*cos(state[1]) + cos(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2) + pow((sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) + cos(dt*state[6])*cos(dt*state[8]))*sin(state[0])*cos(state[1]) - (sin(dt*state[6])*sin(dt*state[7])*cos(dt*state[8]) - sin(dt*state[8])*cos(dt*state[6]))*sin(state[1]) + sin(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2)) + (-(sin(dt*state[6])*sin(dt*state[8]) + sin(dt*state[7])*cos(dt*state[6])*cos(dt*state[8]))*sin(state[1]) + (-sin(dt*state[6])*cos(dt*state[8]) + sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*sin(state[0])*cos(state[1]) + cos(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]))*(-(sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) + cos(dt*state[6])*cos(dt*state[8]))*sin(state[0])*sin(state[1]) + (-sin(dt*state[6])*sin(dt*state[7])*cos(dt*state[8]) + sin(dt*state[8])*cos(dt*state[6]))*cos(state[1]) - sin(dt*state[6])*sin(state[1])*cos(dt*state[7])*cos(state[0]))/(pow(-(sin(dt*state[6])*sin(dt*state[8]) + sin(dt*state[7])*cos(dt*state[6])*cos(dt*state[8]))*sin(state[1]) + (-sin(dt*state[6])*cos(dt*state[8]) + sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*sin(state[0])*cos(state[1]) + cos(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2) + pow((sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) + cos(dt*state[6])*cos(dt*state[8]))*sin(state[0])*cos(state[1]) - (sin(dt*state[6])*sin(dt*state[7])*cos(dt*state[8]) - sin(dt*state[8])*cos(dt*state[6]))*sin(state[1]) + sin(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2));
   out_8175841084230795547[2] = 0;
   out_8175841084230795547[3] = 0;
   out_8175841084230795547[4] = 0;
   out_8175841084230795547[5] = 0;
   out_8175841084230795547[6] = (-(sin(dt*state[6])*sin(dt*state[8]) + sin(dt*state[7])*cos(dt*state[6])*cos(dt*state[8]))*sin(state[1]) + (-sin(dt*state[6])*cos(dt*state[8]) + sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*sin(state[0])*cos(state[1]) + cos(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]))*(dt*cos(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]) + (-dt*sin(dt*state[6])*sin(dt*state[8]) - dt*sin(dt*state[7])*cos(dt*state[6])*cos(dt*state[8]))*sin(state[1]) + (-dt*sin(dt*state[6])*cos(dt*state[8]) + dt*sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*sin(state[0])*cos(state[1]))/(pow(-(sin(dt*state[6])*sin(dt*state[8]) + sin(dt*state[7])*cos(dt*state[6])*cos(dt*state[8]))*sin(state[1]) + (-sin(dt*state[6])*cos(dt*state[8]) + sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*sin(state[0])*cos(state[1]) + cos(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2) + pow((sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) + cos(dt*state[6])*cos(dt*state[8]))*sin(state[0])*cos(state[1]) - (sin(dt*state[6])*sin(dt*state[7])*cos(dt*state[8]) - sin(dt*state[8])*cos(dt*state[6]))*sin(state[1]) + sin(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2)) + (-(sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) + cos(dt*state[6])*cos(dt*state[8]))*sin(state[0])*cos(state[1]) + (sin(dt*state[6])*sin(dt*state[7])*cos(dt*state[8]) - sin(dt*state[8])*cos(dt*state[6]))*sin(state[1]) - sin(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]))*(-dt*sin(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]) + (-dt*sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) - dt*cos(dt*state[6])*cos(dt*state[8]))*sin(state[0])*cos(state[1]) + (dt*sin(dt*state[6])*sin(dt*state[7])*cos(dt*state[8]) - dt*sin(dt*state[8])*cos(dt*state[6]))*sin(state[1]))/(pow(-(sin(dt*state[6])*sin(dt*state[8]) + sin(dt*state[7])*cos(dt*state[6])*cos(dt*state[8]))*sin(state[1]) + (-sin(dt*state[6])*cos(dt*state[8]) + sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*sin(state[0])*cos(state[1]) + cos(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2) + pow((sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) + cos(dt*state[6])*cos(dt*state[8]))*sin(state[0])*cos(state[1]) - (sin(dt*state[6])*sin(dt*state[7])*cos(dt*state[8]) - sin(dt*state[8])*cos(dt*state[6]))*sin(state[1]) + sin(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2));
   out_8175841084230795547[7] = (-(sin(dt*state[6])*sin(dt*state[8]) + sin(dt*state[7])*cos(dt*state[6])*cos(dt*state[8]))*sin(state[1]) + (-sin(dt*state[6])*cos(dt*state[8]) + sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*sin(state[0])*cos(state[1]) + cos(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]))*(-dt*sin(dt*state[6])*sin(dt*state[7])*cos(state[0])*cos(state[1]) + dt*sin(dt*state[6])*sin(dt*state[8])*sin(state[0])*cos(dt*state[7])*cos(state[1]) - dt*sin(dt*state[6])*sin(state[1])*cos(dt*state[7])*cos(dt*state[8]))/(pow(-(sin(dt*state[6])*sin(dt*state[8]) + sin(dt*state[7])*cos(dt*state[6])*cos(dt*state[8]))*sin(state[1]) + (-sin(dt*state[6])*cos(dt*state[8]) + sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*sin(state[0])*cos(state[1]) + cos(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2) + pow((sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) + cos(dt*state[6])*cos(dt*state[8]))*sin(state[0])*cos(state[1]) - (sin(dt*state[6])*sin(dt*state[7])*cos(dt*state[8]) - sin(dt*state[8])*cos(dt*state[6]))*sin(state[1]) + sin(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2)) + (-(sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) + cos(dt*state[6])*cos(dt*state[8]))*sin(state[0])*cos(state[1]) + (sin(dt*state[6])*sin(dt*state[7])*cos(dt*state[8]) - sin(dt*state[8])*cos(dt*state[6]))*sin(state[1]) - sin(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]))*(-dt*sin(dt*state[7])*cos(dt*state[6])*cos(state[0])*cos(state[1]) + dt*sin(dt*state[8])*sin(state[0])*cos(dt*state[6])*cos(dt*state[7])*cos(state[1]) - dt*sin(state[1])*cos(dt*state[6])*cos(dt*state[7])*cos(dt*state[8]))/(pow(-(sin(dt*state[6])*sin(dt*state[8]) + sin(dt*state[7])*cos(dt*state[6])*cos(dt*state[8]))*sin(state[1]) + (-sin(dt*state[6])*cos(dt*state[8]) + sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*sin(state[0])*cos(state[1]) + cos(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2) + pow((sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) + cos(dt*state[6])*cos(dt*state[8]))*sin(state[0])*cos(state[1]) - (sin(dt*state[6])*sin(dt*state[7])*cos(dt*state[8]) - sin(dt*state[8])*cos(dt*state[6]))*sin(state[1]) + sin(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2));
   out_8175841084230795547[8] = ((dt*sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) + dt*cos(dt*state[6])*cos(dt*state[8]))*sin(state[1]) + (dt*sin(dt*state[6])*sin(dt*state[7])*cos(dt*state[8]) - dt*sin(dt*state[8])*cos(dt*state[6]))*sin(state[0])*cos(state[1]))*(-(sin(dt*state[6])*sin(dt*state[8]) + sin(dt*state[7])*cos(dt*state[6])*cos(dt*state[8]))*sin(state[1]) + (-sin(dt*state[6])*cos(dt*state[8]) + sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*sin(state[0])*cos(state[1]) + cos(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]))/(pow(-(sin(dt*state[6])*sin(dt*state[8]) + sin(dt*state[7])*cos(dt*state[6])*cos(dt*state[8]))*sin(state[1]) + (-sin(dt*state[6])*cos(dt*state[8]) + sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*sin(state[0])*cos(state[1]) + cos(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2) + pow((sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) + cos(dt*state[6])*cos(dt*state[8]))*sin(state[0])*cos(state[1]) - (sin(dt*state[6])*sin(dt*state[7])*cos(dt*state[8]) - sin(dt*state[8])*cos(dt*state[6]))*sin(state[1]) + sin(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2)) + ((dt*sin(dt*state[6])*sin(dt*state[8]) + dt*sin(dt*state[7])*cos(dt*state[6])*cos(dt*state[8]))*sin(state[0])*cos(state[1]) + (-dt*sin(dt*state[6])*cos(dt*state[8]) + dt*sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*sin(state[1]))*(-(sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) + cos(dt*state[6])*cos(dt*state[8]))*sin(state[0])*cos(state[1]) + (sin(dt*state[6])*sin(dt*state[7])*cos(dt*state[8]) - sin(dt*state[8])*cos(dt*state[6]))*sin(state[1]) - sin(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]))/(pow(-(sin(dt*state[6])*sin(dt*state[8]) + sin(dt*state[7])*cos(dt*state[6])*cos(dt*state[8]))*sin(state[1]) + (-sin(dt*state[6])*cos(dt*state[8]) + sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*sin(state[0])*cos(state[1]) + cos(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2) + pow((sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) + cos(dt*state[6])*cos(dt*state[8]))*sin(state[0])*cos(state[1]) - (sin(dt*state[6])*sin(dt*state[7])*cos(dt*state[8]) - sin(dt*state[8])*cos(dt*state[6]))*sin(state[1]) + sin(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2));
   out_8175841084230795547[9] = 0;
   out_8175841084230795547[10] = 0;
   out_8175841084230795547[11] = 0;
   out_8175841084230795547[12] = 0;
   out_8175841084230795547[13] = 0;
   out_8175841084230795547[14] = 0;
   out_8175841084230795547[15] = 0;
   out_8175841084230795547[16] = 0;
   out_8175841084230795547[17] = 0;
   out_8175841084230795547[18] = (-sin(dt*state[7])*sin(state[0])*cos(state[1]) - sin(dt*state[8])*cos(dt*state[7])*cos(state[0])*cos(state[1]))/sqrt(1 - pow(sin(dt*state[7])*cos(state[0])*cos(state[1]) - sin(dt*state[8])*sin(state[0])*cos(dt*state[7])*cos(state[1]) + sin(state[1])*cos(dt*state[7])*cos(dt*state[8]), 2));
   out_8175841084230795547[19] = (-sin(dt*state[7])*sin(state[1])*cos(state[0]) + sin(dt*state[8])*sin(state[0])*sin(state[1])*cos(dt*state[7]) + cos(dt*state[7])*cos(dt*state[8])*cos(state[1]))/sqrt(1 - pow(sin(dt*state[7])*cos(state[0])*cos(state[1]) - sin(dt*state[8])*sin(state[0])*cos(dt*state[7])*cos(state[1]) + sin(state[1])*cos(dt*state[7])*cos(dt*state[8]), 2));
   out_8175841084230795547[20] = 0;
   out_8175841084230795547[21] = 0;
   out_8175841084230795547[22] = 0;
   out_8175841084230795547[23] = 0;
   out_8175841084230795547[24] = 0;
   out_8175841084230795547[25] = (dt*sin(dt*state[7])*sin(dt*state[8])*sin(state[0])*cos(state[1]) - dt*sin(dt*state[7])*sin(state[1])*cos(dt*state[8]) + dt*cos(dt*state[7])*cos(state[0])*cos(state[1]))/sqrt(1 - pow(sin(dt*state[7])*cos(state[0])*cos(state[1]) - sin(dt*state[8])*sin(state[0])*cos(dt*state[7])*cos(state[1]) + sin(state[1])*cos(dt*state[7])*cos(dt*state[8]), 2));
   out_8175841084230795547[26] = (-dt*sin(dt*state[8])*sin(state[1])*cos(dt*state[7]) - dt*sin(state[0])*cos(dt*state[7])*cos(dt*state[8])*cos(state[1]))/sqrt(1 - pow(sin(dt*state[7])*cos(state[0])*cos(state[1]) - sin(dt*state[8])*sin(state[0])*cos(dt*state[7])*cos(state[1]) + sin(state[1])*cos(dt*state[7])*cos(dt*state[8]), 2));
   out_8175841084230795547[27] = 0;
   out_8175841084230795547[28] = 0;
   out_8175841084230795547[29] = 0;
   out_8175841084230795547[30] = 0;
   out_8175841084230795547[31] = 0;
   out_8175841084230795547[32] = 0;
   out_8175841084230795547[33] = 0;
   out_8175841084230795547[34] = 0;
   out_8175841084230795547[35] = 0;
   out_8175841084230795547[36] = ((sin(state[0])*sin(state[2]) + sin(state[1])*cos(state[0])*cos(state[2]))*sin(dt*state[8])*cos(dt*state[7]) + (sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*sin(dt*state[7]))*((-sin(state[0])*cos(state[2]) + sin(state[1])*sin(state[2])*cos(state[0]))*sin(dt*state[7]) - (sin(state[0])*sin(state[1])*sin(state[2]) + cos(state[0])*cos(state[2]))*sin(dt*state[8])*cos(dt*state[7]) - sin(state[2])*cos(dt*state[7])*cos(dt*state[8])*cos(state[1]))/(pow(-(sin(state[0])*sin(state[2]) + sin(state[1])*cos(state[0])*cos(state[2]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*sin(dt*state[8])*cos(dt*state[7]) + cos(dt*state[7])*cos(dt*state[8])*cos(state[1])*cos(state[2]), 2) + pow(-(-sin(state[0])*cos(state[2]) + sin(state[1])*sin(state[2])*cos(state[0]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*sin(state[2]) + cos(state[0])*cos(state[2]))*sin(dt*state[8])*cos(dt*state[7]) + sin(state[2])*cos(dt*state[7])*cos(dt*state[8])*cos(state[1]), 2)) + ((-sin(state[0])*cos(state[2]) + sin(state[1])*sin(state[2])*cos(state[0]))*sin(dt*state[8])*cos(dt*state[7]) + (sin(state[0])*sin(state[1])*sin(state[2]) + cos(state[0])*cos(state[2]))*sin(dt*state[7]))*(-(sin(state[0])*sin(state[2]) + sin(state[1])*cos(state[0])*cos(state[2]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*sin(dt*state[8])*cos(dt*state[7]) + cos(dt*state[7])*cos(dt*state[8])*cos(state[1])*cos(state[2]))/(pow(-(sin(state[0])*sin(state[2]) + sin(state[1])*cos(state[0])*cos(state[2]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*sin(dt*state[8])*cos(dt*state[7]) + cos(dt*state[7])*cos(dt*state[8])*cos(state[1])*cos(state[2]), 2) + pow(-(-sin(state[0])*cos(state[2]) + sin(state[1])*sin(state[2])*cos(state[0]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*sin(state[2]) + cos(state[0])*cos(state[2]))*sin(dt*state[8])*cos(dt*state[7]) + sin(state[2])*cos(dt*state[7])*cos(dt*state[8])*cos(state[1]), 2));
   out_8175841084230795547[37] = (-(sin(state[0])*sin(state[2]) + sin(state[1])*cos(state[0])*cos(state[2]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*sin(dt*state[8])*cos(dt*state[7]) + cos(dt*state[7])*cos(dt*state[8])*cos(state[1])*cos(state[2]))*(-sin(dt*state[7])*sin(state[2])*cos(state[0])*cos(state[1]) + sin(dt*state[8])*sin(state[0])*sin(state[2])*cos(dt*state[7])*cos(state[1]) - sin(state[1])*sin(state[2])*cos(dt*state[7])*cos(dt*state[8]))/(pow(-(sin(state[0])*sin(state[2]) + sin(state[1])*cos(state[0])*cos(state[2]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*sin(dt*state[8])*cos(dt*state[7]) + cos(dt*state[7])*cos(dt*state[8])*cos(state[1])*cos(state[2]), 2) + pow(-(-sin(state[0])*cos(state[2]) + sin(state[1])*sin(state[2])*cos(state[0]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*sin(state[2]) + cos(state[0])*cos(state[2]))*sin(dt*state[8])*cos(dt*state[7]) + sin(state[2])*cos(dt*state[7])*cos(dt*state[8])*cos(state[1]), 2)) + ((-sin(state[0])*cos(state[2]) + sin(state[1])*sin(state[2])*cos(state[0]))*sin(dt*state[7]) - (sin(state[0])*sin(state[1])*sin(state[2]) + cos(state[0])*cos(state[2]))*sin(dt*state[8])*cos(dt*state[7]) - sin(state[2])*cos(dt*state[7])*cos(dt*state[8])*cos(state[1]))*(-sin(dt*state[7])*cos(state[0])*cos(state[1])*cos(state[2]) + sin(dt*state[8])*sin(state[0])*cos(dt*state[7])*cos(state[1])*cos(state[2]) - sin(state[1])*cos(dt*state[7])*cos(dt*state[8])*cos(state[2]))/(pow(-(sin(state[0])*sin(state[2]) + sin(state[1])*cos(state[0])*cos(state[2]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*sin(dt*state[8])*cos(dt*state[7]) + cos(dt*state[7])*cos(dt*state[8])*cos(state[1])*cos(state[2]), 2) + pow(-(-sin(state[0])*cos(state[2]) + sin(state[1])*sin(state[2])*cos(state[0]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*sin(state[2]) + cos(state[0])*cos(state[2]))*sin(dt*state[8])*cos(dt*state[7]) + sin(state[2])*cos(dt*state[7])*cos(dt*state[8])*cos(state[1]), 2));
   out_8175841084230795547[38] = ((-sin(state[0])*sin(state[2]) - sin(state[1])*cos(state[0])*cos(state[2]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*sin(dt*state[8])*cos(dt*state[7]) + cos(dt*state[7])*cos(dt*state[8])*cos(state[1])*cos(state[2]))*(-(sin(state[0])*sin(state[2]) + sin(state[1])*cos(state[0])*cos(state[2]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*sin(dt*state[8])*cos(dt*state[7]) + cos(dt*state[7])*cos(dt*state[8])*cos(state[1])*cos(state[2]))/(pow(-(sin(state[0])*sin(state[2]) + sin(state[1])*cos(state[0])*cos(state[2]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*sin(dt*state[8])*cos(dt*state[7]) + cos(dt*state[7])*cos(dt*state[8])*cos(state[1])*cos(state[2]), 2) + pow(-(-sin(state[0])*cos(state[2]) + sin(state[1])*sin(state[2])*cos(state[0]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*sin(state[2]) + cos(state[0])*cos(state[2]))*sin(dt*state[8])*cos(dt*state[7]) + sin(state[2])*cos(dt*state[7])*cos(dt*state[8])*cos(state[1]), 2)) + ((-sin(state[0])*cos(state[2]) + sin(state[1])*sin(state[2])*cos(state[0]))*sin(dt*state[7]) + (-sin(state[0])*sin(state[1])*sin(state[2]) - cos(state[0])*cos(state[2]))*sin(dt*state[8])*cos(dt*state[7]) - sin(state[2])*cos(dt*state[7])*cos(dt*state[8])*cos(state[1]))*((-sin(state[0])*cos(state[2]) + sin(state[1])*sin(state[2])*cos(state[0]))*sin(dt*state[7]) - (sin(state[0])*sin(state[1])*sin(state[2]) + cos(state[0])*cos(state[2]))*sin(dt*state[8])*cos(dt*state[7]) - sin(state[2])*cos(dt*state[7])*cos(dt*state[8])*cos(state[1]))/(pow(-(sin(state[0])*sin(state[2]) + sin(state[1])*cos(state[0])*cos(state[2]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*sin(dt*state[8])*cos(dt*state[7]) + cos(dt*state[7])*cos(dt*state[8])*cos(state[1])*cos(state[2]), 2) + pow(-(-sin(state[0])*cos(state[2]) + sin(state[1])*sin(state[2])*cos(state[0]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*sin(state[2]) + cos(state[0])*cos(state[2]))*sin(dt*state[8])*cos(dt*state[7]) + sin(state[2])*cos(dt*state[7])*cos(dt*state[8])*cos(state[1]), 2));
   out_8175841084230795547[39] = 0;
   out_8175841084230795547[40] = 0;
   out_8175841084230795547[41] = 0;
   out_8175841084230795547[42] = 0;
   out_8175841084230795547[43] = (-(sin(state[0])*sin(state[2]) + sin(state[1])*cos(state[0])*cos(state[2]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*sin(dt*state[8])*cos(dt*state[7]) + cos(dt*state[7])*cos(dt*state[8])*cos(state[1])*cos(state[2]))*(dt*(sin(state[0])*cos(state[2]) - sin(state[1])*sin(state[2])*cos(state[0]))*cos(dt*state[7]) - dt*(sin(state[0])*sin(state[1])*sin(state[2]) + cos(state[0])*cos(state[2]))*sin(dt*state[7])*sin(dt*state[8]) - dt*sin(dt*state[7])*sin(state[2])*cos(dt*state[8])*cos(state[1]))/(pow(-(sin(state[0])*sin(state[2]) + sin(state[1])*cos(state[0])*cos(state[2]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*sin(dt*state[8])*cos(dt*state[7]) + cos(dt*state[7])*cos(dt*state[8])*cos(state[1])*cos(state[2]), 2) + pow(-(-sin(state[0])*cos(state[2]) + sin(state[1])*sin(state[2])*cos(state[0]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*sin(state[2]) + cos(state[0])*cos(state[2]))*sin(dt*state[8])*cos(dt*state[7]) + sin(state[2])*cos(dt*state[7])*cos(dt*state[8])*cos(state[1]), 2)) + ((-sin(state[0])*cos(state[2]) + sin(state[1])*sin(state[2])*cos(state[0]))*sin(dt*state[7]) - (sin(state[0])*sin(state[1])*sin(state[2]) + cos(state[0])*cos(state[2]))*sin(dt*state[8])*cos(dt*state[7]) - sin(state[2])*cos(dt*state[7])*cos(dt*state[8])*cos(state[1]))*(dt*(-sin(state[0])*sin(state[2]) - sin(state[1])*cos(state[0])*cos(state[2]))*cos(dt*state[7]) - dt*(sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*sin(dt*state[7])*sin(dt*state[8]) - dt*sin(dt*state[7])*cos(dt*state[8])*cos(state[1])*cos(state[2]))/(pow(-(sin(state[0])*sin(state[2]) + sin(state[1])*cos(state[0])*cos(state[2]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*sin(dt*state[8])*cos(dt*state[7]) + cos(dt*state[7])*cos(dt*state[8])*cos(state[1])*cos(state[2]), 2) + pow(-(-sin(state[0])*cos(state[2]) + sin(state[1])*sin(state[2])*cos(state[0]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*sin(state[2]) + cos(state[0])*cos(state[2]))*sin(dt*state[8])*cos(dt*state[7]) + sin(state[2])*cos(dt*state[7])*cos(dt*state[8])*cos(state[1]), 2));
   out_8175841084230795547[44] = (dt*(sin(state[0])*sin(state[1])*sin(state[2]) + cos(state[0])*cos(state[2]))*cos(dt*state[7])*cos(dt*state[8]) - dt*sin(dt*state[8])*sin(state[2])*cos(dt*state[7])*cos(state[1]))*(-(sin(state[0])*sin(state[2]) + sin(state[1])*cos(state[0])*cos(state[2]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*sin(dt*state[8])*cos(dt*state[7]) + cos(dt*state[7])*cos(dt*state[8])*cos(state[1])*cos(state[2]))/(pow(-(sin(state[0])*sin(state[2]) + sin(state[1])*cos(state[0])*cos(state[2]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*sin(dt*state[8])*cos(dt*state[7]) + cos(dt*state[7])*cos(dt*state[8])*cos(state[1])*cos(state[2]), 2) + pow(-(-sin(state[0])*cos(state[2]) + sin(state[1])*sin(state[2])*cos(state[0]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*sin(state[2]) + cos(state[0])*cos(state[2]))*sin(dt*state[8])*cos(dt*state[7]) + sin(state[2])*cos(dt*state[7])*cos(dt*state[8])*cos(state[1]), 2)) + (dt*(sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*cos(dt*state[7])*cos(dt*state[8]) - dt*sin(dt*state[8])*cos(dt*state[7])*cos(state[1])*cos(state[2]))*((-sin(state[0])*cos(state[2]) + sin(state[1])*sin(state[2])*cos(state[0]))*sin(dt*state[7]) - (sin(state[0])*sin(state[1])*sin(state[2]) + cos(state[0])*cos(state[2]))*sin(dt*state[8])*cos(dt*state[7]) - sin(state[2])*cos(dt*state[7])*cos(dt*state[8])*cos(state[1]))/(pow(-(sin(state[0])*sin(state[2]) + sin(state[1])*cos(state[0])*cos(state[2]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*sin(dt*state[8])*cos(dt*state[7]) + cos(dt*state[7])*cos(dt*state[8])*cos(state[1])*cos(state[2]), 2) + pow(-(-sin(state[0])*cos(state[2]) + sin(state[1])*sin(state[2])*cos(state[0]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*sin(state[2]) + cos(state[0])*cos(state[2]))*sin(dt*state[8])*cos(dt*state[7]) + sin(state[2])*cos(dt*state[7])*cos(dt*state[8])*cos(state[1]), 2));
   out_8175841084230795547[45] = 0;
   out_8175841084230795547[46] = 0;
   out_8175841084230795547[47] = 0;
   out_8175841084230795547[48] = 0;
   out_8175841084230795547[49] = 0;
   out_8175841084230795547[50] = 0;
   out_8175841084230795547[51] = 0;
   out_8175841084230795547[52] = 0;
   out_8175841084230795547[53] = 0;
   out_8175841084230795547[54] = 0;
   out_8175841084230795547[55] = 0;
   out_8175841084230795547[56] = 0;
   out_8175841084230795547[57] = 1;
   out_8175841084230795547[58] = 0;
   out_8175841084230795547[59] = 0;
   out_8175841084230795547[60] = 0;
   out_8175841084230795547[61] = 0;
   out_8175841084230795547[62] = 0;
   out_8175841084230795547[63] = 0;
   out_8175841084230795547[64] = 0;
   out_8175841084230795547[65] = 0;
   out_8175841084230795547[66] = dt;
   out_8175841084230795547[67] = 0;
   out_8175841084230795547[68] = 0;
   out_8175841084230795547[69] = 0;
   out_8175841084230795547[70] = 0;
   out_8175841084230795547[71] = 0;
   out_8175841084230795547[72] = 0;
   out_8175841084230795547[73] = 0;
   out_8175841084230795547[74] = 0;
   out_8175841084230795547[75] = 0;
   out_8175841084230795547[76] = 1;
   out_8175841084230795547[77] = 0;
   out_8175841084230795547[78] = 0;
   out_8175841084230795547[79] = 0;
   out_8175841084230795547[80] = 0;
   out_8175841084230795547[81] = 0;
   out_8175841084230795547[82] = 0;
   out_8175841084230795547[83] = 0;
   out_8175841084230795547[84] = 0;
   out_8175841084230795547[85] = dt;
   out_8175841084230795547[86] = 0;
   out_8175841084230795547[87] = 0;
   out_8175841084230795547[88] = 0;
   out_8175841084230795547[89] = 0;
   out_8175841084230795547[90] = 0;
   out_8175841084230795547[91] = 0;
   out_8175841084230795547[92] = 0;
   out_8175841084230795547[93] = 0;
   out_8175841084230795547[94] = 0;
   out_8175841084230795547[95] = 1;
   out_8175841084230795547[96] = 0;
   out_8175841084230795547[97] = 0;
   out_8175841084230795547[98] = 0;
   out_8175841084230795547[99] = 0;
   out_8175841084230795547[100] = 0;
   out_8175841084230795547[101] = 0;
   out_8175841084230795547[102] = 0;
   out_8175841084230795547[103] = 0;
   out_8175841084230795547[104] = dt;
   out_8175841084230795547[105] = 0;
   out_8175841084230795547[106] = 0;
   out_8175841084230795547[107] = 0;
   out_8175841084230795547[108] = 0;
   out_8175841084230795547[109] = 0;
   out_8175841084230795547[110] = 0;
   out_8175841084230795547[111] = 0;
   out_8175841084230795547[112] = 0;
   out_8175841084230795547[113] = 0;
   out_8175841084230795547[114] = 1;
   out_8175841084230795547[115] = 0;
   out_8175841084230795547[116] = 0;
   out_8175841084230795547[117] = 0;
   out_8175841084230795547[118] = 0;
   out_8175841084230795547[119] = 0;
   out_8175841084230795547[120] = 0;
   out_8175841084230795547[121] = 0;
   out_8175841084230795547[122] = 0;
   out_8175841084230795547[123] = 0;
   out_8175841084230795547[124] = 0;
   out_8175841084230795547[125] = 0;
   out_8175841084230795547[126] = 0;
   out_8175841084230795547[127] = 0;
   out_8175841084230795547[128] = 0;
   out_8175841084230795547[129] = 0;
   out_8175841084230795547[130] = 0;
   out_8175841084230795547[131] = 0;
   out_8175841084230795547[132] = 0;
   out_8175841084230795547[133] = 1;
   out_8175841084230795547[134] = 0;
   out_8175841084230795547[135] = 0;
   out_8175841084230795547[136] = 0;
   out_8175841084230795547[137] = 0;
   out_8175841084230795547[138] = 0;
   out_8175841084230795547[139] = 0;
   out_8175841084230795547[140] = 0;
   out_8175841084230795547[141] = 0;
   out_8175841084230795547[142] = 0;
   out_8175841084230795547[143] = 0;
   out_8175841084230795547[144] = 0;
   out_8175841084230795547[145] = 0;
   out_8175841084230795547[146] = 0;
   out_8175841084230795547[147] = 0;
   out_8175841084230795547[148] = 0;
   out_8175841084230795547[149] = 0;
   out_8175841084230795547[150] = 0;
   out_8175841084230795547[151] = 0;
   out_8175841084230795547[152] = 1;
   out_8175841084230795547[153] = 0;
   out_8175841084230795547[154] = 0;
   out_8175841084230795547[155] = 0;
   out_8175841084230795547[156] = 0;
   out_8175841084230795547[157] = 0;
   out_8175841084230795547[158] = 0;
   out_8175841084230795547[159] = 0;
   out_8175841084230795547[160] = 0;
   out_8175841084230795547[161] = 0;
   out_8175841084230795547[162] = 0;
   out_8175841084230795547[163] = 0;
   out_8175841084230795547[164] = 0;
   out_8175841084230795547[165] = 0;
   out_8175841084230795547[166] = 0;
   out_8175841084230795547[167] = 0;
   out_8175841084230795547[168] = 0;
   out_8175841084230795547[169] = 0;
   out_8175841084230795547[170] = 0;
   out_8175841084230795547[171] = 1;
   out_8175841084230795547[172] = 0;
   out_8175841084230795547[173] = 0;
   out_8175841084230795547[174] = 0;
   out_8175841084230795547[175] = 0;
   out_8175841084230795547[176] = 0;
   out_8175841084230795547[177] = 0;
   out_8175841084230795547[178] = 0;
   out_8175841084230795547[179] = 0;
   out_8175841084230795547[180] = 0;
   out_8175841084230795547[181] = 0;
   out_8175841084230795547[182] = 0;
   out_8175841084230795547[183] = 0;
   out_8175841084230795547[184] = 0;
   out_8175841084230795547[185] = 0;
   out_8175841084230795547[186] = 0;
   out_8175841084230795547[187] = 0;
   out_8175841084230795547[188] = 0;
   out_8175841084230795547[189] = 0;
   out_8175841084230795547[190] = 1;
   out_8175841084230795547[191] = 0;
   out_8175841084230795547[192] = 0;
   out_8175841084230795547[193] = 0;
   out_8175841084230795547[194] = 0;
   out_8175841084230795547[195] = 0;
   out_8175841084230795547[196] = 0;
   out_8175841084230795547[197] = 0;
   out_8175841084230795547[198] = 0;
   out_8175841084230795547[199] = 0;
   out_8175841084230795547[200] = 0;
   out_8175841084230795547[201] = 0;
   out_8175841084230795547[202] = 0;
   out_8175841084230795547[203] = 0;
   out_8175841084230795547[204] = 0;
   out_8175841084230795547[205] = 0;
   out_8175841084230795547[206] = 0;
   out_8175841084230795547[207] = 0;
   out_8175841084230795547[208] = 0;
   out_8175841084230795547[209] = 1;
   out_8175841084230795547[210] = 0;
   out_8175841084230795547[211] = 0;
   out_8175841084230795547[212] = 0;
   out_8175841084230795547[213] = 0;
   out_8175841084230795547[214] = 0;
   out_8175841084230795547[215] = 0;
   out_8175841084230795547[216] = 0;
   out_8175841084230795547[217] = 0;
   out_8175841084230795547[218] = 0;
   out_8175841084230795547[219] = 0;
   out_8175841084230795547[220] = 0;
   out_8175841084230795547[221] = 0;
   out_8175841084230795547[222] = 0;
   out_8175841084230795547[223] = 0;
   out_8175841084230795547[224] = 0;
   out_8175841084230795547[225] = 0;
   out_8175841084230795547[226] = 0;
   out_8175841084230795547[227] = 0;
   out_8175841084230795547[228] = 1;
   out_8175841084230795547[229] = 0;
   out_8175841084230795547[230] = 0;
   out_8175841084230795547[231] = 0;
   out_8175841084230795547[232] = 0;
   out_8175841084230795547[233] = 0;
   out_8175841084230795547[234] = 0;
   out_8175841084230795547[235] = 0;
   out_8175841084230795547[236] = 0;
   out_8175841084230795547[237] = 0;
   out_8175841084230795547[238] = 0;
   out_8175841084230795547[239] = 0;
   out_8175841084230795547[240] = 0;
   out_8175841084230795547[241] = 0;
   out_8175841084230795547[242] = 0;
   out_8175841084230795547[243] = 0;
   out_8175841084230795547[244] = 0;
   out_8175841084230795547[245] = 0;
   out_8175841084230795547[246] = 0;
   out_8175841084230795547[247] = 1;
   out_8175841084230795547[248] = 0;
   out_8175841084230795547[249] = 0;
   out_8175841084230795547[250] = 0;
   out_8175841084230795547[251] = 0;
   out_8175841084230795547[252] = 0;
   out_8175841084230795547[253] = 0;
   out_8175841084230795547[254] = 0;
   out_8175841084230795547[255] = 0;
   out_8175841084230795547[256] = 0;
   out_8175841084230795547[257] = 0;
   out_8175841084230795547[258] = 0;
   out_8175841084230795547[259] = 0;
   out_8175841084230795547[260] = 0;
   out_8175841084230795547[261] = 0;
   out_8175841084230795547[262] = 0;
   out_8175841084230795547[263] = 0;
   out_8175841084230795547[264] = 0;
   out_8175841084230795547[265] = 0;
   out_8175841084230795547[266] = 1;
   out_8175841084230795547[267] = 0;
   out_8175841084230795547[268] = 0;
   out_8175841084230795547[269] = 0;
   out_8175841084230795547[270] = 0;
   out_8175841084230795547[271] = 0;
   out_8175841084230795547[272] = 0;
   out_8175841084230795547[273] = 0;
   out_8175841084230795547[274] = 0;
   out_8175841084230795547[275] = 0;
   out_8175841084230795547[276] = 0;
   out_8175841084230795547[277] = 0;
   out_8175841084230795547[278] = 0;
   out_8175841084230795547[279] = 0;
   out_8175841084230795547[280] = 0;
   out_8175841084230795547[281] = 0;
   out_8175841084230795547[282] = 0;
   out_8175841084230795547[283] = 0;
   out_8175841084230795547[284] = 0;
   out_8175841084230795547[285] = 1;
   out_8175841084230795547[286] = 0;
   out_8175841084230795547[287] = 0;
   out_8175841084230795547[288] = 0;
   out_8175841084230795547[289] = 0;
   out_8175841084230795547[290] = 0;
   out_8175841084230795547[291] = 0;
   out_8175841084230795547[292] = 0;
   out_8175841084230795547[293] = 0;
   out_8175841084230795547[294] = 0;
   out_8175841084230795547[295] = 0;
   out_8175841084230795547[296] = 0;
   out_8175841084230795547[297] = 0;
   out_8175841084230795547[298] = 0;
   out_8175841084230795547[299] = 0;
   out_8175841084230795547[300] = 0;
   out_8175841084230795547[301] = 0;
   out_8175841084230795547[302] = 0;
   out_8175841084230795547[303] = 0;
   out_8175841084230795547[304] = 1;
   out_8175841084230795547[305] = 0;
   out_8175841084230795547[306] = 0;
   out_8175841084230795547[307] = 0;
   out_8175841084230795547[308] = 0;
   out_8175841084230795547[309] = 0;
   out_8175841084230795547[310] = 0;
   out_8175841084230795547[311] = 0;
   out_8175841084230795547[312] = 0;
   out_8175841084230795547[313] = 0;
   out_8175841084230795547[314] = 0;
   out_8175841084230795547[315] = 0;
   out_8175841084230795547[316] = 0;
   out_8175841084230795547[317] = 0;
   out_8175841084230795547[318] = 0;
   out_8175841084230795547[319] = 0;
   out_8175841084230795547[320] = 0;
   out_8175841084230795547[321] = 0;
   out_8175841084230795547[322] = 0;
   out_8175841084230795547[323] = 1;
}
void h_4(double *state, double *unused, double *out_7491716434739524676) {
   out_7491716434739524676[0] = state[6] + state[9];
   out_7491716434739524676[1] = state[7] + state[10];
   out_7491716434739524676[2] = state[8] + state[11];
}
void H_4(double *state, double *unused, double *out_4492263027566254103) {
   out_4492263027566254103[0] = 0;
   out_4492263027566254103[1] = 0;
   out_4492263027566254103[2] = 0;
   out_4492263027566254103[3] = 0;
   out_4492263027566254103[4] = 0;
   out_4492263027566254103[5] = 0;
   out_4492263027566254103[6] = 1;
   out_4492263027566254103[7] = 0;
   out_4492263027566254103[8] = 0;
   out_4492263027566254103[9] = 1;
   out_4492263027566254103[10] = 0;
   out_4492263027566254103[11] = 0;
   out_4492263027566254103[12] = 0;
   out_4492263027566254103[13] = 0;
   out_4492263027566254103[14] = 0;
   out_4492263027566254103[15] = 0;
   out_4492263027566254103[16] = 0;
   out_4492263027566254103[17] = 0;
   out_4492263027566254103[18] = 0;
   out_4492263027566254103[19] = 0;
   out_4492263027566254103[20] = 0;
   out_4492263027566254103[21] = 0;
   out_4492263027566254103[22] = 0;
   out_4492263027566254103[23] = 0;
   out_4492263027566254103[24] = 0;
   out_4492263027566254103[25] = 1;
   out_4492263027566254103[26] = 0;
   out_4492263027566254103[27] = 0;
   out_4492263027566254103[28] = 1;
   out_4492263027566254103[29] = 0;
   out_4492263027566254103[30] = 0;
   out_4492263027566254103[31] = 0;
   out_4492263027566254103[32] = 0;
   out_4492263027566254103[33] = 0;
   out_4492263027566254103[34] = 0;
   out_4492263027566254103[35] = 0;
   out_4492263027566254103[36] = 0;
   out_4492263027566254103[37] = 0;
   out_4492263027566254103[38] = 0;
   out_4492263027566254103[39] = 0;
   out_4492263027566254103[40] = 0;
   out_4492263027566254103[41] = 0;
   out_4492263027566254103[42] = 0;
   out_4492263027566254103[43] = 0;
   out_4492263027566254103[44] = 1;
   out_4492263027566254103[45] = 0;
   out_4492263027566254103[46] = 0;
   out_4492263027566254103[47] = 1;
   out_4492263027566254103[48] = 0;
   out_4492263027566254103[49] = 0;
   out_4492263027566254103[50] = 0;
   out_4492263027566254103[51] = 0;
   out_4492263027566254103[52] = 0;
   out_4492263027566254103[53] = 0;
}
void h_10(double *state, double *unused, double *out_1535707997210264753) {
   out_1535707997210264753[0] = 9.8100000000000005*sin(state[1]) - state[4]*state[8] + state[5]*state[7] + state[12] + state[15];
   out_1535707997210264753[1] = -9.8100000000000005*sin(state[0])*cos(state[1]) + state[3]*state[8] - state[5]*state[6] + state[13] + state[16];
   out_1535707997210264753[2] = -9.8100000000000005*cos(state[0])*cos(state[1]) - state[3]*state[7] + state[4]*state[6] + state[14] + state[17];
}
void H_10(double *state, double *unused, double *out_536407747524778735) {
   out_536407747524778735[0] = 0;
   out_536407747524778735[1] = 9.8100000000000005*cos(state[1]);
   out_536407747524778735[2] = 0;
   out_536407747524778735[3] = 0;
   out_536407747524778735[4] = -state[8];
   out_536407747524778735[5] = state[7];
   out_536407747524778735[6] = 0;
   out_536407747524778735[7] = state[5];
   out_536407747524778735[8] = -state[4];
   out_536407747524778735[9] = 0;
   out_536407747524778735[10] = 0;
   out_536407747524778735[11] = 0;
   out_536407747524778735[12] = 1;
   out_536407747524778735[13] = 0;
   out_536407747524778735[14] = 0;
   out_536407747524778735[15] = 1;
   out_536407747524778735[16] = 0;
   out_536407747524778735[17] = 0;
   out_536407747524778735[18] = -9.8100000000000005*cos(state[0])*cos(state[1]);
   out_536407747524778735[19] = 9.8100000000000005*sin(state[0])*sin(state[1]);
   out_536407747524778735[20] = 0;
   out_536407747524778735[21] = state[8];
   out_536407747524778735[22] = 0;
   out_536407747524778735[23] = -state[6];
   out_536407747524778735[24] = -state[5];
   out_536407747524778735[25] = 0;
   out_536407747524778735[26] = state[3];
   out_536407747524778735[27] = 0;
   out_536407747524778735[28] = 0;
   out_536407747524778735[29] = 0;
   out_536407747524778735[30] = 0;
   out_536407747524778735[31] = 1;
   out_536407747524778735[32] = 0;
   out_536407747524778735[33] = 0;
   out_536407747524778735[34] = 1;
   out_536407747524778735[35] = 0;
   out_536407747524778735[36] = 9.8100000000000005*sin(state[0])*cos(state[1]);
   out_536407747524778735[37] = 9.8100000000000005*sin(state[1])*cos(state[0]);
   out_536407747524778735[38] = 0;
   out_536407747524778735[39] = -state[7];
   out_536407747524778735[40] = state[6];
   out_536407747524778735[41] = 0;
   out_536407747524778735[42] = state[4];
   out_536407747524778735[43] = -state[3];
   out_536407747524778735[44] = 0;
   out_536407747524778735[45] = 0;
   out_536407747524778735[46] = 0;
   out_536407747524778735[47] = 0;
   out_536407747524778735[48] = 0;
   out_536407747524778735[49] = 0;
   out_536407747524778735[50] = 1;
   out_536407747524778735[51] = 0;
   out_536407747524778735[52] = 0;
   out_536407747524778735[53] = 1;
}
void h_13(double *state, double *unused, double *out_2689924310301084899) {
   out_2689924310301084899[0] = state[3];
   out_2689924310301084899[1] = state[4];
   out_2689924310301084899[2] = state[5];
}
void H_13(double *state, double *unused, double *out_1279989202233921302) {
   out_1279989202233921302[0] = 0;
   out_1279989202233921302[1] = 0;
   out_1279989202233921302[2] = 0;
   out_1279989202233921302[3] = 1;
   out_1279989202233921302[4] = 0;
   out_1279989202233921302[5] = 0;
   out_1279989202233921302[6] = 0;
   out_1279989202233921302[7] = 0;
   out_1279989202233921302[8] = 0;
   out_1279989202233921302[9] = 0;
   out_1279989202233921302[10] = 0;
   out_1279989202233921302[11] = 0;
   out_1279989202233921302[12] = 0;
   out_1279989202233921302[13] = 0;
   out_1279989202233921302[14] = 0;
   out_1279989202233921302[15] = 0;
   out_1279989202233921302[16] = 0;
   out_1279989202233921302[17] = 0;
   out_1279989202233921302[18] = 0;
   out_1279989202233921302[19] = 0;
   out_1279989202233921302[20] = 0;
   out_1279989202233921302[21] = 0;
   out_1279989202233921302[22] = 1;
   out_1279989202233921302[23] = 0;
   out_1279989202233921302[24] = 0;
   out_1279989202233921302[25] = 0;
   out_1279989202233921302[26] = 0;
   out_1279989202233921302[27] = 0;
   out_1279989202233921302[28] = 0;
   out_1279989202233921302[29] = 0;
   out_1279989202233921302[30] = 0;
   out_1279989202233921302[31] = 0;
   out_1279989202233921302[32] = 0;
   out_1279989202233921302[33] = 0;
   out_1279989202233921302[34] = 0;
   out_1279989202233921302[35] = 0;
   out_1279989202233921302[36] = 0;
   out_1279989202233921302[37] = 0;
   out_1279989202233921302[38] = 0;
   out_1279989202233921302[39] = 0;
   out_1279989202233921302[40] = 0;
   out_1279989202233921302[41] = 1;
   out_1279989202233921302[42] = 0;
   out_1279989202233921302[43] = 0;
   out_1279989202233921302[44] = 0;
   out_1279989202233921302[45] = 0;
   out_1279989202233921302[46] = 0;
   out_1279989202233921302[47] = 0;
   out_1279989202233921302[48] = 0;
   out_1279989202233921302[49] = 0;
   out_1279989202233921302[50] = 0;
   out_1279989202233921302[51] = 0;
   out_1279989202233921302[52] = 0;
   out_1279989202233921302[53] = 0;
}
void h_14(double *state, double *unused, double *out_8244128204268359656) {
   out_8244128204268359656[0] = state[6];
   out_8244128204268359656[1] = state[7];
   out_8244128204268359656[2] = state[8];
}
void H_14(double *state, double *unused, double *out_529022171226769574) {
   out_529022171226769574[0] = 0;
   out_529022171226769574[1] = 0;
   out_529022171226769574[2] = 0;
   out_529022171226769574[3] = 0;
   out_529022171226769574[4] = 0;
   out_529022171226769574[5] = 0;
   out_529022171226769574[6] = 1;
   out_529022171226769574[7] = 0;
   out_529022171226769574[8] = 0;
   out_529022171226769574[9] = 0;
   out_529022171226769574[10] = 0;
   out_529022171226769574[11] = 0;
   out_529022171226769574[12] = 0;
   out_529022171226769574[13] = 0;
   out_529022171226769574[14] = 0;
   out_529022171226769574[15] = 0;
   out_529022171226769574[16] = 0;
   out_529022171226769574[17] = 0;
   out_529022171226769574[18] = 0;
   out_529022171226769574[19] = 0;
   out_529022171226769574[20] = 0;
   out_529022171226769574[21] = 0;
   out_529022171226769574[22] = 0;
   out_529022171226769574[23] = 0;
   out_529022171226769574[24] = 0;
   out_529022171226769574[25] = 1;
   out_529022171226769574[26] = 0;
   out_529022171226769574[27] = 0;
   out_529022171226769574[28] = 0;
   out_529022171226769574[29] = 0;
   out_529022171226769574[30] = 0;
   out_529022171226769574[31] = 0;
   out_529022171226769574[32] = 0;
   out_529022171226769574[33] = 0;
   out_529022171226769574[34] = 0;
   out_529022171226769574[35] = 0;
   out_529022171226769574[36] = 0;
   out_529022171226769574[37] = 0;
   out_529022171226769574[38] = 0;
   out_529022171226769574[39] = 0;
   out_529022171226769574[40] = 0;
   out_529022171226769574[41] = 0;
   out_529022171226769574[42] = 0;
   out_529022171226769574[43] = 0;
   out_529022171226769574[44] = 1;
   out_529022171226769574[45] = 0;
   out_529022171226769574[46] = 0;
   out_529022171226769574[47] = 0;
   out_529022171226769574[48] = 0;
   out_529022171226769574[49] = 0;
   out_529022171226769574[50] = 0;
   out_529022171226769574[51] = 0;
   out_529022171226769574[52] = 0;
   out_529022171226769574[53] = 0;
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

void pose_update_4(double *in_x, double *in_P, double *in_z, double *in_R, double *in_ea) {
  update<3, 3, 0>(in_x, in_P, h_4, H_4, NULL, in_z, in_R, in_ea, MAHA_THRESH_4);
}
void pose_update_10(double *in_x, double *in_P, double *in_z, double *in_R, double *in_ea) {
  update<3, 3, 0>(in_x, in_P, h_10, H_10, NULL, in_z, in_R, in_ea, MAHA_THRESH_10);
}
void pose_update_13(double *in_x, double *in_P, double *in_z, double *in_R, double *in_ea) {
  update<3, 3, 0>(in_x, in_P, h_13, H_13, NULL, in_z, in_R, in_ea, MAHA_THRESH_13);
}
void pose_update_14(double *in_x, double *in_P, double *in_z, double *in_R, double *in_ea) {
  update<3, 3, 0>(in_x, in_P, h_14, H_14, NULL, in_z, in_R, in_ea, MAHA_THRESH_14);
}
void pose_err_fun(double *nom_x, double *delta_x, double *out_9124945703870176590) {
  err_fun(nom_x, delta_x, out_9124945703870176590);
}
void pose_inv_err_fun(double *nom_x, double *true_x, double *out_8510780280425767053) {
  inv_err_fun(nom_x, true_x, out_8510780280425767053);
}
void pose_H_mod_fun(double *state, double *out_1355818779185704618) {
  H_mod_fun(state, out_1355818779185704618);
}
void pose_f_fun(double *state, double dt, double *out_1849996851319893504) {
  f_fun(state,  dt, out_1849996851319893504);
}
void pose_F_fun(double *state, double dt, double *out_8175841084230795547) {
  F_fun(state,  dt, out_8175841084230795547);
}
void pose_h_4(double *state, double *unused, double *out_7491716434739524676) {
  h_4(state, unused, out_7491716434739524676);
}
void pose_H_4(double *state, double *unused, double *out_4492263027566254103) {
  H_4(state, unused, out_4492263027566254103);
}
void pose_h_10(double *state, double *unused, double *out_1535707997210264753) {
  h_10(state, unused, out_1535707997210264753);
}
void pose_H_10(double *state, double *unused, double *out_536407747524778735) {
  H_10(state, unused, out_536407747524778735);
}
void pose_h_13(double *state, double *unused, double *out_2689924310301084899) {
  h_13(state, unused, out_2689924310301084899);
}
void pose_H_13(double *state, double *unused, double *out_1279989202233921302) {
  H_13(state, unused, out_1279989202233921302);
}
void pose_h_14(double *state, double *unused, double *out_8244128204268359656) {
  h_14(state, unused, out_8244128204268359656);
}
void pose_H_14(double *state, double *unused, double *out_529022171226769574) {
  H_14(state, unused, out_529022171226769574);
}
void pose_predict(double *in_x, double *in_P, double *in_Q, double dt) {
  predict(in_x, in_P, in_Q, dt);
}
}

const EKF pose = {
  .name = "pose",
  .kinds = { 4, 10, 13, 14 },
  .feature_kinds = {  },
  .f_fun = pose_f_fun,
  .F_fun = pose_F_fun,
  .err_fun = pose_err_fun,
  .inv_err_fun = pose_inv_err_fun,
  .H_mod_fun = pose_H_mod_fun,
  .predict = pose_predict,
  .hs = {
    { 4, pose_h_4 },
    { 10, pose_h_10 },
    { 13, pose_h_13 },
    { 14, pose_h_14 },
  },
  .Hs = {
    { 4, pose_H_4 },
    { 10, pose_H_10 },
    { 13, pose_H_13 },
    { 14, pose_H_14 },
  },
  .updates = {
    { 4, pose_update_4 },
    { 10, pose_update_10 },
    { 13, pose_update_13 },
    { 14, pose_update_14 },
  },
  .Hes = {
  },
  .sets = {
  },
  .extra_routines = {
  },
};

ekf_lib_init(pose)
