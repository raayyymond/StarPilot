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
void err_fun(double *nom_x, double *delta_x, double *out_8470346886783248030) {
   out_8470346886783248030[0] = delta_x[0] + nom_x[0];
   out_8470346886783248030[1] = delta_x[1] + nom_x[1];
   out_8470346886783248030[2] = delta_x[2] + nom_x[2];
   out_8470346886783248030[3] = delta_x[3] + nom_x[3];
   out_8470346886783248030[4] = delta_x[4] + nom_x[4];
   out_8470346886783248030[5] = delta_x[5] + nom_x[5];
   out_8470346886783248030[6] = delta_x[6] + nom_x[6];
   out_8470346886783248030[7] = delta_x[7] + nom_x[7];
   out_8470346886783248030[8] = delta_x[8] + nom_x[8];
   out_8470346886783248030[9] = delta_x[9] + nom_x[9];
   out_8470346886783248030[10] = delta_x[10] + nom_x[10];
   out_8470346886783248030[11] = delta_x[11] + nom_x[11];
   out_8470346886783248030[12] = delta_x[12] + nom_x[12];
   out_8470346886783248030[13] = delta_x[13] + nom_x[13];
   out_8470346886783248030[14] = delta_x[14] + nom_x[14];
   out_8470346886783248030[15] = delta_x[15] + nom_x[15];
   out_8470346886783248030[16] = delta_x[16] + nom_x[16];
   out_8470346886783248030[17] = delta_x[17] + nom_x[17];
}
void inv_err_fun(double *nom_x, double *true_x, double *out_1853267637689658084) {
   out_1853267637689658084[0] = -nom_x[0] + true_x[0];
   out_1853267637689658084[1] = -nom_x[1] + true_x[1];
   out_1853267637689658084[2] = -nom_x[2] + true_x[2];
   out_1853267637689658084[3] = -nom_x[3] + true_x[3];
   out_1853267637689658084[4] = -nom_x[4] + true_x[4];
   out_1853267637689658084[5] = -nom_x[5] + true_x[5];
   out_1853267637689658084[6] = -nom_x[6] + true_x[6];
   out_1853267637689658084[7] = -nom_x[7] + true_x[7];
   out_1853267637689658084[8] = -nom_x[8] + true_x[8];
   out_1853267637689658084[9] = -nom_x[9] + true_x[9];
   out_1853267637689658084[10] = -nom_x[10] + true_x[10];
   out_1853267637689658084[11] = -nom_x[11] + true_x[11];
   out_1853267637689658084[12] = -nom_x[12] + true_x[12];
   out_1853267637689658084[13] = -nom_x[13] + true_x[13];
   out_1853267637689658084[14] = -nom_x[14] + true_x[14];
   out_1853267637689658084[15] = -nom_x[15] + true_x[15];
   out_1853267637689658084[16] = -nom_x[16] + true_x[16];
   out_1853267637689658084[17] = -nom_x[17] + true_x[17];
}
void H_mod_fun(double *state, double *out_3922886312063737145) {
   out_3922886312063737145[0] = 1.0;
   out_3922886312063737145[1] = 0.0;
   out_3922886312063737145[2] = 0.0;
   out_3922886312063737145[3] = 0.0;
   out_3922886312063737145[4] = 0.0;
   out_3922886312063737145[5] = 0.0;
   out_3922886312063737145[6] = 0.0;
   out_3922886312063737145[7] = 0.0;
   out_3922886312063737145[8] = 0.0;
   out_3922886312063737145[9] = 0.0;
   out_3922886312063737145[10] = 0.0;
   out_3922886312063737145[11] = 0.0;
   out_3922886312063737145[12] = 0.0;
   out_3922886312063737145[13] = 0.0;
   out_3922886312063737145[14] = 0.0;
   out_3922886312063737145[15] = 0.0;
   out_3922886312063737145[16] = 0.0;
   out_3922886312063737145[17] = 0.0;
   out_3922886312063737145[18] = 0.0;
   out_3922886312063737145[19] = 1.0;
   out_3922886312063737145[20] = 0.0;
   out_3922886312063737145[21] = 0.0;
   out_3922886312063737145[22] = 0.0;
   out_3922886312063737145[23] = 0.0;
   out_3922886312063737145[24] = 0.0;
   out_3922886312063737145[25] = 0.0;
   out_3922886312063737145[26] = 0.0;
   out_3922886312063737145[27] = 0.0;
   out_3922886312063737145[28] = 0.0;
   out_3922886312063737145[29] = 0.0;
   out_3922886312063737145[30] = 0.0;
   out_3922886312063737145[31] = 0.0;
   out_3922886312063737145[32] = 0.0;
   out_3922886312063737145[33] = 0.0;
   out_3922886312063737145[34] = 0.0;
   out_3922886312063737145[35] = 0.0;
   out_3922886312063737145[36] = 0.0;
   out_3922886312063737145[37] = 0.0;
   out_3922886312063737145[38] = 1.0;
   out_3922886312063737145[39] = 0.0;
   out_3922886312063737145[40] = 0.0;
   out_3922886312063737145[41] = 0.0;
   out_3922886312063737145[42] = 0.0;
   out_3922886312063737145[43] = 0.0;
   out_3922886312063737145[44] = 0.0;
   out_3922886312063737145[45] = 0.0;
   out_3922886312063737145[46] = 0.0;
   out_3922886312063737145[47] = 0.0;
   out_3922886312063737145[48] = 0.0;
   out_3922886312063737145[49] = 0.0;
   out_3922886312063737145[50] = 0.0;
   out_3922886312063737145[51] = 0.0;
   out_3922886312063737145[52] = 0.0;
   out_3922886312063737145[53] = 0.0;
   out_3922886312063737145[54] = 0.0;
   out_3922886312063737145[55] = 0.0;
   out_3922886312063737145[56] = 0.0;
   out_3922886312063737145[57] = 1.0;
   out_3922886312063737145[58] = 0.0;
   out_3922886312063737145[59] = 0.0;
   out_3922886312063737145[60] = 0.0;
   out_3922886312063737145[61] = 0.0;
   out_3922886312063737145[62] = 0.0;
   out_3922886312063737145[63] = 0.0;
   out_3922886312063737145[64] = 0.0;
   out_3922886312063737145[65] = 0.0;
   out_3922886312063737145[66] = 0.0;
   out_3922886312063737145[67] = 0.0;
   out_3922886312063737145[68] = 0.0;
   out_3922886312063737145[69] = 0.0;
   out_3922886312063737145[70] = 0.0;
   out_3922886312063737145[71] = 0.0;
   out_3922886312063737145[72] = 0.0;
   out_3922886312063737145[73] = 0.0;
   out_3922886312063737145[74] = 0.0;
   out_3922886312063737145[75] = 0.0;
   out_3922886312063737145[76] = 1.0;
   out_3922886312063737145[77] = 0.0;
   out_3922886312063737145[78] = 0.0;
   out_3922886312063737145[79] = 0.0;
   out_3922886312063737145[80] = 0.0;
   out_3922886312063737145[81] = 0.0;
   out_3922886312063737145[82] = 0.0;
   out_3922886312063737145[83] = 0.0;
   out_3922886312063737145[84] = 0.0;
   out_3922886312063737145[85] = 0.0;
   out_3922886312063737145[86] = 0.0;
   out_3922886312063737145[87] = 0.0;
   out_3922886312063737145[88] = 0.0;
   out_3922886312063737145[89] = 0.0;
   out_3922886312063737145[90] = 0.0;
   out_3922886312063737145[91] = 0.0;
   out_3922886312063737145[92] = 0.0;
   out_3922886312063737145[93] = 0.0;
   out_3922886312063737145[94] = 0.0;
   out_3922886312063737145[95] = 1.0;
   out_3922886312063737145[96] = 0.0;
   out_3922886312063737145[97] = 0.0;
   out_3922886312063737145[98] = 0.0;
   out_3922886312063737145[99] = 0.0;
   out_3922886312063737145[100] = 0.0;
   out_3922886312063737145[101] = 0.0;
   out_3922886312063737145[102] = 0.0;
   out_3922886312063737145[103] = 0.0;
   out_3922886312063737145[104] = 0.0;
   out_3922886312063737145[105] = 0.0;
   out_3922886312063737145[106] = 0.0;
   out_3922886312063737145[107] = 0.0;
   out_3922886312063737145[108] = 0.0;
   out_3922886312063737145[109] = 0.0;
   out_3922886312063737145[110] = 0.0;
   out_3922886312063737145[111] = 0.0;
   out_3922886312063737145[112] = 0.0;
   out_3922886312063737145[113] = 0.0;
   out_3922886312063737145[114] = 1.0;
   out_3922886312063737145[115] = 0.0;
   out_3922886312063737145[116] = 0.0;
   out_3922886312063737145[117] = 0.0;
   out_3922886312063737145[118] = 0.0;
   out_3922886312063737145[119] = 0.0;
   out_3922886312063737145[120] = 0.0;
   out_3922886312063737145[121] = 0.0;
   out_3922886312063737145[122] = 0.0;
   out_3922886312063737145[123] = 0.0;
   out_3922886312063737145[124] = 0.0;
   out_3922886312063737145[125] = 0.0;
   out_3922886312063737145[126] = 0.0;
   out_3922886312063737145[127] = 0.0;
   out_3922886312063737145[128] = 0.0;
   out_3922886312063737145[129] = 0.0;
   out_3922886312063737145[130] = 0.0;
   out_3922886312063737145[131] = 0.0;
   out_3922886312063737145[132] = 0.0;
   out_3922886312063737145[133] = 1.0;
   out_3922886312063737145[134] = 0.0;
   out_3922886312063737145[135] = 0.0;
   out_3922886312063737145[136] = 0.0;
   out_3922886312063737145[137] = 0.0;
   out_3922886312063737145[138] = 0.0;
   out_3922886312063737145[139] = 0.0;
   out_3922886312063737145[140] = 0.0;
   out_3922886312063737145[141] = 0.0;
   out_3922886312063737145[142] = 0.0;
   out_3922886312063737145[143] = 0.0;
   out_3922886312063737145[144] = 0.0;
   out_3922886312063737145[145] = 0.0;
   out_3922886312063737145[146] = 0.0;
   out_3922886312063737145[147] = 0.0;
   out_3922886312063737145[148] = 0.0;
   out_3922886312063737145[149] = 0.0;
   out_3922886312063737145[150] = 0.0;
   out_3922886312063737145[151] = 0.0;
   out_3922886312063737145[152] = 1.0;
   out_3922886312063737145[153] = 0.0;
   out_3922886312063737145[154] = 0.0;
   out_3922886312063737145[155] = 0.0;
   out_3922886312063737145[156] = 0.0;
   out_3922886312063737145[157] = 0.0;
   out_3922886312063737145[158] = 0.0;
   out_3922886312063737145[159] = 0.0;
   out_3922886312063737145[160] = 0.0;
   out_3922886312063737145[161] = 0.0;
   out_3922886312063737145[162] = 0.0;
   out_3922886312063737145[163] = 0.0;
   out_3922886312063737145[164] = 0.0;
   out_3922886312063737145[165] = 0.0;
   out_3922886312063737145[166] = 0.0;
   out_3922886312063737145[167] = 0.0;
   out_3922886312063737145[168] = 0.0;
   out_3922886312063737145[169] = 0.0;
   out_3922886312063737145[170] = 0.0;
   out_3922886312063737145[171] = 1.0;
   out_3922886312063737145[172] = 0.0;
   out_3922886312063737145[173] = 0.0;
   out_3922886312063737145[174] = 0.0;
   out_3922886312063737145[175] = 0.0;
   out_3922886312063737145[176] = 0.0;
   out_3922886312063737145[177] = 0.0;
   out_3922886312063737145[178] = 0.0;
   out_3922886312063737145[179] = 0.0;
   out_3922886312063737145[180] = 0.0;
   out_3922886312063737145[181] = 0.0;
   out_3922886312063737145[182] = 0.0;
   out_3922886312063737145[183] = 0.0;
   out_3922886312063737145[184] = 0.0;
   out_3922886312063737145[185] = 0.0;
   out_3922886312063737145[186] = 0.0;
   out_3922886312063737145[187] = 0.0;
   out_3922886312063737145[188] = 0.0;
   out_3922886312063737145[189] = 0.0;
   out_3922886312063737145[190] = 1.0;
   out_3922886312063737145[191] = 0.0;
   out_3922886312063737145[192] = 0.0;
   out_3922886312063737145[193] = 0.0;
   out_3922886312063737145[194] = 0.0;
   out_3922886312063737145[195] = 0.0;
   out_3922886312063737145[196] = 0.0;
   out_3922886312063737145[197] = 0.0;
   out_3922886312063737145[198] = 0.0;
   out_3922886312063737145[199] = 0.0;
   out_3922886312063737145[200] = 0.0;
   out_3922886312063737145[201] = 0.0;
   out_3922886312063737145[202] = 0.0;
   out_3922886312063737145[203] = 0.0;
   out_3922886312063737145[204] = 0.0;
   out_3922886312063737145[205] = 0.0;
   out_3922886312063737145[206] = 0.0;
   out_3922886312063737145[207] = 0.0;
   out_3922886312063737145[208] = 0.0;
   out_3922886312063737145[209] = 1.0;
   out_3922886312063737145[210] = 0.0;
   out_3922886312063737145[211] = 0.0;
   out_3922886312063737145[212] = 0.0;
   out_3922886312063737145[213] = 0.0;
   out_3922886312063737145[214] = 0.0;
   out_3922886312063737145[215] = 0.0;
   out_3922886312063737145[216] = 0.0;
   out_3922886312063737145[217] = 0.0;
   out_3922886312063737145[218] = 0.0;
   out_3922886312063737145[219] = 0.0;
   out_3922886312063737145[220] = 0.0;
   out_3922886312063737145[221] = 0.0;
   out_3922886312063737145[222] = 0.0;
   out_3922886312063737145[223] = 0.0;
   out_3922886312063737145[224] = 0.0;
   out_3922886312063737145[225] = 0.0;
   out_3922886312063737145[226] = 0.0;
   out_3922886312063737145[227] = 0.0;
   out_3922886312063737145[228] = 1.0;
   out_3922886312063737145[229] = 0.0;
   out_3922886312063737145[230] = 0.0;
   out_3922886312063737145[231] = 0.0;
   out_3922886312063737145[232] = 0.0;
   out_3922886312063737145[233] = 0.0;
   out_3922886312063737145[234] = 0.0;
   out_3922886312063737145[235] = 0.0;
   out_3922886312063737145[236] = 0.0;
   out_3922886312063737145[237] = 0.0;
   out_3922886312063737145[238] = 0.0;
   out_3922886312063737145[239] = 0.0;
   out_3922886312063737145[240] = 0.0;
   out_3922886312063737145[241] = 0.0;
   out_3922886312063737145[242] = 0.0;
   out_3922886312063737145[243] = 0.0;
   out_3922886312063737145[244] = 0.0;
   out_3922886312063737145[245] = 0.0;
   out_3922886312063737145[246] = 0.0;
   out_3922886312063737145[247] = 1.0;
   out_3922886312063737145[248] = 0.0;
   out_3922886312063737145[249] = 0.0;
   out_3922886312063737145[250] = 0.0;
   out_3922886312063737145[251] = 0.0;
   out_3922886312063737145[252] = 0.0;
   out_3922886312063737145[253] = 0.0;
   out_3922886312063737145[254] = 0.0;
   out_3922886312063737145[255] = 0.0;
   out_3922886312063737145[256] = 0.0;
   out_3922886312063737145[257] = 0.0;
   out_3922886312063737145[258] = 0.0;
   out_3922886312063737145[259] = 0.0;
   out_3922886312063737145[260] = 0.0;
   out_3922886312063737145[261] = 0.0;
   out_3922886312063737145[262] = 0.0;
   out_3922886312063737145[263] = 0.0;
   out_3922886312063737145[264] = 0.0;
   out_3922886312063737145[265] = 0.0;
   out_3922886312063737145[266] = 1.0;
   out_3922886312063737145[267] = 0.0;
   out_3922886312063737145[268] = 0.0;
   out_3922886312063737145[269] = 0.0;
   out_3922886312063737145[270] = 0.0;
   out_3922886312063737145[271] = 0.0;
   out_3922886312063737145[272] = 0.0;
   out_3922886312063737145[273] = 0.0;
   out_3922886312063737145[274] = 0.0;
   out_3922886312063737145[275] = 0.0;
   out_3922886312063737145[276] = 0.0;
   out_3922886312063737145[277] = 0.0;
   out_3922886312063737145[278] = 0.0;
   out_3922886312063737145[279] = 0.0;
   out_3922886312063737145[280] = 0.0;
   out_3922886312063737145[281] = 0.0;
   out_3922886312063737145[282] = 0.0;
   out_3922886312063737145[283] = 0.0;
   out_3922886312063737145[284] = 0.0;
   out_3922886312063737145[285] = 1.0;
   out_3922886312063737145[286] = 0.0;
   out_3922886312063737145[287] = 0.0;
   out_3922886312063737145[288] = 0.0;
   out_3922886312063737145[289] = 0.0;
   out_3922886312063737145[290] = 0.0;
   out_3922886312063737145[291] = 0.0;
   out_3922886312063737145[292] = 0.0;
   out_3922886312063737145[293] = 0.0;
   out_3922886312063737145[294] = 0.0;
   out_3922886312063737145[295] = 0.0;
   out_3922886312063737145[296] = 0.0;
   out_3922886312063737145[297] = 0.0;
   out_3922886312063737145[298] = 0.0;
   out_3922886312063737145[299] = 0.0;
   out_3922886312063737145[300] = 0.0;
   out_3922886312063737145[301] = 0.0;
   out_3922886312063737145[302] = 0.0;
   out_3922886312063737145[303] = 0.0;
   out_3922886312063737145[304] = 1.0;
   out_3922886312063737145[305] = 0.0;
   out_3922886312063737145[306] = 0.0;
   out_3922886312063737145[307] = 0.0;
   out_3922886312063737145[308] = 0.0;
   out_3922886312063737145[309] = 0.0;
   out_3922886312063737145[310] = 0.0;
   out_3922886312063737145[311] = 0.0;
   out_3922886312063737145[312] = 0.0;
   out_3922886312063737145[313] = 0.0;
   out_3922886312063737145[314] = 0.0;
   out_3922886312063737145[315] = 0.0;
   out_3922886312063737145[316] = 0.0;
   out_3922886312063737145[317] = 0.0;
   out_3922886312063737145[318] = 0.0;
   out_3922886312063737145[319] = 0.0;
   out_3922886312063737145[320] = 0.0;
   out_3922886312063737145[321] = 0.0;
   out_3922886312063737145[322] = 0.0;
   out_3922886312063737145[323] = 1.0;
}
void f_fun(double *state, double dt, double *out_851770336277560373) {
   out_851770336277560373[0] = atan2((sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) + cos(dt*state[6])*cos(dt*state[8]))*sin(state[0])*cos(state[1]) - (sin(dt*state[6])*sin(dt*state[7])*cos(dt*state[8]) - sin(dt*state[8])*cos(dt*state[6]))*sin(state[1]) + sin(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), -(sin(dt*state[6])*sin(dt*state[8]) + sin(dt*state[7])*cos(dt*state[6])*cos(dt*state[8]))*sin(state[1]) + (-sin(dt*state[6])*cos(dt*state[8]) + sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*sin(state[0])*cos(state[1]) + cos(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]));
   out_851770336277560373[1] = asin(sin(dt*state[7])*cos(state[0])*cos(state[1]) - sin(dt*state[8])*sin(state[0])*cos(dt*state[7])*cos(state[1]) + sin(state[1])*cos(dt*state[7])*cos(dt*state[8]));
   out_851770336277560373[2] = atan2(-(-sin(state[0])*cos(state[2]) + sin(state[1])*sin(state[2])*cos(state[0]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*sin(state[2]) + cos(state[0])*cos(state[2]))*sin(dt*state[8])*cos(dt*state[7]) + sin(state[2])*cos(dt*state[7])*cos(dt*state[8])*cos(state[1]), -(sin(state[0])*sin(state[2]) + sin(state[1])*cos(state[0])*cos(state[2]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*sin(dt*state[8])*cos(dt*state[7]) + cos(dt*state[7])*cos(dt*state[8])*cos(state[1])*cos(state[2]));
   out_851770336277560373[3] = dt*state[12] + state[3];
   out_851770336277560373[4] = dt*state[13] + state[4];
   out_851770336277560373[5] = dt*state[14] + state[5];
   out_851770336277560373[6] = state[6];
   out_851770336277560373[7] = state[7];
   out_851770336277560373[8] = state[8];
   out_851770336277560373[9] = state[9];
   out_851770336277560373[10] = state[10];
   out_851770336277560373[11] = state[11];
   out_851770336277560373[12] = state[12];
   out_851770336277560373[13] = state[13];
   out_851770336277560373[14] = state[14];
   out_851770336277560373[15] = state[15];
   out_851770336277560373[16] = state[16];
   out_851770336277560373[17] = state[17];
}
void F_fun(double *state, double dt, double *out_2454454562599937301) {
   out_2454454562599937301[0] = ((-sin(dt*state[6])*cos(dt*state[8]) + sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*cos(state[0])*cos(state[1]) - sin(state[0])*cos(dt*state[6])*cos(dt*state[7])*cos(state[1]))*(-(sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) + cos(dt*state[6])*cos(dt*state[8]))*sin(state[0])*cos(state[1]) + (sin(dt*state[6])*sin(dt*state[7])*cos(dt*state[8]) - sin(dt*state[8])*cos(dt*state[6]))*sin(state[1]) - sin(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]))/(pow(-(sin(dt*state[6])*sin(dt*state[8]) + sin(dt*state[7])*cos(dt*state[6])*cos(dt*state[8]))*sin(state[1]) + (-sin(dt*state[6])*cos(dt*state[8]) + sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*sin(state[0])*cos(state[1]) + cos(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2) + pow((sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) + cos(dt*state[6])*cos(dt*state[8]))*sin(state[0])*cos(state[1]) - (sin(dt*state[6])*sin(dt*state[7])*cos(dt*state[8]) - sin(dt*state[8])*cos(dt*state[6]))*sin(state[1]) + sin(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2)) + ((sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) + cos(dt*state[6])*cos(dt*state[8]))*cos(state[0])*cos(state[1]) - sin(dt*state[6])*sin(state[0])*cos(dt*state[7])*cos(state[1]))*(-(sin(dt*state[6])*sin(dt*state[8]) + sin(dt*state[7])*cos(dt*state[6])*cos(dt*state[8]))*sin(state[1]) + (-sin(dt*state[6])*cos(dt*state[8]) + sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*sin(state[0])*cos(state[1]) + cos(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]))/(pow(-(sin(dt*state[6])*sin(dt*state[8]) + sin(dt*state[7])*cos(dt*state[6])*cos(dt*state[8]))*sin(state[1]) + (-sin(dt*state[6])*cos(dt*state[8]) + sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*sin(state[0])*cos(state[1]) + cos(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2) + pow((sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) + cos(dt*state[6])*cos(dt*state[8]))*sin(state[0])*cos(state[1]) - (sin(dt*state[6])*sin(dt*state[7])*cos(dt*state[8]) - sin(dt*state[8])*cos(dt*state[6]))*sin(state[1]) + sin(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2));
   out_2454454562599937301[1] = ((-sin(dt*state[6])*sin(dt*state[8]) - sin(dt*state[7])*cos(dt*state[6])*cos(dt*state[8]))*cos(state[1]) - (-sin(dt*state[6])*cos(dt*state[8]) + sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*sin(state[0])*sin(state[1]) - sin(state[1])*cos(dt*state[6])*cos(dt*state[7])*cos(state[0]))*(-(sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) + cos(dt*state[6])*cos(dt*state[8]))*sin(state[0])*cos(state[1]) + (sin(dt*state[6])*sin(dt*state[7])*cos(dt*state[8]) - sin(dt*state[8])*cos(dt*state[6]))*sin(state[1]) - sin(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]))/(pow(-(sin(dt*state[6])*sin(dt*state[8]) + sin(dt*state[7])*cos(dt*state[6])*cos(dt*state[8]))*sin(state[1]) + (-sin(dt*state[6])*cos(dt*state[8]) + sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*sin(state[0])*cos(state[1]) + cos(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2) + pow((sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) + cos(dt*state[6])*cos(dt*state[8]))*sin(state[0])*cos(state[1]) - (sin(dt*state[6])*sin(dt*state[7])*cos(dt*state[8]) - sin(dt*state[8])*cos(dt*state[6]))*sin(state[1]) + sin(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2)) + (-(sin(dt*state[6])*sin(dt*state[8]) + sin(dt*state[7])*cos(dt*state[6])*cos(dt*state[8]))*sin(state[1]) + (-sin(dt*state[6])*cos(dt*state[8]) + sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*sin(state[0])*cos(state[1]) + cos(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]))*(-(sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) + cos(dt*state[6])*cos(dt*state[8]))*sin(state[0])*sin(state[1]) + (-sin(dt*state[6])*sin(dt*state[7])*cos(dt*state[8]) + sin(dt*state[8])*cos(dt*state[6]))*cos(state[1]) - sin(dt*state[6])*sin(state[1])*cos(dt*state[7])*cos(state[0]))/(pow(-(sin(dt*state[6])*sin(dt*state[8]) + sin(dt*state[7])*cos(dt*state[6])*cos(dt*state[8]))*sin(state[1]) + (-sin(dt*state[6])*cos(dt*state[8]) + sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*sin(state[0])*cos(state[1]) + cos(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2) + pow((sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) + cos(dt*state[6])*cos(dt*state[8]))*sin(state[0])*cos(state[1]) - (sin(dt*state[6])*sin(dt*state[7])*cos(dt*state[8]) - sin(dt*state[8])*cos(dt*state[6]))*sin(state[1]) + sin(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2));
   out_2454454562599937301[2] = 0;
   out_2454454562599937301[3] = 0;
   out_2454454562599937301[4] = 0;
   out_2454454562599937301[5] = 0;
   out_2454454562599937301[6] = (-(sin(dt*state[6])*sin(dt*state[8]) + sin(dt*state[7])*cos(dt*state[6])*cos(dt*state[8]))*sin(state[1]) + (-sin(dt*state[6])*cos(dt*state[8]) + sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*sin(state[0])*cos(state[1]) + cos(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]))*(dt*cos(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]) + (-dt*sin(dt*state[6])*sin(dt*state[8]) - dt*sin(dt*state[7])*cos(dt*state[6])*cos(dt*state[8]))*sin(state[1]) + (-dt*sin(dt*state[6])*cos(dt*state[8]) + dt*sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*sin(state[0])*cos(state[1]))/(pow(-(sin(dt*state[6])*sin(dt*state[8]) + sin(dt*state[7])*cos(dt*state[6])*cos(dt*state[8]))*sin(state[1]) + (-sin(dt*state[6])*cos(dt*state[8]) + sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*sin(state[0])*cos(state[1]) + cos(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2) + pow((sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) + cos(dt*state[6])*cos(dt*state[8]))*sin(state[0])*cos(state[1]) - (sin(dt*state[6])*sin(dt*state[7])*cos(dt*state[8]) - sin(dt*state[8])*cos(dt*state[6]))*sin(state[1]) + sin(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2)) + (-(sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) + cos(dt*state[6])*cos(dt*state[8]))*sin(state[0])*cos(state[1]) + (sin(dt*state[6])*sin(dt*state[7])*cos(dt*state[8]) - sin(dt*state[8])*cos(dt*state[6]))*sin(state[1]) - sin(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]))*(-dt*sin(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]) + (-dt*sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) - dt*cos(dt*state[6])*cos(dt*state[8]))*sin(state[0])*cos(state[1]) + (dt*sin(dt*state[6])*sin(dt*state[7])*cos(dt*state[8]) - dt*sin(dt*state[8])*cos(dt*state[6]))*sin(state[1]))/(pow(-(sin(dt*state[6])*sin(dt*state[8]) + sin(dt*state[7])*cos(dt*state[6])*cos(dt*state[8]))*sin(state[1]) + (-sin(dt*state[6])*cos(dt*state[8]) + sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*sin(state[0])*cos(state[1]) + cos(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2) + pow((sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) + cos(dt*state[6])*cos(dt*state[8]))*sin(state[0])*cos(state[1]) - (sin(dt*state[6])*sin(dt*state[7])*cos(dt*state[8]) - sin(dt*state[8])*cos(dt*state[6]))*sin(state[1]) + sin(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2));
   out_2454454562599937301[7] = (-(sin(dt*state[6])*sin(dt*state[8]) + sin(dt*state[7])*cos(dt*state[6])*cos(dt*state[8]))*sin(state[1]) + (-sin(dt*state[6])*cos(dt*state[8]) + sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*sin(state[0])*cos(state[1]) + cos(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]))*(-dt*sin(dt*state[6])*sin(dt*state[7])*cos(state[0])*cos(state[1]) + dt*sin(dt*state[6])*sin(dt*state[8])*sin(state[0])*cos(dt*state[7])*cos(state[1]) - dt*sin(dt*state[6])*sin(state[1])*cos(dt*state[7])*cos(dt*state[8]))/(pow(-(sin(dt*state[6])*sin(dt*state[8]) + sin(dt*state[7])*cos(dt*state[6])*cos(dt*state[8]))*sin(state[1]) + (-sin(dt*state[6])*cos(dt*state[8]) + sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*sin(state[0])*cos(state[1]) + cos(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2) + pow((sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) + cos(dt*state[6])*cos(dt*state[8]))*sin(state[0])*cos(state[1]) - (sin(dt*state[6])*sin(dt*state[7])*cos(dt*state[8]) - sin(dt*state[8])*cos(dt*state[6]))*sin(state[1]) + sin(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2)) + (-(sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) + cos(dt*state[6])*cos(dt*state[8]))*sin(state[0])*cos(state[1]) + (sin(dt*state[6])*sin(dt*state[7])*cos(dt*state[8]) - sin(dt*state[8])*cos(dt*state[6]))*sin(state[1]) - sin(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]))*(-dt*sin(dt*state[7])*cos(dt*state[6])*cos(state[0])*cos(state[1]) + dt*sin(dt*state[8])*sin(state[0])*cos(dt*state[6])*cos(dt*state[7])*cos(state[1]) - dt*sin(state[1])*cos(dt*state[6])*cos(dt*state[7])*cos(dt*state[8]))/(pow(-(sin(dt*state[6])*sin(dt*state[8]) + sin(dt*state[7])*cos(dt*state[6])*cos(dt*state[8]))*sin(state[1]) + (-sin(dt*state[6])*cos(dt*state[8]) + sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*sin(state[0])*cos(state[1]) + cos(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2) + pow((sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) + cos(dt*state[6])*cos(dt*state[8]))*sin(state[0])*cos(state[1]) - (sin(dt*state[6])*sin(dt*state[7])*cos(dt*state[8]) - sin(dt*state[8])*cos(dt*state[6]))*sin(state[1]) + sin(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2));
   out_2454454562599937301[8] = ((dt*sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) + dt*cos(dt*state[6])*cos(dt*state[8]))*sin(state[1]) + (dt*sin(dt*state[6])*sin(dt*state[7])*cos(dt*state[8]) - dt*sin(dt*state[8])*cos(dt*state[6]))*sin(state[0])*cos(state[1]))*(-(sin(dt*state[6])*sin(dt*state[8]) + sin(dt*state[7])*cos(dt*state[6])*cos(dt*state[8]))*sin(state[1]) + (-sin(dt*state[6])*cos(dt*state[8]) + sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*sin(state[0])*cos(state[1]) + cos(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]))/(pow(-(sin(dt*state[6])*sin(dt*state[8]) + sin(dt*state[7])*cos(dt*state[6])*cos(dt*state[8]))*sin(state[1]) + (-sin(dt*state[6])*cos(dt*state[8]) + sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*sin(state[0])*cos(state[1]) + cos(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2) + pow((sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) + cos(dt*state[6])*cos(dt*state[8]))*sin(state[0])*cos(state[1]) - (sin(dt*state[6])*sin(dt*state[7])*cos(dt*state[8]) - sin(dt*state[8])*cos(dt*state[6]))*sin(state[1]) + sin(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2)) + ((dt*sin(dt*state[6])*sin(dt*state[8]) + dt*sin(dt*state[7])*cos(dt*state[6])*cos(dt*state[8]))*sin(state[0])*cos(state[1]) + (-dt*sin(dt*state[6])*cos(dt*state[8]) + dt*sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*sin(state[1]))*(-(sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) + cos(dt*state[6])*cos(dt*state[8]))*sin(state[0])*cos(state[1]) + (sin(dt*state[6])*sin(dt*state[7])*cos(dt*state[8]) - sin(dt*state[8])*cos(dt*state[6]))*sin(state[1]) - sin(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]))/(pow(-(sin(dt*state[6])*sin(dt*state[8]) + sin(dt*state[7])*cos(dt*state[6])*cos(dt*state[8]))*sin(state[1]) + (-sin(dt*state[6])*cos(dt*state[8]) + sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*sin(state[0])*cos(state[1]) + cos(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2) + pow((sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) + cos(dt*state[6])*cos(dt*state[8]))*sin(state[0])*cos(state[1]) - (sin(dt*state[6])*sin(dt*state[7])*cos(dt*state[8]) - sin(dt*state[8])*cos(dt*state[6]))*sin(state[1]) + sin(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2));
   out_2454454562599937301[9] = 0;
   out_2454454562599937301[10] = 0;
   out_2454454562599937301[11] = 0;
   out_2454454562599937301[12] = 0;
   out_2454454562599937301[13] = 0;
   out_2454454562599937301[14] = 0;
   out_2454454562599937301[15] = 0;
   out_2454454562599937301[16] = 0;
   out_2454454562599937301[17] = 0;
   out_2454454562599937301[18] = (-sin(dt*state[7])*sin(state[0])*cos(state[1]) - sin(dt*state[8])*cos(dt*state[7])*cos(state[0])*cos(state[1]))/sqrt(1 - pow(sin(dt*state[7])*cos(state[0])*cos(state[1]) - sin(dt*state[8])*sin(state[0])*cos(dt*state[7])*cos(state[1]) + sin(state[1])*cos(dt*state[7])*cos(dt*state[8]), 2));
   out_2454454562599937301[19] = (-sin(dt*state[7])*sin(state[1])*cos(state[0]) + sin(dt*state[8])*sin(state[0])*sin(state[1])*cos(dt*state[7]) + cos(dt*state[7])*cos(dt*state[8])*cos(state[1]))/sqrt(1 - pow(sin(dt*state[7])*cos(state[0])*cos(state[1]) - sin(dt*state[8])*sin(state[0])*cos(dt*state[7])*cos(state[1]) + sin(state[1])*cos(dt*state[7])*cos(dt*state[8]), 2));
   out_2454454562599937301[20] = 0;
   out_2454454562599937301[21] = 0;
   out_2454454562599937301[22] = 0;
   out_2454454562599937301[23] = 0;
   out_2454454562599937301[24] = 0;
   out_2454454562599937301[25] = (dt*sin(dt*state[7])*sin(dt*state[8])*sin(state[0])*cos(state[1]) - dt*sin(dt*state[7])*sin(state[1])*cos(dt*state[8]) + dt*cos(dt*state[7])*cos(state[0])*cos(state[1]))/sqrt(1 - pow(sin(dt*state[7])*cos(state[0])*cos(state[1]) - sin(dt*state[8])*sin(state[0])*cos(dt*state[7])*cos(state[1]) + sin(state[1])*cos(dt*state[7])*cos(dt*state[8]), 2));
   out_2454454562599937301[26] = (-dt*sin(dt*state[8])*sin(state[1])*cos(dt*state[7]) - dt*sin(state[0])*cos(dt*state[7])*cos(dt*state[8])*cos(state[1]))/sqrt(1 - pow(sin(dt*state[7])*cos(state[0])*cos(state[1]) - sin(dt*state[8])*sin(state[0])*cos(dt*state[7])*cos(state[1]) + sin(state[1])*cos(dt*state[7])*cos(dt*state[8]), 2));
   out_2454454562599937301[27] = 0;
   out_2454454562599937301[28] = 0;
   out_2454454562599937301[29] = 0;
   out_2454454562599937301[30] = 0;
   out_2454454562599937301[31] = 0;
   out_2454454562599937301[32] = 0;
   out_2454454562599937301[33] = 0;
   out_2454454562599937301[34] = 0;
   out_2454454562599937301[35] = 0;
   out_2454454562599937301[36] = ((sin(state[0])*sin(state[2]) + sin(state[1])*cos(state[0])*cos(state[2]))*sin(dt*state[8])*cos(dt*state[7]) + (sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*sin(dt*state[7]))*((-sin(state[0])*cos(state[2]) + sin(state[1])*sin(state[2])*cos(state[0]))*sin(dt*state[7]) - (sin(state[0])*sin(state[1])*sin(state[2]) + cos(state[0])*cos(state[2]))*sin(dt*state[8])*cos(dt*state[7]) - sin(state[2])*cos(dt*state[7])*cos(dt*state[8])*cos(state[1]))/(pow(-(sin(state[0])*sin(state[2]) + sin(state[1])*cos(state[0])*cos(state[2]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*sin(dt*state[8])*cos(dt*state[7]) + cos(dt*state[7])*cos(dt*state[8])*cos(state[1])*cos(state[2]), 2) + pow(-(-sin(state[0])*cos(state[2]) + sin(state[1])*sin(state[2])*cos(state[0]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*sin(state[2]) + cos(state[0])*cos(state[2]))*sin(dt*state[8])*cos(dt*state[7]) + sin(state[2])*cos(dt*state[7])*cos(dt*state[8])*cos(state[1]), 2)) + ((-sin(state[0])*cos(state[2]) + sin(state[1])*sin(state[2])*cos(state[0]))*sin(dt*state[8])*cos(dt*state[7]) + (sin(state[0])*sin(state[1])*sin(state[2]) + cos(state[0])*cos(state[2]))*sin(dt*state[7]))*(-(sin(state[0])*sin(state[2]) + sin(state[1])*cos(state[0])*cos(state[2]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*sin(dt*state[8])*cos(dt*state[7]) + cos(dt*state[7])*cos(dt*state[8])*cos(state[1])*cos(state[2]))/(pow(-(sin(state[0])*sin(state[2]) + sin(state[1])*cos(state[0])*cos(state[2]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*sin(dt*state[8])*cos(dt*state[7]) + cos(dt*state[7])*cos(dt*state[8])*cos(state[1])*cos(state[2]), 2) + pow(-(-sin(state[0])*cos(state[2]) + sin(state[1])*sin(state[2])*cos(state[0]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*sin(state[2]) + cos(state[0])*cos(state[2]))*sin(dt*state[8])*cos(dt*state[7]) + sin(state[2])*cos(dt*state[7])*cos(dt*state[8])*cos(state[1]), 2));
   out_2454454562599937301[37] = (-(sin(state[0])*sin(state[2]) + sin(state[1])*cos(state[0])*cos(state[2]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*sin(dt*state[8])*cos(dt*state[7]) + cos(dt*state[7])*cos(dt*state[8])*cos(state[1])*cos(state[2]))*(-sin(dt*state[7])*sin(state[2])*cos(state[0])*cos(state[1]) + sin(dt*state[8])*sin(state[0])*sin(state[2])*cos(dt*state[7])*cos(state[1]) - sin(state[1])*sin(state[2])*cos(dt*state[7])*cos(dt*state[8]))/(pow(-(sin(state[0])*sin(state[2]) + sin(state[1])*cos(state[0])*cos(state[2]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*sin(dt*state[8])*cos(dt*state[7]) + cos(dt*state[7])*cos(dt*state[8])*cos(state[1])*cos(state[2]), 2) + pow(-(-sin(state[0])*cos(state[2]) + sin(state[1])*sin(state[2])*cos(state[0]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*sin(state[2]) + cos(state[0])*cos(state[2]))*sin(dt*state[8])*cos(dt*state[7]) + sin(state[2])*cos(dt*state[7])*cos(dt*state[8])*cos(state[1]), 2)) + ((-sin(state[0])*cos(state[2]) + sin(state[1])*sin(state[2])*cos(state[0]))*sin(dt*state[7]) - (sin(state[0])*sin(state[1])*sin(state[2]) + cos(state[0])*cos(state[2]))*sin(dt*state[8])*cos(dt*state[7]) - sin(state[2])*cos(dt*state[7])*cos(dt*state[8])*cos(state[1]))*(-sin(dt*state[7])*cos(state[0])*cos(state[1])*cos(state[2]) + sin(dt*state[8])*sin(state[0])*cos(dt*state[7])*cos(state[1])*cos(state[2]) - sin(state[1])*cos(dt*state[7])*cos(dt*state[8])*cos(state[2]))/(pow(-(sin(state[0])*sin(state[2]) + sin(state[1])*cos(state[0])*cos(state[2]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*sin(dt*state[8])*cos(dt*state[7]) + cos(dt*state[7])*cos(dt*state[8])*cos(state[1])*cos(state[2]), 2) + pow(-(-sin(state[0])*cos(state[2]) + sin(state[1])*sin(state[2])*cos(state[0]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*sin(state[2]) + cos(state[0])*cos(state[2]))*sin(dt*state[8])*cos(dt*state[7]) + sin(state[2])*cos(dt*state[7])*cos(dt*state[8])*cos(state[1]), 2));
   out_2454454562599937301[38] = ((-sin(state[0])*sin(state[2]) - sin(state[1])*cos(state[0])*cos(state[2]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*sin(dt*state[8])*cos(dt*state[7]) + cos(dt*state[7])*cos(dt*state[8])*cos(state[1])*cos(state[2]))*(-(sin(state[0])*sin(state[2]) + sin(state[1])*cos(state[0])*cos(state[2]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*sin(dt*state[8])*cos(dt*state[7]) + cos(dt*state[7])*cos(dt*state[8])*cos(state[1])*cos(state[2]))/(pow(-(sin(state[0])*sin(state[2]) + sin(state[1])*cos(state[0])*cos(state[2]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*sin(dt*state[8])*cos(dt*state[7]) + cos(dt*state[7])*cos(dt*state[8])*cos(state[1])*cos(state[2]), 2) + pow(-(-sin(state[0])*cos(state[2]) + sin(state[1])*sin(state[2])*cos(state[0]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*sin(state[2]) + cos(state[0])*cos(state[2]))*sin(dt*state[8])*cos(dt*state[7]) + sin(state[2])*cos(dt*state[7])*cos(dt*state[8])*cos(state[1]), 2)) + ((-sin(state[0])*cos(state[2]) + sin(state[1])*sin(state[2])*cos(state[0]))*sin(dt*state[7]) + (-sin(state[0])*sin(state[1])*sin(state[2]) - cos(state[0])*cos(state[2]))*sin(dt*state[8])*cos(dt*state[7]) - sin(state[2])*cos(dt*state[7])*cos(dt*state[8])*cos(state[1]))*((-sin(state[0])*cos(state[2]) + sin(state[1])*sin(state[2])*cos(state[0]))*sin(dt*state[7]) - (sin(state[0])*sin(state[1])*sin(state[2]) + cos(state[0])*cos(state[2]))*sin(dt*state[8])*cos(dt*state[7]) - sin(state[2])*cos(dt*state[7])*cos(dt*state[8])*cos(state[1]))/(pow(-(sin(state[0])*sin(state[2]) + sin(state[1])*cos(state[0])*cos(state[2]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*sin(dt*state[8])*cos(dt*state[7]) + cos(dt*state[7])*cos(dt*state[8])*cos(state[1])*cos(state[2]), 2) + pow(-(-sin(state[0])*cos(state[2]) + sin(state[1])*sin(state[2])*cos(state[0]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*sin(state[2]) + cos(state[0])*cos(state[2]))*sin(dt*state[8])*cos(dt*state[7]) + sin(state[2])*cos(dt*state[7])*cos(dt*state[8])*cos(state[1]), 2));
   out_2454454562599937301[39] = 0;
   out_2454454562599937301[40] = 0;
   out_2454454562599937301[41] = 0;
   out_2454454562599937301[42] = 0;
   out_2454454562599937301[43] = (-(sin(state[0])*sin(state[2]) + sin(state[1])*cos(state[0])*cos(state[2]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*sin(dt*state[8])*cos(dt*state[7]) + cos(dt*state[7])*cos(dt*state[8])*cos(state[1])*cos(state[2]))*(dt*(sin(state[0])*cos(state[2]) - sin(state[1])*sin(state[2])*cos(state[0]))*cos(dt*state[7]) - dt*(sin(state[0])*sin(state[1])*sin(state[2]) + cos(state[0])*cos(state[2]))*sin(dt*state[7])*sin(dt*state[8]) - dt*sin(dt*state[7])*sin(state[2])*cos(dt*state[8])*cos(state[1]))/(pow(-(sin(state[0])*sin(state[2]) + sin(state[1])*cos(state[0])*cos(state[2]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*sin(dt*state[8])*cos(dt*state[7]) + cos(dt*state[7])*cos(dt*state[8])*cos(state[1])*cos(state[2]), 2) + pow(-(-sin(state[0])*cos(state[2]) + sin(state[1])*sin(state[2])*cos(state[0]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*sin(state[2]) + cos(state[0])*cos(state[2]))*sin(dt*state[8])*cos(dt*state[7]) + sin(state[2])*cos(dt*state[7])*cos(dt*state[8])*cos(state[1]), 2)) + ((-sin(state[0])*cos(state[2]) + sin(state[1])*sin(state[2])*cos(state[0]))*sin(dt*state[7]) - (sin(state[0])*sin(state[1])*sin(state[2]) + cos(state[0])*cos(state[2]))*sin(dt*state[8])*cos(dt*state[7]) - sin(state[2])*cos(dt*state[7])*cos(dt*state[8])*cos(state[1]))*(dt*(-sin(state[0])*sin(state[2]) - sin(state[1])*cos(state[0])*cos(state[2]))*cos(dt*state[7]) - dt*(sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*sin(dt*state[7])*sin(dt*state[8]) - dt*sin(dt*state[7])*cos(dt*state[8])*cos(state[1])*cos(state[2]))/(pow(-(sin(state[0])*sin(state[2]) + sin(state[1])*cos(state[0])*cos(state[2]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*sin(dt*state[8])*cos(dt*state[7]) + cos(dt*state[7])*cos(dt*state[8])*cos(state[1])*cos(state[2]), 2) + pow(-(-sin(state[0])*cos(state[2]) + sin(state[1])*sin(state[2])*cos(state[0]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*sin(state[2]) + cos(state[0])*cos(state[2]))*sin(dt*state[8])*cos(dt*state[7]) + sin(state[2])*cos(dt*state[7])*cos(dt*state[8])*cos(state[1]), 2));
   out_2454454562599937301[44] = (dt*(sin(state[0])*sin(state[1])*sin(state[2]) + cos(state[0])*cos(state[2]))*cos(dt*state[7])*cos(dt*state[8]) - dt*sin(dt*state[8])*sin(state[2])*cos(dt*state[7])*cos(state[1]))*(-(sin(state[0])*sin(state[2]) + sin(state[1])*cos(state[0])*cos(state[2]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*sin(dt*state[8])*cos(dt*state[7]) + cos(dt*state[7])*cos(dt*state[8])*cos(state[1])*cos(state[2]))/(pow(-(sin(state[0])*sin(state[2]) + sin(state[1])*cos(state[0])*cos(state[2]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*sin(dt*state[8])*cos(dt*state[7]) + cos(dt*state[7])*cos(dt*state[8])*cos(state[1])*cos(state[2]), 2) + pow(-(-sin(state[0])*cos(state[2]) + sin(state[1])*sin(state[2])*cos(state[0]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*sin(state[2]) + cos(state[0])*cos(state[2]))*sin(dt*state[8])*cos(dt*state[7]) + sin(state[2])*cos(dt*state[7])*cos(dt*state[8])*cos(state[1]), 2)) + (dt*(sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*cos(dt*state[7])*cos(dt*state[8]) - dt*sin(dt*state[8])*cos(dt*state[7])*cos(state[1])*cos(state[2]))*((-sin(state[0])*cos(state[2]) + sin(state[1])*sin(state[2])*cos(state[0]))*sin(dt*state[7]) - (sin(state[0])*sin(state[1])*sin(state[2]) + cos(state[0])*cos(state[2]))*sin(dt*state[8])*cos(dt*state[7]) - sin(state[2])*cos(dt*state[7])*cos(dt*state[8])*cos(state[1]))/(pow(-(sin(state[0])*sin(state[2]) + sin(state[1])*cos(state[0])*cos(state[2]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*sin(dt*state[8])*cos(dt*state[7]) + cos(dt*state[7])*cos(dt*state[8])*cos(state[1])*cos(state[2]), 2) + pow(-(-sin(state[0])*cos(state[2]) + sin(state[1])*sin(state[2])*cos(state[0]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*sin(state[2]) + cos(state[0])*cos(state[2]))*sin(dt*state[8])*cos(dt*state[7]) + sin(state[2])*cos(dt*state[7])*cos(dt*state[8])*cos(state[1]), 2));
   out_2454454562599937301[45] = 0;
   out_2454454562599937301[46] = 0;
   out_2454454562599937301[47] = 0;
   out_2454454562599937301[48] = 0;
   out_2454454562599937301[49] = 0;
   out_2454454562599937301[50] = 0;
   out_2454454562599937301[51] = 0;
   out_2454454562599937301[52] = 0;
   out_2454454562599937301[53] = 0;
   out_2454454562599937301[54] = 0;
   out_2454454562599937301[55] = 0;
   out_2454454562599937301[56] = 0;
   out_2454454562599937301[57] = 1;
   out_2454454562599937301[58] = 0;
   out_2454454562599937301[59] = 0;
   out_2454454562599937301[60] = 0;
   out_2454454562599937301[61] = 0;
   out_2454454562599937301[62] = 0;
   out_2454454562599937301[63] = 0;
   out_2454454562599937301[64] = 0;
   out_2454454562599937301[65] = 0;
   out_2454454562599937301[66] = dt;
   out_2454454562599937301[67] = 0;
   out_2454454562599937301[68] = 0;
   out_2454454562599937301[69] = 0;
   out_2454454562599937301[70] = 0;
   out_2454454562599937301[71] = 0;
   out_2454454562599937301[72] = 0;
   out_2454454562599937301[73] = 0;
   out_2454454562599937301[74] = 0;
   out_2454454562599937301[75] = 0;
   out_2454454562599937301[76] = 1;
   out_2454454562599937301[77] = 0;
   out_2454454562599937301[78] = 0;
   out_2454454562599937301[79] = 0;
   out_2454454562599937301[80] = 0;
   out_2454454562599937301[81] = 0;
   out_2454454562599937301[82] = 0;
   out_2454454562599937301[83] = 0;
   out_2454454562599937301[84] = 0;
   out_2454454562599937301[85] = dt;
   out_2454454562599937301[86] = 0;
   out_2454454562599937301[87] = 0;
   out_2454454562599937301[88] = 0;
   out_2454454562599937301[89] = 0;
   out_2454454562599937301[90] = 0;
   out_2454454562599937301[91] = 0;
   out_2454454562599937301[92] = 0;
   out_2454454562599937301[93] = 0;
   out_2454454562599937301[94] = 0;
   out_2454454562599937301[95] = 1;
   out_2454454562599937301[96] = 0;
   out_2454454562599937301[97] = 0;
   out_2454454562599937301[98] = 0;
   out_2454454562599937301[99] = 0;
   out_2454454562599937301[100] = 0;
   out_2454454562599937301[101] = 0;
   out_2454454562599937301[102] = 0;
   out_2454454562599937301[103] = 0;
   out_2454454562599937301[104] = dt;
   out_2454454562599937301[105] = 0;
   out_2454454562599937301[106] = 0;
   out_2454454562599937301[107] = 0;
   out_2454454562599937301[108] = 0;
   out_2454454562599937301[109] = 0;
   out_2454454562599937301[110] = 0;
   out_2454454562599937301[111] = 0;
   out_2454454562599937301[112] = 0;
   out_2454454562599937301[113] = 0;
   out_2454454562599937301[114] = 1;
   out_2454454562599937301[115] = 0;
   out_2454454562599937301[116] = 0;
   out_2454454562599937301[117] = 0;
   out_2454454562599937301[118] = 0;
   out_2454454562599937301[119] = 0;
   out_2454454562599937301[120] = 0;
   out_2454454562599937301[121] = 0;
   out_2454454562599937301[122] = 0;
   out_2454454562599937301[123] = 0;
   out_2454454562599937301[124] = 0;
   out_2454454562599937301[125] = 0;
   out_2454454562599937301[126] = 0;
   out_2454454562599937301[127] = 0;
   out_2454454562599937301[128] = 0;
   out_2454454562599937301[129] = 0;
   out_2454454562599937301[130] = 0;
   out_2454454562599937301[131] = 0;
   out_2454454562599937301[132] = 0;
   out_2454454562599937301[133] = 1;
   out_2454454562599937301[134] = 0;
   out_2454454562599937301[135] = 0;
   out_2454454562599937301[136] = 0;
   out_2454454562599937301[137] = 0;
   out_2454454562599937301[138] = 0;
   out_2454454562599937301[139] = 0;
   out_2454454562599937301[140] = 0;
   out_2454454562599937301[141] = 0;
   out_2454454562599937301[142] = 0;
   out_2454454562599937301[143] = 0;
   out_2454454562599937301[144] = 0;
   out_2454454562599937301[145] = 0;
   out_2454454562599937301[146] = 0;
   out_2454454562599937301[147] = 0;
   out_2454454562599937301[148] = 0;
   out_2454454562599937301[149] = 0;
   out_2454454562599937301[150] = 0;
   out_2454454562599937301[151] = 0;
   out_2454454562599937301[152] = 1;
   out_2454454562599937301[153] = 0;
   out_2454454562599937301[154] = 0;
   out_2454454562599937301[155] = 0;
   out_2454454562599937301[156] = 0;
   out_2454454562599937301[157] = 0;
   out_2454454562599937301[158] = 0;
   out_2454454562599937301[159] = 0;
   out_2454454562599937301[160] = 0;
   out_2454454562599937301[161] = 0;
   out_2454454562599937301[162] = 0;
   out_2454454562599937301[163] = 0;
   out_2454454562599937301[164] = 0;
   out_2454454562599937301[165] = 0;
   out_2454454562599937301[166] = 0;
   out_2454454562599937301[167] = 0;
   out_2454454562599937301[168] = 0;
   out_2454454562599937301[169] = 0;
   out_2454454562599937301[170] = 0;
   out_2454454562599937301[171] = 1;
   out_2454454562599937301[172] = 0;
   out_2454454562599937301[173] = 0;
   out_2454454562599937301[174] = 0;
   out_2454454562599937301[175] = 0;
   out_2454454562599937301[176] = 0;
   out_2454454562599937301[177] = 0;
   out_2454454562599937301[178] = 0;
   out_2454454562599937301[179] = 0;
   out_2454454562599937301[180] = 0;
   out_2454454562599937301[181] = 0;
   out_2454454562599937301[182] = 0;
   out_2454454562599937301[183] = 0;
   out_2454454562599937301[184] = 0;
   out_2454454562599937301[185] = 0;
   out_2454454562599937301[186] = 0;
   out_2454454562599937301[187] = 0;
   out_2454454562599937301[188] = 0;
   out_2454454562599937301[189] = 0;
   out_2454454562599937301[190] = 1;
   out_2454454562599937301[191] = 0;
   out_2454454562599937301[192] = 0;
   out_2454454562599937301[193] = 0;
   out_2454454562599937301[194] = 0;
   out_2454454562599937301[195] = 0;
   out_2454454562599937301[196] = 0;
   out_2454454562599937301[197] = 0;
   out_2454454562599937301[198] = 0;
   out_2454454562599937301[199] = 0;
   out_2454454562599937301[200] = 0;
   out_2454454562599937301[201] = 0;
   out_2454454562599937301[202] = 0;
   out_2454454562599937301[203] = 0;
   out_2454454562599937301[204] = 0;
   out_2454454562599937301[205] = 0;
   out_2454454562599937301[206] = 0;
   out_2454454562599937301[207] = 0;
   out_2454454562599937301[208] = 0;
   out_2454454562599937301[209] = 1;
   out_2454454562599937301[210] = 0;
   out_2454454562599937301[211] = 0;
   out_2454454562599937301[212] = 0;
   out_2454454562599937301[213] = 0;
   out_2454454562599937301[214] = 0;
   out_2454454562599937301[215] = 0;
   out_2454454562599937301[216] = 0;
   out_2454454562599937301[217] = 0;
   out_2454454562599937301[218] = 0;
   out_2454454562599937301[219] = 0;
   out_2454454562599937301[220] = 0;
   out_2454454562599937301[221] = 0;
   out_2454454562599937301[222] = 0;
   out_2454454562599937301[223] = 0;
   out_2454454562599937301[224] = 0;
   out_2454454562599937301[225] = 0;
   out_2454454562599937301[226] = 0;
   out_2454454562599937301[227] = 0;
   out_2454454562599937301[228] = 1;
   out_2454454562599937301[229] = 0;
   out_2454454562599937301[230] = 0;
   out_2454454562599937301[231] = 0;
   out_2454454562599937301[232] = 0;
   out_2454454562599937301[233] = 0;
   out_2454454562599937301[234] = 0;
   out_2454454562599937301[235] = 0;
   out_2454454562599937301[236] = 0;
   out_2454454562599937301[237] = 0;
   out_2454454562599937301[238] = 0;
   out_2454454562599937301[239] = 0;
   out_2454454562599937301[240] = 0;
   out_2454454562599937301[241] = 0;
   out_2454454562599937301[242] = 0;
   out_2454454562599937301[243] = 0;
   out_2454454562599937301[244] = 0;
   out_2454454562599937301[245] = 0;
   out_2454454562599937301[246] = 0;
   out_2454454562599937301[247] = 1;
   out_2454454562599937301[248] = 0;
   out_2454454562599937301[249] = 0;
   out_2454454562599937301[250] = 0;
   out_2454454562599937301[251] = 0;
   out_2454454562599937301[252] = 0;
   out_2454454562599937301[253] = 0;
   out_2454454562599937301[254] = 0;
   out_2454454562599937301[255] = 0;
   out_2454454562599937301[256] = 0;
   out_2454454562599937301[257] = 0;
   out_2454454562599937301[258] = 0;
   out_2454454562599937301[259] = 0;
   out_2454454562599937301[260] = 0;
   out_2454454562599937301[261] = 0;
   out_2454454562599937301[262] = 0;
   out_2454454562599937301[263] = 0;
   out_2454454562599937301[264] = 0;
   out_2454454562599937301[265] = 0;
   out_2454454562599937301[266] = 1;
   out_2454454562599937301[267] = 0;
   out_2454454562599937301[268] = 0;
   out_2454454562599937301[269] = 0;
   out_2454454562599937301[270] = 0;
   out_2454454562599937301[271] = 0;
   out_2454454562599937301[272] = 0;
   out_2454454562599937301[273] = 0;
   out_2454454562599937301[274] = 0;
   out_2454454562599937301[275] = 0;
   out_2454454562599937301[276] = 0;
   out_2454454562599937301[277] = 0;
   out_2454454562599937301[278] = 0;
   out_2454454562599937301[279] = 0;
   out_2454454562599937301[280] = 0;
   out_2454454562599937301[281] = 0;
   out_2454454562599937301[282] = 0;
   out_2454454562599937301[283] = 0;
   out_2454454562599937301[284] = 0;
   out_2454454562599937301[285] = 1;
   out_2454454562599937301[286] = 0;
   out_2454454562599937301[287] = 0;
   out_2454454562599937301[288] = 0;
   out_2454454562599937301[289] = 0;
   out_2454454562599937301[290] = 0;
   out_2454454562599937301[291] = 0;
   out_2454454562599937301[292] = 0;
   out_2454454562599937301[293] = 0;
   out_2454454562599937301[294] = 0;
   out_2454454562599937301[295] = 0;
   out_2454454562599937301[296] = 0;
   out_2454454562599937301[297] = 0;
   out_2454454562599937301[298] = 0;
   out_2454454562599937301[299] = 0;
   out_2454454562599937301[300] = 0;
   out_2454454562599937301[301] = 0;
   out_2454454562599937301[302] = 0;
   out_2454454562599937301[303] = 0;
   out_2454454562599937301[304] = 1;
   out_2454454562599937301[305] = 0;
   out_2454454562599937301[306] = 0;
   out_2454454562599937301[307] = 0;
   out_2454454562599937301[308] = 0;
   out_2454454562599937301[309] = 0;
   out_2454454562599937301[310] = 0;
   out_2454454562599937301[311] = 0;
   out_2454454562599937301[312] = 0;
   out_2454454562599937301[313] = 0;
   out_2454454562599937301[314] = 0;
   out_2454454562599937301[315] = 0;
   out_2454454562599937301[316] = 0;
   out_2454454562599937301[317] = 0;
   out_2454454562599937301[318] = 0;
   out_2454454562599937301[319] = 0;
   out_2454454562599937301[320] = 0;
   out_2454454562599937301[321] = 0;
   out_2454454562599937301[322] = 0;
   out_2454454562599937301[323] = 1;
}
void h_4(double *state, double *unused, double *out_5218676648605783165) {
   out_5218676648605783165[0] = state[6] + state[9];
   out_5218676648605783165[1] = state[7] + state[10];
   out_5218676648605783165[2] = state[8] + state[11];
}
void H_4(double *state, double *unused, double *out_4677047314118449752) {
   out_4677047314118449752[0] = 0;
   out_4677047314118449752[1] = 0;
   out_4677047314118449752[2] = 0;
   out_4677047314118449752[3] = 0;
   out_4677047314118449752[4] = 0;
   out_4677047314118449752[5] = 0;
   out_4677047314118449752[6] = 1;
   out_4677047314118449752[7] = 0;
   out_4677047314118449752[8] = 0;
   out_4677047314118449752[9] = 1;
   out_4677047314118449752[10] = 0;
   out_4677047314118449752[11] = 0;
   out_4677047314118449752[12] = 0;
   out_4677047314118449752[13] = 0;
   out_4677047314118449752[14] = 0;
   out_4677047314118449752[15] = 0;
   out_4677047314118449752[16] = 0;
   out_4677047314118449752[17] = 0;
   out_4677047314118449752[18] = 0;
   out_4677047314118449752[19] = 0;
   out_4677047314118449752[20] = 0;
   out_4677047314118449752[21] = 0;
   out_4677047314118449752[22] = 0;
   out_4677047314118449752[23] = 0;
   out_4677047314118449752[24] = 0;
   out_4677047314118449752[25] = 1;
   out_4677047314118449752[26] = 0;
   out_4677047314118449752[27] = 0;
   out_4677047314118449752[28] = 1;
   out_4677047314118449752[29] = 0;
   out_4677047314118449752[30] = 0;
   out_4677047314118449752[31] = 0;
   out_4677047314118449752[32] = 0;
   out_4677047314118449752[33] = 0;
   out_4677047314118449752[34] = 0;
   out_4677047314118449752[35] = 0;
   out_4677047314118449752[36] = 0;
   out_4677047314118449752[37] = 0;
   out_4677047314118449752[38] = 0;
   out_4677047314118449752[39] = 0;
   out_4677047314118449752[40] = 0;
   out_4677047314118449752[41] = 0;
   out_4677047314118449752[42] = 0;
   out_4677047314118449752[43] = 0;
   out_4677047314118449752[44] = 1;
   out_4677047314118449752[45] = 0;
   out_4677047314118449752[46] = 0;
   out_4677047314118449752[47] = 1;
   out_4677047314118449752[48] = 0;
   out_4677047314118449752[49] = 0;
   out_4677047314118449752[50] = 0;
   out_4677047314118449752[51] = 0;
   out_4677047314118449752[52] = 0;
   out_4677047314118449752[53] = 0;
}
void h_10(double *state, double *unused, double *out_2681696510098882066) {
   out_2681696510098882066[0] = 9.8100000000000005*sin(state[1]) - state[4]*state[8] + state[5]*state[7] + state[12] + state[15];
   out_2681696510098882066[1] = -9.8100000000000005*sin(state[0])*cos(state[1]) + state[3]*state[8] - state[5]*state[6] + state[13] + state[16];
   out_2681696510098882066[2] = -9.8100000000000005*cos(state[0])*cos(state[1]) - state[3]*state[7] + state[4]*state[6] + state[14] + state[17];
}
void H_10(double *state, double *unused, double *out_5877655019854627034) {
   out_5877655019854627034[0] = 0;
   out_5877655019854627034[1] = 9.8100000000000005*cos(state[1]);
   out_5877655019854627034[2] = 0;
   out_5877655019854627034[3] = 0;
   out_5877655019854627034[4] = -state[8];
   out_5877655019854627034[5] = state[7];
   out_5877655019854627034[6] = 0;
   out_5877655019854627034[7] = state[5];
   out_5877655019854627034[8] = -state[4];
   out_5877655019854627034[9] = 0;
   out_5877655019854627034[10] = 0;
   out_5877655019854627034[11] = 0;
   out_5877655019854627034[12] = 1;
   out_5877655019854627034[13] = 0;
   out_5877655019854627034[14] = 0;
   out_5877655019854627034[15] = 1;
   out_5877655019854627034[16] = 0;
   out_5877655019854627034[17] = 0;
   out_5877655019854627034[18] = -9.8100000000000005*cos(state[0])*cos(state[1]);
   out_5877655019854627034[19] = 9.8100000000000005*sin(state[0])*sin(state[1]);
   out_5877655019854627034[20] = 0;
   out_5877655019854627034[21] = state[8];
   out_5877655019854627034[22] = 0;
   out_5877655019854627034[23] = -state[6];
   out_5877655019854627034[24] = -state[5];
   out_5877655019854627034[25] = 0;
   out_5877655019854627034[26] = state[3];
   out_5877655019854627034[27] = 0;
   out_5877655019854627034[28] = 0;
   out_5877655019854627034[29] = 0;
   out_5877655019854627034[30] = 0;
   out_5877655019854627034[31] = 1;
   out_5877655019854627034[32] = 0;
   out_5877655019854627034[33] = 0;
   out_5877655019854627034[34] = 1;
   out_5877655019854627034[35] = 0;
   out_5877655019854627034[36] = 9.8100000000000005*sin(state[0])*cos(state[1]);
   out_5877655019854627034[37] = 9.8100000000000005*sin(state[1])*cos(state[0]);
   out_5877655019854627034[38] = 0;
   out_5877655019854627034[39] = -state[7];
   out_5877655019854627034[40] = state[6];
   out_5877655019854627034[41] = 0;
   out_5877655019854627034[42] = state[4];
   out_5877655019854627034[43] = -state[3];
   out_5877655019854627034[44] = 0;
   out_5877655019854627034[45] = 0;
   out_5877655019854627034[46] = 0;
   out_5877655019854627034[47] = 0;
   out_5877655019854627034[48] = 0;
   out_5877655019854627034[49] = 0;
   out_5877655019854627034[50] = 1;
   out_5877655019854627034[51] = 0;
   out_5877655019854627034[52] = 0;
   out_5877655019854627034[53] = 1;
}
void h_13(double *state, double *unused, double *out_5153037807321630626) {
   out_5153037807321630626[0] = state[3];
   out_5153037807321630626[1] = state[4];
   out_5153037807321630626[2] = state[5];
}
void H_13(double *state, double *unused, double *out_7889321139450782553) {
   out_7889321139450782553[0] = 0;
   out_7889321139450782553[1] = 0;
   out_7889321139450782553[2] = 0;
   out_7889321139450782553[3] = 1;
   out_7889321139450782553[4] = 0;
   out_7889321139450782553[5] = 0;
   out_7889321139450782553[6] = 0;
   out_7889321139450782553[7] = 0;
   out_7889321139450782553[8] = 0;
   out_7889321139450782553[9] = 0;
   out_7889321139450782553[10] = 0;
   out_7889321139450782553[11] = 0;
   out_7889321139450782553[12] = 0;
   out_7889321139450782553[13] = 0;
   out_7889321139450782553[14] = 0;
   out_7889321139450782553[15] = 0;
   out_7889321139450782553[16] = 0;
   out_7889321139450782553[17] = 0;
   out_7889321139450782553[18] = 0;
   out_7889321139450782553[19] = 0;
   out_7889321139450782553[20] = 0;
   out_7889321139450782553[21] = 0;
   out_7889321139450782553[22] = 1;
   out_7889321139450782553[23] = 0;
   out_7889321139450782553[24] = 0;
   out_7889321139450782553[25] = 0;
   out_7889321139450782553[26] = 0;
   out_7889321139450782553[27] = 0;
   out_7889321139450782553[28] = 0;
   out_7889321139450782553[29] = 0;
   out_7889321139450782553[30] = 0;
   out_7889321139450782553[31] = 0;
   out_7889321139450782553[32] = 0;
   out_7889321139450782553[33] = 0;
   out_7889321139450782553[34] = 0;
   out_7889321139450782553[35] = 0;
   out_7889321139450782553[36] = 0;
   out_7889321139450782553[37] = 0;
   out_7889321139450782553[38] = 0;
   out_7889321139450782553[39] = 0;
   out_7889321139450782553[40] = 0;
   out_7889321139450782553[41] = 1;
   out_7889321139450782553[42] = 0;
   out_7889321139450782553[43] = 0;
   out_7889321139450782553[44] = 0;
   out_7889321139450782553[45] = 0;
   out_7889321139450782553[46] = 0;
   out_7889321139450782553[47] = 0;
   out_7889321139450782553[48] = 0;
   out_7889321139450782553[49] = 0;
   out_7889321139450782553[50] = 0;
   out_7889321139450782553[51] = 0;
   out_7889321139450782553[52] = 0;
   out_7889321139450782553[53] = 0;
}
void h_14(double *state, double *unused, double *out_1272830316935458012) {
   out_1272830316935458012[0] = state[6];
   out_1272830316935458012[1] = state[7];
   out_1272830316935458012[2] = state[8];
}
void H_14(double *state, double *unused, double *out_8640288170457934281) {
   out_8640288170457934281[0] = 0;
   out_8640288170457934281[1] = 0;
   out_8640288170457934281[2] = 0;
   out_8640288170457934281[3] = 0;
   out_8640288170457934281[4] = 0;
   out_8640288170457934281[5] = 0;
   out_8640288170457934281[6] = 1;
   out_8640288170457934281[7] = 0;
   out_8640288170457934281[8] = 0;
   out_8640288170457934281[9] = 0;
   out_8640288170457934281[10] = 0;
   out_8640288170457934281[11] = 0;
   out_8640288170457934281[12] = 0;
   out_8640288170457934281[13] = 0;
   out_8640288170457934281[14] = 0;
   out_8640288170457934281[15] = 0;
   out_8640288170457934281[16] = 0;
   out_8640288170457934281[17] = 0;
   out_8640288170457934281[18] = 0;
   out_8640288170457934281[19] = 0;
   out_8640288170457934281[20] = 0;
   out_8640288170457934281[21] = 0;
   out_8640288170457934281[22] = 0;
   out_8640288170457934281[23] = 0;
   out_8640288170457934281[24] = 0;
   out_8640288170457934281[25] = 1;
   out_8640288170457934281[26] = 0;
   out_8640288170457934281[27] = 0;
   out_8640288170457934281[28] = 0;
   out_8640288170457934281[29] = 0;
   out_8640288170457934281[30] = 0;
   out_8640288170457934281[31] = 0;
   out_8640288170457934281[32] = 0;
   out_8640288170457934281[33] = 0;
   out_8640288170457934281[34] = 0;
   out_8640288170457934281[35] = 0;
   out_8640288170457934281[36] = 0;
   out_8640288170457934281[37] = 0;
   out_8640288170457934281[38] = 0;
   out_8640288170457934281[39] = 0;
   out_8640288170457934281[40] = 0;
   out_8640288170457934281[41] = 0;
   out_8640288170457934281[42] = 0;
   out_8640288170457934281[43] = 0;
   out_8640288170457934281[44] = 1;
   out_8640288170457934281[45] = 0;
   out_8640288170457934281[46] = 0;
   out_8640288170457934281[47] = 0;
   out_8640288170457934281[48] = 0;
   out_8640288170457934281[49] = 0;
   out_8640288170457934281[50] = 0;
   out_8640288170457934281[51] = 0;
   out_8640288170457934281[52] = 0;
   out_8640288170457934281[53] = 0;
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
void pose_err_fun(double *nom_x, double *delta_x, double *out_8470346886783248030) {
  err_fun(nom_x, delta_x, out_8470346886783248030);
}
void pose_inv_err_fun(double *nom_x, double *true_x, double *out_1853267637689658084) {
  inv_err_fun(nom_x, true_x, out_1853267637689658084);
}
void pose_H_mod_fun(double *state, double *out_3922886312063737145) {
  H_mod_fun(state, out_3922886312063737145);
}
void pose_f_fun(double *state, double dt, double *out_851770336277560373) {
  f_fun(state,  dt, out_851770336277560373);
}
void pose_F_fun(double *state, double dt, double *out_2454454562599937301) {
  F_fun(state,  dt, out_2454454562599937301);
}
void pose_h_4(double *state, double *unused, double *out_5218676648605783165) {
  h_4(state, unused, out_5218676648605783165);
}
void pose_H_4(double *state, double *unused, double *out_4677047314118449752) {
  H_4(state, unused, out_4677047314118449752);
}
void pose_h_10(double *state, double *unused, double *out_2681696510098882066) {
  h_10(state, unused, out_2681696510098882066);
}
void pose_H_10(double *state, double *unused, double *out_5877655019854627034) {
  H_10(state, unused, out_5877655019854627034);
}
void pose_h_13(double *state, double *unused, double *out_5153037807321630626) {
  h_13(state, unused, out_5153037807321630626);
}
void pose_H_13(double *state, double *unused, double *out_7889321139450782553) {
  H_13(state, unused, out_7889321139450782553);
}
void pose_h_14(double *state, double *unused, double *out_1272830316935458012) {
  h_14(state, unused, out_1272830316935458012);
}
void pose_H_14(double *state, double *unused, double *out_8640288170457934281) {
  H_14(state, unused, out_8640288170457934281);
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
