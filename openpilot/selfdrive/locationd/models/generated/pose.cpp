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
void err_fun(double *nom_x, double *delta_x, double *out_8198574160592725610) {
   out_8198574160592725610[0] = delta_x[0] + nom_x[0];
   out_8198574160592725610[1] = delta_x[1] + nom_x[1];
   out_8198574160592725610[2] = delta_x[2] + nom_x[2];
   out_8198574160592725610[3] = delta_x[3] + nom_x[3];
   out_8198574160592725610[4] = delta_x[4] + nom_x[4];
   out_8198574160592725610[5] = delta_x[5] + nom_x[5];
   out_8198574160592725610[6] = delta_x[6] + nom_x[6];
   out_8198574160592725610[7] = delta_x[7] + nom_x[7];
   out_8198574160592725610[8] = delta_x[8] + nom_x[8];
   out_8198574160592725610[9] = delta_x[9] + nom_x[9];
   out_8198574160592725610[10] = delta_x[10] + nom_x[10];
   out_8198574160592725610[11] = delta_x[11] + nom_x[11];
   out_8198574160592725610[12] = delta_x[12] + nom_x[12];
   out_8198574160592725610[13] = delta_x[13] + nom_x[13];
   out_8198574160592725610[14] = delta_x[14] + nom_x[14];
   out_8198574160592725610[15] = delta_x[15] + nom_x[15];
   out_8198574160592725610[16] = delta_x[16] + nom_x[16];
   out_8198574160592725610[17] = delta_x[17] + nom_x[17];
}
void inv_err_fun(double *nom_x, double *true_x, double *out_2192469049641139964) {
   out_2192469049641139964[0] = -nom_x[0] + true_x[0];
   out_2192469049641139964[1] = -nom_x[1] + true_x[1];
   out_2192469049641139964[2] = -nom_x[2] + true_x[2];
   out_2192469049641139964[3] = -nom_x[3] + true_x[3];
   out_2192469049641139964[4] = -nom_x[4] + true_x[4];
   out_2192469049641139964[5] = -nom_x[5] + true_x[5];
   out_2192469049641139964[6] = -nom_x[6] + true_x[6];
   out_2192469049641139964[7] = -nom_x[7] + true_x[7];
   out_2192469049641139964[8] = -nom_x[8] + true_x[8];
   out_2192469049641139964[9] = -nom_x[9] + true_x[9];
   out_2192469049641139964[10] = -nom_x[10] + true_x[10];
   out_2192469049641139964[11] = -nom_x[11] + true_x[11];
   out_2192469049641139964[12] = -nom_x[12] + true_x[12];
   out_2192469049641139964[13] = -nom_x[13] + true_x[13];
   out_2192469049641139964[14] = -nom_x[14] + true_x[14];
   out_2192469049641139964[15] = -nom_x[15] + true_x[15];
   out_2192469049641139964[16] = -nom_x[16] + true_x[16];
   out_2192469049641139964[17] = -nom_x[17] + true_x[17];
}
void H_mod_fun(double *state, double *out_705623894968348114) {
   out_705623894968348114[0] = 1.0;
   out_705623894968348114[1] = 0.0;
   out_705623894968348114[2] = 0.0;
   out_705623894968348114[3] = 0.0;
   out_705623894968348114[4] = 0.0;
   out_705623894968348114[5] = 0.0;
   out_705623894968348114[6] = 0.0;
   out_705623894968348114[7] = 0.0;
   out_705623894968348114[8] = 0.0;
   out_705623894968348114[9] = 0.0;
   out_705623894968348114[10] = 0.0;
   out_705623894968348114[11] = 0.0;
   out_705623894968348114[12] = 0.0;
   out_705623894968348114[13] = 0.0;
   out_705623894968348114[14] = 0.0;
   out_705623894968348114[15] = 0.0;
   out_705623894968348114[16] = 0.0;
   out_705623894968348114[17] = 0.0;
   out_705623894968348114[18] = 0.0;
   out_705623894968348114[19] = 1.0;
   out_705623894968348114[20] = 0.0;
   out_705623894968348114[21] = 0.0;
   out_705623894968348114[22] = 0.0;
   out_705623894968348114[23] = 0.0;
   out_705623894968348114[24] = 0.0;
   out_705623894968348114[25] = 0.0;
   out_705623894968348114[26] = 0.0;
   out_705623894968348114[27] = 0.0;
   out_705623894968348114[28] = 0.0;
   out_705623894968348114[29] = 0.0;
   out_705623894968348114[30] = 0.0;
   out_705623894968348114[31] = 0.0;
   out_705623894968348114[32] = 0.0;
   out_705623894968348114[33] = 0.0;
   out_705623894968348114[34] = 0.0;
   out_705623894968348114[35] = 0.0;
   out_705623894968348114[36] = 0.0;
   out_705623894968348114[37] = 0.0;
   out_705623894968348114[38] = 1.0;
   out_705623894968348114[39] = 0.0;
   out_705623894968348114[40] = 0.0;
   out_705623894968348114[41] = 0.0;
   out_705623894968348114[42] = 0.0;
   out_705623894968348114[43] = 0.0;
   out_705623894968348114[44] = 0.0;
   out_705623894968348114[45] = 0.0;
   out_705623894968348114[46] = 0.0;
   out_705623894968348114[47] = 0.0;
   out_705623894968348114[48] = 0.0;
   out_705623894968348114[49] = 0.0;
   out_705623894968348114[50] = 0.0;
   out_705623894968348114[51] = 0.0;
   out_705623894968348114[52] = 0.0;
   out_705623894968348114[53] = 0.0;
   out_705623894968348114[54] = 0.0;
   out_705623894968348114[55] = 0.0;
   out_705623894968348114[56] = 0.0;
   out_705623894968348114[57] = 1.0;
   out_705623894968348114[58] = 0.0;
   out_705623894968348114[59] = 0.0;
   out_705623894968348114[60] = 0.0;
   out_705623894968348114[61] = 0.0;
   out_705623894968348114[62] = 0.0;
   out_705623894968348114[63] = 0.0;
   out_705623894968348114[64] = 0.0;
   out_705623894968348114[65] = 0.0;
   out_705623894968348114[66] = 0.0;
   out_705623894968348114[67] = 0.0;
   out_705623894968348114[68] = 0.0;
   out_705623894968348114[69] = 0.0;
   out_705623894968348114[70] = 0.0;
   out_705623894968348114[71] = 0.0;
   out_705623894968348114[72] = 0.0;
   out_705623894968348114[73] = 0.0;
   out_705623894968348114[74] = 0.0;
   out_705623894968348114[75] = 0.0;
   out_705623894968348114[76] = 1.0;
   out_705623894968348114[77] = 0.0;
   out_705623894968348114[78] = 0.0;
   out_705623894968348114[79] = 0.0;
   out_705623894968348114[80] = 0.0;
   out_705623894968348114[81] = 0.0;
   out_705623894968348114[82] = 0.0;
   out_705623894968348114[83] = 0.0;
   out_705623894968348114[84] = 0.0;
   out_705623894968348114[85] = 0.0;
   out_705623894968348114[86] = 0.0;
   out_705623894968348114[87] = 0.0;
   out_705623894968348114[88] = 0.0;
   out_705623894968348114[89] = 0.0;
   out_705623894968348114[90] = 0.0;
   out_705623894968348114[91] = 0.0;
   out_705623894968348114[92] = 0.0;
   out_705623894968348114[93] = 0.0;
   out_705623894968348114[94] = 0.0;
   out_705623894968348114[95] = 1.0;
   out_705623894968348114[96] = 0.0;
   out_705623894968348114[97] = 0.0;
   out_705623894968348114[98] = 0.0;
   out_705623894968348114[99] = 0.0;
   out_705623894968348114[100] = 0.0;
   out_705623894968348114[101] = 0.0;
   out_705623894968348114[102] = 0.0;
   out_705623894968348114[103] = 0.0;
   out_705623894968348114[104] = 0.0;
   out_705623894968348114[105] = 0.0;
   out_705623894968348114[106] = 0.0;
   out_705623894968348114[107] = 0.0;
   out_705623894968348114[108] = 0.0;
   out_705623894968348114[109] = 0.0;
   out_705623894968348114[110] = 0.0;
   out_705623894968348114[111] = 0.0;
   out_705623894968348114[112] = 0.0;
   out_705623894968348114[113] = 0.0;
   out_705623894968348114[114] = 1.0;
   out_705623894968348114[115] = 0.0;
   out_705623894968348114[116] = 0.0;
   out_705623894968348114[117] = 0.0;
   out_705623894968348114[118] = 0.0;
   out_705623894968348114[119] = 0.0;
   out_705623894968348114[120] = 0.0;
   out_705623894968348114[121] = 0.0;
   out_705623894968348114[122] = 0.0;
   out_705623894968348114[123] = 0.0;
   out_705623894968348114[124] = 0.0;
   out_705623894968348114[125] = 0.0;
   out_705623894968348114[126] = 0.0;
   out_705623894968348114[127] = 0.0;
   out_705623894968348114[128] = 0.0;
   out_705623894968348114[129] = 0.0;
   out_705623894968348114[130] = 0.0;
   out_705623894968348114[131] = 0.0;
   out_705623894968348114[132] = 0.0;
   out_705623894968348114[133] = 1.0;
   out_705623894968348114[134] = 0.0;
   out_705623894968348114[135] = 0.0;
   out_705623894968348114[136] = 0.0;
   out_705623894968348114[137] = 0.0;
   out_705623894968348114[138] = 0.0;
   out_705623894968348114[139] = 0.0;
   out_705623894968348114[140] = 0.0;
   out_705623894968348114[141] = 0.0;
   out_705623894968348114[142] = 0.0;
   out_705623894968348114[143] = 0.0;
   out_705623894968348114[144] = 0.0;
   out_705623894968348114[145] = 0.0;
   out_705623894968348114[146] = 0.0;
   out_705623894968348114[147] = 0.0;
   out_705623894968348114[148] = 0.0;
   out_705623894968348114[149] = 0.0;
   out_705623894968348114[150] = 0.0;
   out_705623894968348114[151] = 0.0;
   out_705623894968348114[152] = 1.0;
   out_705623894968348114[153] = 0.0;
   out_705623894968348114[154] = 0.0;
   out_705623894968348114[155] = 0.0;
   out_705623894968348114[156] = 0.0;
   out_705623894968348114[157] = 0.0;
   out_705623894968348114[158] = 0.0;
   out_705623894968348114[159] = 0.0;
   out_705623894968348114[160] = 0.0;
   out_705623894968348114[161] = 0.0;
   out_705623894968348114[162] = 0.0;
   out_705623894968348114[163] = 0.0;
   out_705623894968348114[164] = 0.0;
   out_705623894968348114[165] = 0.0;
   out_705623894968348114[166] = 0.0;
   out_705623894968348114[167] = 0.0;
   out_705623894968348114[168] = 0.0;
   out_705623894968348114[169] = 0.0;
   out_705623894968348114[170] = 0.0;
   out_705623894968348114[171] = 1.0;
   out_705623894968348114[172] = 0.0;
   out_705623894968348114[173] = 0.0;
   out_705623894968348114[174] = 0.0;
   out_705623894968348114[175] = 0.0;
   out_705623894968348114[176] = 0.0;
   out_705623894968348114[177] = 0.0;
   out_705623894968348114[178] = 0.0;
   out_705623894968348114[179] = 0.0;
   out_705623894968348114[180] = 0.0;
   out_705623894968348114[181] = 0.0;
   out_705623894968348114[182] = 0.0;
   out_705623894968348114[183] = 0.0;
   out_705623894968348114[184] = 0.0;
   out_705623894968348114[185] = 0.0;
   out_705623894968348114[186] = 0.0;
   out_705623894968348114[187] = 0.0;
   out_705623894968348114[188] = 0.0;
   out_705623894968348114[189] = 0.0;
   out_705623894968348114[190] = 1.0;
   out_705623894968348114[191] = 0.0;
   out_705623894968348114[192] = 0.0;
   out_705623894968348114[193] = 0.0;
   out_705623894968348114[194] = 0.0;
   out_705623894968348114[195] = 0.0;
   out_705623894968348114[196] = 0.0;
   out_705623894968348114[197] = 0.0;
   out_705623894968348114[198] = 0.0;
   out_705623894968348114[199] = 0.0;
   out_705623894968348114[200] = 0.0;
   out_705623894968348114[201] = 0.0;
   out_705623894968348114[202] = 0.0;
   out_705623894968348114[203] = 0.0;
   out_705623894968348114[204] = 0.0;
   out_705623894968348114[205] = 0.0;
   out_705623894968348114[206] = 0.0;
   out_705623894968348114[207] = 0.0;
   out_705623894968348114[208] = 0.0;
   out_705623894968348114[209] = 1.0;
   out_705623894968348114[210] = 0.0;
   out_705623894968348114[211] = 0.0;
   out_705623894968348114[212] = 0.0;
   out_705623894968348114[213] = 0.0;
   out_705623894968348114[214] = 0.0;
   out_705623894968348114[215] = 0.0;
   out_705623894968348114[216] = 0.0;
   out_705623894968348114[217] = 0.0;
   out_705623894968348114[218] = 0.0;
   out_705623894968348114[219] = 0.0;
   out_705623894968348114[220] = 0.0;
   out_705623894968348114[221] = 0.0;
   out_705623894968348114[222] = 0.0;
   out_705623894968348114[223] = 0.0;
   out_705623894968348114[224] = 0.0;
   out_705623894968348114[225] = 0.0;
   out_705623894968348114[226] = 0.0;
   out_705623894968348114[227] = 0.0;
   out_705623894968348114[228] = 1.0;
   out_705623894968348114[229] = 0.0;
   out_705623894968348114[230] = 0.0;
   out_705623894968348114[231] = 0.0;
   out_705623894968348114[232] = 0.0;
   out_705623894968348114[233] = 0.0;
   out_705623894968348114[234] = 0.0;
   out_705623894968348114[235] = 0.0;
   out_705623894968348114[236] = 0.0;
   out_705623894968348114[237] = 0.0;
   out_705623894968348114[238] = 0.0;
   out_705623894968348114[239] = 0.0;
   out_705623894968348114[240] = 0.0;
   out_705623894968348114[241] = 0.0;
   out_705623894968348114[242] = 0.0;
   out_705623894968348114[243] = 0.0;
   out_705623894968348114[244] = 0.0;
   out_705623894968348114[245] = 0.0;
   out_705623894968348114[246] = 0.0;
   out_705623894968348114[247] = 1.0;
   out_705623894968348114[248] = 0.0;
   out_705623894968348114[249] = 0.0;
   out_705623894968348114[250] = 0.0;
   out_705623894968348114[251] = 0.0;
   out_705623894968348114[252] = 0.0;
   out_705623894968348114[253] = 0.0;
   out_705623894968348114[254] = 0.0;
   out_705623894968348114[255] = 0.0;
   out_705623894968348114[256] = 0.0;
   out_705623894968348114[257] = 0.0;
   out_705623894968348114[258] = 0.0;
   out_705623894968348114[259] = 0.0;
   out_705623894968348114[260] = 0.0;
   out_705623894968348114[261] = 0.0;
   out_705623894968348114[262] = 0.0;
   out_705623894968348114[263] = 0.0;
   out_705623894968348114[264] = 0.0;
   out_705623894968348114[265] = 0.0;
   out_705623894968348114[266] = 1.0;
   out_705623894968348114[267] = 0.0;
   out_705623894968348114[268] = 0.0;
   out_705623894968348114[269] = 0.0;
   out_705623894968348114[270] = 0.0;
   out_705623894968348114[271] = 0.0;
   out_705623894968348114[272] = 0.0;
   out_705623894968348114[273] = 0.0;
   out_705623894968348114[274] = 0.0;
   out_705623894968348114[275] = 0.0;
   out_705623894968348114[276] = 0.0;
   out_705623894968348114[277] = 0.0;
   out_705623894968348114[278] = 0.0;
   out_705623894968348114[279] = 0.0;
   out_705623894968348114[280] = 0.0;
   out_705623894968348114[281] = 0.0;
   out_705623894968348114[282] = 0.0;
   out_705623894968348114[283] = 0.0;
   out_705623894968348114[284] = 0.0;
   out_705623894968348114[285] = 1.0;
   out_705623894968348114[286] = 0.0;
   out_705623894968348114[287] = 0.0;
   out_705623894968348114[288] = 0.0;
   out_705623894968348114[289] = 0.0;
   out_705623894968348114[290] = 0.0;
   out_705623894968348114[291] = 0.0;
   out_705623894968348114[292] = 0.0;
   out_705623894968348114[293] = 0.0;
   out_705623894968348114[294] = 0.0;
   out_705623894968348114[295] = 0.0;
   out_705623894968348114[296] = 0.0;
   out_705623894968348114[297] = 0.0;
   out_705623894968348114[298] = 0.0;
   out_705623894968348114[299] = 0.0;
   out_705623894968348114[300] = 0.0;
   out_705623894968348114[301] = 0.0;
   out_705623894968348114[302] = 0.0;
   out_705623894968348114[303] = 0.0;
   out_705623894968348114[304] = 1.0;
   out_705623894968348114[305] = 0.0;
   out_705623894968348114[306] = 0.0;
   out_705623894968348114[307] = 0.0;
   out_705623894968348114[308] = 0.0;
   out_705623894968348114[309] = 0.0;
   out_705623894968348114[310] = 0.0;
   out_705623894968348114[311] = 0.0;
   out_705623894968348114[312] = 0.0;
   out_705623894968348114[313] = 0.0;
   out_705623894968348114[314] = 0.0;
   out_705623894968348114[315] = 0.0;
   out_705623894968348114[316] = 0.0;
   out_705623894968348114[317] = 0.0;
   out_705623894968348114[318] = 0.0;
   out_705623894968348114[319] = 0.0;
   out_705623894968348114[320] = 0.0;
   out_705623894968348114[321] = 0.0;
   out_705623894968348114[322] = 0.0;
   out_705623894968348114[323] = 1.0;
}
void f_fun(double *state, double dt, double *out_5534791010974704998) {
   out_5534791010974704998[0] = atan2((sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) + cos(dt*state[6])*cos(dt*state[8]))*sin(state[0])*cos(state[1]) - (sin(dt*state[6])*sin(dt*state[7])*cos(dt*state[8]) - sin(dt*state[8])*cos(dt*state[6]))*sin(state[1]) + sin(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), -(sin(dt*state[6])*sin(dt*state[8]) + sin(dt*state[7])*cos(dt*state[6])*cos(dt*state[8]))*sin(state[1]) + (-sin(dt*state[6])*cos(dt*state[8]) + sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*sin(state[0])*cos(state[1]) + cos(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]));
   out_5534791010974704998[1] = asin(sin(dt*state[7])*cos(state[0])*cos(state[1]) - sin(dt*state[8])*sin(state[0])*cos(dt*state[7])*cos(state[1]) + sin(state[1])*cos(dt*state[7])*cos(dt*state[8]));
   out_5534791010974704998[2] = atan2(-(-sin(state[0])*cos(state[2]) + sin(state[1])*sin(state[2])*cos(state[0]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*sin(state[2]) + cos(state[0])*cos(state[2]))*sin(dt*state[8])*cos(dt*state[7]) + sin(state[2])*cos(dt*state[7])*cos(dt*state[8])*cos(state[1]), -(sin(state[0])*sin(state[2]) + sin(state[1])*cos(state[0])*cos(state[2]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*sin(dt*state[8])*cos(dt*state[7]) + cos(dt*state[7])*cos(dt*state[8])*cos(state[1])*cos(state[2]));
   out_5534791010974704998[3] = dt*state[12] + state[3];
   out_5534791010974704998[4] = dt*state[13] + state[4];
   out_5534791010974704998[5] = dt*state[14] + state[5];
   out_5534791010974704998[6] = state[6];
   out_5534791010974704998[7] = state[7];
   out_5534791010974704998[8] = state[8];
   out_5534791010974704998[9] = state[9];
   out_5534791010974704998[10] = state[10];
   out_5534791010974704998[11] = state[11];
   out_5534791010974704998[12] = state[12];
   out_5534791010974704998[13] = state[13];
   out_5534791010974704998[14] = state[14];
   out_5534791010974704998[15] = state[15];
   out_5534791010974704998[16] = state[16];
   out_5534791010974704998[17] = state[17];
}
void F_fun(double *state, double dt, double *out_437538921835911774) {
   out_437538921835911774[0] = ((-sin(dt*state[6])*cos(dt*state[8]) + sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*cos(state[0])*cos(state[1]) - sin(state[0])*cos(dt*state[6])*cos(dt*state[7])*cos(state[1]))*(-(sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) + cos(dt*state[6])*cos(dt*state[8]))*sin(state[0])*cos(state[1]) + (sin(dt*state[6])*sin(dt*state[7])*cos(dt*state[8]) - sin(dt*state[8])*cos(dt*state[6]))*sin(state[1]) - sin(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]))/(pow(-(sin(dt*state[6])*sin(dt*state[8]) + sin(dt*state[7])*cos(dt*state[6])*cos(dt*state[8]))*sin(state[1]) + (-sin(dt*state[6])*cos(dt*state[8]) + sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*sin(state[0])*cos(state[1]) + cos(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2) + pow((sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) + cos(dt*state[6])*cos(dt*state[8]))*sin(state[0])*cos(state[1]) - (sin(dt*state[6])*sin(dt*state[7])*cos(dt*state[8]) - sin(dt*state[8])*cos(dt*state[6]))*sin(state[1]) + sin(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2)) + ((sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) + cos(dt*state[6])*cos(dt*state[8]))*cos(state[0])*cos(state[1]) - sin(dt*state[6])*sin(state[0])*cos(dt*state[7])*cos(state[1]))*(-(sin(dt*state[6])*sin(dt*state[8]) + sin(dt*state[7])*cos(dt*state[6])*cos(dt*state[8]))*sin(state[1]) + (-sin(dt*state[6])*cos(dt*state[8]) + sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*sin(state[0])*cos(state[1]) + cos(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]))/(pow(-(sin(dt*state[6])*sin(dt*state[8]) + sin(dt*state[7])*cos(dt*state[6])*cos(dt*state[8]))*sin(state[1]) + (-sin(dt*state[6])*cos(dt*state[8]) + sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*sin(state[0])*cos(state[1]) + cos(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2) + pow((sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) + cos(dt*state[6])*cos(dt*state[8]))*sin(state[0])*cos(state[1]) - (sin(dt*state[6])*sin(dt*state[7])*cos(dt*state[8]) - sin(dt*state[8])*cos(dt*state[6]))*sin(state[1]) + sin(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2));
   out_437538921835911774[1] = ((-sin(dt*state[6])*sin(dt*state[8]) - sin(dt*state[7])*cos(dt*state[6])*cos(dt*state[8]))*cos(state[1]) - (-sin(dt*state[6])*cos(dt*state[8]) + sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*sin(state[0])*sin(state[1]) - sin(state[1])*cos(dt*state[6])*cos(dt*state[7])*cos(state[0]))*(-(sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) + cos(dt*state[6])*cos(dt*state[8]))*sin(state[0])*cos(state[1]) + (sin(dt*state[6])*sin(dt*state[7])*cos(dt*state[8]) - sin(dt*state[8])*cos(dt*state[6]))*sin(state[1]) - sin(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]))/(pow(-(sin(dt*state[6])*sin(dt*state[8]) + sin(dt*state[7])*cos(dt*state[6])*cos(dt*state[8]))*sin(state[1]) + (-sin(dt*state[6])*cos(dt*state[8]) + sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*sin(state[0])*cos(state[1]) + cos(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2) + pow((sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) + cos(dt*state[6])*cos(dt*state[8]))*sin(state[0])*cos(state[1]) - (sin(dt*state[6])*sin(dt*state[7])*cos(dt*state[8]) - sin(dt*state[8])*cos(dt*state[6]))*sin(state[1]) + sin(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2)) + (-(sin(dt*state[6])*sin(dt*state[8]) + sin(dt*state[7])*cos(dt*state[6])*cos(dt*state[8]))*sin(state[1]) + (-sin(dt*state[6])*cos(dt*state[8]) + sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*sin(state[0])*cos(state[1]) + cos(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]))*(-(sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) + cos(dt*state[6])*cos(dt*state[8]))*sin(state[0])*sin(state[1]) + (-sin(dt*state[6])*sin(dt*state[7])*cos(dt*state[8]) + sin(dt*state[8])*cos(dt*state[6]))*cos(state[1]) - sin(dt*state[6])*sin(state[1])*cos(dt*state[7])*cos(state[0]))/(pow(-(sin(dt*state[6])*sin(dt*state[8]) + sin(dt*state[7])*cos(dt*state[6])*cos(dt*state[8]))*sin(state[1]) + (-sin(dt*state[6])*cos(dt*state[8]) + sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*sin(state[0])*cos(state[1]) + cos(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2) + pow((sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) + cos(dt*state[6])*cos(dt*state[8]))*sin(state[0])*cos(state[1]) - (sin(dt*state[6])*sin(dt*state[7])*cos(dt*state[8]) - sin(dt*state[8])*cos(dt*state[6]))*sin(state[1]) + sin(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2));
   out_437538921835911774[2] = 0;
   out_437538921835911774[3] = 0;
   out_437538921835911774[4] = 0;
   out_437538921835911774[5] = 0;
   out_437538921835911774[6] = (-(sin(dt*state[6])*sin(dt*state[8]) + sin(dt*state[7])*cos(dt*state[6])*cos(dt*state[8]))*sin(state[1]) + (-sin(dt*state[6])*cos(dt*state[8]) + sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*sin(state[0])*cos(state[1]) + cos(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]))*(dt*cos(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]) + (-dt*sin(dt*state[6])*sin(dt*state[8]) - dt*sin(dt*state[7])*cos(dt*state[6])*cos(dt*state[8]))*sin(state[1]) + (-dt*sin(dt*state[6])*cos(dt*state[8]) + dt*sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*sin(state[0])*cos(state[1]))/(pow(-(sin(dt*state[6])*sin(dt*state[8]) + sin(dt*state[7])*cos(dt*state[6])*cos(dt*state[8]))*sin(state[1]) + (-sin(dt*state[6])*cos(dt*state[8]) + sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*sin(state[0])*cos(state[1]) + cos(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2) + pow((sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) + cos(dt*state[6])*cos(dt*state[8]))*sin(state[0])*cos(state[1]) - (sin(dt*state[6])*sin(dt*state[7])*cos(dt*state[8]) - sin(dt*state[8])*cos(dt*state[6]))*sin(state[1]) + sin(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2)) + (-(sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) + cos(dt*state[6])*cos(dt*state[8]))*sin(state[0])*cos(state[1]) + (sin(dt*state[6])*sin(dt*state[7])*cos(dt*state[8]) - sin(dt*state[8])*cos(dt*state[6]))*sin(state[1]) - sin(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]))*(-dt*sin(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]) + (-dt*sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) - dt*cos(dt*state[6])*cos(dt*state[8]))*sin(state[0])*cos(state[1]) + (dt*sin(dt*state[6])*sin(dt*state[7])*cos(dt*state[8]) - dt*sin(dt*state[8])*cos(dt*state[6]))*sin(state[1]))/(pow(-(sin(dt*state[6])*sin(dt*state[8]) + sin(dt*state[7])*cos(dt*state[6])*cos(dt*state[8]))*sin(state[1]) + (-sin(dt*state[6])*cos(dt*state[8]) + sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*sin(state[0])*cos(state[1]) + cos(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2) + pow((sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) + cos(dt*state[6])*cos(dt*state[8]))*sin(state[0])*cos(state[1]) - (sin(dt*state[6])*sin(dt*state[7])*cos(dt*state[8]) - sin(dt*state[8])*cos(dt*state[6]))*sin(state[1]) + sin(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2));
   out_437538921835911774[7] = (-(sin(dt*state[6])*sin(dt*state[8]) + sin(dt*state[7])*cos(dt*state[6])*cos(dt*state[8]))*sin(state[1]) + (-sin(dt*state[6])*cos(dt*state[8]) + sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*sin(state[0])*cos(state[1]) + cos(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]))*(-dt*sin(dt*state[6])*sin(dt*state[7])*cos(state[0])*cos(state[1]) + dt*sin(dt*state[6])*sin(dt*state[8])*sin(state[0])*cos(dt*state[7])*cos(state[1]) - dt*sin(dt*state[6])*sin(state[1])*cos(dt*state[7])*cos(dt*state[8]))/(pow(-(sin(dt*state[6])*sin(dt*state[8]) + sin(dt*state[7])*cos(dt*state[6])*cos(dt*state[8]))*sin(state[1]) + (-sin(dt*state[6])*cos(dt*state[8]) + sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*sin(state[0])*cos(state[1]) + cos(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2) + pow((sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) + cos(dt*state[6])*cos(dt*state[8]))*sin(state[0])*cos(state[1]) - (sin(dt*state[6])*sin(dt*state[7])*cos(dt*state[8]) - sin(dt*state[8])*cos(dt*state[6]))*sin(state[1]) + sin(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2)) + (-(sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) + cos(dt*state[6])*cos(dt*state[8]))*sin(state[0])*cos(state[1]) + (sin(dt*state[6])*sin(dt*state[7])*cos(dt*state[8]) - sin(dt*state[8])*cos(dt*state[6]))*sin(state[1]) - sin(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]))*(-dt*sin(dt*state[7])*cos(dt*state[6])*cos(state[0])*cos(state[1]) + dt*sin(dt*state[8])*sin(state[0])*cos(dt*state[6])*cos(dt*state[7])*cos(state[1]) - dt*sin(state[1])*cos(dt*state[6])*cos(dt*state[7])*cos(dt*state[8]))/(pow(-(sin(dt*state[6])*sin(dt*state[8]) + sin(dt*state[7])*cos(dt*state[6])*cos(dt*state[8]))*sin(state[1]) + (-sin(dt*state[6])*cos(dt*state[8]) + sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*sin(state[0])*cos(state[1]) + cos(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2) + pow((sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) + cos(dt*state[6])*cos(dt*state[8]))*sin(state[0])*cos(state[1]) - (sin(dt*state[6])*sin(dt*state[7])*cos(dt*state[8]) - sin(dt*state[8])*cos(dt*state[6]))*sin(state[1]) + sin(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2));
   out_437538921835911774[8] = ((dt*sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) + dt*cos(dt*state[6])*cos(dt*state[8]))*sin(state[1]) + (dt*sin(dt*state[6])*sin(dt*state[7])*cos(dt*state[8]) - dt*sin(dt*state[8])*cos(dt*state[6]))*sin(state[0])*cos(state[1]))*(-(sin(dt*state[6])*sin(dt*state[8]) + sin(dt*state[7])*cos(dt*state[6])*cos(dt*state[8]))*sin(state[1]) + (-sin(dt*state[6])*cos(dt*state[8]) + sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*sin(state[0])*cos(state[1]) + cos(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]))/(pow(-(sin(dt*state[6])*sin(dt*state[8]) + sin(dt*state[7])*cos(dt*state[6])*cos(dt*state[8]))*sin(state[1]) + (-sin(dt*state[6])*cos(dt*state[8]) + sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*sin(state[0])*cos(state[1]) + cos(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2) + pow((sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) + cos(dt*state[6])*cos(dt*state[8]))*sin(state[0])*cos(state[1]) - (sin(dt*state[6])*sin(dt*state[7])*cos(dt*state[8]) - sin(dt*state[8])*cos(dt*state[6]))*sin(state[1]) + sin(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2)) + ((dt*sin(dt*state[6])*sin(dt*state[8]) + dt*sin(dt*state[7])*cos(dt*state[6])*cos(dt*state[8]))*sin(state[0])*cos(state[1]) + (-dt*sin(dt*state[6])*cos(dt*state[8]) + dt*sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*sin(state[1]))*(-(sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) + cos(dt*state[6])*cos(dt*state[8]))*sin(state[0])*cos(state[1]) + (sin(dt*state[6])*sin(dt*state[7])*cos(dt*state[8]) - sin(dt*state[8])*cos(dt*state[6]))*sin(state[1]) - sin(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]))/(pow(-(sin(dt*state[6])*sin(dt*state[8]) + sin(dt*state[7])*cos(dt*state[6])*cos(dt*state[8]))*sin(state[1]) + (-sin(dt*state[6])*cos(dt*state[8]) + sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*sin(state[0])*cos(state[1]) + cos(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2) + pow((sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) + cos(dt*state[6])*cos(dt*state[8]))*sin(state[0])*cos(state[1]) - (sin(dt*state[6])*sin(dt*state[7])*cos(dt*state[8]) - sin(dt*state[8])*cos(dt*state[6]))*sin(state[1]) + sin(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2));
   out_437538921835911774[9] = 0;
   out_437538921835911774[10] = 0;
   out_437538921835911774[11] = 0;
   out_437538921835911774[12] = 0;
   out_437538921835911774[13] = 0;
   out_437538921835911774[14] = 0;
   out_437538921835911774[15] = 0;
   out_437538921835911774[16] = 0;
   out_437538921835911774[17] = 0;
   out_437538921835911774[18] = (-sin(dt*state[7])*sin(state[0])*cos(state[1]) - sin(dt*state[8])*cos(dt*state[7])*cos(state[0])*cos(state[1]))/sqrt(1 - pow(sin(dt*state[7])*cos(state[0])*cos(state[1]) - sin(dt*state[8])*sin(state[0])*cos(dt*state[7])*cos(state[1]) + sin(state[1])*cos(dt*state[7])*cos(dt*state[8]), 2));
   out_437538921835911774[19] = (-sin(dt*state[7])*sin(state[1])*cos(state[0]) + sin(dt*state[8])*sin(state[0])*sin(state[1])*cos(dt*state[7]) + cos(dt*state[7])*cos(dt*state[8])*cos(state[1]))/sqrt(1 - pow(sin(dt*state[7])*cos(state[0])*cos(state[1]) - sin(dt*state[8])*sin(state[0])*cos(dt*state[7])*cos(state[1]) + sin(state[1])*cos(dt*state[7])*cos(dt*state[8]), 2));
   out_437538921835911774[20] = 0;
   out_437538921835911774[21] = 0;
   out_437538921835911774[22] = 0;
   out_437538921835911774[23] = 0;
   out_437538921835911774[24] = 0;
   out_437538921835911774[25] = (dt*sin(dt*state[7])*sin(dt*state[8])*sin(state[0])*cos(state[1]) - dt*sin(dt*state[7])*sin(state[1])*cos(dt*state[8]) + dt*cos(dt*state[7])*cos(state[0])*cos(state[1]))/sqrt(1 - pow(sin(dt*state[7])*cos(state[0])*cos(state[1]) - sin(dt*state[8])*sin(state[0])*cos(dt*state[7])*cos(state[1]) + sin(state[1])*cos(dt*state[7])*cos(dt*state[8]), 2));
   out_437538921835911774[26] = (-dt*sin(dt*state[8])*sin(state[1])*cos(dt*state[7]) - dt*sin(state[0])*cos(dt*state[7])*cos(dt*state[8])*cos(state[1]))/sqrt(1 - pow(sin(dt*state[7])*cos(state[0])*cos(state[1]) - sin(dt*state[8])*sin(state[0])*cos(dt*state[7])*cos(state[1]) + sin(state[1])*cos(dt*state[7])*cos(dt*state[8]), 2));
   out_437538921835911774[27] = 0;
   out_437538921835911774[28] = 0;
   out_437538921835911774[29] = 0;
   out_437538921835911774[30] = 0;
   out_437538921835911774[31] = 0;
   out_437538921835911774[32] = 0;
   out_437538921835911774[33] = 0;
   out_437538921835911774[34] = 0;
   out_437538921835911774[35] = 0;
   out_437538921835911774[36] = ((sin(state[0])*sin(state[2]) + sin(state[1])*cos(state[0])*cos(state[2]))*sin(dt*state[8])*cos(dt*state[7]) + (sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*sin(dt*state[7]))*((-sin(state[0])*cos(state[2]) + sin(state[1])*sin(state[2])*cos(state[0]))*sin(dt*state[7]) - (sin(state[0])*sin(state[1])*sin(state[2]) + cos(state[0])*cos(state[2]))*sin(dt*state[8])*cos(dt*state[7]) - sin(state[2])*cos(dt*state[7])*cos(dt*state[8])*cos(state[1]))/(pow(-(sin(state[0])*sin(state[2]) + sin(state[1])*cos(state[0])*cos(state[2]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*sin(dt*state[8])*cos(dt*state[7]) + cos(dt*state[7])*cos(dt*state[8])*cos(state[1])*cos(state[2]), 2) + pow(-(-sin(state[0])*cos(state[2]) + sin(state[1])*sin(state[2])*cos(state[0]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*sin(state[2]) + cos(state[0])*cos(state[2]))*sin(dt*state[8])*cos(dt*state[7]) + sin(state[2])*cos(dt*state[7])*cos(dt*state[8])*cos(state[1]), 2)) + ((-sin(state[0])*cos(state[2]) + sin(state[1])*sin(state[2])*cos(state[0]))*sin(dt*state[8])*cos(dt*state[7]) + (sin(state[0])*sin(state[1])*sin(state[2]) + cos(state[0])*cos(state[2]))*sin(dt*state[7]))*(-(sin(state[0])*sin(state[2]) + sin(state[1])*cos(state[0])*cos(state[2]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*sin(dt*state[8])*cos(dt*state[7]) + cos(dt*state[7])*cos(dt*state[8])*cos(state[1])*cos(state[2]))/(pow(-(sin(state[0])*sin(state[2]) + sin(state[1])*cos(state[0])*cos(state[2]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*sin(dt*state[8])*cos(dt*state[7]) + cos(dt*state[7])*cos(dt*state[8])*cos(state[1])*cos(state[2]), 2) + pow(-(-sin(state[0])*cos(state[2]) + sin(state[1])*sin(state[2])*cos(state[0]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*sin(state[2]) + cos(state[0])*cos(state[2]))*sin(dt*state[8])*cos(dt*state[7]) + sin(state[2])*cos(dt*state[7])*cos(dt*state[8])*cos(state[1]), 2));
   out_437538921835911774[37] = (-(sin(state[0])*sin(state[2]) + sin(state[1])*cos(state[0])*cos(state[2]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*sin(dt*state[8])*cos(dt*state[7]) + cos(dt*state[7])*cos(dt*state[8])*cos(state[1])*cos(state[2]))*(-sin(dt*state[7])*sin(state[2])*cos(state[0])*cos(state[1]) + sin(dt*state[8])*sin(state[0])*sin(state[2])*cos(dt*state[7])*cos(state[1]) - sin(state[1])*sin(state[2])*cos(dt*state[7])*cos(dt*state[8]))/(pow(-(sin(state[0])*sin(state[2]) + sin(state[1])*cos(state[0])*cos(state[2]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*sin(dt*state[8])*cos(dt*state[7]) + cos(dt*state[7])*cos(dt*state[8])*cos(state[1])*cos(state[2]), 2) + pow(-(-sin(state[0])*cos(state[2]) + sin(state[1])*sin(state[2])*cos(state[0]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*sin(state[2]) + cos(state[0])*cos(state[2]))*sin(dt*state[8])*cos(dt*state[7]) + sin(state[2])*cos(dt*state[7])*cos(dt*state[8])*cos(state[1]), 2)) + ((-sin(state[0])*cos(state[2]) + sin(state[1])*sin(state[2])*cos(state[0]))*sin(dt*state[7]) - (sin(state[0])*sin(state[1])*sin(state[2]) + cos(state[0])*cos(state[2]))*sin(dt*state[8])*cos(dt*state[7]) - sin(state[2])*cos(dt*state[7])*cos(dt*state[8])*cos(state[1]))*(-sin(dt*state[7])*cos(state[0])*cos(state[1])*cos(state[2]) + sin(dt*state[8])*sin(state[0])*cos(dt*state[7])*cos(state[1])*cos(state[2]) - sin(state[1])*cos(dt*state[7])*cos(dt*state[8])*cos(state[2]))/(pow(-(sin(state[0])*sin(state[2]) + sin(state[1])*cos(state[0])*cos(state[2]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*sin(dt*state[8])*cos(dt*state[7]) + cos(dt*state[7])*cos(dt*state[8])*cos(state[1])*cos(state[2]), 2) + pow(-(-sin(state[0])*cos(state[2]) + sin(state[1])*sin(state[2])*cos(state[0]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*sin(state[2]) + cos(state[0])*cos(state[2]))*sin(dt*state[8])*cos(dt*state[7]) + sin(state[2])*cos(dt*state[7])*cos(dt*state[8])*cos(state[1]), 2));
   out_437538921835911774[38] = ((-sin(state[0])*sin(state[2]) - sin(state[1])*cos(state[0])*cos(state[2]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*sin(dt*state[8])*cos(dt*state[7]) + cos(dt*state[7])*cos(dt*state[8])*cos(state[1])*cos(state[2]))*(-(sin(state[0])*sin(state[2]) + sin(state[1])*cos(state[0])*cos(state[2]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*sin(dt*state[8])*cos(dt*state[7]) + cos(dt*state[7])*cos(dt*state[8])*cos(state[1])*cos(state[2]))/(pow(-(sin(state[0])*sin(state[2]) + sin(state[1])*cos(state[0])*cos(state[2]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*sin(dt*state[8])*cos(dt*state[7]) + cos(dt*state[7])*cos(dt*state[8])*cos(state[1])*cos(state[2]), 2) + pow(-(-sin(state[0])*cos(state[2]) + sin(state[1])*sin(state[2])*cos(state[0]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*sin(state[2]) + cos(state[0])*cos(state[2]))*sin(dt*state[8])*cos(dt*state[7]) + sin(state[2])*cos(dt*state[7])*cos(dt*state[8])*cos(state[1]), 2)) + ((-sin(state[0])*cos(state[2]) + sin(state[1])*sin(state[2])*cos(state[0]))*sin(dt*state[7]) + (-sin(state[0])*sin(state[1])*sin(state[2]) - cos(state[0])*cos(state[2]))*sin(dt*state[8])*cos(dt*state[7]) - sin(state[2])*cos(dt*state[7])*cos(dt*state[8])*cos(state[1]))*((-sin(state[0])*cos(state[2]) + sin(state[1])*sin(state[2])*cos(state[0]))*sin(dt*state[7]) - (sin(state[0])*sin(state[1])*sin(state[2]) + cos(state[0])*cos(state[2]))*sin(dt*state[8])*cos(dt*state[7]) - sin(state[2])*cos(dt*state[7])*cos(dt*state[8])*cos(state[1]))/(pow(-(sin(state[0])*sin(state[2]) + sin(state[1])*cos(state[0])*cos(state[2]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*sin(dt*state[8])*cos(dt*state[7]) + cos(dt*state[7])*cos(dt*state[8])*cos(state[1])*cos(state[2]), 2) + pow(-(-sin(state[0])*cos(state[2]) + sin(state[1])*sin(state[2])*cos(state[0]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*sin(state[2]) + cos(state[0])*cos(state[2]))*sin(dt*state[8])*cos(dt*state[7]) + sin(state[2])*cos(dt*state[7])*cos(dt*state[8])*cos(state[1]), 2));
   out_437538921835911774[39] = 0;
   out_437538921835911774[40] = 0;
   out_437538921835911774[41] = 0;
   out_437538921835911774[42] = 0;
   out_437538921835911774[43] = (-(sin(state[0])*sin(state[2]) + sin(state[1])*cos(state[0])*cos(state[2]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*sin(dt*state[8])*cos(dt*state[7]) + cos(dt*state[7])*cos(dt*state[8])*cos(state[1])*cos(state[2]))*(dt*(sin(state[0])*cos(state[2]) - sin(state[1])*sin(state[2])*cos(state[0]))*cos(dt*state[7]) - dt*(sin(state[0])*sin(state[1])*sin(state[2]) + cos(state[0])*cos(state[2]))*sin(dt*state[7])*sin(dt*state[8]) - dt*sin(dt*state[7])*sin(state[2])*cos(dt*state[8])*cos(state[1]))/(pow(-(sin(state[0])*sin(state[2]) + sin(state[1])*cos(state[0])*cos(state[2]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*sin(dt*state[8])*cos(dt*state[7]) + cos(dt*state[7])*cos(dt*state[8])*cos(state[1])*cos(state[2]), 2) + pow(-(-sin(state[0])*cos(state[2]) + sin(state[1])*sin(state[2])*cos(state[0]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*sin(state[2]) + cos(state[0])*cos(state[2]))*sin(dt*state[8])*cos(dt*state[7]) + sin(state[2])*cos(dt*state[7])*cos(dt*state[8])*cos(state[1]), 2)) + ((-sin(state[0])*cos(state[2]) + sin(state[1])*sin(state[2])*cos(state[0]))*sin(dt*state[7]) - (sin(state[0])*sin(state[1])*sin(state[2]) + cos(state[0])*cos(state[2]))*sin(dt*state[8])*cos(dt*state[7]) - sin(state[2])*cos(dt*state[7])*cos(dt*state[8])*cos(state[1]))*(dt*(-sin(state[0])*sin(state[2]) - sin(state[1])*cos(state[0])*cos(state[2]))*cos(dt*state[7]) - dt*(sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*sin(dt*state[7])*sin(dt*state[8]) - dt*sin(dt*state[7])*cos(dt*state[8])*cos(state[1])*cos(state[2]))/(pow(-(sin(state[0])*sin(state[2]) + sin(state[1])*cos(state[0])*cos(state[2]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*sin(dt*state[8])*cos(dt*state[7]) + cos(dt*state[7])*cos(dt*state[8])*cos(state[1])*cos(state[2]), 2) + pow(-(-sin(state[0])*cos(state[2]) + sin(state[1])*sin(state[2])*cos(state[0]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*sin(state[2]) + cos(state[0])*cos(state[2]))*sin(dt*state[8])*cos(dt*state[7]) + sin(state[2])*cos(dt*state[7])*cos(dt*state[8])*cos(state[1]), 2));
   out_437538921835911774[44] = (dt*(sin(state[0])*sin(state[1])*sin(state[2]) + cos(state[0])*cos(state[2]))*cos(dt*state[7])*cos(dt*state[8]) - dt*sin(dt*state[8])*sin(state[2])*cos(dt*state[7])*cos(state[1]))*(-(sin(state[0])*sin(state[2]) + sin(state[1])*cos(state[0])*cos(state[2]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*sin(dt*state[8])*cos(dt*state[7]) + cos(dt*state[7])*cos(dt*state[8])*cos(state[1])*cos(state[2]))/(pow(-(sin(state[0])*sin(state[2]) + sin(state[1])*cos(state[0])*cos(state[2]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*sin(dt*state[8])*cos(dt*state[7]) + cos(dt*state[7])*cos(dt*state[8])*cos(state[1])*cos(state[2]), 2) + pow(-(-sin(state[0])*cos(state[2]) + sin(state[1])*sin(state[2])*cos(state[0]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*sin(state[2]) + cos(state[0])*cos(state[2]))*sin(dt*state[8])*cos(dt*state[7]) + sin(state[2])*cos(dt*state[7])*cos(dt*state[8])*cos(state[1]), 2)) + (dt*(sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*cos(dt*state[7])*cos(dt*state[8]) - dt*sin(dt*state[8])*cos(dt*state[7])*cos(state[1])*cos(state[2]))*((-sin(state[0])*cos(state[2]) + sin(state[1])*sin(state[2])*cos(state[0]))*sin(dt*state[7]) - (sin(state[0])*sin(state[1])*sin(state[2]) + cos(state[0])*cos(state[2]))*sin(dt*state[8])*cos(dt*state[7]) - sin(state[2])*cos(dt*state[7])*cos(dt*state[8])*cos(state[1]))/(pow(-(sin(state[0])*sin(state[2]) + sin(state[1])*cos(state[0])*cos(state[2]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*sin(dt*state[8])*cos(dt*state[7]) + cos(dt*state[7])*cos(dt*state[8])*cos(state[1])*cos(state[2]), 2) + pow(-(-sin(state[0])*cos(state[2]) + sin(state[1])*sin(state[2])*cos(state[0]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*sin(state[2]) + cos(state[0])*cos(state[2]))*sin(dt*state[8])*cos(dt*state[7]) + sin(state[2])*cos(dt*state[7])*cos(dt*state[8])*cos(state[1]), 2));
   out_437538921835911774[45] = 0;
   out_437538921835911774[46] = 0;
   out_437538921835911774[47] = 0;
   out_437538921835911774[48] = 0;
   out_437538921835911774[49] = 0;
   out_437538921835911774[50] = 0;
   out_437538921835911774[51] = 0;
   out_437538921835911774[52] = 0;
   out_437538921835911774[53] = 0;
   out_437538921835911774[54] = 0;
   out_437538921835911774[55] = 0;
   out_437538921835911774[56] = 0;
   out_437538921835911774[57] = 1;
   out_437538921835911774[58] = 0;
   out_437538921835911774[59] = 0;
   out_437538921835911774[60] = 0;
   out_437538921835911774[61] = 0;
   out_437538921835911774[62] = 0;
   out_437538921835911774[63] = 0;
   out_437538921835911774[64] = 0;
   out_437538921835911774[65] = 0;
   out_437538921835911774[66] = dt;
   out_437538921835911774[67] = 0;
   out_437538921835911774[68] = 0;
   out_437538921835911774[69] = 0;
   out_437538921835911774[70] = 0;
   out_437538921835911774[71] = 0;
   out_437538921835911774[72] = 0;
   out_437538921835911774[73] = 0;
   out_437538921835911774[74] = 0;
   out_437538921835911774[75] = 0;
   out_437538921835911774[76] = 1;
   out_437538921835911774[77] = 0;
   out_437538921835911774[78] = 0;
   out_437538921835911774[79] = 0;
   out_437538921835911774[80] = 0;
   out_437538921835911774[81] = 0;
   out_437538921835911774[82] = 0;
   out_437538921835911774[83] = 0;
   out_437538921835911774[84] = 0;
   out_437538921835911774[85] = dt;
   out_437538921835911774[86] = 0;
   out_437538921835911774[87] = 0;
   out_437538921835911774[88] = 0;
   out_437538921835911774[89] = 0;
   out_437538921835911774[90] = 0;
   out_437538921835911774[91] = 0;
   out_437538921835911774[92] = 0;
   out_437538921835911774[93] = 0;
   out_437538921835911774[94] = 0;
   out_437538921835911774[95] = 1;
   out_437538921835911774[96] = 0;
   out_437538921835911774[97] = 0;
   out_437538921835911774[98] = 0;
   out_437538921835911774[99] = 0;
   out_437538921835911774[100] = 0;
   out_437538921835911774[101] = 0;
   out_437538921835911774[102] = 0;
   out_437538921835911774[103] = 0;
   out_437538921835911774[104] = dt;
   out_437538921835911774[105] = 0;
   out_437538921835911774[106] = 0;
   out_437538921835911774[107] = 0;
   out_437538921835911774[108] = 0;
   out_437538921835911774[109] = 0;
   out_437538921835911774[110] = 0;
   out_437538921835911774[111] = 0;
   out_437538921835911774[112] = 0;
   out_437538921835911774[113] = 0;
   out_437538921835911774[114] = 1;
   out_437538921835911774[115] = 0;
   out_437538921835911774[116] = 0;
   out_437538921835911774[117] = 0;
   out_437538921835911774[118] = 0;
   out_437538921835911774[119] = 0;
   out_437538921835911774[120] = 0;
   out_437538921835911774[121] = 0;
   out_437538921835911774[122] = 0;
   out_437538921835911774[123] = 0;
   out_437538921835911774[124] = 0;
   out_437538921835911774[125] = 0;
   out_437538921835911774[126] = 0;
   out_437538921835911774[127] = 0;
   out_437538921835911774[128] = 0;
   out_437538921835911774[129] = 0;
   out_437538921835911774[130] = 0;
   out_437538921835911774[131] = 0;
   out_437538921835911774[132] = 0;
   out_437538921835911774[133] = 1;
   out_437538921835911774[134] = 0;
   out_437538921835911774[135] = 0;
   out_437538921835911774[136] = 0;
   out_437538921835911774[137] = 0;
   out_437538921835911774[138] = 0;
   out_437538921835911774[139] = 0;
   out_437538921835911774[140] = 0;
   out_437538921835911774[141] = 0;
   out_437538921835911774[142] = 0;
   out_437538921835911774[143] = 0;
   out_437538921835911774[144] = 0;
   out_437538921835911774[145] = 0;
   out_437538921835911774[146] = 0;
   out_437538921835911774[147] = 0;
   out_437538921835911774[148] = 0;
   out_437538921835911774[149] = 0;
   out_437538921835911774[150] = 0;
   out_437538921835911774[151] = 0;
   out_437538921835911774[152] = 1;
   out_437538921835911774[153] = 0;
   out_437538921835911774[154] = 0;
   out_437538921835911774[155] = 0;
   out_437538921835911774[156] = 0;
   out_437538921835911774[157] = 0;
   out_437538921835911774[158] = 0;
   out_437538921835911774[159] = 0;
   out_437538921835911774[160] = 0;
   out_437538921835911774[161] = 0;
   out_437538921835911774[162] = 0;
   out_437538921835911774[163] = 0;
   out_437538921835911774[164] = 0;
   out_437538921835911774[165] = 0;
   out_437538921835911774[166] = 0;
   out_437538921835911774[167] = 0;
   out_437538921835911774[168] = 0;
   out_437538921835911774[169] = 0;
   out_437538921835911774[170] = 0;
   out_437538921835911774[171] = 1;
   out_437538921835911774[172] = 0;
   out_437538921835911774[173] = 0;
   out_437538921835911774[174] = 0;
   out_437538921835911774[175] = 0;
   out_437538921835911774[176] = 0;
   out_437538921835911774[177] = 0;
   out_437538921835911774[178] = 0;
   out_437538921835911774[179] = 0;
   out_437538921835911774[180] = 0;
   out_437538921835911774[181] = 0;
   out_437538921835911774[182] = 0;
   out_437538921835911774[183] = 0;
   out_437538921835911774[184] = 0;
   out_437538921835911774[185] = 0;
   out_437538921835911774[186] = 0;
   out_437538921835911774[187] = 0;
   out_437538921835911774[188] = 0;
   out_437538921835911774[189] = 0;
   out_437538921835911774[190] = 1;
   out_437538921835911774[191] = 0;
   out_437538921835911774[192] = 0;
   out_437538921835911774[193] = 0;
   out_437538921835911774[194] = 0;
   out_437538921835911774[195] = 0;
   out_437538921835911774[196] = 0;
   out_437538921835911774[197] = 0;
   out_437538921835911774[198] = 0;
   out_437538921835911774[199] = 0;
   out_437538921835911774[200] = 0;
   out_437538921835911774[201] = 0;
   out_437538921835911774[202] = 0;
   out_437538921835911774[203] = 0;
   out_437538921835911774[204] = 0;
   out_437538921835911774[205] = 0;
   out_437538921835911774[206] = 0;
   out_437538921835911774[207] = 0;
   out_437538921835911774[208] = 0;
   out_437538921835911774[209] = 1;
   out_437538921835911774[210] = 0;
   out_437538921835911774[211] = 0;
   out_437538921835911774[212] = 0;
   out_437538921835911774[213] = 0;
   out_437538921835911774[214] = 0;
   out_437538921835911774[215] = 0;
   out_437538921835911774[216] = 0;
   out_437538921835911774[217] = 0;
   out_437538921835911774[218] = 0;
   out_437538921835911774[219] = 0;
   out_437538921835911774[220] = 0;
   out_437538921835911774[221] = 0;
   out_437538921835911774[222] = 0;
   out_437538921835911774[223] = 0;
   out_437538921835911774[224] = 0;
   out_437538921835911774[225] = 0;
   out_437538921835911774[226] = 0;
   out_437538921835911774[227] = 0;
   out_437538921835911774[228] = 1;
   out_437538921835911774[229] = 0;
   out_437538921835911774[230] = 0;
   out_437538921835911774[231] = 0;
   out_437538921835911774[232] = 0;
   out_437538921835911774[233] = 0;
   out_437538921835911774[234] = 0;
   out_437538921835911774[235] = 0;
   out_437538921835911774[236] = 0;
   out_437538921835911774[237] = 0;
   out_437538921835911774[238] = 0;
   out_437538921835911774[239] = 0;
   out_437538921835911774[240] = 0;
   out_437538921835911774[241] = 0;
   out_437538921835911774[242] = 0;
   out_437538921835911774[243] = 0;
   out_437538921835911774[244] = 0;
   out_437538921835911774[245] = 0;
   out_437538921835911774[246] = 0;
   out_437538921835911774[247] = 1;
   out_437538921835911774[248] = 0;
   out_437538921835911774[249] = 0;
   out_437538921835911774[250] = 0;
   out_437538921835911774[251] = 0;
   out_437538921835911774[252] = 0;
   out_437538921835911774[253] = 0;
   out_437538921835911774[254] = 0;
   out_437538921835911774[255] = 0;
   out_437538921835911774[256] = 0;
   out_437538921835911774[257] = 0;
   out_437538921835911774[258] = 0;
   out_437538921835911774[259] = 0;
   out_437538921835911774[260] = 0;
   out_437538921835911774[261] = 0;
   out_437538921835911774[262] = 0;
   out_437538921835911774[263] = 0;
   out_437538921835911774[264] = 0;
   out_437538921835911774[265] = 0;
   out_437538921835911774[266] = 1;
   out_437538921835911774[267] = 0;
   out_437538921835911774[268] = 0;
   out_437538921835911774[269] = 0;
   out_437538921835911774[270] = 0;
   out_437538921835911774[271] = 0;
   out_437538921835911774[272] = 0;
   out_437538921835911774[273] = 0;
   out_437538921835911774[274] = 0;
   out_437538921835911774[275] = 0;
   out_437538921835911774[276] = 0;
   out_437538921835911774[277] = 0;
   out_437538921835911774[278] = 0;
   out_437538921835911774[279] = 0;
   out_437538921835911774[280] = 0;
   out_437538921835911774[281] = 0;
   out_437538921835911774[282] = 0;
   out_437538921835911774[283] = 0;
   out_437538921835911774[284] = 0;
   out_437538921835911774[285] = 1;
   out_437538921835911774[286] = 0;
   out_437538921835911774[287] = 0;
   out_437538921835911774[288] = 0;
   out_437538921835911774[289] = 0;
   out_437538921835911774[290] = 0;
   out_437538921835911774[291] = 0;
   out_437538921835911774[292] = 0;
   out_437538921835911774[293] = 0;
   out_437538921835911774[294] = 0;
   out_437538921835911774[295] = 0;
   out_437538921835911774[296] = 0;
   out_437538921835911774[297] = 0;
   out_437538921835911774[298] = 0;
   out_437538921835911774[299] = 0;
   out_437538921835911774[300] = 0;
   out_437538921835911774[301] = 0;
   out_437538921835911774[302] = 0;
   out_437538921835911774[303] = 0;
   out_437538921835911774[304] = 1;
   out_437538921835911774[305] = 0;
   out_437538921835911774[306] = 0;
   out_437538921835911774[307] = 0;
   out_437538921835911774[308] = 0;
   out_437538921835911774[309] = 0;
   out_437538921835911774[310] = 0;
   out_437538921835911774[311] = 0;
   out_437538921835911774[312] = 0;
   out_437538921835911774[313] = 0;
   out_437538921835911774[314] = 0;
   out_437538921835911774[315] = 0;
   out_437538921835911774[316] = 0;
   out_437538921835911774[317] = 0;
   out_437538921835911774[318] = 0;
   out_437538921835911774[319] = 0;
   out_437538921835911774[320] = 0;
   out_437538921835911774[321] = 0;
   out_437538921835911774[322] = 0;
   out_437538921835911774[323] = 1;
}
void h_4(double *state, double *unused, double *out_6602503363047340960) {
   out_6602503363047340960[0] = state[6] + state[9];
   out_6602503363047340960[1] = state[7] + state[10];
   out_6602503363047340960[2] = state[8] + state[11];
}
void H_4(double *state, double *unused, double *out_3235789191674700792) {
   out_3235789191674700792[0] = 0;
   out_3235789191674700792[1] = 0;
   out_3235789191674700792[2] = 0;
   out_3235789191674700792[3] = 0;
   out_3235789191674700792[4] = 0;
   out_3235789191674700792[5] = 0;
   out_3235789191674700792[6] = 1;
   out_3235789191674700792[7] = 0;
   out_3235789191674700792[8] = 0;
   out_3235789191674700792[9] = 1;
   out_3235789191674700792[10] = 0;
   out_3235789191674700792[11] = 0;
   out_3235789191674700792[12] = 0;
   out_3235789191674700792[13] = 0;
   out_3235789191674700792[14] = 0;
   out_3235789191674700792[15] = 0;
   out_3235789191674700792[16] = 0;
   out_3235789191674700792[17] = 0;
   out_3235789191674700792[18] = 0;
   out_3235789191674700792[19] = 0;
   out_3235789191674700792[20] = 0;
   out_3235789191674700792[21] = 0;
   out_3235789191674700792[22] = 0;
   out_3235789191674700792[23] = 0;
   out_3235789191674700792[24] = 0;
   out_3235789191674700792[25] = 1;
   out_3235789191674700792[26] = 0;
   out_3235789191674700792[27] = 0;
   out_3235789191674700792[28] = 1;
   out_3235789191674700792[29] = 0;
   out_3235789191674700792[30] = 0;
   out_3235789191674700792[31] = 0;
   out_3235789191674700792[32] = 0;
   out_3235789191674700792[33] = 0;
   out_3235789191674700792[34] = 0;
   out_3235789191674700792[35] = 0;
   out_3235789191674700792[36] = 0;
   out_3235789191674700792[37] = 0;
   out_3235789191674700792[38] = 0;
   out_3235789191674700792[39] = 0;
   out_3235789191674700792[40] = 0;
   out_3235789191674700792[41] = 0;
   out_3235789191674700792[42] = 0;
   out_3235789191674700792[43] = 0;
   out_3235789191674700792[44] = 1;
   out_3235789191674700792[45] = 0;
   out_3235789191674700792[46] = 0;
   out_3235789191674700792[47] = 1;
   out_3235789191674700792[48] = 0;
   out_3235789191674700792[49] = 0;
   out_3235789191674700792[50] = 0;
   out_3235789191674700792[51] = 0;
   out_3235789191674700792[52] = 0;
   out_3235789191674700792[53] = 0;
}
void h_10(double *state, double *unused, double *out_2886166910953629456) {
   out_2886166910953629456[0] = 9.8100000000000005*sin(state[1]) - state[4]*state[8] + state[5]*state[7] + state[12] + state[15];
   out_2886166910953629456[1] = -9.8100000000000005*sin(state[0])*cos(state[1]) + state[3]*state[8] - state[5]*state[6] + state[13] + state[16];
   out_2886166910953629456[2] = -9.8100000000000005*cos(state[0])*cos(state[1]) - state[3]*state[7] + state[4]*state[6] + state[14] + state[17];
}
void H_10(double *state, double *unused, double *out_3548192658639201961) {
   out_3548192658639201961[0] = 0;
   out_3548192658639201961[1] = 9.8100000000000005*cos(state[1]);
   out_3548192658639201961[2] = 0;
   out_3548192658639201961[3] = 0;
   out_3548192658639201961[4] = -state[8];
   out_3548192658639201961[5] = state[7];
   out_3548192658639201961[6] = 0;
   out_3548192658639201961[7] = state[5];
   out_3548192658639201961[8] = -state[4];
   out_3548192658639201961[9] = 0;
   out_3548192658639201961[10] = 0;
   out_3548192658639201961[11] = 0;
   out_3548192658639201961[12] = 1;
   out_3548192658639201961[13] = 0;
   out_3548192658639201961[14] = 0;
   out_3548192658639201961[15] = 1;
   out_3548192658639201961[16] = 0;
   out_3548192658639201961[17] = 0;
   out_3548192658639201961[18] = -9.8100000000000005*cos(state[0])*cos(state[1]);
   out_3548192658639201961[19] = 9.8100000000000005*sin(state[0])*sin(state[1]);
   out_3548192658639201961[20] = 0;
   out_3548192658639201961[21] = state[8];
   out_3548192658639201961[22] = 0;
   out_3548192658639201961[23] = -state[6];
   out_3548192658639201961[24] = -state[5];
   out_3548192658639201961[25] = 0;
   out_3548192658639201961[26] = state[3];
   out_3548192658639201961[27] = 0;
   out_3548192658639201961[28] = 0;
   out_3548192658639201961[29] = 0;
   out_3548192658639201961[30] = 0;
   out_3548192658639201961[31] = 1;
   out_3548192658639201961[32] = 0;
   out_3548192658639201961[33] = 0;
   out_3548192658639201961[34] = 1;
   out_3548192658639201961[35] = 0;
   out_3548192658639201961[36] = 9.8100000000000005*sin(state[0])*cos(state[1]);
   out_3548192658639201961[37] = 9.8100000000000005*sin(state[1])*cos(state[0]);
   out_3548192658639201961[38] = 0;
   out_3548192658639201961[39] = -state[7];
   out_3548192658639201961[40] = state[6];
   out_3548192658639201961[41] = 0;
   out_3548192658639201961[42] = state[4];
   out_3548192658639201961[43] = -state[3];
   out_3548192658639201961[44] = 0;
   out_3548192658639201961[45] = 0;
   out_3548192658639201961[46] = 0;
   out_3548192658639201961[47] = 0;
   out_3548192658639201961[48] = 0;
   out_3548192658639201961[49] = 0;
   out_3548192658639201961[50] = 1;
   out_3548192658639201961[51] = 0;
   out_3548192658639201961[52] = 0;
   out_3548192658639201961[53] = 1;
}
void h_13(double *state, double *unused, double *out_4011552005284571308) {
   out_4011552005284571308[0] = state[3];
   out_4011552005284571308[1] = state[4];
   out_4011552005284571308[2] = state[5];
}
void H_13(double *state, double *unused, double *out_7600323673718149895) {
   out_7600323673718149895[0] = 0;
   out_7600323673718149895[1] = 0;
   out_7600323673718149895[2] = 0;
   out_7600323673718149895[3] = 1;
   out_7600323673718149895[4] = 0;
   out_7600323673718149895[5] = 0;
   out_7600323673718149895[6] = 0;
   out_7600323673718149895[7] = 0;
   out_7600323673718149895[8] = 0;
   out_7600323673718149895[9] = 0;
   out_7600323673718149895[10] = 0;
   out_7600323673718149895[11] = 0;
   out_7600323673718149895[12] = 0;
   out_7600323673718149895[13] = 0;
   out_7600323673718149895[14] = 0;
   out_7600323673718149895[15] = 0;
   out_7600323673718149895[16] = 0;
   out_7600323673718149895[17] = 0;
   out_7600323673718149895[18] = 0;
   out_7600323673718149895[19] = 0;
   out_7600323673718149895[20] = 0;
   out_7600323673718149895[21] = 0;
   out_7600323673718149895[22] = 1;
   out_7600323673718149895[23] = 0;
   out_7600323673718149895[24] = 0;
   out_7600323673718149895[25] = 0;
   out_7600323673718149895[26] = 0;
   out_7600323673718149895[27] = 0;
   out_7600323673718149895[28] = 0;
   out_7600323673718149895[29] = 0;
   out_7600323673718149895[30] = 0;
   out_7600323673718149895[31] = 0;
   out_7600323673718149895[32] = 0;
   out_7600323673718149895[33] = 0;
   out_7600323673718149895[34] = 0;
   out_7600323673718149895[35] = 0;
   out_7600323673718149895[36] = 0;
   out_7600323673718149895[37] = 0;
   out_7600323673718149895[38] = 0;
   out_7600323673718149895[39] = 0;
   out_7600323673718149895[40] = 0;
   out_7600323673718149895[41] = 1;
   out_7600323673718149895[42] = 0;
   out_7600323673718149895[43] = 0;
   out_7600323673718149895[44] = 0;
   out_7600323673718149895[45] = 0;
   out_7600323673718149895[46] = 0;
   out_7600323673718149895[47] = 0;
   out_7600323673718149895[48] = 0;
   out_7600323673718149895[49] = 0;
   out_7600323673718149895[50] = 0;
   out_7600323673718149895[51] = 0;
   out_7600323673718149895[52] = 0;
   out_7600323673718149895[53] = 0;
}
void h_14(double *state, double *unused, double *out_5149109860736863172) {
   out_5149109860736863172[0] = state[6];
   out_5149109860736863172[1] = state[7];
   out_5149109860736863172[2] = state[8];
}
void H_14(double *state, double *unused, double *out_7199030048014185321) {
   out_7199030048014185321[0] = 0;
   out_7199030048014185321[1] = 0;
   out_7199030048014185321[2] = 0;
   out_7199030048014185321[3] = 0;
   out_7199030048014185321[4] = 0;
   out_7199030048014185321[5] = 0;
   out_7199030048014185321[6] = 1;
   out_7199030048014185321[7] = 0;
   out_7199030048014185321[8] = 0;
   out_7199030048014185321[9] = 0;
   out_7199030048014185321[10] = 0;
   out_7199030048014185321[11] = 0;
   out_7199030048014185321[12] = 0;
   out_7199030048014185321[13] = 0;
   out_7199030048014185321[14] = 0;
   out_7199030048014185321[15] = 0;
   out_7199030048014185321[16] = 0;
   out_7199030048014185321[17] = 0;
   out_7199030048014185321[18] = 0;
   out_7199030048014185321[19] = 0;
   out_7199030048014185321[20] = 0;
   out_7199030048014185321[21] = 0;
   out_7199030048014185321[22] = 0;
   out_7199030048014185321[23] = 0;
   out_7199030048014185321[24] = 0;
   out_7199030048014185321[25] = 1;
   out_7199030048014185321[26] = 0;
   out_7199030048014185321[27] = 0;
   out_7199030048014185321[28] = 0;
   out_7199030048014185321[29] = 0;
   out_7199030048014185321[30] = 0;
   out_7199030048014185321[31] = 0;
   out_7199030048014185321[32] = 0;
   out_7199030048014185321[33] = 0;
   out_7199030048014185321[34] = 0;
   out_7199030048014185321[35] = 0;
   out_7199030048014185321[36] = 0;
   out_7199030048014185321[37] = 0;
   out_7199030048014185321[38] = 0;
   out_7199030048014185321[39] = 0;
   out_7199030048014185321[40] = 0;
   out_7199030048014185321[41] = 0;
   out_7199030048014185321[42] = 0;
   out_7199030048014185321[43] = 0;
   out_7199030048014185321[44] = 1;
   out_7199030048014185321[45] = 0;
   out_7199030048014185321[46] = 0;
   out_7199030048014185321[47] = 0;
   out_7199030048014185321[48] = 0;
   out_7199030048014185321[49] = 0;
   out_7199030048014185321[50] = 0;
   out_7199030048014185321[51] = 0;
   out_7199030048014185321[52] = 0;
   out_7199030048014185321[53] = 0;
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
void pose_err_fun(double *nom_x, double *delta_x, double *out_8198574160592725610) {
  err_fun(nom_x, delta_x, out_8198574160592725610);
}
void pose_inv_err_fun(double *nom_x, double *true_x, double *out_2192469049641139964) {
  inv_err_fun(nom_x, true_x, out_2192469049641139964);
}
void pose_H_mod_fun(double *state, double *out_705623894968348114) {
  H_mod_fun(state, out_705623894968348114);
}
void pose_f_fun(double *state, double dt, double *out_5534791010974704998) {
  f_fun(state,  dt, out_5534791010974704998);
}
void pose_F_fun(double *state, double dt, double *out_437538921835911774) {
  F_fun(state,  dt, out_437538921835911774);
}
void pose_h_4(double *state, double *unused, double *out_6602503363047340960) {
  h_4(state, unused, out_6602503363047340960);
}
void pose_H_4(double *state, double *unused, double *out_3235789191674700792) {
  H_4(state, unused, out_3235789191674700792);
}
void pose_h_10(double *state, double *unused, double *out_2886166910953629456) {
  h_10(state, unused, out_2886166910953629456);
}
void pose_H_10(double *state, double *unused, double *out_3548192658639201961) {
  H_10(state, unused, out_3548192658639201961);
}
void pose_h_13(double *state, double *unused, double *out_4011552005284571308) {
  h_13(state, unused, out_4011552005284571308);
}
void pose_H_13(double *state, double *unused, double *out_7600323673718149895) {
  H_13(state, unused, out_7600323673718149895);
}
void pose_h_14(double *state, double *unused, double *out_5149109860736863172) {
  h_14(state, unused, out_5149109860736863172);
}
void pose_H_14(double *state, double *unused, double *out_7199030048014185321) {
  H_14(state, unused, out_7199030048014185321);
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
