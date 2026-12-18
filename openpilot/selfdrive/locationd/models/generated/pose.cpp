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
void err_fun(double *nom_x, double *delta_x, double *out_9096075460510264627) {
   out_9096075460510264627[0] = delta_x[0] + nom_x[0];
   out_9096075460510264627[1] = delta_x[1] + nom_x[1];
   out_9096075460510264627[2] = delta_x[2] + nom_x[2];
   out_9096075460510264627[3] = delta_x[3] + nom_x[3];
   out_9096075460510264627[4] = delta_x[4] + nom_x[4];
   out_9096075460510264627[5] = delta_x[5] + nom_x[5];
   out_9096075460510264627[6] = delta_x[6] + nom_x[6];
   out_9096075460510264627[7] = delta_x[7] + nom_x[7];
   out_9096075460510264627[8] = delta_x[8] + nom_x[8];
   out_9096075460510264627[9] = delta_x[9] + nom_x[9];
   out_9096075460510264627[10] = delta_x[10] + nom_x[10];
   out_9096075460510264627[11] = delta_x[11] + nom_x[11];
   out_9096075460510264627[12] = delta_x[12] + nom_x[12];
   out_9096075460510264627[13] = delta_x[13] + nom_x[13];
   out_9096075460510264627[14] = delta_x[14] + nom_x[14];
   out_9096075460510264627[15] = delta_x[15] + nom_x[15];
   out_9096075460510264627[16] = delta_x[16] + nom_x[16];
   out_9096075460510264627[17] = delta_x[17] + nom_x[17];
}
void inv_err_fun(double *nom_x, double *true_x, double *out_6931008979931350533) {
   out_6931008979931350533[0] = -nom_x[0] + true_x[0];
   out_6931008979931350533[1] = -nom_x[1] + true_x[1];
   out_6931008979931350533[2] = -nom_x[2] + true_x[2];
   out_6931008979931350533[3] = -nom_x[3] + true_x[3];
   out_6931008979931350533[4] = -nom_x[4] + true_x[4];
   out_6931008979931350533[5] = -nom_x[5] + true_x[5];
   out_6931008979931350533[6] = -nom_x[6] + true_x[6];
   out_6931008979931350533[7] = -nom_x[7] + true_x[7];
   out_6931008979931350533[8] = -nom_x[8] + true_x[8];
   out_6931008979931350533[9] = -nom_x[9] + true_x[9];
   out_6931008979931350533[10] = -nom_x[10] + true_x[10];
   out_6931008979931350533[11] = -nom_x[11] + true_x[11];
   out_6931008979931350533[12] = -nom_x[12] + true_x[12];
   out_6931008979931350533[13] = -nom_x[13] + true_x[13];
   out_6931008979931350533[14] = -nom_x[14] + true_x[14];
   out_6931008979931350533[15] = -nom_x[15] + true_x[15];
   out_6931008979931350533[16] = -nom_x[16] + true_x[16];
   out_6931008979931350533[17] = -nom_x[17] + true_x[17];
}
void H_mod_fun(double *state, double *out_4862473057776729295) {
   out_4862473057776729295[0] = 1.0;
   out_4862473057776729295[1] = 0.0;
   out_4862473057776729295[2] = 0.0;
   out_4862473057776729295[3] = 0.0;
   out_4862473057776729295[4] = 0.0;
   out_4862473057776729295[5] = 0.0;
   out_4862473057776729295[6] = 0.0;
   out_4862473057776729295[7] = 0.0;
   out_4862473057776729295[8] = 0.0;
   out_4862473057776729295[9] = 0.0;
   out_4862473057776729295[10] = 0.0;
   out_4862473057776729295[11] = 0.0;
   out_4862473057776729295[12] = 0.0;
   out_4862473057776729295[13] = 0.0;
   out_4862473057776729295[14] = 0.0;
   out_4862473057776729295[15] = 0.0;
   out_4862473057776729295[16] = 0.0;
   out_4862473057776729295[17] = 0.0;
   out_4862473057776729295[18] = 0.0;
   out_4862473057776729295[19] = 1.0;
   out_4862473057776729295[20] = 0.0;
   out_4862473057776729295[21] = 0.0;
   out_4862473057776729295[22] = 0.0;
   out_4862473057776729295[23] = 0.0;
   out_4862473057776729295[24] = 0.0;
   out_4862473057776729295[25] = 0.0;
   out_4862473057776729295[26] = 0.0;
   out_4862473057776729295[27] = 0.0;
   out_4862473057776729295[28] = 0.0;
   out_4862473057776729295[29] = 0.0;
   out_4862473057776729295[30] = 0.0;
   out_4862473057776729295[31] = 0.0;
   out_4862473057776729295[32] = 0.0;
   out_4862473057776729295[33] = 0.0;
   out_4862473057776729295[34] = 0.0;
   out_4862473057776729295[35] = 0.0;
   out_4862473057776729295[36] = 0.0;
   out_4862473057776729295[37] = 0.0;
   out_4862473057776729295[38] = 1.0;
   out_4862473057776729295[39] = 0.0;
   out_4862473057776729295[40] = 0.0;
   out_4862473057776729295[41] = 0.0;
   out_4862473057776729295[42] = 0.0;
   out_4862473057776729295[43] = 0.0;
   out_4862473057776729295[44] = 0.0;
   out_4862473057776729295[45] = 0.0;
   out_4862473057776729295[46] = 0.0;
   out_4862473057776729295[47] = 0.0;
   out_4862473057776729295[48] = 0.0;
   out_4862473057776729295[49] = 0.0;
   out_4862473057776729295[50] = 0.0;
   out_4862473057776729295[51] = 0.0;
   out_4862473057776729295[52] = 0.0;
   out_4862473057776729295[53] = 0.0;
   out_4862473057776729295[54] = 0.0;
   out_4862473057776729295[55] = 0.0;
   out_4862473057776729295[56] = 0.0;
   out_4862473057776729295[57] = 1.0;
   out_4862473057776729295[58] = 0.0;
   out_4862473057776729295[59] = 0.0;
   out_4862473057776729295[60] = 0.0;
   out_4862473057776729295[61] = 0.0;
   out_4862473057776729295[62] = 0.0;
   out_4862473057776729295[63] = 0.0;
   out_4862473057776729295[64] = 0.0;
   out_4862473057776729295[65] = 0.0;
   out_4862473057776729295[66] = 0.0;
   out_4862473057776729295[67] = 0.0;
   out_4862473057776729295[68] = 0.0;
   out_4862473057776729295[69] = 0.0;
   out_4862473057776729295[70] = 0.0;
   out_4862473057776729295[71] = 0.0;
   out_4862473057776729295[72] = 0.0;
   out_4862473057776729295[73] = 0.0;
   out_4862473057776729295[74] = 0.0;
   out_4862473057776729295[75] = 0.0;
   out_4862473057776729295[76] = 1.0;
   out_4862473057776729295[77] = 0.0;
   out_4862473057776729295[78] = 0.0;
   out_4862473057776729295[79] = 0.0;
   out_4862473057776729295[80] = 0.0;
   out_4862473057776729295[81] = 0.0;
   out_4862473057776729295[82] = 0.0;
   out_4862473057776729295[83] = 0.0;
   out_4862473057776729295[84] = 0.0;
   out_4862473057776729295[85] = 0.0;
   out_4862473057776729295[86] = 0.0;
   out_4862473057776729295[87] = 0.0;
   out_4862473057776729295[88] = 0.0;
   out_4862473057776729295[89] = 0.0;
   out_4862473057776729295[90] = 0.0;
   out_4862473057776729295[91] = 0.0;
   out_4862473057776729295[92] = 0.0;
   out_4862473057776729295[93] = 0.0;
   out_4862473057776729295[94] = 0.0;
   out_4862473057776729295[95] = 1.0;
   out_4862473057776729295[96] = 0.0;
   out_4862473057776729295[97] = 0.0;
   out_4862473057776729295[98] = 0.0;
   out_4862473057776729295[99] = 0.0;
   out_4862473057776729295[100] = 0.0;
   out_4862473057776729295[101] = 0.0;
   out_4862473057776729295[102] = 0.0;
   out_4862473057776729295[103] = 0.0;
   out_4862473057776729295[104] = 0.0;
   out_4862473057776729295[105] = 0.0;
   out_4862473057776729295[106] = 0.0;
   out_4862473057776729295[107] = 0.0;
   out_4862473057776729295[108] = 0.0;
   out_4862473057776729295[109] = 0.0;
   out_4862473057776729295[110] = 0.0;
   out_4862473057776729295[111] = 0.0;
   out_4862473057776729295[112] = 0.0;
   out_4862473057776729295[113] = 0.0;
   out_4862473057776729295[114] = 1.0;
   out_4862473057776729295[115] = 0.0;
   out_4862473057776729295[116] = 0.0;
   out_4862473057776729295[117] = 0.0;
   out_4862473057776729295[118] = 0.0;
   out_4862473057776729295[119] = 0.0;
   out_4862473057776729295[120] = 0.0;
   out_4862473057776729295[121] = 0.0;
   out_4862473057776729295[122] = 0.0;
   out_4862473057776729295[123] = 0.0;
   out_4862473057776729295[124] = 0.0;
   out_4862473057776729295[125] = 0.0;
   out_4862473057776729295[126] = 0.0;
   out_4862473057776729295[127] = 0.0;
   out_4862473057776729295[128] = 0.0;
   out_4862473057776729295[129] = 0.0;
   out_4862473057776729295[130] = 0.0;
   out_4862473057776729295[131] = 0.0;
   out_4862473057776729295[132] = 0.0;
   out_4862473057776729295[133] = 1.0;
   out_4862473057776729295[134] = 0.0;
   out_4862473057776729295[135] = 0.0;
   out_4862473057776729295[136] = 0.0;
   out_4862473057776729295[137] = 0.0;
   out_4862473057776729295[138] = 0.0;
   out_4862473057776729295[139] = 0.0;
   out_4862473057776729295[140] = 0.0;
   out_4862473057776729295[141] = 0.0;
   out_4862473057776729295[142] = 0.0;
   out_4862473057776729295[143] = 0.0;
   out_4862473057776729295[144] = 0.0;
   out_4862473057776729295[145] = 0.0;
   out_4862473057776729295[146] = 0.0;
   out_4862473057776729295[147] = 0.0;
   out_4862473057776729295[148] = 0.0;
   out_4862473057776729295[149] = 0.0;
   out_4862473057776729295[150] = 0.0;
   out_4862473057776729295[151] = 0.0;
   out_4862473057776729295[152] = 1.0;
   out_4862473057776729295[153] = 0.0;
   out_4862473057776729295[154] = 0.0;
   out_4862473057776729295[155] = 0.0;
   out_4862473057776729295[156] = 0.0;
   out_4862473057776729295[157] = 0.0;
   out_4862473057776729295[158] = 0.0;
   out_4862473057776729295[159] = 0.0;
   out_4862473057776729295[160] = 0.0;
   out_4862473057776729295[161] = 0.0;
   out_4862473057776729295[162] = 0.0;
   out_4862473057776729295[163] = 0.0;
   out_4862473057776729295[164] = 0.0;
   out_4862473057776729295[165] = 0.0;
   out_4862473057776729295[166] = 0.0;
   out_4862473057776729295[167] = 0.0;
   out_4862473057776729295[168] = 0.0;
   out_4862473057776729295[169] = 0.0;
   out_4862473057776729295[170] = 0.0;
   out_4862473057776729295[171] = 1.0;
   out_4862473057776729295[172] = 0.0;
   out_4862473057776729295[173] = 0.0;
   out_4862473057776729295[174] = 0.0;
   out_4862473057776729295[175] = 0.0;
   out_4862473057776729295[176] = 0.0;
   out_4862473057776729295[177] = 0.0;
   out_4862473057776729295[178] = 0.0;
   out_4862473057776729295[179] = 0.0;
   out_4862473057776729295[180] = 0.0;
   out_4862473057776729295[181] = 0.0;
   out_4862473057776729295[182] = 0.0;
   out_4862473057776729295[183] = 0.0;
   out_4862473057776729295[184] = 0.0;
   out_4862473057776729295[185] = 0.0;
   out_4862473057776729295[186] = 0.0;
   out_4862473057776729295[187] = 0.0;
   out_4862473057776729295[188] = 0.0;
   out_4862473057776729295[189] = 0.0;
   out_4862473057776729295[190] = 1.0;
   out_4862473057776729295[191] = 0.0;
   out_4862473057776729295[192] = 0.0;
   out_4862473057776729295[193] = 0.0;
   out_4862473057776729295[194] = 0.0;
   out_4862473057776729295[195] = 0.0;
   out_4862473057776729295[196] = 0.0;
   out_4862473057776729295[197] = 0.0;
   out_4862473057776729295[198] = 0.0;
   out_4862473057776729295[199] = 0.0;
   out_4862473057776729295[200] = 0.0;
   out_4862473057776729295[201] = 0.0;
   out_4862473057776729295[202] = 0.0;
   out_4862473057776729295[203] = 0.0;
   out_4862473057776729295[204] = 0.0;
   out_4862473057776729295[205] = 0.0;
   out_4862473057776729295[206] = 0.0;
   out_4862473057776729295[207] = 0.0;
   out_4862473057776729295[208] = 0.0;
   out_4862473057776729295[209] = 1.0;
   out_4862473057776729295[210] = 0.0;
   out_4862473057776729295[211] = 0.0;
   out_4862473057776729295[212] = 0.0;
   out_4862473057776729295[213] = 0.0;
   out_4862473057776729295[214] = 0.0;
   out_4862473057776729295[215] = 0.0;
   out_4862473057776729295[216] = 0.0;
   out_4862473057776729295[217] = 0.0;
   out_4862473057776729295[218] = 0.0;
   out_4862473057776729295[219] = 0.0;
   out_4862473057776729295[220] = 0.0;
   out_4862473057776729295[221] = 0.0;
   out_4862473057776729295[222] = 0.0;
   out_4862473057776729295[223] = 0.0;
   out_4862473057776729295[224] = 0.0;
   out_4862473057776729295[225] = 0.0;
   out_4862473057776729295[226] = 0.0;
   out_4862473057776729295[227] = 0.0;
   out_4862473057776729295[228] = 1.0;
   out_4862473057776729295[229] = 0.0;
   out_4862473057776729295[230] = 0.0;
   out_4862473057776729295[231] = 0.0;
   out_4862473057776729295[232] = 0.0;
   out_4862473057776729295[233] = 0.0;
   out_4862473057776729295[234] = 0.0;
   out_4862473057776729295[235] = 0.0;
   out_4862473057776729295[236] = 0.0;
   out_4862473057776729295[237] = 0.0;
   out_4862473057776729295[238] = 0.0;
   out_4862473057776729295[239] = 0.0;
   out_4862473057776729295[240] = 0.0;
   out_4862473057776729295[241] = 0.0;
   out_4862473057776729295[242] = 0.0;
   out_4862473057776729295[243] = 0.0;
   out_4862473057776729295[244] = 0.0;
   out_4862473057776729295[245] = 0.0;
   out_4862473057776729295[246] = 0.0;
   out_4862473057776729295[247] = 1.0;
   out_4862473057776729295[248] = 0.0;
   out_4862473057776729295[249] = 0.0;
   out_4862473057776729295[250] = 0.0;
   out_4862473057776729295[251] = 0.0;
   out_4862473057776729295[252] = 0.0;
   out_4862473057776729295[253] = 0.0;
   out_4862473057776729295[254] = 0.0;
   out_4862473057776729295[255] = 0.0;
   out_4862473057776729295[256] = 0.0;
   out_4862473057776729295[257] = 0.0;
   out_4862473057776729295[258] = 0.0;
   out_4862473057776729295[259] = 0.0;
   out_4862473057776729295[260] = 0.0;
   out_4862473057776729295[261] = 0.0;
   out_4862473057776729295[262] = 0.0;
   out_4862473057776729295[263] = 0.0;
   out_4862473057776729295[264] = 0.0;
   out_4862473057776729295[265] = 0.0;
   out_4862473057776729295[266] = 1.0;
   out_4862473057776729295[267] = 0.0;
   out_4862473057776729295[268] = 0.0;
   out_4862473057776729295[269] = 0.0;
   out_4862473057776729295[270] = 0.0;
   out_4862473057776729295[271] = 0.0;
   out_4862473057776729295[272] = 0.0;
   out_4862473057776729295[273] = 0.0;
   out_4862473057776729295[274] = 0.0;
   out_4862473057776729295[275] = 0.0;
   out_4862473057776729295[276] = 0.0;
   out_4862473057776729295[277] = 0.0;
   out_4862473057776729295[278] = 0.0;
   out_4862473057776729295[279] = 0.0;
   out_4862473057776729295[280] = 0.0;
   out_4862473057776729295[281] = 0.0;
   out_4862473057776729295[282] = 0.0;
   out_4862473057776729295[283] = 0.0;
   out_4862473057776729295[284] = 0.0;
   out_4862473057776729295[285] = 1.0;
   out_4862473057776729295[286] = 0.0;
   out_4862473057776729295[287] = 0.0;
   out_4862473057776729295[288] = 0.0;
   out_4862473057776729295[289] = 0.0;
   out_4862473057776729295[290] = 0.0;
   out_4862473057776729295[291] = 0.0;
   out_4862473057776729295[292] = 0.0;
   out_4862473057776729295[293] = 0.0;
   out_4862473057776729295[294] = 0.0;
   out_4862473057776729295[295] = 0.0;
   out_4862473057776729295[296] = 0.0;
   out_4862473057776729295[297] = 0.0;
   out_4862473057776729295[298] = 0.0;
   out_4862473057776729295[299] = 0.0;
   out_4862473057776729295[300] = 0.0;
   out_4862473057776729295[301] = 0.0;
   out_4862473057776729295[302] = 0.0;
   out_4862473057776729295[303] = 0.0;
   out_4862473057776729295[304] = 1.0;
   out_4862473057776729295[305] = 0.0;
   out_4862473057776729295[306] = 0.0;
   out_4862473057776729295[307] = 0.0;
   out_4862473057776729295[308] = 0.0;
   out_4862473057776729295[309] = 0.0;
   out_4862473057776729295[310] = 0.0;
   out_4862473057776729295[311] = 0.0;
   out_4862473057776729295[312] = 0.0;
   out_4862473057776729295[313] = 0.0;
   out_4862473057776729295[314] = 0.0;
   out_4862473057776729295[315] = 0.0;
   out_4862473057776729295[316] = 0.0;
   out_4862473057776729295[317] = 0.0;
   out_4862473057776729295[318] = 0.0;
   out_4862473057776729295[319] = 0.0;
   out_4862473057776729295[320] = 0.0;
   out_4862473057776729295[321] = 0.0;
   out_4862473057776729295[322] = 0.0;
   out_4862473057776729295[323] = 1.0;
}
void f_fun(double *state, double dt, double *out_4804084248980058916) {
   out_4804084248980058916[0] = atan2((sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) + cos(dt*state[6])*cos(dt*state[8]))*sin(state[0])*cos(state[1]) - (sin(dt*state[6])*sin(dt*state[7])*cos(dt*state[8]) - sin(dt*state[8])*cos(dt*state[6]))*sin(state[1]) + sin(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), -(sin(dt*state[6])*sin(dt*state[8]) + sin(dt*state[7])*cos(dt*state[6])*cos(dt*state[8]))*sin(state[1]) + (-sin(dt*state[6])*cos(dt*state[8]) + sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*sin(state[0])*cos(state[1]) + cos(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]));
   out_4804084248980058916[1] = asin(sin(dt*state[7])*cos(state[0])*cos(state[1]) - sin(dt*state[8])*sin(state[0])*cos(dt*state[7])*cos(state[1]) + sin(state[1])*cos(dt*state[7])*cos(dt*state[8]));
   out_4804084248980058916[2] = atan2(-(-sin(state[0])*cos(state[2]) + sin(state[1])*sin(state[2])*cos(state[0]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*sin(state[2]) + cos(state[0])*cos(state[2]))*sin(dt*state[8])*cos(dt*state[7]) + sin(state[2])*cos(dt*state[7])*cos(dt*state[8])*cos(state[1]), -(sin(state[0])*sin(state[2]) + sin(state[1])*cos(state[0])*cos(state[2]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*sin(dt*state[8])*cos(dt*state[7]) + cos(dt*state[7])*cos(dt*state[8])*cos(state[1])*cos(state[2]));
   out_4804084248980058916[3] = dt*state[12] + state[3];
   out_4804084248980058916[4] = dt*state[13] + state[4];
   out_4804084248980058916[5] = dt*state[14] + state[5];
   out_4804084248980058916[6] = state[6];
   out_4804084248980058916[7] = state[7];
   out_4804084248980058916[8] = state[8];
   out_4804084248980058916[9] = state[9];
   out_4804084248980058916[10] = state[10];
   out_4804084248980058916[11] = state[11];
   out_4804084248980058916[12] = state[12];
   out_4804084248980058916[13] = state[13];
   out_4804084248980058916[14] = state[14];
   out_4804084248980058916[15] = state[15];
   out_4804084248980058916[16] = state[16];
   out_4804084248980058916[17] = state[17];
}
void F_fun(double *state, double dt, double *out_2086551701482310520) {
   out_2086551701482310520[0] = ((-sin(dt*state[6])*cos(dt*state[8]) + sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*cos(state[0])*cos(state[1]) - sin(state[0])*cos(dt*state[6])*cos(dt*state[7])*cos(state[1]))*(-(sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) + cos(dt*state[6])*cos(dt*state[8]))*sin(state[0])*cos(state[1]) + (sin(dt*state[6])*sin(dt*state[7])*cos(dt*state[8]) - sin(dt*state[8])*cos(dt*state[6]))*sin(state[1]) - sin(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]))/(pow(-(sin(dt*state[6])*sin(dt*state[8]) + sin(dt*state[7])*cos(dt*state[6])*cos(dt*state[8]))*sin(state[1]) + (-sin(dt*state[6])*cos(dt*state[8]) + sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*sin(state[0])*cos(state[1]) + cos(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2) + pow((sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) + cos(dt*state[6])*cos(dt*state[8]))*sin(state[0])*cos(state[1]) - (sin(dt*state[6])*sin(dt*state[7])*cos(dt*state[8]) - sin(dt*state[8])*cos(dt*state[6]))*sin(state[1]) + sin(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2)) + ((sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) + cos(dt*state[6])*cos(dt*state[8]))*cos(state[0])*cos(state[1]) - sin(dt*state[6])*sin(state[0])*cos(dt*state[7])*cos(state[1]))*(-(sin(dt*state[6])*sin(dt*state[8]) + sin(dt*state[7])*cos(dt*state[6])*cos(dt*state[8]))*sin(state[1]) + (-sin(dt*state[6])*cos(dt*state[8]) + sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*sin(state[0])*cos(state[1]) + cos(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]))/(pow(-(sin(dt*state[6])*sin(dt*state[8]) + sin(dt*state[7])*cos(dt*state[6])*cos(dt*state[8]))*sin(state[1]) + (-sin(dt*state[6])*cos(dt*state[8]) + sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*sin(state[0])*cos(state[1]) + cos(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2) + pow((sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) + cos(dt*state[6])*cos(dt*state[8]))*sin(state[0])*cos(state[1]) - (sin(dt*state[6])*sin(dt*state[7])*cos(dt*state[8]) - sin(dt*state[8])*cos(dt*state[6]))*sin(state[1]) + sin(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2));
   out_2086551701482310520[1] = ((-sin(dt*state[6])*sin(dt*state[8]) - sin(dt*state[7])*cos(dt*state[6])*cos(dt*state[8]))*cos(state[1]) - (-sin(dt*state[6])*cos(dt*state[8]) + sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*sin(state[0])*sin(state[1]) - sin(state[1])*cos(dt*state[6])*cos(dt*state[7])*cos(state[0]))*(-(sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) + cos(dt*state[6])*cos(dt*state[8]))*sin(state[0])*cos(state[1]) + (sin(dt*state[6])*sin(dt*state[7])*cos(dt*state[8]) - sin(dt*state[8])*cos(dt*state[6]))*sin(state[1]) - sin(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]))/(pow(-(sin(dt*state[6])*sin(dt*state[8]) + sin(dt*state[7])*cos(dt*state[6])*cos(dt*state[8]))*sin(state[1]) + (-sin(dt*state[6])*cos(dt*state[8]) + sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*sin(state[0])*cos(state[1]) + cos(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2) + pow((sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) + cos(dt*state[6])*cos(dt*state[8]))*sin(state[0])*cos(state[1]) - (sin(dt*state[6])*sin(dt*state[7])*cos(dt*state[8]) - sin(dt*state[8])*cos(dt*state[6]))*sin(state[1]) + sin(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2)) + (-(sin(dt*state[6])*sin(dt*state[8]) + sin(dt*state[7])*cos(dt*state[6])*cos(dt*state[8]))*sin(state[1]) + (-sin(dt*state[6])*cos(dt*state[8]) + sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*sin(state[0])*cos(state[1]) + cos(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]))*(-(sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) + cos(dt*state[6])*cos(dt*state[8]))*sin(state[0])*sin(state[1]) + (-sin(dt*state[6])*sin(dt*state[7])*cos(dt*state[8]) + sin(dt*state[8])*cos(dt*state[6]))*cos(state[1]) - sin(dt*state[6])*sin(state[1])*cos(dt*state[7])*cos(state[0]))/(pow(-(sin(dt*state[6])*sin(dt*state[8]) + sin(dt*state[7])*cos(dt*state[6])*cos(dt*state[8]))*sin(state[1]) + (-sin(dt*state[6])*cos(dt*state[8]) + sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*sin(state[0])*cos(state[1]) + cos(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2) + pow((sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) + cos(dt*state[6])*cos(dt*state[8]))*sin(state[0])*cos(state[1]) - (sin(dt*state[6])*sin(dt*state[7])*cos(dt*state[8]) - sin(dt*state[8])*cos(dt*state[6]))*sin(state[1]) + sin(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2));
   out_2086551701482310520[2] = 0;
   out_2086551701482310520[3] = 0;
   out_2086551701482310520[4] = 0;
   out_2086551701482310520[5] = 0;
   out_2086551701482310520[6] = (-(sin(dt*state[6])*sin(dt*state[8]) + sin(dt*state[7])*cos(dt*state[6])*cos(dt*state[8]))*sin(state[1]) + (-sin(dt*state[6])*cos(dt*state[8]) + sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*sin(state[0])*cos(state[1]) + cos(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]))*(dt*cos(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]) + (-dt*sin(dt*state[6])*sin(dt*state[8]) - dt*sin(dt*state[7])*cos(dt*state[6])*cos(dt*state[8]))*sin(state[1]) + (-dt*sin(dt*state[6])*cos(dt*state[8]) + dt*sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*sin(state[0])*cos(state[1]))/(pow(-(sin(dt*state[6])*sin(dt*state[8]) + sin(dt*state[7])*cos(dt*state[6])*cos(dt*state[8]))*sin(state[1]) + (-sin(dt*state[6])*cos(dt*state[8]) + sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*sin(state[0])*cos(state[1]) + cos(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2) + pow((sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) + cos(dt*state[6])*cos(dt*state[8]))*sin(state[0])*cos(state[1]) - (sin(dt*state[6])*sin(dt*state[7])*cos(dt*state[8]) - sin(dt*state[8])*cos(dt*state[6]))*sin(state[1]) + sin(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2)) + (-(sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) + cos(dt*state[6])*cos(dt*state[8]))*sin(state[0])*cos(state[1]) + (sin(dt*state[6])*sin(dt*state[7])*cos(dt*state[8]) - sin(dt*state[8])*cos(dt*state[6]))*sin(state[1]) - sin(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]))*(-dt*sin(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]) + (-dt*sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) - dt*cos(dt*state[6])*cos(dt*state[8]))*sin(state[0])*cos(state[1]) + (dt*sin(dt*state[6])*sin(dt*state[7])*cos(dt*state[8]) - dt*sin(dt*state[8])*cos(dt*state[6]))*sin(state[1]))/(pow(-(sin(dt*state[6])*sin(dt*state[8]) + sin(dt*state[7])*cos(dt*state[6])*cos(dt*state[8]))*sin(state[1]) + (-sin(dt*state[6])*cos(dt*state[8]) + sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*sin(state[0])*cos(state[1]) + cos(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2) + pow((sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) + cos(dt*state[6])*cos(dt*state[8]))*sin(state[0])*cos(state[1]) - (sin(dt*state[6])*sin(dt*state[7])*cos(dt*state[8]) - sin(dt*state[8])*cos(dt*state[6]))*sin(state[1]) + sin(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2));
   out_2086551701482310520[7] = (-(sin(dt*state[6])*sin(dt*state[8]) + sin(dt*state[7])*cos(dt*state[6])*cos(dt*state[8]))*sin(state[1]) + (-sin(dt*state[6])*cos(dt*state[8]) + sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*sin(state[0])*cos(state[1]) + cos(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]))*(-dt*sin(dt*state[6])*sin(dt*state[7])*cos(state[0])*cos(state[1]) + dt*sin(dt*state[6])*sin(dt*state[8])*sin(state[0])*cos(dt*state[7])*cos(state[1]) - dt*sin(dt*state[6])*sin(state[1])*cos(dt*state[7])*cos(dt*state[8]))/(pow(-(sin(dt*state[6])*sin(dt*state[8]) + sin(dt*state[7])*cos(dt*state[6])*cos(dt*state[8]))*sin(state[1]) + (-sin(dt*state[6])*cos(dt*state[8]) + sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*sin(state[0])*cos(state[1]) + cos(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2) + pow((sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) + cos(dt*state[6])*cos(dt*state[8]))*sin(state[0])*cos(state[1]) - (sin(dt*state[6])*sin(dt*state[7])*cos(dt*state[8]) - sin(dt*state[8])*cos(dt*state[6]))*sin(state[1]) + sin(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2)) + (-(sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) + cos(dt*state[6])*cos(dt*state[8]))*sin(state[0])*cos(state[1]) + (sin(dt*state[6])*sin(dt*state[7])*cos(dt*state[8]) - sin(dt*state[8])*cos(dt*state[6]))*sin(state[1]) - sin(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]))*(-dt*sin(dt*state[7])*cos(dt*state[6])*cos(state[0])*cos(state[1]) + dt*sin(dt*state[8])*sin(state[0])*cos(dt*state[6])*cos(dt*state[7])*cos(state[1]) - dt*sin(state[1])*cos(dt*state[6])*cos(dt*state[7])*cos(dt*state[8]))/(pow(-(sin(dt*state[6])*sin(dt*state[8]) + sin(dt*state[7])*cos(dt*state[6])*cos(dt*state[8]))*sin(state[1]) + (-sin(dt*state[6])*cos(dt*state[8]) + sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*sin(state[0])*cos(state[1]) + cos(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2) + pow((sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) + cos(dt*state[6])*cos(dt*state[8]))*sin(state[0])*cos(state[1]) - (sin(dt*state[6])*sin(dt*state[7])*cos(dt*state[8]) - sin(dt*state[8])*cos(dt*state[6]))*sin(state[1]) + sin(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2));
   out_2086551701482310520[8] = ((dt*sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) + dt*cos(dt*state[6])*cos(dt*state[8]))*sin(state[1]) + (dt*sin(dt*state[6])*sin(dt*state[7])*cos(dt*state[8]) - dt*sin(dt*state[8])*cos(dt*state[6]))*sin(state[0])*cos(state[1]))*(-(sin(dt*state[6])*sin(dt*state[8]) + sin(dt*state[7])*cos(dt*state[6])*cos(dt*state[8]))*sin(state[1]) + (-sin(dt*state[6])*cos(dt*state[8]) + sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*sin(state[0])*cos(state[1]) + cos(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]))/(pow(-(sin(dt*state[6])*sin(dt*state[8]) + sin(dt*state[7])*cos(dt*state[6])*cos(dt*state[8]))*sin(state[1]) + (-sin(dt*state[6])*cos(dt*state[8]) + sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*sin(state[0])*cos(state[1]) + cos(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2) + pow((sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) + cos(dt*state[6])*cos(dt*state[8]))*sin(state[0])*cos(state[1]) - (sin(dt*state[6])*sin(dt*state[7])*cos(dt*state[8]) - sin(dt*state[8])*cos(dt*state[6]))*sin(state[1]) + sin(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2)) + ((dt*sin(dt*state[6])*sin(dt*state[8]) + dt*sin(dt*state[7])*cos(dt*state[6])*cos(dt*state[8]))*sin(state[0])*cos(state[1]) + (-dt*sin(dt*state[6])*cos(dt*state[8]) + dt*sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*sin(state[1]))*(-(sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) + cos(dt*state[6])*cos(dt*state[8]))*sin(state[0])*cos(state[1]) + (sin(dt*state[6])*sin(dt*state[7])*cos(dt*state[8]) - sin(dt*state[8])*cos(dt*state[6]))*sin(state[1]) - sin(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]))/(pow(-(sin(dt*state[6])*sin(dt*state[8]) + sin(dt*state[7])*cos(dt*state[6])*cos(dt*state[8]))*sin(state[1]) + (-sin(dt*state[6])*cos(dt*state[8]) + sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*sin(state[0])*cos(state[1]) + cos(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2) + pow((sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) + cos(dt*state[6])*cos(dt*state[8]))*sin(state[0])*cos(state[1]) - (sin(dt*state[6])*sin(dt*state[7])*cos(dt*state[8]) - sin(dt*state[8])*cos(dt*state[6]))*sin(state[1]) + sin(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2));
   out_2086551701482310520[9] = 0;
   out_2086551701482310520[10] = 0;
   out_2086551701482310520[11] = 0;
   out_2086551701482310520[12] = 0;
   out_2086551701482310520[13] = 0;
   out_2086551701482310520[14] = 0;
   out_2086551701482310520[15] = 0;
   out_2086551701482310520[16] = 0;
   out_2086551701482310520[17] = 0;
   out_2086551701482310520[18] = (-sin(dt*state[7])*sin(state[0])*cos(state[1]) - sin(dt*state[8])*cos(dt*state[7])*cos(state[0])*cos(state[1]))/sqrt(1 - pow(sin(dt*state[7])*cos(state[0])*cos(state[1]) - sin(dt*state[8])*sin(state[0])*cos(dt*state[7])*cos(state[1]) + sin(state[1])*cos(dt*state[7])*cos(dt*state[8]), 2));
   out_2086551701482310520[19] = (-sin(dt*state[7])*sin(state[1])*cos(state[0]) + sin(dt*state[8])*sin(state[0])*sin(state[1])*cos(dt*state[7]) + cos(dt*state[7])*cos(dt*state[8])*cos(state[1]))/sqrt(1 - pow(sin(dt*state[7])*cos(state[0])*cos(state[1]) - sin(dt*state[8])*sin(state[0])*cos(dt*state[7])*cos(state[1]) + sin(state[1])*cos(dt*state[7])*cos(dt*state[8]), 2));
   out_2086551701482310520[20] = 0;
   out_2086551701482310520[21] = 0;
   out_2086551701482310520[22] = 0;
   out_2086551701482310520[23] = 0;
   out_2086551701482310520[24] = 0;
   out_2086551701482310520[25] = (dt*sin(dt*state[7])*sin(dt*state[8])*sin(state[0])*cos(state[1]) - dt*sin(dt*state[7])*sin(state[1])*cos(dt*state[8]) + dt*cos(dt*state[7])*cos(state[0])*cos(state[1]))/sqrt(1 - pow(sin(dt*state[7])*cos(state[0])*cos(state[1]) - sin(dt*state[8])*sin(state[0])*cos(dt*state[7])*cos(state[1]) + sin(state[1])*cos(dt*state[7])*cos(dt*state[8]), 2));
   out_2086551701482310520[26] = (-dt*sin(dt*state[8])*sin(state[1])*cos(dt*state[7]) - dt*sin(state[0])*cos(dt*state[7])*cos(dt*state[8])*cos(state[1]))/sqrt(1 - pow(sin(dt*state[7])*cos(state[0])*cos(state[1]) - sin(dt*state[8])*sin(state[0])*cos(dt*state[7])*cos(state[1]) + sin(state[1])*cos(dt*state[7])*cos(dt*state[8]), 2));
   out_2086551701482310520[27] = 0;
   out_2086551701482310520[28] = 0;
   out_2086551701482310520[29] = 0;
   out_2086551701482310520[30] = 0;
   out_2086551701482310520[31] = 0;
   out_2086551701482310520[32] = 0;
   out_2086551701482310520[33] = 0;
   out_2086551701482310520[34] = 0;
   out_2086551701482310520[35] = 0;
   out_2086551701482310520[36] = ((sin(state[0])*sin(state[2]) + sin(state[1])*cos(state[0])*cos(state[2]))*sin(dt*state[8])*cos(dt*state[7]) + (sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*sin(dt*state[7]))*((-sin(state[0])*cos(state[2]) + sin(state[1])*sin(state[2])*cos(state[0]))*sin(dt*state[7]) - (sin(state[0])*sin(state[1])*sin(state[2]) + cos(state[0])*cos(state[2]))*sin(dt*state[8])*cos(dt*state[7]) - sin(state[2])*cos(dt*state[7])*cos(dt*state[8])*cos(state[1]))/(pow(-(sin(state[0])*sin(state[2]) + sin(state[1])*cos(state[0])*cos(state[2]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*sin(dt*state[8])*cos(dt*state[7]) + cos(dt*state[7])*cos(dt*state[8])*cos(state[1])*cos(state[2]), 2) + pow(-(-sin(state[0])*cos(state[2]) + sin(state[1])*sin(state[2])*cos(state[0]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*sin(state[2]) + cos(state[0])*cos(state[2]))*sin(dt*state[8])*cos(dt*state[7]) + sin(state[2])*cos(dt*state[7])*cos(dt*state[8])*cos(state[1]), 2)) + ((-sin(state[0])*cos(state[2]) + sin(state[1])*sin(state[2])*cos(state[0]))*sin(dt*state[8])*cos(dt*state[7]) + (sin(state[0])*sin(state[1])*sin(state[2]) + cos(state[0])*cos(state[2]))*sin(dt*state[7]))*(-(sin(state[0])*sin(state[2]) + sin(state[1])*cos(state[0])*cos(state[2]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*sin(dt*state[8])*cos(dt*state[7]) + cos(dt*state[7])*cos(dt*state[8])*cos(state[1])*cos(state[2]))/(pow(-(sin(state[0])*sin(state[2]) + sin(state[1])*cos(state[0])*cos(state[2]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*sin(dt*state[8])*cos(dt*state[7]) + cos(dt*state[7])*cos(dt*state[8])*cos(state[1])*cos(state[2]), 2) + pow(-(-sin(state[0])*cos(state[2]) + sin(state[1])*sin(state[2])*cos(state[0]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*sin(state[2]) + cos(state[0])*cos(state[2]))*sin(dt*state[8])*cos(dt*state[7]) + sin(state[2])*cos(dt*state[7])*cos(dt*state[8])*cos(state[1]), 2));
   out_2086551701482310520[37] = (-(sin(state[0])*sin(state[2]) + sin(state[1])*cos(state[0])*cos(state[2]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*sin(dt*state[8])*cos(dt*state[7]) + cos(dt*state[7])*cos(dt*state[8])*cos(state[1])*cos(state[2]))*(-sin(dt*state[7])*sin(state[2])*cos(state[0])*cos(state[1]) + sin(dt*state[8])*sin(state[0])*sin(state[2])*cos(dt*state[7])*cos(state[1]) - sin(state[1])*sin(state[2])*cos(dt*state[7])*cos(dt*state[8]))/(pow(-(sin(state[0])*sin(state[2]) + sin(state[1])*cos(state[0])*cos(state[2]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*sin(dt*state[8])*cos(dt*state[7]) + cos(dt*state[7])*cos(dt*state[8])*cos(state[1])*cos(state[2]), 2) + pow(-(-sin(state[0])*cos(state[2]) + sin(state[1])*sin(state[2])*cos(state[0]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*sin(state[2]) + cos(state[0])*cos(state[2]))*sin(dt*state[8])*cos(dt*state[7]) + sin(state[2])*cos(dt*state[7])*cos(dt*state[8])*cos(state[1]), 2)) + ((-sin(state[0])*cos(state[2]) + sin(state[1])*sin(state[2])*cos(state[0]))*sin(dt*state[7]) - (sin(state[0])*sin(state[1])*sin(state[2]) + cos(state[0])*cos(state[2]))*sin(dt*state[8])*cos(dt*state[7]) - sin(state[2])*cos(dt*state[7])*cos(dt*state[8])*cos(state[1]))*(-sin(dt*state[7])*cos(state[0])*cos(state[1])*cos(state[2]) + sin(dt*state[8])*sin(state[0])*cos(dt*state[7])*cos(state[1])*cos(state[2]) - sin(state[1])*cos(dt*state[7])*cos(dt*state[8])*cos(state[2]))/(pow(-(sin(state[0])*sin(state[2]) + sin(state[1])*cos(state[0])*cos(state[2]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*sin(dt*state[8])*cos(dt*state[7]) + cos(dt*state[7])*cos(dt*state[8])*cos(state[1])*cos(state[2]), 2) + pow(-(-sin(state[0])*cos(state[2]) + sin(state[1])*sin(state[2])*cos(state[0]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*sin(state[2]) + cos(state[0])*cos(state[2]))*sin(dt*state[8])*cos(dt*state[7]) + sin(state[2])*cos(dt*state[7])*cos(dt*state[8])*cos(state[1]), 2));
   out_2086551701482310520[38] = ((-sin(state[0])*sin(state[2]) - sin(state[1])*cos(state[0])*cos(state[2]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*sin(dt*state[8])*cos(dt*state[7]) + cos(dt*state[7])*cos(dt*state[8])*cos(state[1])*cos(state[2]))*(-(sin(state[0])*sin(state[2]) + sin(state[1])*cos(state[0])*cos(state[2]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*sin(dt*state[8])*cos(dt*state[7]) + cos(dt*state[7])*cos(dt*state[8])*cos(state[1])*cos(state[2]))/(pow(-(sin(state[0])*sin(state[2]) + sin(state[1])*cos(state[0])*cos(state[2]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*sin(dt*state[8])*cos(dt*state[7]) + cos(dt*state[7])*cos(dt*state[8])*cos(state[1])*cos(state[2]), 2) + pow(-(-sin(state[0])*cos(state[2]) + sin(state[1])*sin(state[2])*cos(state[0]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*sin(state[2]) + cos(state[0])*cos(state[2]))*sin(dt*state[8])*cos(dt*state[7]) + sin(state[2])*cos(dt*state[7])*cos(dt*state[8])*cos(state[1]), 2)) + ((-sin(state[0])*cos(state[2]) + sin(state[1])*sin(state[2])*cos(state[0]))*sin(dt*state[7]) + (-sin(state[0])*sin(state[1])*sin(state[2]) - cos(state[0])*cos(state[2]))*sin(dt*state[8])*cos(dt*state[7]) - sin(state[2])*cos(dt*state[7])*cos(dt*state[8])*cos(state[1]))*((-sin(state[0])*cos(state[2]) + sin(state[1])*sin(state[2])*cos(state[0]))*sin(dt*state[7]) - (sin(state[0])*sin(state[1])*sin(state[2]) + cos(state[0])*cos(state[2]))*sin(dt*state[8])*cos(dt*state[7]) - sin(state[2])*cos(dt*state[7])*cos(dt*state[8])*cos(state[1]))/(pow(-(sin(state[0])*sin(state[2]) + sin(state[1])*cos(state[0])*cos(state[2]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*sin(dt*state[8])*cos(dt*state[7]) + cos(dt*state[7])*cos(dt*state[8])*cos(state[1])*cos(state[2]), 2) + pow(-(-sin(state[0])*cos(state[2]) + sin(state[1])*sin(state[2])*cos(state[0]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*sin(state[2]) + cos(state[0])*cos(state[2]))*sin(dt*state[8])*cos(dt*state[7]) + sin(state[2])*cos(dt*state[7])*cos(dt*state[8])*cos(state[1]), 2));
   out_2086551701482310520[39] = 0;
   out_2086551701482310520[40] = 0;
   out_2086551701482310520[41] = 0;
   out_2086551701482310520[42] = 0;
   out_2086551701482310520[43] = (-(sin(state[0])*sin(state[2]) + sin(state[1])*cos(state[0])*cos(state[2]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*sin(dt*state[8])*cos(dt*state[7]) + cos(dt*state[7])*cos(dt*state[8])*cos(state[1])*cos(state[2]))*(dt*(sin(state[0])*cos(state[2]) - sin(state[1])*sin(state[2])*cos(state[0]))*cos(dt*state[7]) - dt*(sin(state[0])*sin(state[1])*sin(state[2]) + cos(state[0])*cos(state[2]))*sin(dt*state[7])*sin(dt*state[8]) - dt*sin(dt*state[7])*sin(state[2])*cos(dt*state[8])*cos(state[1]))/(pow(-(sin(state[0])*sin(state[2]) + sin(state[1])*cos(state[0])*cos(state[2]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*sin(dt*state[8])*cos(dt*state[7]) + cos(dt*state[7])*cos(dt*state[8])*cos(state[1])*cos(state[2]), 2) + pow(-(-sin(state[0])*cos(state[2]) + sin(state[1])*sin(state[2])*cos(state[0]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*sin(state[2]) + cos(state[0])*cos(state[2]))*sin(dt*state[8])*cos(dt*state[7]) + sin(state[2])*cos(dt*state[7])*cos(dt*state[8])*cos(state[1]), 2)) + ((-sin(state[0])*cos(state[2]) + sin(state[1])*sin(state[2])*cos(state[0]))*sin(dt*state[7]) - (sin(state[0])*sin(state[1])*sin(state[2]) + cos(state[0])*cos(state[2]))*sin(dt*state[8])*cos(dt*state[7]) - sin(state[2])*cos(dt*state[7])*cos(dt*state[8])*cos(state[1]))*(dt*(-sin(state[0])*sin(state[2]) - sin(state[1])*cos(state[0])*cos(state[2]))*cos(dt*state[7]) - dt*(sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*sin(dt*state[7])*sin(dt*state[8]) - dt*sin(dt*state[7])*cos(dt*state[8])*cos(state[1])*cos(state[2]))/(pow(-(sin(state[0])*sin(state[2]) + sin(state[1])*cos(state[0])*cos(state[2]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*sin(dt*state[8])*cos(dt*state[7]) + cos(dt*state[7])*cos(dt*state[8])*cos(state[1])*cos(state[2]), 2) + pow(-(-sin(state[0])*cos(state[2]) + sin(state[1])*sin(state[2])*cos(state[0]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*sin(state[2]) + cos(state[0])*cos(state[2]))*sin(dt*state[8])*cos(dt*state[7]) + sin(state[2])*cos(dt*state[7])*cos(dt*state[8])*cos(state[1]), 2));
   out_2086551701482310520[44] = (dt*(sin(state[0])*sin(state[1])*sin(state[2]) + cos(state[0])*cos(state[2]))*cos(dt*state[7])*cos(dt*state[8]) - dt*sin(dt*state[8])*sin(state[2])*cos(dt*state[7])*cos(state[1]))*(-(sin(state[0])*sin(state[2]) + sin(state[1])*cos(state[0])*cos(state[2]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*sin(dt*state[8])*cos(dt*state[7]) + cos(dt*state[7])*cos(dt*state[8])*cos(state[1])*cos(state[2]))/(pow(-(sin(state[0])*sin(state[2]) + sin(state[1])*cos(state[0])*cos(state[2]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*sin(dt*state[8])*cos(dt*state[7]) + cos(dt*state[7])*cos(dt*state[8])*cos(state[1])*cos(state[2]), 2) + pow(-(-sin(state[0])*cos(state[2]) + sin(state[1])*sin(state[2])*cos(state[0]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*sin(state[2]) + cos(state[0])*cos(state[2]))*sin(dt*state[8])*cos(dt*state[7]) + sin(state[2])*cos(dt*state[7])*cos(dt*state[8])*cos(state[1]), 2)) + (dt*(sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*cos(dt*state[7])*cos(dt*state[8]) - dt*sin(dt*state[8])*cos(dt*state[7])*cos(state[1])*cos(state[2]))*((-sin(state[0])*cos(state[2]) + sin(state[1])*sin(state[2])*cos(state[0]))*sin(dt*state[7]) - (sin(state[0])*sin(state[1])*sin(state[2]) + cos(state[0])*cos(state[2]))*sin(dt*state[8])*cos(dt*state[7]) - sin(state[2])*cos(dt*state[7])*cos(dt*state[8])*cos(state[1]))/(pow(-(sin(state[0])*sin(state[2]) + sin(state[1])*cos(state[0])*cos(state[2]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*sin(dt*state[8])*cos(dt*state[7]) + cos(dt*state[7])*cos(dt*state[8])*cos(state[1])*cos(state[2]), 2) + pow(-(-sin(state[0])*cos(state[2]) + sin(state[1])*sin(state[2])*cos(state[0]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*sin(state[2]) + cos(state[0])*cos(state[2]))*sin(dt*state[8])*cos(dt*state[7]) + sin(state[2])*cos(dt*state[7])*cos(dt*state[8])*cos(state[1]), 2));
   out_2086551701482310520[45] = 0;
   out_2086551701482310520[46] = 0;
   out_2086551701482310520[47] = 0;
   out_2086551701482310520[48] = 0;
   out_2086551701482310520[49] = 0;
   out_2086551701482310520[50] = 0;
   out_2086551701482310520[51] = 0;
   out_2086551701482310520[52] = 0;
   out_2086551701482310520[53] = 0;
   out_2086551701482310520[54] = 0;
   out_2086551701482310520[55] = 0;
   out_2086551701482310520[56] = 0;
   out_2086551701482310520[57] = 1;
   out_2086551701482310520[58] = 0;
   out_2086551701482310520[59] = 0;
   out_2086551701482310520[60] = 0;
   out_2086551701482310520[61] = 0;
   out_2086551701482310520[62] = 0;
   out_2086551701482310520[63] = 0;
   out_2086551701482310520[64] = 0;
   out_2086551701482310520[65] = 0;
   out_2086551701482310520[66] = dt;
   out_2086551701482310520[67] = 0;
   out_2086551701482310520[68] = 0;
   out_2086551701482310520[69] = 0;
   out_2086551701482310520[70] = 0;
   out_2086551701482310520[71] = 0;
   out_2086551701482310520[72] = 0;
   out_2086551701482310520[73] = 0;
   out_2086551701482310520[74] = 0;
   out_2086551701482310520[75] = 0;
   out_2086551701482310520[76] = 1;
   out_2086551701482310520[77] = 0;
   out_2086551701482310520[78] = 0;
   out_2086551701482310520[79] = 0;
   out_2086551701482310520[80] = 0;
   out_2086551701482310520[81] = 0;
   out_2086551701482310520[82] = 0;
   out_2086551701482310520[83] = 0;
   out_2086551701482310520[84] = 0;
   out_2086551701482310520[85] = dt;
   out_2086551701482310520[86] = 0;
   out_2086551701482310520[87] = 0;
   out_2086551701482310520[88] = 0;
   out_2086551701482310520[89] = 0;
   out_2086551701482310520[90] = 0;
   out_2086551701482310520[91] = 0;
   out_2086551701482310520[92] = 0;
   out_2086551701482310520[93] = 0;
   out_2086551701482310520[94] = 0;
   out_2086551701482310520[95] = 1;
   out_2086551701482310520[96] = 0;
   out_2086551701482310520[97] = 0;
   out_2086551701482310520[98] = 0;
   out_2086551701482310520[99] = 0;
   out_2086551701482310520[100] = 0;
   out_2086551701482310520[101] = 0;
   out_2086551701482310520[102] = 0;
   out_2086551701482310520[103] = 0;
   out_2086551701482310520[104] = dt;
   out_2086551701482310520[105] = 0;
   out_2086551701482310520[106] = 0;
   out_2086551701482310520[107] = 0;
   out_2086551701482310520[108] = 0;
   out_2086551701482310520[109] = 0;
   out_2086551701482310520[110] = 0;
   out_2086551701482310520[111] = 0;
   out_2086551701482310520[112] = 0;
   out_2086551701482310520[113] = 0;
   out_2086551701482310520[114] = 1;
   out_2086551701482310520[115] = 0;
   out_2086551701482310520[116] = 0;
   out_2086551701482310520[117] = 0;
   out_2086551701482310520[118] = 0;
   out_2086551701482310520[119] = 0;
   out_2086551701482310520[120] = 0;
   out_2086551701482310520[121] = 0;
   out_2086551701482310520[122] = 0;
   out_2086551701482310520[123] = 0;
   out_2086551701482310520[124] = 0;
   out_2086551701482310520[125] = 0;
   out_2086551701482310520[126] = 0;
   out_2086551701482310520[127] = 0;
   out_2086551701482310520[128] = 0;
   out_2086551701482310520[129] = 0;
   out_2086551701482310520[130] = 0;
   out_2086551701482310520[131] = 0;
   out_2086551701482310520[132] = 0;
   out_2086551701482310520[133] = 1;
   out_2086551701482310520[134] = 0;
   out_2086551701482310520[135] = 0;
   out_2086551701482310520[136] = 0;
   out_2086551701482310520[137] = 0;
   out_2086551701482310520[138] = 0;
   out_2086551701482310520[139] = 0;
   out_2086551701482310520[140] = 0;
   out_2086551701482310520[141] = 0;
   out_2086551701482310520[142] = 0;
   out_2086551701482310520[143] = 0;
   out_2086551701482310520[144] = 0;
   out_2086551701482310520[145] = 0;
   out_2086551701482310520[146] = 0;
   out_2086551701482310520[147] = 0;
   out_2086551701482310520[148] = 0;
   out_2086551701482310520[149] = 0;
   out_2086551701482310520[150] = 0;
   out_2086551701482310520[151] = 0;
   out_2086551701482310520[152] = 1;
   out_2086551701482310520[153] = 0;
   out_2086551701482310520[154] = 0;
   out_2086551701482310520[155] = 0;
   out_2086551701482310520[156] = 0;
   out_2086551701482310520[157] = 0;
   out_2086551701482310520[158] = 0;
   out_2086551701482310520[159] = 0;
   out_2086551701482310520[160] = 0;
   out_2086551701482310520[161] = 0;
   out_2086551701482310520[162] = 0;
   out_2086551701482310520[163] = 0;
   out_2086551701482310520[164] = 0;
   out_2086551701482310520[165] = 0;
   out_2086551701482310520[166] = 0;
   out_2086551701482310520[167] = 0;
   out_2086551701482310520[168] = 0;
   out_2086551701482310520[169] = 0;
   out_2086551701482310520[170] = 0;
   out_2086551701482310520[171] = 1;
   out_2086551701482310520[172] = 0;
   out_2086551701482310520[173] = 0;
   out_2086551701482310520[174] = 0;
   out_2086551701482310520[175] = 0;
   out_2086551701482310520[176] = 0;
   out_2086551701482310520[177] = 0;
   out_2086551701482310520[178] = 0;
   out_2086551701482310520[179] = 0;
   out_2086551701482310520[180] = 0;
   out_2086551701482310520[181] = 0;
   out_2086551701482310520[182] = 0;
   out_2086551701482310520[183] = 0;
   out_2086551701482310520[184] = 0;
   out_2086551701482310520[185] = 0;
   out_2086551701482310520[186] = 0;
   out_2086551701482310520[187] = 0;
   out_2086551701482310520[188] = 0;
   out_2086551701482310520[189] = 0;
   out_2086551701482310520[190] = 1;
   out_2086551701482310520[191] = 0;
   out_2086551701482310520[192] = 0;
   out_2086551701482310520[193] = 0;
   out_2086551701482310520[194] = 0;
   out_2086551701482310520[195] = 0;
   out_2086551701482310520[196] = 0;
   out_2086551701482310520[197] = 0;
   out_2086551701482310520[198] = 0;
   out_2086551701482310520[199] = 0;
   out_2086551701482310520[200] = 0;
   out_2086551701482310520[201] = 0;
   out_2086551701482310520[202] = 0;
   out_2086551701482310520[203] = 0;
   out_2086551701482310520[204] = 0;
   out_2086551701482310520[205] = 0;
   out_2086551701482310520[206] = 0;
   out_2086551701482310520[207] = 0;
   out_2086551701482310520[208] = 0;
   out_2086551701482310520[209] = 1;
   out_2086551701482310520[210] = 0;
   out_2086551701482310520[211] = 0;
   out_2086551701482310520[212] = 0;
   out_2086551701482310520[213] = 0;
   out_2086551701482310520[214] = 0;
   out_2086551701482310520[215] = 0;
   out_2086551701482310520[216] = 0;
   out_2086551701482310520[217] = 0;
   out_2086551701482310520[218] = 0;
   out_2086551701482310520[219] = 0;
   out_2086551701482310520[220] = 0;
   out_2086551701482310520[221] = 0;
   out_2086551701482310520[222] = 0;
   out_2086551701482310520[223] = 0;
   out_2086551701482310520[224] = 0;
   out_2086551701482310520[225] = 0;
   out_2086551701482310520[226] = 0;
   out_2086551701482310520[227] = 0;
   out_2086551701482310520[228] = 1;
   out_2086551701482310520[229] = 0;
   out_2086551701482310520[230] = 0;
   out_2086551701482310520[231] = 0;
   out_2086551701482310520[232] = 0;
   out_2086551701482310520[233] = 0;
   out_2086551701482310520[234] = 0;
   out_2086551701482310520[235] = 0;
   out_2086551701482310520[236] = 0;
   out_2086551701482310520[237] = 0;
   out_2086551701482310520[238] = 0;
   out_2086551701482310520[239] = 0;
   out_2086551701482310520[240] = 0;
   out_2086551701482310520[241] = 0;
   out_2086551701482310520[242] = 0;
   out_2086551701482310520[243] = 0;
   out_2086551701482310520[244] = 0;
   out_2086551701482310520[245] = 0;
   out_2086551701482310520[246] = 0;
   out_2086551701482310520[247] = 1;
   out_2086551701482310520[248] = 0;
   out_2086551701482310520[249] = 0;
   out_2086551701482310520[250] = 0;
   out_2086551701482310520[251] = 0;
   out_2086551701482310520[252] = 0;
   out_2086551701482310520[253] = 0;
   out_2086551701482310520[254] = 0;
   out_2086551701482310520[255] = 0;
   out_2086551701482310520[256] = 0;
   out_2086551701482310520[257] = 0;
   out_2086551701482310520[258] = 0;
   out_2086551701482310520[259] = 0;
   out_2086551701482310520[260] = 0;
   out_2086551701482310520[261] = 0;
   out_2086551701482310520[262] = 0;
   out_2086551701482310520[263] = 0;
   out_2086551701482310520[264] = 0;
   out_2086551701482310520[265] = 0;
   out_2086551701482310520[266] = 1;
   out_2086551701482310520[267] = 0;
   out_2086551701482310520[268] = 0;
   out_2086551701482310520[269] = 0;
   out_2086551701482310520[270] = 0;
   out_2086551701482310520[271] = 0;
   out_2086551701482310520[272] = 0;
   out_2086551701482310520[273] = 0;
   out_2086551701482310520[274] = 0;
   out_2086551701482310520[275] = 0;
   out_2086551701482310520[276] = 0;
   out_2086551701482310520[277] = 0;
   out_2086551701482310520[278] = 0;
   out_2086551701482310520[279] = 0;
   out_2086551701482310520[280] = 0;
   out_2086551701482310520[281] = 0;
   out_2086551701482310520[282] = 0;
   out_2086551701482310520[283] = 0;
   out_2086551701482310520[284] = 0;
   out_2086551701482310520[285] = 1;
   out_2086551701482310520[286] = 0;
   out_2086551701482310520[287] = 0;
   out_2086551701482310520[288] = 0;
   out_2086551701482310520[289] = 0;
   out_2086551701482310520[290] = 0;
   out_2086551701482310520[291] = 0;
   out_2086551701482310520[292] = 0;
   out_2086551701482310520[293] = 0;
   out_2086551701482310520[294] = 0;
   out_2086551701482310520[295] = 0;
   out_2086551701482310520[296] = 0;
   out_2086551701482310520[297] = 0;
   out_2086551701482310520[298] = 0;
   out_2086551701482310520[299] = 0;
   out_2086551701482310520[300] = 0;
   out_2086551701482310520[301] = 0;
   out_2086551701482310520[302] = 0;
   out_2086551701482310520[303] = 0;
   out_2086551701482310520[304] = 1;
   out_2086551701482310520[305] = 0;
   out_2086551701482310520[306] = 0;
   out_2086551701482310520[307] = 0;
   out_2086551701482310520[308] = 0;
   out_2086551701482310520[309] = 0;
   out_2086551701482310520[310] = 0;
   out_2086551701482310520[311] = 0;
   out_2086551701482310520[312] = 0;
   out_2086551701482310520[313] = 0;
   out_2086551701482310520[314] = 0;
   out_2086551701482310520[315] = 0;
   out_2086551701482310520[316] = 0;
   out_2086551701482310520[317] = 0;
   out_2086551701482310520[318] = 0;
   out_2086551701482310520[319] = 0;
   out_2086551701482310520[320] = 0;
   out_2086551701482310520[321] = 0;
   out_2086551701482310520[322] = 0;
   out_2086551701482310520[323] = 1;
}
void h_4(double *state, double *unused, double *out_5862801733171282451) {
   out_5862801733171282451[0] = state[6] + state[9];
   out_5862801733171282451[1] = state[7] + state[10];
   out_5862801733171282451[2] = state[8] + state[11];
}
void H_4(double *state, double *unused, double *out_8431752630893741586) {
   out_8431752630893741586[0] = 0;
   out_8431752630893741586[1] = 0;
   out_8431752630893741586[2] = 0;
   out_8431752630893741586[3] = 0;
   out_8431752630893741586[4] = 0;
   out_8431752630893741586[5] = 0;
   out_8431752630893741586[6] = 1;
   out_8431752630893741586[7] = 0;
   out_8431752630893741586[8] = 0;
   out_8431752630893741586[9] = 1;
   out_8431752630893741586[10] = 0;
   out_8431752630893741586[11] = 0;
   out_8431752630893741586[12] = 0;
   out_8431752630893741586[13] = 0;
   out_8431752630893741586[14] = 0;
   out_8431752630893741586[15] = 0;
   out_8431752630893741586[16] = 0;
   out_8431752630893741586[17] = 0;
   out_8431752630893741586[18] = 0;
   out_8431752630893741586[19] = 0;
   out_8431752630893741586[20] = 0;
   out_8431752630893741586[21] = 0;
   out_8431752630893741586[22] = 0;
   out_8431752630893741586[23] = 0;
   out_8431752630893741586[24] = 0;
   out_8431752630893741586[25] = 1;
   out_8431752630893741586[26] = 0;
   out_8431752630893741586[27] = 0;
   out_8431752630893741586[28] = 1;
   out_8431752630893741586[29] = 0;
   out_8431752630893741586[30] = 0;
   out_8431752630893741586[31] = 0;
   out_8431752630893741586[32] = 0;
   out_8431752630893741586[33] = 0;
   out_8431752630893741586[34] = 0;
   out_8431752630893741586[35] = 0;
   out_8431752630893741586[36] = 0;
   out_8431752630893741586[37] = 0;
   out_8431752630893741586[38] = 0;
   out_8431752630893741586[39] = 0;
   out_8431752630893741586[40] = 0;
   out_8431752630893741586[41] = 0;
   out_8431752630893741586[42] = 0;
   out_8431752630893741586[43] = 0;
   out_8431752630893741586[44] = 1;
   out_8431752630893741586[45] = 0;
   out_8431752630893741586[46] = 0;
   out_8431752630893741586[47] = 1;
   out_8431752630893741586[48] = 0;
   out_8431752630893741586[49] = 0;
   out_8431752630893741586[50] = 0;
   out_8431752630893741586[51] = 0;
   out_8431752630893741586[52] = 0;
   out_8431752630893741586[53] = 0;
}
void h_10(double *state, double *unused, double *out_5952743802245586640) {
   out_5952743802245586640[0] = 9.8100000000000005*sin(state[1]) - state[4]*state[8] + state[5]*state[7] + state[12] + state[15];
   out_5952743802245586640[1] = -9.8100000000000005*sin(state[0])*cos(state[1]) + state[3]*state[8] - state[5]*state[6] + state[13] + state[16];
   out_5952743802245586640[2] = -9.8100000000000005*cos(state[0])*cos(state[1]) - state[3]*state[7] + state[4]*state[6] + state[14] + state[17];
}
void H_10(double *state, double *unused, double *out_300779930101673655) {
   out_300779930101673655[0] = 0;
   out_300779930101673655[1] = 9.8100000000000005*cos(state[1]);
   out_300779930101673655[2] = 0;
   out_300779930101673655[3] = 0;
   out_300779930101673655[4] = -state[8];
   out_300779930101673655[5] = state[7];
   out_300779930101673655[6] = 0;
   out_300779930101673655[7] = state[5];
   out_300779930101673655[8] = -state[4];
   out_300779930101673655[9] = 0;
   out_300779930101673655[10] = 0;
   out_300779930101673655[11] = 0;
   out_300779930101673655[12] = 1;
   out_300779930101673655[13] = 0;
   out_300779930101673655[14] = 0;
   out_300779930101673655[15] = 1;
   out_300779930101673655[16] = 0;
   out_300779930101673655[17] = 0;
   out_300779930101673655[18] = -9.8100000000000005*cos(state[0])*cos(state[1]);
   out_300779930101673655[19] = 9.8100000000000005*sin(state[0])*sin(state[1]);
   out_300779930101673655[20] = 0;
   out_300779930101673655[21] = state[8];
   out_300779930101673655[22] = 0;
   out_300779930101673655[23] = -state[6];
   out_300779930101673655[24] = -state[5];
   out_300779930101673655[25] = 0;
   out_300779930101673655[26] = state[3];
   out_300779930101673655[27] = 0;
   out_300779930101673655[28] = 0;
   out_300779930101673655[29] = 0;
   out_300779930101673655[30] = 0;
   out_300779930101673655[31] = 1;
   out_300779930101673655[32] = 0;
   out_300779930101673655[33] = 0;
   out_300779930101673655[34] = 1;
   out_300779930101673655[35] = 0;
   out_300779930101673655[36] = 9.8100000000000005*sin(state[0])*cos(state[1]);
   out_300779930101673655[37] = 9.8100000000000005*sin(state[1])*cos(state[0]);
   out_300779930101673655[38] = 0;
   out_300779930101673655[39] = -state[7];
   out_300779930101673655[40] = state[6];
   out_300779930101673655[41] = 0;
   out_300779930101673655[42] = state[4];
   out_300779930101673655[43] = -state[3];
   out_300779930101673655[44] = 0;
   out_300779930101673655[45] = 0;
   out_300779930101673655[46] = 0;
   out_300779930101673655[47] = 0;
   out_300779930101673655[48] = 0;
   out_300779930101673655[49] = 0;
   out_300779930101673655[50] = 1;
   out_300779930101673655[51] = 0;
   out_300779930101673655[52] = 0;
   out_300779930101673655[53] = 1;
}
void h_13(double *state, double *unused, double *out_839024016354793001) {
   out_839024016354793001[0] = state[3];
   out_839024016354793001[1] = state[4];
   out_839024016354793001[2] = state[5];
}
void H_13(double *state, double *unused, double *out_5219478805561408785) {
   out_5219478805561408785[0] = 0;
   out_5219478805561408785[1] = 0;
   out_5219478805561408785[2] = 0;
   out_5219478805561408785[3] = 1;
   out_5219478805561408785[4] = 0;
   out_5219478805561408785[5] = 0;
   out_5219478805561408785[6] = 0;
   out_5219478805561408785[7] = 0;
   out_5219478805561408785[8] = 0;
   out_5219478805561408785[9] = 0;
   out_5219478805561408785[10] = 0;
   out_5219478805561408785[11] = 0;
   out_5219478805561408785[12] = 0;
   out_5219478805561408785[13] = 0;
   out_5219478805561408785[14] = 0;
   out_5219478805561408785[15] = 0;
   out_5219478805561408785[16] = 0;
   out_5219478805561408785[17] = 0;
   out_5219478805561408785[18] = 0;
   out_5219478805561408785[19] = 0;
   out_5219478805561408785[20] = 0;
   out_5219478805561408785[21] = 0;
   out_5219478805561408785[22] = 1;
   out_5219478805561408785[23] = 0;
   out_5219478805561408785[24] = 0;
   out_5219478805561408785[25] = 0;
   out_5219478805561408785[26] = 0;
   out_5219478805561408785[27] = 0;
   out_5219478805561408785[28] = 0;
   out_5219478805561408785[29] = 0;
   out_5219478805561408785[30] = 0;
   out_5219478805561408785[31] = 0;
   out_5219478805561408785[32] = 0;
   out_5219478805561408785[33] = 0;
   out_5219478805561408785[34] = 0;
   out_5219478805561408785[35] = 0;
   out_5219478805561408785[36] = 0;
   out_5219478805561408785[37] = 0;
   out_5219478805561408785[38] = 0;
   out_5219478805561408785[39] = 0;
   out_5219478805561408785[40] = 0;
   out_5219478805561408785[41] = 1;
   out_5219478805561408785[42] = 0;
   out_5219478805561408785[43] = 0;
   out_5219478805561408785[44] = 0;
   out_5219478805561408785[45] = 0;
   out_5219478805561408785[46] = 0;
   out_5219478805561408785[47] = 0;
   out_5219478805561408785[48] = 0;
   out_5219478805561408785[49] = 0;
   out_5219478805561408785[50] = 0;
   out_5219478805561408785[51] = 0;
   out_5219478805561408785[52] = 0;
   out_5219478805561408785[53] = 0;
}
void h_14(double *state, double *unused, double *out_3810658213178470878) {
   out_3810658213178470878[0] = state[6];
   out_3810658213178470878[1] = state[7];
   out_3810658213178470878[2] = state[8];
}
void H_14(double *state, double *unused, double *out_6932203010520437734) {
   out_6932203010520437734[0] = 0;
   out_6932203010520437734[1] = 0;
   out_6932203010520437734[2] = 0;
   out_6932203010520437734[3] = 0;
   out_6932203010520437734[4] = 0;
   out_6932203010520437734[5] = 0;
   out_6932203010520437734[6] = 1;
   out_6932203010520437734[7] = 0;
   out_6932203010520437734[8] = 0;
   out_6932203010520437734[9] = 0;
   out_6932203010520437734[10] = 0;
   out_6932203010520437734[11] = 0;
   out_6932203010520437734[12] = 0;
   out_6932203010520437734[13] = 0;
   out_6932203010520437734[14] = 0;
   out_6932203010520437734[15] = 0;
   out_6932203010520437734[16] = 0;
   out_6932203010520437734[17] = 0;
   out_6932203010520437734[18] = 0;
   out_6932203010520437734[19] = 0;
   out_6932203010520437734[20] = 0;
   out_6932203010520437734[21] = 0;
   out_6932203010520437734[22] = 0;
   out_6932203010520437734[23] = 0;
   out_6932203010520437734[24] = 0;
   out_6932203010520437734[25] = 1;
   out_6932203010520437734[26] = 0;
   out_6932203010520437734[27] = 0;
   out_6932203010520437734[28] = 0;
   out_6932203010520437734[29] = 0;
   out_6932203010520437734[30] = 0;
   out_6932203010520437734[31] = 0;
   out_6932203010520437734[32] = 0;
   out_6932203010520437734[33] = 0;
   out_6932203010520437734[34] = 0;
   out_6932203010520437734[35] = 0;
   out_6932203010520437734[36] = 0;
   out_6932203010520437734[37] = 0;
   out_6932203010520437734[38] = 0;
   out_6932203010520437734[39] = 0;
   out_6932203010520437734[40] = 0;
   out_6932203010520437734[41] = 0;
   out_6932203010520437734[42] = 0;
   out_6932203010520437734[43] = 0;
   out_6932203010520437734[44] = 1;
   out_6932203010520437734[45] = 0;
   out_6932203010520437734[46] = 0;
   out_6932203010520437734[47] = 0;
   out_6932203010520437734[48] = 0;
   out_6932203010520437734[49] = 0;
   out_6932203010520437734[50] = 0;
   out_6932203010520437734[51] = 0;
   out_6932203010520437734[52] = 0;
   out_6932203010520437734[53] = 0;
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
void pose_err_fun(double *nom_x, double *delta_x, double *out_9096075460510264627) {
  err_fun(nom_x, delta_x, out_9096075460510264627);
}
void pose_inv_err_fun(double *nom_x, double *true_x, double *out_6931008979931350533) {
  inv_err_fun(nom_x, true_x, out_6931008979931350533);
}
void pose_H_mod_fun(double *state, double *out_4862473057776729295) {
  H_mod_fun(state, out_4862473057776729295);
}
void pose_f_fun(double *state, double dt, double *out_4804084248980058916) {
  f_fun(state,  dt, out_4804084248980058916);
}
void pose_F_fun(double *state, double dt, double *out_2086551701482310520) {
  F_fun(state,  dt, out_2086551701482310520);
}
void pose_h_4(double *state, double *unused, double *out_5862801733171282451) {
  h_4(state, unused, out_5862801733171282451);
}
void pose_H_4(double *state, double *unused, double *out_8431752630893741586) {
  H_4(state, unused, out_8431752630893741586);
}
void pose_h_10(double *state, double *unused, double *out_5952743802245586640) {
  h_10(state, unused, out_5952743802245586640);
}
void pose_H_10(double *state, double *unused, double *out_300779930101673655) {
  H_10(state, unused, out_300779930101673655);
}
void pose_h_13(double *state, double *unused, double *out_839024016354793001) {
  h_13(state, unused, out_839024016354793001);
}
void pose_H_13(double *state, double *unused, double *out_5219478805561408785) {
  H_13(state, unused, out_5219478805561408785);
}
void pose_h_14(double *state, double *unused, double *out_3810658213178470878) {
  h_14(state, unused, out_3810658213178470878);
}
void pose_H_14(double *state, double *unused, double *out_6932203010520437734) {
  H_14(state, unused, out_6932203010520437734);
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
