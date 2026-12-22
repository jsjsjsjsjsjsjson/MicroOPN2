// All-integer Yamaha YM2612 (OPN2) FM synthesizer implementation.
// SPDX-License-Identifier: MIT

#include "micro_opn2.h"
#include <string.h>

#if MICRO_OPN_OP_ALGO == MICRO_OPN_OP_ALGO_LUT

// 256-entry base Total Level attenuation mantissa table
MICRO_OPN_HOT_LUT uint16_t micro_opn2_base_tl[256] = {
     8168,  8148,  8124,  8104,  8080,  8060,  8040,  8016,  7996,  7972,  7952,  7932,  7908,  7888,  7864,  7844,
     7824,  7804,  7780,  7760,  7740,  7720,  7696,  7676,  7656,  7636,  7616,  7592,  7572,  7552,  7532,  7512,
     7492,  7472,  7452,  7432,  7412,  7392,  7372,  7352,  7332,  7312,  7292,  7272,  7252,  7232,  7212,  7192,
     7176,  7156,  7136,  7116,  7096,  7076,  7060,  7040,  7020,  7000,  6984,  6964,  6944,  6928,  6908,  6888,
     6868,  6852,  6832,  6816,  6796,  6776,  6760,  6740,  6724,  6704,  6688,  6668,  6652,  6632,  6616,  6596,
     6580,  6560,  6544,  6524,  6508,  6492,  6472,  6456,  6436,  6420,  6404,  6384,  6368,  6352,  6336,  6316,
     6300,  6284,  6264,  6248,  6232,  6216,  6200,  6180,  6164,  6148,  6132,  6116,  6100,  6080,  6064,  6048,
     6032,  6016,  6000,  5984,  5968,  5952,  5936,  5920,  5904,  5888,  5872,  5856,  5840,  5824,  5808,  5792,
     5776,  5760,  5744,  5732,  5716,  5700,  5684,  5668,  5652,  5636,  5624,  5608,  5592,  5576,  5564,  5548,
     5532,  5516,  5504,  5488,  5472,  5456,  5444,  5428,  5412,  5400,  5384,  5368,  5356,  5340,  5328,  5312,
     5296,  5284,  5268,  5256,  5240,  5228,  5212,  5200,  5184,  5168,  5156,  5144,  5128,  5116,  5100,  5088,
     5072,  5060,  5044,  5032,  5020,  5004,  4992,  4976,  4964,  4952,  4936,  4924,  4912,  4896,  4884,  4872,
     4856,  4844,  4832,  4820,  4804,  4792,  4780,  4768,  4752,  4740,  4728,  4716,  4704,  4688,  4676,  4664,
     4652,  4640,  4628,  4616,  4600,  4588,  4576,  4564,  4552,  4540,  4528,  4516,  4504,  4492,  4480,  4468,
     4456,  4444,  4432,  4420,  4408,  4396,  4384,  4372,  4360,  4348,  4336,  4324,  4312,  4300,  4288,  4276,
     4264,  4256,  4244,  4232,  4220,  4208,  4196,  4184,  4176,  4164,  4152,  4140,  4128,  4120,  4108,  4096
};

// 1024-entry full-cycle log-sine table with sign in bit 0
MICRO_OPN_HOT_LUT uint16_t micro_opn2_sin[1024] = {
     4274,  3462,  3086,  2838,  2652,  2504,  2380,  2274,  2182,  2100,  2026,  1958,  1898,  1840,  1788,  1738,
     1692,  1650,  1608,  1570,  1534,  1498,  1464,  1434,  1402,  1374,  1344,  1318,  1292,  1266,  1242,  1218,
     1196,  1174,  1152,  1132,  1112,  1092,  1072,  1054,  1036,  1018,  1002,   984,   968,   952,   936,   922,
      906,   892,   878,   864,   850,   836,   822,   810,   798,   784,   772,   760,   750,   738,   726,   716,
      704,   694,   682,   672,   662,   652,   642,   632,   622,   614,   604,   594,   586,   578,   568,   560,
      552,   542,   534,   526,   518,   510,   502,   496,   488,   480,   472,   466,   458,   452,   444,   438,
      430,   424,   418,   410,   404,   398,   392,   386,   380,   374,   368,   362,   356,   350,   344,   338,
      334,   328,   322,   318,   312,   306,   302,   296,   292,   286,   282,   276,   272,   268,   262,   258,
      254,   250,   244,   240,   236,   232,   228,   224,   220,   216,   212,   208,   204,   200,   196,   192,
      188,   184,   182,   178,   174,   170,   166,   164,   160,   156,   154,   150,   148,   144,   140,   138,
      134,   132,   128,   126,   124,   120,   118,   114,   112,   110,   106,   104,   102,    98,    96,    94,
       92,    90,    86,    84,    82,    80,    78,    76,    74,    72,    70,    68,    66,    64,    62,    60,
       58,    56,    54,    52,    50,    48,    46,    46,    44,    42,    40,    40,    38,    36,    34,    34,
       32,    30,    30,    28,    26,    26,    24,    24,    22,    20,    20,    18,    18,    16,    16,    14,
       14,    14,    12,    12,    10,    10,    10,     8,     8,     8,     6,     6,     6,     4,     4,     4,
        4,     2,     2,     2,     2,     2,     2,     2,     0,     0,     0,     0,     0,     0,     0,     0,
        0,     0,     0,     0,     0,     0,     0,     0,     2,     2,     2,     2,     2,     2,     2,     4,
        4,     4,     4,     6,     6,     6,     8,     8,     8,    10,    10,    10,    12,    12,    14,    14,
       14,    16,    16,    18,    18,    20,    20,    22,    24,    24,    26,    26,    28,    30,    30,    32,
       34,    34,    36,    38,    40,    40,    42,    44,    46,    46,    48,    50,    52,    54,    56,    58,
       60,    62,    64,    66,    68,    70,    72,    74,    76,    78,    80,    82,    84,    86,    90,    92,
       94,    96,    98,   102,   104,   106,   110,   112,   114,   118,   120,   124,   126,   128,   132,   134,
      138,   140,   144,   148,   150,   154,   156,   160,   164,   166,   170,   174,   178,   182,   184,   188,
      192,   196,   200,   204,   208,   212,   216,   220,   224,   228,   232,   236,   240,   244,   250,   254,
      258,   262,   268,   272,   276,   282,   286,   292,   296,   302,   306,   312,   318,   322,   328,   334,
      338,   344,   350,   356,   362,   368,   374,   380,   386,   392,   398,   404,   410,   418,   424,   430,
      438,   444,   452,   458,   466,   472,   480,   488,   496,   502,   510,   518,   526,   534,   542,   552,
      560,   568,   578,   586,   594,   604,   614,   622,   632,   642,   652,   662,   672,   682,   694,   704,
      716,   726,   738,   750,   760,   772,   784,   798,   810,   822,   836,   850,   864,   878,   892,   906,
      922,   936,   952,   968,   984,  1002,  1018,  1036,  1054,  1072,  1092,  1112,  1132,  1152,  1174,  1196,
     1218,  1242,  1266,  1292,  1318,  1344,  1374,  1402,  1434,  1464,  1498,  1534,  1570,  1608,  1650,  1692,
     1738,  1788,  1840,  1898,  1958,  2026,  2100,  2182,  2274,  2380,  2504,  2652,  2838,  3086,  3462,  4274,
     4275,  3463,  3087,  2839,  2653,  2505,  2381,  2275,  2183,  2101,  2027,  1959,  1899,  1841,  1789,  1739,
     1693,  1651,  1609,  1571,  1535,  1499,  1465,  1435,  1403,  1375,  1345,  1319,  1293,  1267,  1243,  1219,
     1197,  1175,  1153,  1133,  1113,  1093,  1073,  1055,  1037,  1019,  1003,   985,   969,   953,   937,   923,
      907,   893,   879,   865,   851,   837,   823,   811,   799,   785,   773,   761,   751,   739,   727,   717,
      705,   695,   683,   673,   663,   653,   643,   633,   623,   615,   605,   595,   587,   579,   569,   561,
      553,   543,   535,   527,   519,   511,   503,   497,   489,   481,   473,   467,   459,   453,   445,   439,
      431,   425,   419,   411,   405,   399,   393,   387,   381,   375,   369,   363,   357,   351,   345,   339,
      335,   329,   323,   319,   313,   307,   303,   297,   293,   287,   283,   277,   273,   269,   263,   259,
      255,   251,   245,   241,   237,   233,   229,   225,   221,   217,   213,   209,   205,   201,   197,   193,
      189,   185,   183,   179,   175,   171,   167,   165,   161,   157,   155,   151,   149,   145,   141,   139,
      135,   133,   129,   127,   125,   121,   119,   115,   113,   111,   107,   105,   103,    99,    97,    95,
       93,    91,    87,    85,    83,    81,    79,    77,    75,    73,    71,    69,    67,    65,    63,    61,
       59,    57,    55,    53,    51,    49,    47,    47,    45,    43,    41,    41,    39,    37,    35,    35,
       33,    31,    31,    29,    27,    27,    25,    25,    23,    21,    21,    19,    19,    17,    17,    15,
       15,    15,    13,    13,    11,    11,    11,     9,     9,     9,     7,     7,     7,     5,     5,     5,
        5,     3,     3,     3,     3,     3,     3,     3,     1,     1,     1,     1,     1,     1,     1,     1,
        1,     1,     1,     1,     1,     1,     1,     1,     3,     3,     3,     3,     3,     3,     3,     5,
        5,     5,     5,     7,     7,     7,     9,     9,     9,    11,    11,    11,    13,    13,    15,    15,
       15,    17,    17,    19,    19,    21,    21,    23,    25,    25,    27,    27,    29,    31,    31,    33,
       35,    35,    37,    39,    41,    41,    43,    45,    47,    47,    49,    51,    53,    55,    57,    59,
       61,    63,    65,    67,    69,    71,    73,    75,    77,    79,    81,    83,    85,    87,    91,    93,
       95,    97,    99,   103,   105,   107,   111,   113,   115,   119,   121,   125,   127,   129,   133,   135,
      139,   141,   145,   149,   151,   155,   157,   161,   165,   167,   171,   175,   179,   183,   185,   189,
      193,   197,   201,   205,   209,   213,   217,   221,   225,   229,   233,   237,   241,   245,   251,   255,
      259,   263,   269,   273,   277,   283,   287,   293,   297,   303,   307,   313,   319,   323,   329,   335,
      339,   345,   351,   357,   363,   369,   375,   381,   387,   393,   399,   405,   411,   419,   425,   431,
      439,   445,   453,   459,   467,   473,   481,   489,   497,   503,   511,   519,   527,   535,   543,   553,
      561,   569,   579,   587,   595,   605,   615,   623,   633,   643,   653,   663,   673,   683,   695,   705,
      717,   727,   739,   751,   761,   773,   785,   799,   811,   823,   837,   851,   865,   879,   893,   907,
      923,   937,   953,   969,   985,  1003,  1019,  1037,  1055,  1073,  1093,  1113,  1133,  1153,  1175,  1197,
     1219,  1243,  1267,  1293,  1319,  1345,  1375,  1403,  1435,  1465,  1499,  1535,  1571,  1609,  1651,  1693,
     1739,  1789,  1841,  1899,  1959,  2027,  2101,  2183,  2275,  2381,  2505,  2653,  2839,  3087,  3463,  4275
};

#endif // MICRO_OPN_OP_ALGO == MICRO_OPN_OP_ALGO_LUT

// Sustain Level attenuation table (3 dB per step)
static const uint16_t micro_opn2_sl_tab[16] = {
    0, 32, 64, 96, 128, 160, 192, 224,
    256, 288, 320, 352, 384, 416, 448, 992
};

// Detune table (4 rows of 32 keycode steps)
static const uint8_t micro_opn2_dt_tab[4][32] = {
    // DT = 0
    {  0,  0,  0,  0,  0,  0,  0,  0,  0,  0,  0,  0,  0,  0,  0,  0,
       0,  0,  0,  0,  0,  0,  0,  0,  0,  0,  0,  0,  0,  0,  0,  0 },
    // DT = 1
    {  0,  0,  0,  0,  1,  1,  1,  1,  1,  1,  1,  1,  2,  2,  2,  2,
       2,  3,  3,  3,  4,  4,  4,  5,  5,  6,  6,  7,  8,  8,  8,  8 },
    // DT = 2
    {  1,  1,  1,  1,  2,  2,  2,  2,  2,  3,  3,  3,  4,  4,  4,  5,
       5,  6,  6,  7,  8,  8,  9, 10, 11, 12, 13, 14, 16, 16, 16, 16 },
    // DT = 3
    {  2,  2,  2,  2,  2,  3,  3,  3,  4,  4,  4,  5,  5,  6,  6,  7,
       8,  8,  9, 10, 11, 12, 13, 14, 16, 17, 19, 20, 22, 22, 22, 22 }
};

// Note index lookup for keycode calculation (F-number bits 10..7)
MICRO_OPN_HOT_LUT uint8_t micro_opn2_fn_note[16] = {
    0, 0, 0, 0, 0, 0, 0, 1, 2, 3, 3, 3, 3, 3, 3, 3
};

// Base envelope generator rate increment table (16.16 fixed-point at 44100 Hz)
MICRO_OPN_HOT_LUT uint32_t micro_opn2_eg_rate_tab[64] = {
         0,      0,      6,      6,     13,     16,     19,     23,
        26,     32,     39,     45,     52,     64,     77,     90,
       103,    129,    155,    180,    206,    258,    309,    361,
       412,    515,    618,    722,    825,   1031,   1237,   1443,
      1649,   2061,   2474,   2886,   3298,   4123,   4947,   5772,
      6597,   8246,   9895,  11544,  13193,  16491,  19790,  23088,
     26386,  32983,  39579,  46176,  52773,  65966,  79159,  92352,
    105545, 131932, 158318, 184704, 211090, 211090, 211090, 211090
};

// LFO frequencies in centihertz (0..7)
static const uint16_t lfo_freq_mhz[8] = { 398, 556, 602, 637, 688, 963, 4810, 7220 };

// Mapping from register slot offset (S1=0, S3=1, S2=2, S4=3) to operator index
MICRO_OPN_HOT_LUT uint8_t op_remap[4] = { 0, 2, 1, 3 };

#if MICRO_OPN_OP_ALGO == MICRO_OPN_OP_ALGO_LUT

// Log-sine FM operator evaluation with phase modulation
static inline int32_t micro_opn2_calc_op(uint32_t phase, uint32_t eg, int32_t pm) {
    uint32_t p = (eg << 3) + micro_opn2_sin[((phase >> 10) + (pm >> 1)) & 1023];
    if (p >= 6656) return 0;
    int32_t val = (int32_t)(micro_opn2_base_tl[(p >> 1) & 0xFF] >> (p >> 9));
    return (p & 1) ? -val : val;
}

// Operator 1 evaluation with self-feedback phase modulation
static inline int32_t micro_opn2_calc_op1(uint32_t phase, uint32_t eg, int32_t pm) {
    uint32_t p = (eg << 3) + micro_opn2_sin[((phase >> 10) + pm) & 1023];
    if (p >= 6656) return 0;
    int32_t val = (int32_t)(micro_opn2_base_tl[(p >> 1) & 0xFF] >> (p >> 9));
    return (p & 1) ? -val : val;
}

#else // MICRO_OPN_OP_ALGO_POLY

static inline int32_t micro_opn2_calc_op_idx(uint32_t idx, uint32_t eg) {
    uint32_t shift = eg >> 6;
    if (shift >= 13U) return 0;
    uint32_t f = eg & 63U;
    uint32_t amp = (8192U - ((5675U * f - 26U * f * f) >> 6)) >> shift;
    uint32_t q = idx & 511U;
    uint32_t p15 = (q * (512U - q)) >> 1;
    uint32_t p_sq = (p15 * p15) >> 15;
    uint32_t sin_q15 = (25395U * p15 + 7373U * p_sq) >> 15;
    int32_t val = (int32_t)((amp * sin_q15) >> 15);
    return (idx & 512U) ? -val : val;
}

static inline int32_t micro_opn2_calc_op(uint32_t phase, uint32_t eg, int32_t pm) {
    uint32_t idx = ((phase >> 10) + (uint32_t)(pm >> 1)) & 1023U;
    return micro_opn2_calc_op_idx(idx, eg);
}

static inline int32_t micro_opn2_calc_op1(uint32_t phase, uint32_t eg, int32_t pm) {
    uint32_t idx = ((phase >> 10) + (uint32_t)pm) & 1023U;
    return micro_opn2_calc_op_idx(idx, eg);
}

#endif // MICRO_OPN_OP_ALGO

static void update_operator_phase_step(MicroOPN2 *ctx, MicroOPN2Operator *op, uint16_t fnum, uint8_t block);

void micro_opn2_init(MicroOPN2 *ctx, uint32_t clock, uint32_t sample_rate) {
    if (!ctx) return;
    memset(ctx, 0, sizeof(*ctx));
    micro_opn2_set_rate(ctx, clock, sample_rate);
    micro_opn2_reset(ctx);
}

void micro_opn2_reset(MicroOPN2 *ctx) {
    if (!ctx) return;

    memset(ctx->ch, 0, sizeof(ctx->ch));
    memset(ctx->regs, 0, sizeof(ctx->regs));

    for (int c = 0; c < 6; c++) {
        ctx->ch[c].pan_l = 1;
        ctx->ch[c].pan_r = 1;
        for (int o = 0; o < 4; o++) {
            ctx->ch[c].op[o].env_level_fp = 1023U << 16;
            ctx->ch[c].op[o].tl_atten = 1023;
            ctx->ch[c].op[o].eg_state = MICRO_OPN2_EG_OFF;
        }
    }

    ctx->ch3_special_mode = 0;
    ctx->dac_enabled = 0;
    ctx->dac_sample = 0;
    ctx->dac_target = 0;
    ctx->dac_prev = 0;
    ctx->dac_timer = 0;
    ctx->dac_period = 0;
    ctx->dac_step_idx = 0;
    ctx->dac_step_fp = 0;
    ctx->dac_acc_fp = 0;
    ctx->eg_timer_fp = 0;
    ctx->lfo_enabled = 0;
    ctx->lfo_phase = 0;
    ctx->lfo_am = 0;
    ctx->lfo_pm = 0;
}

void micro_opn2_set_rate(MicroOPN2 *ctx, uint32_t clock, uint32_t sample_rate) {
    if (!ctx) return;
    if (clock == 0) clock = MICRO_OPN2_CLOCK_NTSC;
    if (sample_rate == 0) sample_rate = 44100;

    ctx->master_clock = clock;
    ctx->sample_rate = sample_rate;

    // Native OPN2 rate is master_clock / 144
    uint32_t native_rate = micro_opn_udiv32(clock, 144U);
    ctx->rate_ratio_fp = micro_opn_udiv32((uint32_t)native_rate << 16, sample_rate);

    // EG rate scale factor relative to 44100 Hz
    ctx->eg_step_fp = (sample_rate == 44100U) ? 65536U : micro_opn_udiv32((uint32_t)44100U << 16, sample_rate);

    for (int c = 0; c < 6; c++) {
        MicroOPN2Channel *ch = &ctx->ch[c];
        for (int o = 0; o < 4; o++) {
            uint16_t fnum = (c == 2 && ctx->ch3_special_mode) ? ctx->ch3_fnum[o] : ch->fnum;
            uint8_t block = (c == 2 && ctx->ch3_special_mode) ? ctx->ch3_block[o] : ch->block;
            update_operator_phase_step(ctx, &ch->op[o], fnum, block);
        }
    }
}

// Compute operator phase increment scaled to output sample rate
static void update_operator_phase_step(MicroOPN2 *ctx, MicroOPN2Operator *op, uint16_t fnum, uint8_t block) {
    uint32_t step = (uint32_t)fnum;
    if (block > 1) {
        step <<= (block - 1);
    } else if (block == 0) {
        step >>= 1;
    }

    uint8_t kcode = (block << 2) | micro_opn2_fn_note[(fnum >> 7) & 0x0F];
    int32_t dt_val = micro_opn2_dt_tab[op->dt & 3][kcode];
    if (op->dt >= 4) {
        dt_val = -dt_val;
    }

    int32_t signed_step = (int32_t)step + dt_val;
    if (signed_step < 0) signed_step = 0;

    // Multiplier: 0 = 0.5x, 1..15 = 1..15x
    if (op->mul == 0) {
        signed_step >>= 1;
    } else {
#if MICRO_OPN_HAS_HW_MUL
        signed_step *= op->mul;
#else
        int32_t acc = 0;
        uint8_t m = op->mul;
        int32_t s = signed_step;
        if (m & 1) acc += s;
        if (m & 2) acc += (s << 1);
        if (m & 4) acc += (s << 2);
        if (m & 8) acc += (s << 3);
        signed_step = acc;
#endif
    }

#if MICRO_OPN_HAS_HW_MUL
    op->phase_step = (uint32_t)(((uint64_t)signed_step * ctx->rate_ratio_fp) >> 16);
#else
    uint32_t a = (uint32_t)signed_step;
    uint32_t b = ctx->rate_ratio_fp;
    uint32_t res_hi = 0;
    uint32_t res_lo = 0;
    while (b > 0U) {
        if (b & 1U) {
            uint32_t prev = res_lo;
            res_lo += a;
            if (res_lo < prev) res_hi++;
        }
        res_hi = (res_hi << 1) | (a >> 31);
        a <<= 1;
        b >>= 1;
    }
    op->phase_step = (res_hi << 16) | (res_lo >> 16);
#endif
}

static inline void opn2_key_on(MicroOPN2Channel *ch, uint8_t op_idx) {
    MicroOPN2Operator *op = &ch->op[op_idx];
    op->phase = 0;
    op->eg_state = MICRO_OPN2_EG_ATTACK;
    if (op->ar >= 31) {
        op->env_level_fp = 0;
        op->eg_state = (op->sl_atten == 0) ? MICRO_OPN2_EG_SUSTAIN : MICRO_OPN2_EG_DECAY;
    }
}

static inline void opn2_key_off(MicroOPN2Channel *ch, uint8_t op_idx) {
    MicroOPN2Operator *op = &ch->op[op_idx];
    if (op->eg_state != MICRO_OPN2_EG_OFF) {
        op->eg_state = MICRO_OPN2_EG_RELEASE;
    }
}

void micro_opn2_write_p0(MicroOPN2 *ctx, uint8_t reg, uint8_t value) {
    micro_opn2_write(ctx, 0, reg, value);
}

void micro_opn2_write_p1(MicroOPN2 *ctx, uint8_t reg, uint8_t value) {
    micro_opn2_write(ctx, 1, reg, value);
}

void micro_opn2_write(MicroOPN2 *ctx, uint8_t port, uint8_t reg, uint8_t value) {
    if (!ctx || port > 1) return;

    ctx->regs[port][reg] = value;

    if (ctx->reg_hook) {
        ctx->reg_hook(ctx->hook_data, port, reg, value);
    }

    // Port 0 global control registers
    if (port == 0) {
        if (reg == 0x22) {
            ctx->lfo_enabled = (value >> 3) & 1;
            ctx->lfo_freq = value & 0x07;
            uint32_t hz_x100 = lfo_freq_mhz[ctx->lfo_freq];
            uint32_t denom = (ctx->sample_rate << 6) + (ctx->sample_rate << 5) + (ctx->sample_rate << 2);
            ctx->lfo_step = micro_opn_udiv32((uint32_t)hz_x100 << 16, denom);
            return;
        } else if (reg == 0x27) {
            ctx->ch3_special_mode = ((value >> 6) & 0x03) == 1;
            return;
        } else if (reg == 0x28) {
            // Key On/Off: bits 0..2 = channel, bits 4..7 = operators
            uint8_t ch_num = value & 0x07;
            if (ch_num <= 2 || (ch_num >= 4 && ch_num <= 6)) {
                uint8_t c_idx = (ch_num <= 2) ? ch_num : (ch_num - 1);
                MicroOPN2Channel *ch = &ctx->ch[c_idx];
                uint8_t new_mask = (value >> 4) & 0x0F;
                for (int o = 0; o < 4; o++) {
                    uint8_t bit = 1 << o;
                    if ((new_mask & bit) && !(ch->key_mask & bit)) {
                        opn2_key_on(ch, o);
                    } else if (!(new_mask & bit) && (ch->key_mask & bit)) {
                        opn2_key_off(ch, o);
                    }
                }
                ch->key_mask = new_mask;
            }
            return;
        } else if (reg == 0x2A) {
            // DAC data: scale 8-bit unsigned (0..255) to 14-bit signed (-8192..+8128)
            int16_t s = (int16_t)(((int32_t)value - 128) << 6);
            ctx->dac_target = s;
            if (!ctx->dac_interp) {
                ctx->dac_sample = s;
                ctx->dac_prev = s;
                return;
            }
            uint16_t period = ctx->dac_timer;
            ctx->dac_timer = 0;
            ctx->dac_prev = ctx->dac_sample;
            if (period >= 1 && period <= 256) {
                ctx->dac_period = period;
                ctx->dac_step_idx = 0;
                ctx->dac_acc_fp = (int32_t)ctx->dac_prev << 16;
                int32_t diff = (int32_t)ctx->dac_target - (int32_t)ctx->dac_prev;
#if MICRO_OPN_HAS_HW_DIV
                ctx->dac_step_fp = (diff << 16) / (int32_t)period;
#elif MICRO_OPN_HAS_HW_MUL
                static const uint16_t dac_recip_tab[17] = {
                    0, 65535, 32768, 21845, 16384, 13107, 10923, 9362,
                    8192, 7282, 6554, 5958, 5461, 5041, 4681, 4369, 4096
                };
                if (period <= 16) {
                    ctx->dac_step_fp = diff * (int32_t)dac_recip_tab[period];
                } else {
                    uint8_t shift = 4;
                    uint16_t p = period >> 4;
                    while (p > 1) { p >>= 1; shift++; }
                    ctx->dac_step_fp = diff << (16 - shift);
                }
#else
                uint8_t shift = 0;
                uint16_t p = period;
                while (p > 1) { p >>= 1; shift++; }
                ctx->dac_step_fp = diff << (16 - shift);
#endif
            } else {
                ctx->dac_period = 0;
                ctx->dac_step_idx = 0;
                ctx->dac_step_fp = 0;
                ctx->dac_acc_fp = (int32_t)s << 16;
                ctx->dac_sample = s;
                ctx->dac_prev = s;
            }
            return;
        } else if (reg == 0x2B) {
            ctx->dac_enabled = (value >> 7) & 1;
            return;
        }
    }

    uint8_t ch_base = port * 3;
    uint8_t ch_offset = reg & 0x03;
    if (ch_offset > 2) return;
    uint8_t ch_idx = ch_base + ch_offset;
    MicroOPN2Channel *ch = &ctx->ch[ch_idx];

    // Operator registers (0x30..0x9E)
    if (reg >= 0x30 && reg <= 0x9E) {
        uint8_t op_code = (reg >> 2) & 0x03;
        uint8_t op_idx = op_remap[op_code];
        MicroOPN2Operator *op = &ch->op[op_idx];

        switch (reg & 0xF0) {
            case 0x30: // DT / MUL
                op->dt = (value >> 4) & 0x07;
                op->mul = value & 0x0F;
                {
                    uint16_t fnum = (ch_idx == 2 && ctx->ch3_special_mode) ? ctx->ch3_fnum[op_idx] : ch->fnum;
                    uint8_t block = (ch_idx == 2 && ctx->ch3_special_mode) ? ctx->ch3_block[op_idx] : ch->block;
                    update_operator_phase_step(ctx, op, fnum, block);
                }
                break;

            case 0x40: // Total Level (0.75 dB steps)
                op->tl_atten = (uint16_t)(value & 0x7F) << 3;
                break;

            case 0x50: // Key Scaling / Attack Rate
                op->ks = (value >> 6) & 0x03;
                op->ar = value & 0x1F;
                break;

            case 0x60: // AM Enable / Decay Rate 1
                op->am = (value >> 7) & 0x01;
                op->d1r = value & 0x1F;
                break;

            case 0x70: // Decay Rate 2 (sustain rate)
                op->d2r = value & 0x1F;
                break;

            case 0x80: // Sustain Level / Release Rate
                op->sl_atten = micro_opn2_sl_tab[(value >> 4) & 0x0F];
                op->rr = value & 0x0F;
                break;

            default:
                break;
        }
        return;
    }

    // Frequency registers (0xA0..0xAE)
    if ((reg & 0xF0) == 0xA0) {
        if (port == 0 && (reg >= 0xA8 && reg <= 0xAE)) {
            // Channel 3 special mode per-operator frequencies
            switch (reg) {
                case 0xA8: // Op 3 (S3) F-Number low
                    ctx->ch3_fnum[2] = (ctx->ch3_fnum[2] & 0x0700) | value;
                    update_operator_phase_step(ctx, &ctx->ch[2].op[2], ctx->ch3_fnum[2], ctx->ch3_block[2]);
                    break;
                case 0xAC: // Op 3 (S3) Block & F-Number high
                    ctx->ch3_fnum[2] = (ctx->ch3_fnum[2] & 0x00FF) | ((uint16_t)(value & 0x07) << 8);
                    ctx->ch3_block[2] = (value >> 3) & 0x07;
                    update_operator_phase_step(ctx, &ctx->ch[2].op[2], ctx->ch3_fnum[2], ctx->ch3_block[2]);
                    break;
                case 0xA9: // Op 1 (S1) F-Number low
                    ctx->ch3_fnum[0] = (ctx->ch3_fnum[0] & 0x0700) | value;
                    update_operator_phase_step(ctx, &ctx->ch[2].op[0], ctx->ch3_fnum[0], ctx->ch3_block[0]);
                    break;
                case 0xAD: // Op 1 (S1) Block & F-Number high
                    ctx->ch3_fnum[0] = (ctx->ch3_fnum[0] & 0x00FF) | ((uint16_t)(value & 0x07) << 8);
                    ctx->ch3_block[0] = (value >> 3) & 0x07;
                    update_operator_phase_step(ctx, &ctx->ch[2].op[0], ctx->ch3_fnum[0], ctx->ch3_block[0]);
                    break;
                case 0xAA: // Op 2 (S2) F-Number low
                    ctx->ch3_fnum[1] = (ctx->ch3_fnum[1] & 0x0700) | value;
                    update_operator_phase_step(ctx, &ctx->ch[2].op[1], ctx->ch3_fnum[1], ctx->ch3_block[1]);
                    break;
                case 0xAE: // Op 2 (S2) Block & F-Number high
                    ctx->ch3_fnum[1] = (ctx->ch3_fnum[1] & 0x00FF) | ((uint16_t)(value & 0x07) << 8);
                    ctx->ch3_block[1] = (value >> 3) & 0x07;
                    update_operator_phase_step(ctx, &ctx->ch[2].op[1], ctx->ch3_fnum[1], ctx->ch3_block[1]);
                    break;
            }
            return;
        }

        if (reg <= 0xA2) {
            ch->fnum = (ch->fnum & 0x0700) | value;
            for (int o = 0; o < 4; o++) {
                if (ch_idx == 2 && ctx->ch3_special_mode && o < 3) continue;
                update_operator_phase_step(ctx, &ch->op[o], ch->fnum, ch->block);
            }
        } else if (reg >= 0xA4 && reg <= 0xA6) {
            ch->fnum = (ch->fnum & 0x00FF) | ((uint16_t)(value & 0x07) << 8);
            ch->block = (value >> 3) & 0x07;
            for (int o = 0; o < 4; o++) {
                if (ch_idx == 2 && ctx->ch3_special_mode && o < 3) continue;
                update_operator_phase_step(ctx, &ch->op[o], ch->fnum, ch->block);
            }
        }
        return;
    }

    // Feedback and algorithm (0xB0..0xB2)
    if (reg >= 0xB0 && reg <= 0xB2) {
        ch->feedback = (value >> 3) & 0x07;
        ch->algo = value & 0x07;
        return;
    }

    // Panning and LFO sensitivity (0xB4..0xB6)
    if (reg >= 0xB4 && reg <= 0xB6) {
        ch->pan_l = (value >> 7) & 1;
        ch->pan_r = (value >> 6) & 1;
        ch->ams = (value >> 4) & 0x03;
        ch->pms = value & 0x07;
        return;
    }
}

// Optional EG sub-sampling divider (default 1 = bit-exact per-sample update;
// MCUs can pass -DMICRO_OPN2_EG_DIV=3U to match YM2612's 3-cycle EG divider).
#ifndef MICRO_OPN2_EG_DIV
#define MICRO_OPN2_EG_DIV 1U
#endif

// Scale EG step to current sample rate
#if MICRO_OPN_HAS_HW_MUL
static inline uint32_t calc_eg_step(uint32_t base_step, uint32_t eg_step_fp, uint8_t eg_ticks) {
    (void)eg_ticks;
    uint32_t s = (eg_step_fp == 65536U) ? base_step : (uint32_t)(((uint64_t)base_step * eg_step_fp) >> 16);
#if MICRO_OPN2_EG_DIV == 3U
    return (s << 1) + s;
#elif MICRO_OPN2_EG_DIV > 1U
    return s * MICRO_OPN2_EG_DIV;
#else
    return s;
#endif
}
#else
static inline uint32_t calc_eg_step(uint32_t base_step, uint32_t eg_step_fp, uint8_t eg_ticks) {
    (void)eg_step_fp;
    if (eg_ticks == 1U) return base_step;
    if (eg_ticks == 2U) return base_step << 1;
    uint32_t acc = 0U;
    uint32_t s = base_step;
    uint8_t t = eg_ticks;
    while (t > 0U) {
        if (t & 1U) acc += s;
        s <<= 1;
        t >>= 1;
    }
    return acc;
}
#endif

// Advance operator envelope generator by one audio sample
static inline void update_operator_eg(MicroOPN2 *ctx, MicroOPN2Channel *ch, MicroOPN2Operator *op, uint8_t eg_ticks) {
    uint8_t st = op->eg_state;
    if (st == MICRO_OPN2_EG_OFF) {
        op->env_level_fp = 1023U << 16;
        return;
    }
#if !MICRO_OPN_HAS_HW_MUL
    if (eg_ticks == 0U) return;
#endif

    // Fast exit for stationary operators before computing kcode/ksr
    if ((st == MICRO_OPN2_EG_DECAY   && op->d1r == 0) ||
        (st == MICRO_OPN2_EG_SUSTAIN && op->d2r == 0) ||
        (st == MICRO_OPN2_EG_ATTACK  && op->ar  == 0)) {
        return;
    }

    int op_idx = (int)(op - ch->op);
    int ch_idx = (int)(ch - ctx->ch);
    uint16_t fnum = (ch_idx == 2 && ctx->ch3_special_mode) ? ctx->ch3_fnum[op_idx] : ch->fnum;
    uint8_t block = (ch_idx == 2 && ctx->ch3_special_mode) ? ctx->ch3_block[op_idx] : ch->block;
    uint8_t kcode = (block << 2) | micro_opn2_fn_note[(fnum >> 7) & 0x0F];
    uint8_t ksr = kcode >> (3 - op->ks);

    uint8_t rate = 0;
    switch (st) {
        case MICRO_OPN2_EG_ATTACK:
            if (op->ar == 0) break;
            rate = (op->ar << 1) + ksr;
            if (op->ar >= 31 || rate >= 62) {
                op->env_level_fp = 0;
                op->eg_state = (op->sl_atten == 0) ? MICRO_OPN2_EG_SUSTAIN : MICRO_OPN2_EG_DECAY;
                return;
            }
            if (rate > 0) {
                if (rate > 63) rate = 63;
                uint32_t base_step = micro_opn2_eg_rate_tab[rate];
                uint32_t step = calc_eg_step(base_step, ctx->eg_step_fp, eg_ticks);
                uint32_t cur = op->env_level_fp >> 16;
                // Exponential attack curve: delta = ((cur + 1) * step) >> 4
#if MICRO_OPN_HAS_HW_MUL
                uint32_t delta = ((cur + 1) * step) >> 4;
#else
                uint32_t v = cur + 1U;
                uint8_t msb = 0U;
                uint32_t tmp = v;
                if (tmp >= 16U) { tmp >>= 4; msb += 4U; }
                if (tmp >= 4U)  { tmp >>= 2; msb += 2U; }
                if (tmp >= 2U)  { msb += 1U; }
                uint32_t delta = (step << msb);
                if (msb > 0U && (v & (1U << (msb - 1U)))) {
                    delta += (step << (msb - 1U));
                }
                delta >>= 4;
#endif
                if (delta < step) delta = step;
                if (delta == 0) delta = 1;
                if (op->env_level_fp > delta) {
                    op->env_level_fp -= delta;
                } else {
                    op->env_level_fp = 0;
                    op->eg_state = (op->sl_atten == 0) ? MICRO_OPN2_EG_SUSTAIN : MICRO_OPN2_EG_DECAY;
                }
            }
            break;

        case MICRO_OPN2_EG_DECAY:
            if (op->d1r == 0) break;
            rate = (op->d1r << 1) + ksr;
            if (rate > 0) {
                if (rate > 63) rate = 63;
                uint32_t base_step = micro_opn2_eg_rate_tab[rate];
                uint32_t step = calc_eg_step(base_step, ctx->eg_step_fp, eg_ticks);
                op->env_level_fp += step;
                if ((op->env_level_fp >> 16) >= op->sl_atten) {
                    op->eg_state = MICRO_OPN2_EG_SUSTAIN;
                }
                if ((op->env_level_fp >> 16) >= 1023) {
                    op->env_level_fp = 1023U << 16;
                    op->eg_state = MICRO_OPN2_EG_OFF;
                }
            }
            break;

        case MICRO_OPN2_EG_SUSTAIN:
            if (op->d2r == 0) break;
            rate = (op->d2r << 1) + ksr;
            if (rate > 0) {
                if (rate > 63) rate = 63;
                uint32_t base_step = micro_opn2_eg_rate_tab[rate];
                uint32_t step = calc_eg_step(base_step, ctx->eg_step_fp, eg_ticks);
                op->env_level_fp += step;
                if ((op->env_level_fp >> 16) >= 1023) {
                    op->env_level_fp = 1023U << 16;
                    op->eg_state = MICRO_OPN2_EG_OFF;
                }
            }
            break;

        case MICRO_OPN2_EG_RELEASE:
            rate = (op->rr << 2) + 2 + ksr;
            if (rate > 63) rate = 63;
            {
                uint32_t base_step = micro_opn2_eg_rate_tab[rate];
                uint32_t step = calc_eg_step(base_step, ctx->eg_step_fp, eg_ticks);
                op->env_level_fp += step;
                if ((op->env_level_fp >> 16) >= 1023) {
                    op->env_level_fp = 1023U << 16;
                    op->eg_state = MICRO_OPN2_EG_OFF;
                }
            }
            break;
    }
}

void micro_opn2_render_sample(MicroOPN2 *ctx, int16_t *out_left, int16_t *out_right) {
    if (!ctx) return;

#if !MICRO_OPN_HAS_HW_MUL
    uint8_t eg_ticks = 0U;
    if (ctx->eg_step_fp == 65536U) {
        eg_ticks = 1U;
    } else {
        ctx->eg_timer_fp += ctx->eg_step_fp;
        while (ctx->eg_timer_fp >= 65536U) {
            ctx->eg_timer_fp -= 65536U;
            eg_ticks++;
        }
    }
#else
    const uint8_t eg_ticks = 1U;
#if MICRO_OPN2_EG_DIV > 1U
    uint8_t do_eg = 0U;
    if (ctx->eg_timer_fp == 0U) {
        do_eg = 1U;
        ctx->eg_timer_fp = MICRO_OPN2_EG_DIV - 1U;
    } else {
        ctx->eg_timer_fp--;
    }
#else
    const uint8_t do_eg = 1U;
#endif
#endif

    // Advance LFO (AM triangle wave 0..126, PM -8..+7)
    if (ctx->lfo_enabled) {
        ctx->lfo_phase += ctx->lfo_step;
        uint32_t lfo_p = (ctx->lfo_phase >> 8) & 0xFF;
        ctx->lfo_am = (uint8_t)((lfo_p < 128) ? (lfo_p) : (255 - lfo_p));
        ctx->lfo_pm = (int8_t)((int32_t)ctx->lfo_am - 64) >> 3;
    }

    int32_t sum_l = 0;
    int32_t sum_r = 0;

    for (int c = 0; c < 6; c++) {
        MicroOPN2Channel *ch = &ctx->ch[c];

        // Channel 6 DAC mode bypasses FM synthesis
        if (c == 5 && ctx->dac_enabled) {
            if (ctx->dac_interp) {
                if (ctx->dac_timer < 65535) ctx->dac_timer++;
                if (ctx->dac_step_idx < ctx->dac_period) {
                    ctx->dac_step_idx++;
                    if (ctx->dac_step_idx >= ctx->dac_period) {
                        ctx->dac_sample = ctx->dac_target;
                    } else {
                        ctx->dac_acc_fp += ctx->dac_step_fp;
                        ctx->dac_sample = (int16_t)(ctx->dac_acc_fp >> 16);
                    }
                }
            }
            int16_t s = ctx->dac_sample;
            if (ch->pan_l) sum_l += s;
            if (ch->pan_r) sum_r += s;
            continue;
        }

        // Fast skip completely silent channels (all 4 ops OFF, no key held)
        if (ch->key_mask == 0 &&
            ch->op[0].eg_state == MICRO_OPN2_EG_OFF &&
            ch->op[1].eg_state == MICRO_OPN2_EG_OFF &&
            ch->op[2].eg_state == MICRO_OPN2_EG_OFF &&
            ch->op[3].eg_state == MICRO_OPN2_EG_OFF) {
            ch->mem_value = 0;
            continue;
        }

        uint32_t atten[4];
        int active = 0;
        uint32_t am_val = (ctx->lfo_enabled && ch->ams) ? (uint32_t)(ctx->lfo_am >> (4 - ch->ams)) : 0U;
        for (int o = 0; o < 4; o++) {
#if MICRO_OPN_HAS_HW_MUL && (MICRO_OPN2_EG_DIV > 1U)
            if (do_eg) {
                update_operator_eg(ctx, ch, &ch->op[o], eg_ticks);
            }
#else
            (void)do_eg;
            update_operator_eg(ctx, ch, &ch->op[o], eg_ticks);
#endif
            ch->op[o].phase = (ch->op[o].phase + ch->op[o].phase_step) & 0xFFFFF;

            uint32_t a = (ch->op[o].env_level_fp >> 16) + ch->op[o].tl_atten;
            if (ch->op[o].am && am_val) {
                a += am_val;
            }
            atten[o] = a;
            if (a < 832) active = 1;
        }

        if (!active && ch->key_mask == 0) {
            ch->mem_value = 0;
            continue;
        }

        int32_t pm_offset = 0;
        if (ctx->lfo_enabled && ch->pms) {
            pm_offset = (int32_t)ctx->lfo_pm << (ch->pms + 5);
        }

        int32_t out1 = 0, out2 = 0, out3 = 0, out4 = 0;
        int32_t mem = 0;
        int32_t carrier = 0;
        int32_t prev_mem = ch->mem_value;

        int32_t fb_mod = 0;
        if (ch->feedback > 0) {
            int32_t fb_sum = (int32_t)ch->fb_prev[0] + (int32_t)ch->fb_prev[1];
            fb_mod = fb_sum >> (10 - ch->feedback);
        }

        // Operator 1 (with self-feedback)
        if (atten[0] < 832) {
            out1 = micro_opn2_calc_op1(ch->op[0].phase + pm_offset, atten[0], fb_mod);
        }
        ch->fb_prev[1] = ch->fb_prev[0];
        ch->fb_prev[0] = (int16_t)out1;
        ch->op[0].out = (int16_t)out1;

        // Dispatch Op3/Op2/Op4 via single switch(algo) instead of 4 chained if/else blocks
        switch (ch->algo) {
            case 0: // Op1 -> Op2 -> Op3 -> Op4
                if (atten[2] < 832) out3 = micro_opn2_calc_op(ch->op[2].phase + pm_offset, atten[2], prev_mem);
                if (atten[1] < 832) out2 = micro_opn2_calc_op(ch->op[1].phase + pm_offset, atten[1], out1);
                if (atten[3] < 832) out4 = micro_opn2_calc_op(ch->op[3].phase + pm_offset, atten[3], out3);
                mem = out2;
                carrier = out4;
                break;
            case 1: // (Op1 + Op2) -> Op3 -> Op4
                if (atten[2] < 832) out3 = micro_opn2_calc_op(ch->op[2].phase + pm_offset, atten[2], prev_mem);
                if (atten[1] < 832) out2 = micro_opn2_calc_op(ch->op[1].phase + pm_offset, atten[1], 0);
                if (atten[3] < 832) out4 = micro_opn2_calc_op(ch->op[3].phase + pm_offset, atten[3], out3);
                mem = out1 + out2;
                carrier = out4;
                break;
            case 2: // (Op1 + (Op2 -> Op3)) -> Op4
                if (atten[2] < 832) out3 = micro_opn2_calc_op(ch->op[2].phase + pm_offset, atten[2], prev_mem);
                if (atten[1] < 832) out2 = micro_opn2_calc_op(ch->op[1].phase + pm_offset, atten[1], 0);
                if (atten[3] < 832) out4 = micro_opn2_calc_op(ch->op[3].phase + pm_offset, atten[3], out1 + out3);
                mem = out2;
                carrier = out4;
                break;
            case 3: // ((Op1 -> Op2) + Op3) -> Op4
                if (atten[2] < 832) out3 = micro_opn2_calc_op(ch->op[2].phase + pm_offset, atten[2], 0);
                if (atten[1] < 832) out2 = micro_opn2_calc_op(ch->op[1].phase + pm_offset, atten[1], out1);
                if (atten[3] < 832) out4 = micro_opn2_calc_op(ch->op[3].phase + pm_offset, atten[3], prev_mem + out3);
                mem = out2;
                carrier = out4;
                break;
            case 4: // (Op1 -> Op2) + (Op3 -> Op4)
                if (atten[2] < 832) out3 = micro_opn2_calc_op(ch->op[2].phase + pm_offset, atten[2], prev_mem);
                if (atten[1] < 832) out2 = micro_opn2_calc_op(ch->op[1].phase + pm_offset, atten[1], out1);
                if (atten[3] < 832) out4 = micro_opn2_calc_op(ch->op[3].phase + pm_offset, atten[3], out3);
                carrier = out2 + out4;
                break;
            case 5: // Op1 -> (Op2 + Op3 + Op4)
                if (atten[2] < 832) out3 = micro_opn2_calc_op(ch->op[2].phase + pm_offset, atten[2], prev_mem);
                if (atten[1] < 832) out2 = micro_opn2_calc_op(ch->op[1].phase + pm_offset, atten[1], out1);
                if (atten[3] < 832) out4 = micro_opn2_calc_op(ch->op[3].phase + pm_offset, atten[3], out1);
                mem = out1;
                carrier = out3 + out2 + out4;
                break;
            case 6: // (Op1 -> Op2) + Op3 + Op4
                if (atten[2] < 832) out3 = micro_opn2_calc_op(ch->op[2].phase + pm_offset, atten[2], prev_mem);
                if (atten[1] < 832) out2 = micro_opn2_calc_op(ch->op[1].phase + pm_offset, atten[1], out1);
                if (atten[3] < 832) out4 = micro_opn2_calc_op(ch->op[3].phase + pm_offset, atten[3], 0);
                carrier = out3 + out2 + out4;
                break;
            default: // 7: Op1 + Op2 + Op3 + Op4
                if (atten[2] < 832) out3 = micro_opn2_calc_op(ch->op[2].phase + pm_offset, atten[2], prev_mem);
                if (atten[1] < 832) out2 = micro_opn2_calc_op(ch->op[1].phase + pm_offset, atten[1], 0);
                if (atten[3] < 832) out4 = micro_opn2_calc_op(ch->op[3].phase + pm_offset, atten[3], 0);
                carrier = out1 + out3 + out2 + out4;
                break;
        }
        ch->op[2].out = (int16_t)out3;
        ch->op[1].out = (int16_t)out2;
        ch->op[3].out = (int16_t)out4;

        ch->mem_value = (int16_t)mem;

        if (ch->pan_l) sum_l += carrier;
        if (ch->pan_r) sum_r += carrier;
    }

    if (sum_l > 32767) sum_l = 32767;
    else if (sum_l < -32768) sum_l = -32768;

    if (sum_r > 32767) sum_r = 32767;
    else if (sum_r < -32768) sum_r = -32768;

    if (out_left)  *out_left  = (int16_t)sum_l;
    if (out_right) *out_right = (int16_t)sum_r;
}

void micro_opn2_render_buffer(MicroOPN2 *ctx, int16_t *left_buf, int16_t *right_buf,
                              size_t num_samples, int mix_additive) {
    if (!ctx) return;
    for (size_t i = 0; i < num_samples; i++) {
        int16_t l, r;
        micro_opn2_render_sample(ctx, &l, &r);
        if (mix_additive) {
            if (left_buf)  left_buf[i]  += l;
            if (right_buf) right_buf[i] += r;
        } else {
            if (left_buf)  left_buf[i]  = l;
            if (right_buf) right_buf[i] = r;
        }
    }
}

void micro_opn2_render_stereo(MicroOPN2 *ctx, int16_t *left_buf, int16_t *right_buf, size_t num_samples) {
    micro_opn2_render_buffer(ctx, left_buf, right_buf, num_samples, 0);
}

void micro_opn2_render_interleaved(MicroOPN2 *ctx, int16_t *interleaved_buf, size_t num_samples) {
    if (!ctx || !interleaved_buf) return;
    for (size_t i = 0; i < num_samples; i++) {
        int16_t l, r;
        micro_opn2_render_sample(ctx, &l, &r);
        interleaved_buf[i * 2]     = l;
        interleaved_buf[i * 2 + 1] = r;
    }
}

uint8_t micro_opn2_read_reg(const MicroOPN2 *ctx, uint8_t port, uint8_t reg) {
    if (!ctx || port > 1) return 0;
    return ctx->regs[port][reg];
}

uint8_t micro_opn2_get_reg(const MicroOPN2 *ctx, uint8_t port, uint8_t reg) {
    return micro_opn2_read_reg(ctx, port, reg);
}

int micro_opn2_get_operator_info(const MicroOPN2 *ctx, uint8_t channel, uint8_t op,
                                 MicroOPN2OperatorInfo *info) {
    if (!ctx || channel >= 6 || op >= 4 || !info) return -1;

    const MicroOPN2Operator *o = &ctx->ch[channel].op[op];
    info->eg_state = (MicroOPN2EGState)o->eg_state;
    info->attenuation = (uint16_t)((o->env_level_fp >> 16) + o->tl_atten);
    info->phase = o->phase;
    info->phase_step = o->phase_step;
    info->tl = o->tl_atten;
    info->sl = o->sl_atten;
    info->ar = o->ar;
    info->d1r = o->d1r;
    info->d2r = o->d2r;
    info->rr = o->rr;
    info->mul = o->mul;
    info->dt = o->dt;
    info->ks = o->ks;
    info->am_enable = o->am;
    info->last_sample = o->out;
    return 0;
}

int micro_opn2_get_channel_info(const MicroOPN2 *ctx, uint8_t channel, MicroOPN2ChannelInfo *info) {
    if (!ctx || channel >= 6 || !info) return -1;

    const MicroOPN2Channel *ch = &ctx->ch[channel];
    info->fnum = ch->fnum;
    info->block = ch->block;
    info->algo = ch->algo;
    info->feedback = ch->feedback;
    info->pan_left = ch->pan_l;
    info->pan_right = ch->pan_r;
    info->pms = ch->pms;
    info->ams = ch->ams;
    info->key_on_mask = ch->key_mask;
    info->last_sample = ch->op[3].out;
    return 0;
}

void micro_opn2_get_dac_info(const MicroOPN2 *ctx, uint8_t *enabled, int16_t *sample) {
    if (!ctx) return;
    if (enabled) *enabled = ctx->dac_enabled;
    if (sample)  *sample  = ctx->dac_sample;
}

void micro_opn2_set_dac_interpolation(MicroOPN2 *ctx, uint8_t enabled) {
    if (!ctx) return;
    ctx->dac_interp = enabled ? 1 : 0;
    if (!ctx->dac_interp) {
        ctx->dac_sample = ctx->dac_target;
        ctx->dac_prev = ctx->dac_target;
        ctx->dac_period = 0;
        ctx->dac_step_idx = 0;
        ctx->dac_step_fp = 0;
    }
}

uint8_t micro_opn2_get_dac_interpolation(const MicroOPN2 *ctx) {
    return ctx ? ctx->dac_interp : 0;
}

void micro_opn2_set_reg_hook(MicroOPN2 *ctx, MicroOPN2RegHook hook, void *user_data) {
    if (!ctx) return;
    ctx->reg_hook  = hook;
    ctx->hook_data = user_data;
}
