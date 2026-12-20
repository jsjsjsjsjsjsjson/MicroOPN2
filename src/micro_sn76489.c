// All-integer SN76489 (PSG) sound chip implementation.
// SPDX-License-Identifier: MIT

#include "micro_sn76489.h"
#include <string.h>

// Logarithmic attenuation volume table (2 dB per step, 16 entries)
MICRO_OPN_HOT_LUT int16_t sn76489_vol_table[16] = {
    2800, 2224, 1767, 1403, 1115,  885,  703,  559,
     444,  352,  280,  222,  177,  140,  111,    0
};

// Noise divider values in 16-clock ticks for rates 0..2 (rate 3 uses tone ch 2)
MICRO_OPN_HOT_LUT uint16_t noise_div_table[4] = { 32, 64, 128, 0 };

void micro_sn76489_init(MicroSN76489 *ctx, uint32_t clock, uint32_t sample_rate) {
    if (!ctx) return;
    memset(ctx, 0, sizeof(*ctx));
    micro_sn76489_set_rate(ctx, clock, sample_rate);
    micro_sn76489_reset(ctx);
}

void micro_sn76489_reset(MicroSN76489 *ctx) {
    if (!ctx) return;

    for (int i = 0; i < 3; i++) {
        ctx->tone_period[i] = 1;
        ctx->tone_counter[i] = 1;
        ctx->tone_output[i] = 1;
        ctx->volume[i] = 15;
    }

    ctx->noise_rate = 0;
    ctx->noise_mode = 0;
    ctx->noise_counter = noise_div_table[0];
    ctx->lfsr = 0x8000;
    ctx->volume[3] = 15;

    ctx->latched_reg = 0;
    ctx->clock_accum_fp = 0;
}

void micro_sn76489_set_rate(MicroSN76489 *ctx, uint32_t clock, uint32_t sample_rate) {
    if (!ctx) return;
    if (clock == 0) clock = MICRO_SN76489_CLOCK_NTSC;
    if (sample_rate == 0) sample_rate = 44100;

    // 16-clock ticks per audio sample in 16.16 fixed-point: ((clock / 16) << 16) / sample_rate
    uint32_t div = micro_opn_udiv32(clock, sample_rate);
#if MICRO_OPN_HAS_HW_DIV
    uint32_t rem = clock % sample_rate;
#else
    uint32_t prod = 0U;
    uint32_t a = div, b = sample_rate;
    while (b > 0U) {
        if (b & 1U) prod += a;
        a <<= 1;
        b >>= 1;
    }
    uint32_t rem = clock - prod;
#endif
    ctx->clock_step_fp = (div << 12) + micro_opn_udiv32(rem << 12, sample_rate);
}

void micro_sn76489_write(MicroSN76489 *ctx, uint8_t data) {
    if (!ctx) return;

    if (ctx->write_hook) {
        ctx->write_hook(ctx->hook_data, data);
    }

    if (data & 0x80) {
        // Latch/write byte: bit 6..4 = register, bit 3..0 = low 4 data bits
        uint8_t reg = (data >> 4) & 0x07;
        ctx->latched_reg = reg;

        switch (reg) {
            case 0: // Tone 0 period low
            case 2: // Tone 1 period low
            case 4: // Tone 2 period low
            {
                uint8_t ch = reg >> 1;
                ctx->tone_period[ch] = (ctx->tone_period[ch] & 0x03F0) | (data & 0x0F);
                if (ctx->tone_counter[ch] == 0) ctx->tone_counter[ch] = 1;
                break;
            }
            case 1: // Tone 0 volume
            case 3: // Tone 1 volume
            case 5: // Tone 2 volume
            case 7: // Noise volume
            {
                uint8_t ch = reg >> 1;
                ctx->volume[ch] = data & 0x0F;
                break;
            }
            case 6: // Noise control
            {
                ctx->noise_mode = (data >> 2) & 0x01; // 0=periodic, 1=white
                ctx->noise_rate = data & 0x03;
                ctx->lfsr = 0x8000;
                break;
            }
            default:
                break;
        }
    } else {
        // Data byte: updates high 6 bits of the latched register
        uint8_t reg = ctx->latched_reg;
        switch (reg) {
            case 0: // Tone 0 period high
            case 2: // Tone 1 period high
            case 4: // Tone 2 period high
            {
                uint8_t ch = reg >> 1;
                ctx->tone_period[ch] = (ctx->tone_period[ch] & 0x000F) | ((uint16_t)(data & 0x3F) << 4);
                if (ctx->tone_counter[ch] == 0) ctx->tone_counter[ch] = 1;
                break;
            }
            case 1:
            case 3:
            case 5:
            case 7:
            {
                uint8_t ch = reg >> 1;
                ctx->volume[ch] = data & 0x0F;
                break;
            }
            case 6:
            {
                ctx->noise_mode = (data >> 2) & 0x01;
                ctx->noise_rate = data & 0x03;
                ctx->lfsr = 0x8000;
                break;
            }
            default:
                break;
        }
    }
}

int16_t micro_sn76489_render_sample(MicroSN76489 *ctx) {
    if (!ctx) return 0;

    ctx->clock_accum_fp += ctx->clock_step_fp;
    uint32_t ticks = ctx->clock_accum_fp >> 16;
    ctx->clock_accum_fp &= 0xFFFF;

    while (ticks > 0) {
        ticks--;

        // Tone channels 0..2
        for (int i = 0; i < 3; i++) {
            if (ctx->tone_counter[i] > 0) {
                ctx->tone_counter[i]--;
            }
            if (ctx->tone_counter[i] == 0) {
                uint16_t p = ctx->tone_period[i];
                ctx->tone_counter[i] = (p > 1) ? p : 1;
                if (p > 1) {
                    ctx->tone_output[i] = -ctx->tone_output[i];
                } else {
                    ctx->tone_output[i] = 1;
                }
            }
        }

        // Noise channel (16-bit LFSR with polynomial 0x0009)
        if (ctx->noise_counter > 0) {
            ctx->noise_counter--;
        }
        if (ctx->noise_counter == 0) {
            uint16_t tp2 = ctx->tone_period[2];
            uint16_t n_period = (ctx->noise_rate == 3)
                                ? ((tp2 > 0 ? tp2 : 1) << 1)
                                : noise_div_table[ctx->noise_rate];
            ctx->noise_counter = (n_period > 0) ? n_period : 1;

            uint16_t feedback;
            if (ctx->noise_mode) {
                feedback = (ctx->lfsr & 1) ^ ((ctx->lfsr >> 3) & 1);
            } else {
                feedback = ctx->lfsr & 1;
            }
            ctx->lfsr = (ctx->lfsr >> 1) | (feedback << 15);
        }
    }

    int32_t sum = 0;
    for (int i = 0; i < 3; i++) {
        if (ctx->volume[i] < 15) {
            int16_t vol = sn76489_vol_table[ctx->volume[i]];
            sum += (ctx->tone_output[i] > 0) ? vol : -vol;
        }
    }

    if (ctx->volume[3] < 15) {
        int16_t vol = sn76489_vol_table[ctx->volume[3]];
        sum += (ctx->lfsr & 1) ? vol : -vol;
    }

    if (sum > 32767) sum = 32767;
    else if (sum < -32768) sum = -32768;

    return (int16_t)sum;
}

void micro_sn76489_render_mono(MicroSN76489 *ctx, int16_t *out_buf, size_t num_samples) {
    if (!ctx || !out_buf) return;
    for (size_t i = 0; i < num_samples; i++) {
        out_buf[i] = micro_sn76489_render_sample(ctx);
    }
}

void micro_sn76489_render_stereo(MicroSN76489 *ctx, int16_t *left_buf, int16_t *right_buf,
                                 size_t num_samples, int mix_additive) {
    if (!ctx) return;
    for (size_t i = 0; i < num_samples; i++) {
        int16_t s = micro_sn76489_render_sample(ctx);
        if (mix_additive) {
            if (left_buf)  left_buf[i]  += s;
            if (right_buf) right_buf[i] += s;
        } else {
            if (left_buf)  left_buf[i]  = s;
            if (right_buf) right_buf[i] = s;
        }
    }
}

int micro_sn76489_get_channel_info(const MicroSN76489 *ctx, uint8_t channel,
                                   uint16_t *period, uint8_t *volume, int8_t *polarity) {
    if (!ctx || channel >= 3) return -1;
    if (period)   *period   = ctx->tone_period[channel];
    if (volume)   *volume   = ctx->volume[channel];
    if (polarity) *polarity = ctx->tone_output[channel];
    return 0;
}

void micro_sn76489_get_noise_info(const MicroSN76489 *ctx, uint8_t *rate,
                                  uint8_t *mode, uint16_t *lfsr, uint8_t *volume) {
    if (!ctx) return;
    if (rate)   *rate   = ctx->noise_rate;
    if (mode)   *mode   = ctx->noise_mode;
    if (lfsr)   *lfsr   = ctx->lfsr;
    if (volume) *volume = ctx->volume[3];
}

void micro_sn76489_set_write_hook(MicroSN76489 *ctx, MicroSN76489WriteHook hook, void *user_data) {
    if (!ctx) return;
    ctx->write_hook = hook;
    ctx->hook_data  = user_data;
}
