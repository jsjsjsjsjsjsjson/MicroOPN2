// All-integer Texas Instruments SN76489 (PSG) sound chip engine.
// SPDX-License-Identifier: MIT

#ifndef MICRO_SN76489_H
#define MICRO_SN76489_H

#include <stdint.h>
#include <stddef.h>
#include "micro_opn_config.h"

#ifdef __cplusplus
extern "C" {
#endif

#define MICRO_SN76489_CLOCK_NTSC    3579545U   // NTSC master clock (Hz)
#define MICRO_SN76489_CLOCK_PAL     3546893U   // PAL master clock (Hz)

// Register write callback hook
typedef void (*MicroSN76489WriteHook)(void *user_data, uint8_t data);

// SN76489 PSG emulator context
typedef struct MicroSN76489 {
    // Tone generators (channels 0..2)
    uint16_t tone_period[3];       // 10-bit tone period reload value (0..1023)
    uint16_t tone_counter[3];      // Tone countdown counter
    int8_t   tone_output[3];       // Current square wave polarity (-1 or +1)
    uint8_t  volume[4];            // Attenuation for ch 0..2 tone and ch 3 noise (0..15, 15=silent)

    // Noise generator (channel 3)
    uint8_t  noise_rate;           // Noise rate divider select (0..3)
    uint8_t  noise_mode;           // 0 = periodic noise, 1 = white noise
    uint16_t noise_counter;        // Noise countdown counter
    uint16_t lfsr;                 // 16-bit Linear Feedback Shift Register

    // Control and clocking
    uint8_t  latched_reg;          // Currently latched register (0..7)
    uint32_t clock_accum_fp;       // Fractional clock accumulator (16.16 fixed-point)
    uint32_t clock_step_fp;        // (chip_clock / 16) / sample_rate (16.16 fixed-point)

    // Write hook callback
    MicroSN76489WriteHook write_hook; // Optional callback on byte write
    void                 *hook_data;  // User context passed to write_hook
} MicroSN76489;

// Initialize SN76489 synthesizer instance with master clock and output sample rate
void micro_sn76489_init(MicroSN76489 *ctx, uint32_t clock, uint32_t sample_rate);

// Reset SN76489 synthesizer state (silences all channels and resets LFSR)
void micro_sn76489_reset(MicroSN76489 *ctx);

// Update master clock and output sample rate (Hz)
void micro_sn76489_set_rate(MicroSN76489 *ctx, uint32_t clock, uint32_t sample_rate);

// Write a command or data byte to the SN76489 chip
void micro_sn76489_write(MicroSN76489 *ctx, uint8_t data);

// Synthesize one 16-bit signed mono sample
int16_t micro_sn76489_render_sample(MicroSN76489 *ctx);

// Synthesize a block of 16-bit mono samples
void micro_sn76489_render_mono(MicroSN76489 *ctx, int16_t *out_buf, size_t num_samples);

// Synthesize stereo samples (adds to buffers if mix_additive != 0, otherwise overwrites)
void micro_sn76489_render_stereo(MicroSN76489 *ctx, int16_t *left_buf, int16_t *right_buf,
                                 size_t num_samples, int mix_additive);

// Query tone channel (0..2) period, volume (0..15), and polarity (-1/+1); returns 0 on success
int micro_sn76489_get_channel_info(const MicroSN76489 *ctx, uint8_t channel,
                                   uint16_t *period, uint8_t *volume, int8_t *polarity);

// Query noise channel rate (0..3), mode (0=periodic, 1=white), LFSR state, and volume (0..15)
void micro_sn76489_get_noise_info(const MicroSN76489 *ctx, uint8_t *rate,
                                  uint8_t *mode, uint16_t *lfsr, uint8_t *volume);

// Set register write callback hook (NULL to disable)
void micro_sn76489_set_write_hook(MicroSN76489 *ctx, MicroSN76489WriteHook hook, void *user_data);

#ifdef __cplusplus
}
#endif

#endif // MICRO_SN76489_H
