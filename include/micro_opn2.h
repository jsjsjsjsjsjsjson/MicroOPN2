// All-integer Yamaha YM2612 (OPN2) FM synthesizer engine.
// SPDX-License-Identifier: MIT

#ifndef MICRO_OPN2_H
#define MICRO_OPN2_H

#include <stdint.h>
#include <stddef.h>
#include "micro_opn_config.h"

#ifdef __cplusplus
extern "C" {
#endif

// Default master clocks and native sampling rate
#define MICRO_OPN2_CLOCK_NTSC      7670454U   // NTSC master clock (Hz)
#define MICRO_OPN2_CLOCK_PAL       7600489U   // PAL master clock (Hz)
#define MICRO_OPN2_NATIVE_RATE     53267U     // Master clock / 144

#define MICRO_OPN2_CHANNELS        6U
#define MICRO_OPN2_OPERATORS       4U

// Operator Envelope Generator (EG) phase states
typedef enum {
    MICRO_OPN2_EG_OFF     = 0,
    MICRO_OPN2_EG_ATTACK  = 1,
    MICRO_OPN2_EG_DECAY   = 2,
    MICRO_OPN2_EG_SUSTAIN = 3,
    MICRO_OPN2_EG_RELEASE = 4
} MicroOPN2EGState;

// Operator runtime status snapshot
typedef struct {
    MicroOPN2EGState eg_state;     // Current envelope state
    uint16_t attenuation;          // Current attenuation (0=max vol, 4096=silence)
    uint32_t phase;                // Current 20-bit phase accumulator
    uint32_t phase_step;           // Phase increment per sample
    uint16_t tl;                   // Total Level attenuation (0..4064)
    uint16_t sl;                   // Sustain Level attenuation (0..1920)
    uint8_t  ar;                   // Attack rate (0..31)
    uint8_t  d1r;                  // Decay rate 1 (0..31)
    uint8_t  d2r;                  // Decay rate 2 / sustain rate (0..31)
    uint8_t  rr;                   // Release rate (0..15)
    uint8_t  mul;                  // Frequency multiplier (0..15)
    uint8_t  dt;                   // Detune setting (0..7)
    uint8_t  ks;                   // Key scaling (0..3)
    uint8_t  am_enable;            // AM enable flag (0 or 1)
    int16_t  last_sample;          // Most recent operator output sample
} MicroOPN2OperatorInfo;

// Channel runtime status snapshot
typedef struct {
    uint16_t fnum;                 // Base frequency number (11-bit)
    uint8_t  block;                // Block / octave (0..7)
    uint8_t  algo;                 // Algorithm (0..7)
    uint8_t  feedback;             // Feedback factor (0..7)
    uint8_t  pan_left;             // Left output enable (0 or 1)
    uint8_t  pan_right;            // Right output enable (0 or 1)
    uint8_t  pms;                  // Phase modulation sensitivity (0..7)
    uint8_t  ams;                  // Amplitude modulation sensitivity (0..3)
    uint8_t  key_on_mask;          // Bitmask of active operators (bits 0..3)
    int16_t  last_sample;          // Most recent channel output sample
} MicroOPN2ChannelInfo;

// Register write callback hook
typedef void (*MicroOPN2RegHook)(void *user_data, uint8_t port, uint8_t reg, uint8_t value);

// Internal operator state
typedef struct {
    uint32_t phase;                // 20-bit phase accumulator
    uint32_t phase_step;           // Phase increment per output sample
    uint32_t env_level_fp;         // Envelope attenuation level (16.16 fixed-point)
    uint16_t tl_atten;             // Total Level attenuation (TL * 8)
    uint16_t sl_atten;             // Sustain Level attenuation
    uint8_t  eg_state;             // MicroOPN2EGState
    uint8_t  ar;                   // Attack rate
    uint8_t  d1r;                  // Decay rate 1
    uint8_t  d2r;                  // Sustain rate
    uint8_t  rr;                   // Release rate
    uint8_t  mul;                  // Frequency multiplier
    uint8_t  dt;                   // Detune index
    uint8_t  ks;                   // Key scaling
    uint8_t  am;                   // AM enable
    int16_t  out;                  // Operator output sample (-2042..+2042)
} MicroOPN2Operator;

// Internal channel state
typedef struct {
    MicroOPN2Operator op[4];       // Operators 1..4
    uint16_t fnum;                 // F-number (11-bit)
    uint8_t  block;                // Block (3-bit)
    uint8_t  algo;                 // Algorithm (0..7)
    uint8_t  feedback;             // Feedback factor (0..7)
    uint8_t  pms;                  // Phase modulation sensitivity (0..7)
    uint8_t  ams;                  // Amplitude modulation sensitivity (0..3)
    uint8_t  pan_l;                // Left pan enable
    uint8_t  pan_r;                // Right pan enable
    uint8_t  key_mask;             // Key-on bitmask for operators 1..4
    int16_t  fb_prev[2];           // Previous outputs of Op 1 for feedback
    int16_t  mem_value;            // Delayed sample pipeline register (MEM)
} MicroOPN2Channel;

// OPN2 synthesizer instance context
typedef struct MicroOPN2 {
    MicroOPN2Channel ch[6];        // 6 FM channels
    uint8_t  regs[2][256];         // Shadow registers for port 0 and port 1

    // Timing and clocking
    uint32_t master_clock;         // Master clock (Hz)
    uint32_t sample_rate;          // Output audio sample rate (Hz)
    uint32_t rate_ratio_fp;        // (native_rate << 16) / sample_rate (16.16 fixed-point)
    uint32_t eg_timer_fp;          // Envelope generator timer accumulator
    uint32_t eg_step_fp;           // EG timer step per sample

    // Channel 3 special mode
    uint8_t  ch3_special_mode;     // 1 if Channel 3 special mode is active
    uint16_t ch3_fnum[4];          // Per-operator F-numbers for Ch3 special mode
    uint8_t  ch3_block[4];         // Per-operator Blocks for Ch3 special mode

    // Channel 6 DAC mode
    uint8_t  dac_enabled;          // 1 if reg 0x2B bit 7 is set
    uint8_t  dac_interp;           // 1 if DAC linear interpolation is enabled
    int16_t  dac_sample;           // Current DAC output sample (-8192..+8128)
    int16_t  dac_target;           // Target DAC sample from latest write
    int16_t  dac_prev;             // Previous DAC sample before latest write
    uint16_t dac_timer;            // Sample counter since last 0x2A write
    uint16_t dac_period;           // Measured interval between last two writes
    uint16_t dac_step_idx;         // Current interpolation step (0..dac_period)
    int32_t  dac_step_fp;          // Slope per sample (16.16 fixed-point)
    int32_t  dac_acc_fp;           // Accumulated DAC sample (16.16 fixed-point)

    // Low Frequency Oscillator (LFO)
    uint8_t  lfo_enabled;          // 1 if reg 0x22 bit 3 is set
    uint8_t  lfo_freq;             // LFO frequency index (0..7)
    uint32_t lfo_phase;            // LFO phase accumulator
    uint32_t lfo_step;             // LFO phase step
    uint8_t  lfo_am;               // Current LFO amplitude modulation value (0..126)
    int8_t   lfo_pm;               // Current LFO phase modulation value (-8..+7)

    // Register write hook
    MicroOPN2RegHook reg_hook;     // Optional callback on register write
    void            *hook_data;    // User context passed to reg_hook
} MicroOPN2;

// Initialize OPN2 synthesizer instance with master clock and output sample rate
void micro_opn2_init(MicroOPN2 *ctx, uint32_t clock, uint32_t sample_rate);

// Reset OPN2 synthesizer state (silences all channels and clears registers)
void micro_opn2_reset(MicroOPN2 *ctx);

// Update master clock and output sample rate (Hz)
void micro_opn2_set_rate(MicroOPN2 *ctx, uint32_t clock, uint32_t sample_rate);

// Write byte to Port 0 (channels 1..3 and global registers 0x20..0x2B)
void micro_opn2_write_p0(MicroOPN2 *ctx, uint8_t reg, uint8_t value);

// Write byte to Port 1 (channels 4..6)
void micro_opn2_write_p1(MicroOPN2 *ctx, uint8_t reg, uint8_t value);

// Write byte to selected port (0 or 1)
void micro_opn2_write(MicroOPN2 *ctx, uint8_t port, uint8_t reg, uint8_t value);

// Synthesize one 16-bit signed stereo sample pair
void micro_opn2_render_sample(MicroOPN2 *ctx, int16_t *out_left, int16_t *out_right);

// Synthesize a block of stereo samples into separate left/right buffers
void micro_opn2_render_stereo(MicroOPN2 *ctx, int16_t *left_buf, int16_t *right_buf, size_t num_samples);

// Synthesize a block of stereo samples into an interleaved [L, R, ...] buffer
void micro_opn2_render_interleaved(MicroOPN2 *ctx, int16_t *interleaved_buf, size_t num_samples);

// Read a shadow register value for port (0 or 1)
uint8_t micro_opn2_read_reg(const MicroOPN2 *ctx, uint8_t port, uint8_t reg);

// Query runtime status of a channel (0..5); returns 0 on success, -1 on invalid input
int micro_opn2_get_channel_info(const MicroOPN2 *ctx, uint8_t channel, MicroOPN2ChannelInfo *info);

// Query runtime status of an operator (channel 0..5, operator_idx 0..3); returns 0 on success
int micro_opn2_get_operator_info(const MicroOPN2 *ctx, uint8_t channel, uint8_t operator_idx, MicroOPN2OperatorInfo *info);

// Query Channel 6 DAC enable state and current sample value
void micro_opn2_get_dac_info(const MicroOPN2 *ctx, uint8_t *dac_enabled, int16_t *dac_sample);

// Enable (1) or disable (0) linear interpolation between DAC writes
void micro_opn2_set_dac_interpolation(MicroOPN2 *ctx, uint8_t enabled);

// Return 1 if DAC linear interpolation is enabled, 0 otherwise
uint8_t micro_opn2_get_dac_interpolation(const MicroOPN2 *ctx);

// Set register write callback hook (NULL to disable)
void micro_opn2_set_reg_hook(MicroOPN2 *ctx, MicroOPN2RegHook hook, void *user_data);

#ifdef __cplusplus
}
#endif

#endif // MICRO_OPN2_H
