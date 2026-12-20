// Streaming VGM player engine combining MicroOPN2 and MicroSN76489.
// SPDX-License-Identifier: MIT

#ifndef MICRO_VGM_H
#define MICRO_VGM_H

#include <stdint.h>
#include <stddef.h>
#include "micro_opn_config.h"
#include "micro_opn2.h"
#include "micro_sn76489.h"

#ifdef __cplusplus
extern "C" {
#endif

#define MICRO_VGM_MAX_DATA_BLOCKS   32U
#define MICRO_VGM_MAX_STREAMS       4U

// Metadata extracted from the VGM header
typedef struct {
    uint32_t version;              // VGM specification version (e.g. 0x0171 = 1.71)
    uint32_t sn76489_clock;        // SN76489 master clock frequency (Hz, masked)
    uint32_t ym2612_clock;         // YM2612 master clock frequency (Hz, masked)
    uint32_t total_samples;        // Total duration in 44100 Hz samples
    uint32_t loop_samples;         // Loop duration in 44100 Hz samples
    uint32_t loop_offset;          // Byte offset of loop point in VGM buffer
    uint32_t rate_hz;              // Target frame rate (e.g. 50 or 60 Hz)
    uint32_t data_offset;          // Byte offset to start of VGM command stream
    uint32_t data_size;            // Total size of the VGM byte buffer
    uint8_t  opn2_count;           // Number of active YM2612/OPN2 chips (0..2)
    uint8_t  sn76489_count;        // Number of active SN76489 PSG chips (0..2)
} MicroVGMInfo;

// Runtime playback status
typedef struct {
    uint32_t current_sample;       // Output samples rendered so far
    uint32_t total_samples;        // Total duration scaled to output sample rate
    uint32_t loop_count;           // Completed loop count
    uint32_t stream_pc;            // Current command offset in VGM buffer
    uint8_t  is_ended;             // 1 if playback reached end (0x66) without looping
    uint8_t  dac_stream_active;    // 1 if DAC stream 0 is active
    uint32_t dac_stream_freq;      // Frequency of DAC stream 0 (Hz)
} MicroVGMPlaybackStatus;

// VGM playback event callback
typedef void (*MicroVGMEventHook)(void *user_data, int event_type);

#define MICRO_VGM_EVENT_LOOP       1
#define MICRO_VGM_EVENT_END        2

// Global register write hook for monitoring all chip writes
typedef void (*MicroVGMRegWriteHook)(void *user_data, uint8_t chip_id, uint8_t port, uint8_t reg, uint8_t val);

#define MICRO_VGM_CHIP_SN76489     0
#define MICRO_VGM_CHIP_YM2612      1
#define MICRO_VGM_CHIP_SN76489_2   2
#define MICRO_VGM_CHIP_YM2612_2    3

// Zero-copy descriptor for a 0x67 PCM data block
typedef struct {
    const uint8_t *data;           // Direct pointer inside VGM buffer
    uint32_t       size;           // Block size in bytes
    uint32_t       bank_offset;    // Cumulative offset in data bank 0
} MicroVGMDataBlock;

// DAC stream controller state (VGM commands 0x90..0x95)
typedef struct {
    uint8_t  active;               // 1 if currently streaming
    uint8_t  chip_type;            // Target chip type (bit 7 selects secondary chip)
    uint8_t  port;                 // Target chip port
    uint8_t  cmd_reg;              // Target chip register (0x2A)
    uint8_t  bank_id;              // Source data bank ID
    uint8_t  step_size;            // Step size
    uint8_t  step_base;            // Step base
    uint8_t  loop;                 // 1 if stream loops
    uint32_t freq;                 // Playback frequency (Hz)
    uint32_t step_fp;              // (freq << 16) / output_sample_rate
    uint32_t pos_fp;               // Sub-sample position (16.16 fixed-point)
    uint32_t start_bank_offset;    // Start byte offset within data bank
    uint32_t length;               // Stream length in bytes
    uint32_t current_byte_idx;     // Current index in bytes
} MicroVGMDACStream;

// Main VGM player context
typedef struct MicroVGM {
    // Sound chip instances
    MicroOPN2     opn2;            // Primary YM2612 core
    MicroOPN2     opn2_2;          // Secondary YM2612 core (dual-chip VGM)
    MicroSN76489  sn76489;         // Primary SN76489 PSG core
    MicroSN76489  sn76489_2;       // Secondary SN76489 PSG core (dual-chip VGM)

    // Input VGM buffer
    const uint8_t *vgm_data;       // Pointer to VGM bytes in ROM/RAM
    uint32_t       vgm_size;       // Size of VGM buffer in bytes
    MicroVGMInfo   info;           // Parsed VGM header metadata

    // Playback state
    uint32_t pc;                   // Current read offset in VGM buffer
    uint32_t sample_rate;          // Output audio sample rate (Hz)
    uint32_t samples_rendered;     // Output samples synthesized
    uint32_t samples_to_wait;      // Remaining wait ticks at 44100 Hz
    uint32_t vgm_tick_acc;         // Fractional accumulator for 44100 Hz VGM timing
    uint32_t pcm_bank_pos;         // Read position in PCM data bank for 0x80..0x8F
    uint32_t loop_count;           // Completed loop count
    uint8_t  ended;                // 1 if playback ended
    uint8_t  loop_enabled;         // 1 to enable looping, 0 to stop at end
    uint8_t  pcm_interp_enabled;   // 1 to enable PCM sample linear interpolation

    // Data blocks and DAC streams
    MicroVGMDataBlock data_blocks[MICRO_VGM_MAX_DATA_BLOCKS];
    uint32_t          num_data_blocks;
    uint32_t          total_bank_size;
    MicroVGMDACStream streams[MICRO_VGM_MAX_STREAMS];

    // Callbacks
    MicroVGMEventHook    event_hook;
    void                *event_data;
    MicroVGMRegWriteHook reg_write_hook;
    void                *reg_write_data;
} MicroVGM;

// Initialize VGM player with a raw VGM byte buffer and output sample rate; returns 0 on success
int micro_vgm_init(MicroVGM *player, const uint8_t *vgm_data, uint32_t vgm_size, uint32_t output_sample_rate);

// Reset playback to the start of the VGM stream
void micro_vgm_restart(MicroVGM *player);

// Enable (1) or disable (0) automatic song looping
void micro_vgm_set_loop(MicroVGM *player, uint8_t loop_enabled);

// Enable (1) or disable (0) linear interpolation for DAC streaming and direct PCM writes
void micro_vgm_set_pcm_interpolation(MicroVGM *player, uint8_t enabled);

// Return 1 if PCM linear interpolation is enabled, 0 otherwise
uint8_t micro_vgm_get_pcm_interpolation(const MicroVGM *player);

// Synthesize one stereo sample pair; returns 1 if playing, 0 if ended
int micro_vgm_render_sample(MicroVGM *player, int16_t *out_left, int16_t *out_right);

// Synthesize a block of stereo samples into separate left/right buffers; returns samples rendered
size_t micro_vgm_render(MicroVGM *player, int16_t *left_buf, int16_t *right_buf, size_t num_samples);

// Synthesize a block of stereo samples into an interleaved [L, R, ...] buffer; returns pairs rendered
size_t micro_vgm_render_interleaved(MicroVGM *player, int16_t *interleaved_buf, size_t num_samples);

// Copy parsed VGM header metadata into info
void micro_vgm_get_info(const MicroVGM *player, MicroVGMInfo *info);

// Copy dynamic playback status into status
void micro_vgm_get_playback_status(const MicroVGM *player, MicroVGMPlaybackStatus *status);

// Return pointer to primary MicroOPN2 instance
MicroOPN2 *micro_vgm_get_opn2(MicroVGM *player);

// Return pointer to MicroOPN2 instance by chip index (0 or 1), or NULL if out of range
MicroOPN2 *micro_vgm_get_opn2_ex(MicroVGM *player, uint8_t chip_idx);

// Return pointer to primary MicroSN76489 instance
MicroSN76489 *micro_vgm_get_sn76489(MicroVGM *player);

// Return pointer to MicroSN76489 instance by chip index (0 or 1), or NULL if out of range
MicroSN76489 *micro_vgm_get_sn76489_ex(MicroVGM *player, uint8_t chip_idx);

// Set event callback hook for loop/end notifications (NULL to disable)
void micro_vgm_set_event_hook(MicroVGM *player, MicroVGMEventHook hook, void *user_data);

// Set global register write callback hook (NULL to disable)
void micro_vgm_set_reg_write_hook(MicroVGM *player, MicroVGMRegWriteHook hook, void *user_data);

#ifdef __cplusplus
}
#endif

#endif // MICRO_VGM_H
