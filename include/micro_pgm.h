// 6502-driven Programmable Music (.pgm) player engine for MicroOPN.
// Executes .pgm programs using sid6581::Cpu6502 driving MicroOPN2 + MicroSN76489.
// SPDX-License-Identifier: MIT

#ifndef MICRO_PGM_H
#define MICRO_PGM_H

#include <stdint.h>
#include <stddef.h>
#include "micro_opn_config.h"
#include "micro_opn2.h"
#include "micro_sn76489.h"

#ifdef __cplusplus
extern "C" {
#endif

// .pgm file header constants (64 bytes, little-endian)
#define MICRO_PGM_MAGIC_0           'P'
#define MICRO_PGM_MAGIC_1           'G'
#define MICRO_PGM_MAGIC_2           'M'
#define MICRO_PGM_MAGIC_3           0x01U
#define MICRO_PGM_HEADER_SIZE       64U
#define MICRO_PGM_RAM_SIZE          4096U    // $0000-$0FFF: ZP + Stack + Work RAM
#define MICRO_PGM_MAX_STREAMS       4U
#define MICRO_PGM_MAX_DACM_CH       2U
#define MICRO_PGM_DEFAULT_MAX_CYC   200000U

// MCU-tunable PBC1 random-access PCM block cache (fixed static SRAM, zero heap!)
// Total cache SRAM = MICRO_PGM_PCM_CACHE_SLOTS * MICRO_PGM_PCM_BLOCK_MAX bytes.
#ifndef MICRO_PGM_PCM_CACHE_SLOTS
#define MICRO_PGM_PCM_CACHE_SLOTS   4U
#endif
#ifndef MICRO_PGM_PCM_BLOCK_MAX
#define MICRO_PGM_PCM_BLOCK_MAX     1024U
#endif

// Header flags
#define MICRO_PGM_FLAG_HAS_LOOP     (1U << 0)
#define MICRO_PGM_FLAG_HAS_PCM      (1U << 1)
#define MICRO_PGM_FLAG_PRG_WRITABLE (1U << 2)
#define MICRO_PGM_FLAG_DUAL_OPN2    (1U << 3)
#define MICRO_PGM_FLAG_DUAL_SN      (1U << 4)
#define MICRO_PGM_FLAG_AUTO_RESTART (1U << 5)

// MMIO Register Map ($D000-$D0FF, plus direct YM2612 mirrors at $D400-$D7FF)
#define MICRO_PGM_MMIO_YM1_P0_ADDR  0xD000U
#define MICRO_PGM_MMIO_YM1_P0_DATA  0xD001U
#define MICRO_PGM_MMIO_YM1_P1_ADDR  0xD002U
#define MICRO_PGM_MMIO_YM1_P1_DATA  0xD003U
#define MICRO_PGM_MMIO_YM2_P0_ADDR  0xD004U
#define MICRO_PGM_MMIO_YM2_P0_DATA  0xD005U
#define MICRO_PGM_MMIO_YM2_P1_ADDR  0xD006U
#define MICRO_PGM_MMIO_YM2_P1_DATA  0xD007U
#define MICRO_PGM_MMIO_SN1_DATA     0xD008U
#define MICRO_PGM_MMIO_SN2_DATA     0xD009U

#define MICRO_PGM_MMIO_WAIT_LO      0xD010U
#define MICRO_PGM_MMIO_WAIT_HI      0xD011U
#define MICRO_PGM_MMIO_WAIT_FRAMES  0xD012U
#define MICRO_PGM_MMIO_CTRL         0xD013U
#define MICRO_PGM_MMIO_STATUS       0xD014U
#define MICRO_PGM_MMIO_FRAME_LO     0xD015U
#define MICRO_PGM_MMIO_FRAME_HI     0xD016U
#define MICRO_PGM_MMIO_BANK_LO      0xD018U
#define MICRO_PGM_MMIO_BANK_MID     0xD019U
#define MICRO_PGM_MMIO_BANK_HI      0xD01AU

#define MICRO_PGM_MMIO_STR_ID       0xD020U
#define MICRO_PGM_MMIO_STR_CHIP     0xD021U
#define MICRO_PGM_MMIO_STR_PORT     0xD022U
#define MICRO_PGM_MMIO_STR_REG      0xD023U
#define MICRO_PGM_MMIO_STR_OFF_0    0xD024U
#define MICRO_PGM_MMIO_STR_OFF_1    0xD025U
#define MICRO_PGM_MMIO_STR_OFF_2    0xD026U
#define MICRO_PGM_MMIO_STR_LEN_0    0xD027U
#define MICRO_PGM_MMIO_STR_LEN_1    0xD028U
#define MICRO_PGM_MMIO_STR_LEN_2    0xD029U
#define MICRO_PGM_MMIO_STR_FREQ_0   0xD02AU
#define MICRO_PGM_MMIO_STR_FREQ_1   0xD02BU
#define MICRO_PGM_MMIO_STR_FREQ_2   0xD02CU
#define MICRO_PGM_MMIO_STR_CMD      0xD02DU
#define MICRO_PGM_MMIO_STR_OFF_3    0xD02EU
#define MICRO_PGM_MMIO_STR_MODE     0xD02FU

// Event types (matching micro_vgm.h)
#define MICRO_PGM_EVENT_LOOP        1
#define MICRO_PGM_EVENT_END         2

#define MICRO_PGM_CHIP_SN76489      0
#define MICRO_PGM_CHIP_YM2612       1
#define MICRO_PGM_CHIP_SN76489_2    2
#define MICRO_PGM_CHIP_YM2612_2     3

// Parsed .pgm header metadata
typedef struct {
    uint16_t version;
    uint16_t flags;
    uint32_t ym2612_clock;
    uint32_t sn76489_clock;
    uint32_t total_samples;
    uint32_t loop_samples;
    uint16_t frame_samples;
    uint16_t load_addr;
    uint16_t init_addr;
    uint16_t play_addr;
    uint32_t prg_offset;
    uint32_t prg_size;
    uint32_t data_offset;
    uint32_t data_size;
    uint32_t pcm_offset;
    uint32_t pcm_size;
    uint32_t max_cycles;
    uint32_t file_size;
    uint8_t  opn2_count;
    uint8_t  sn76489_count;
} MicroPGMInfo;

// Runtime playback status
typedef struct {
    uint32_t current_sample;
    uint32_t total_samples;
    uint32_t loop_count;
    uint32_t tick_count;
    uint32_t last_play_cycles;
    uint64_t total_cpu_cycles;
    uint8_t  is_ended;
    uint8_t  cpu_fault;
    uint16_t fault_pc;
    uint8_t  dac_stream_active;
    uint32_t dac_stream_freq;
    // Live 6502 CPU & PGM program telemetry
    uint16_t cpu_pc;
    uint8_t  cpu_a;
    uint8_t  cpu_x;
    uint8_t  cpu_y;
    uint8_t  cpu_sp;
    uint8_t  cpu_p;
    uint8_t  cpu_stopped;
    uint32_t data_bank;
    uint32_t samples_to_wait;
    uint32_t dac_dt_wait;
    uint32_t dac_cur_idx;
    uint32_t dac_length;
    uint8_t  dac_dt_sp;
    uint8_t  dac_mode;
    uint8_t  huff_ready;
    uint16_t dt_rule_count;
    uint16_t dt_huff_syms;
    uint32_t pcm_raw_size;
    uint8_t  pcm_transform; // 0=raw, 1=d1, 2=stored, 0xFF=none
    uint8_t  loop_enabled;
} MicroPGMPlaybackStatus;

typedef void (*MicroPGMEventHook)(void *user_data, int event_type);
typedef void (*MicroPGMRegWriteHook)(void *user_data, uint8_t chip_id, uint8_t port, uint8_t reg, uint8_t val);

// Opaque C handle (backed by C++ MicroPGMImpl; zero-heap static creation supported via size helper or new/delete)
typedef struct MicroPGM MicroPGM;

// Returns 1 if buffer begins with valid "PGM\x01" magic
int micro_pgm_is_pgm(const uint8_t *data, uint32_t size);

// Zero-heap MCU helpers: query exact struct size and construct in caller-supplied static RAM
size_t    micro_pgm_sizeof(void);
MicroPGM *micro_pgm_construct(void *storage, size_t storage_size);

// Allocate/free a MicroPGM player instance (desktop convenience)
MicroPGM *micro_pgm_create(void);
void      micro_pgm_destroy(MicroPGM *player);

// Initialize from a raw .pgm byte buffer (zero-copy for PRG/Data/PCM when !PRG_WRITABLE); returns 0 on success
int micro_pgm_init(MicroPGM *player, const uint8_t *pgm_data, uint32_t pgm_size, uint32_t output_sample_rate);

void micro_pgm_restart(MicroPGM *player);
void micro_pgm_set_loop(MicroPGM *player, uint8_t loop_enabled);
void micro_pgm_set_pcm_interpolation(MicroPGM *player, uint8_t enabled);
uint8_t micro_pgm_get_pcm_interpolation(const MicroPGM *player);

int    micro_pgm_render_sample(MicroPGM *player, int16_t *out_left, int16_t *out_right);
size_t micro_pgm_render(MicroPGM *player, int16_t *left_buf, int16_t *right_buf, size_t num_samples);
size_t micro_pgm_render_interleaved(MicroPGM *player, int16_t *interleaved_buf, size_t num_samples);

void micro_pgm_get_info(const MicroPGM *player, MicroPGMInfo *info);
void micro_pgm_get_playback_status(const MicroPGM *player, MicroPGMPlaybackStatus *status);

MicroOPN2    *micro_pgm_get_opn2(MicroPGM *player);
MicroOPN2    *micro_pgm_get_opn2_ex(MicroPGM *player, uint8_t chip_idx);
MicroSN76489 *micro_pgm_get_sn76489(MicroPGM *player);
MicroSN76489 *micro_pgm_get_sn76489_ex(MicroPGM *player, uint8_t chip_idx);

void micro_pgm_set_event_hook(MicroPGM *player, MicroPGMEventHook hook, void *user_data);
void micro_pgm_set_reg_write_hook(MicroPGM *player, MicroPGMRegWriteHook hook, void *user_data);

#ifdef __cplusplus
}
#endif

#endif // MICRO_PGM_H
