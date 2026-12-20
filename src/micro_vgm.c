// Streaming VGM player implementation.
// SPDX-License-Identifier: MIT

#include "micro_vgm.h"
#include <string.h>

static inline uint16_t read_u16_le(const uint8_t *p) {
    return (uint16_t)p[0] | ((uint16_t)p[1] << 8);
}

static inline uint32_t read_u32_le(const uint8_t *p) {
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) |
           ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

// Read one byte from the indexed PCM data bank (returns 0x80 silence if out of range)
static inline uint8_t vgm_read_bank_byte(const MicroVGM *player, uint32_t offset) {
    for (uint32_t i = 0; i < player->num_data_blocks; i++) {
        const MicroVGMDataBlock *b = &player->data_blocks[i];
        if (offset >= b->bank_offset && offset < (b->bank_offset + b->size)) {
            return b->data[offset - b->bank_offset];
        }
    }
    return 0x80;
}

// Pre-scan and index all 0x67 PCM data blocks in the VGM stream
static void scan_vgm_data_blocks(MicroVGM *player) {
    player->num_data_blocks = 0;
    player->total_bank_size = 0;

    uint32_t idx = player->info.data_offset;
    uint32_t end = player->vgm_size;

    while (idx < end) {
        uint8_t cmd = player->vgm_data[idx];
        if (cmd == 0x50) {
            idx += 2;
        } else if (cmd == 0x52 || cmd == 0x53) {
            idx += 3;
        } else if (cmd == 0x61) {
            idx += 3;
        } else if (cmd == 0x62 || cmd == 0x63 || (cmd >= 0x70 && cmd <= 0x8F)) {
            idx += 1;
        } else if (cmd == 0x67) {
            // Data block format: 0x67 0x66 type size(4 bytes)
            if (idx + 7 <= end && player->vgm_data[idx + 1] == 0x66) {
                uint8_t btype = player->vgm_data[idx + 2];
                uint32_t bsize = read_u32_le(&player->vgm_data[idx + 3]);
                if (btype == 0x00 && player->num_data_blocks < MICRO_VGM_MAX_DATA_BLOCKS) {
                    MicroVGMDataBlock *b = &player->data_blocks[player->num_data_blocks++];
                    b->data = &player->vgm_data[idx + 7];
                    b->size = bsize;
                    b->bank_offset = player->total_bank_size;
                    player->total_bank_size += bsize;
                }
                idx += 7 + bsize;
            } else {
                idx++;
            }
        } else if (cmd == 0x90 || cmd == 0x91 || cmd == 0x95) {
            idx += 5;
        } else if (cmd == 0x92) {
            idx += 6;
        } else if (cmd == 0x93) {
            idx += 11;
        } else if (cmd == 0x94) {
            idx += 2;
        } else if (cmd == 0x66) {
            break;
        } else if (cmd >= 0x30 && cmd <= 0x4F) {
            idx += 2;
        } else if (cmd >= 0x51 && cmd <= 0x5F) {
            idx += 3;
        } else if (cmd == 0xE0) {
            idx += 5;
        } else {
            idx++;
        }
    }
}

int micro_vgm_init(MicroVGM *player, const uint8_t *vgm_data, uint32_t vgm_size, uint32_t output_sample_rate) {
    if (!player || !vgm_data || vgm_size < 0x40) {
        return -1;
    }

    memset(player, 0, sizeof(*player));
    player->vgm_data = vgm_data;
    player->vgm_size = vgm_size;
    player->sample_rate = output_sample_rate ? output_sample_rate : 44100;
    player->loop_enabled = 1;

    if (vgm_data[0] != 'V' || vgm_data[1] != 'g' || vgm_data[2] != 'm' || vgm_data[3] != ' ') {
        return -2;
    }

    player->info.version = read_u32_le(&vgm_data[0x08]);
    uint32_t raw_sn_clock = read_u32_le(&vgm_data[0x0C]);
    player->info.sn76489_clock = raw_sn_clock & 0x3FFFFFFFU;
    player->info.total_samples = read_u32_le(&vgm_data[0x18]);

    uint32_t loop_offset = read_u32_le(&vgm_data[0x1C]);
    if (loop_offset != 0) {
        player->info.loop_offset = 0x1C + loop_offset;
    } else {
        player->info.loop_offset = 0;
    }

    player->info.loop_samples = read_u32_le(&vgm_data[0x20]);
    player->info.rate_hz = read_u32_le(&vgm_data[0x24]);

    uint32_t raw_ym_clock = 0;
    if (player->info.version >= 0x0110 && vgm_size >= 0x30) {
        raw_ym_clock = read_u32_le(&vgm_data[0x2C]);
    }
    player->info.ym2612_clock = raw_ym_clock & 0x3FFFFFFFU;

    // Bit 30 in header clock indicates dual-chip mode (VGM 1.51+)
    player->info.sn76489_count = (player->info.sn76489_clock == 0) ? 0
                               : ((raw_sn_clock & 0x40000000U) ? 2 : 1);
    player->info.opn2_count = (player->info.ym2612_clock == 0) ? 0
                            : ((raw_ym_clock & 0x40000000U) ? 2 : 1);

    uint32_t data_offset = 0;
    if (player->info.version >= 0x0150 && vgm_size >= 0x38) {
        data_offset = read_u32_le(&vgm_data[0x34]);
    }

    if (data_offset != 0) {
        player->info.data_offset = 0x34 + data_offset;
    } else {
        player->info.data_offset = 0x40;
    }

    player->info.data_size = vgm_size;

    uint32_t sn_clock = player->info.sn76489_clock ? player->info.sn76489_clock : MICRO_SN76489_CLOCK_NTSC;
    uint32_t ym_clock = player->info.ym2612_clock ? player->info.ym2612_clock : MICRO_OPN2_CLOCK_NTSC;

    micro_opn2_init(&player->opn2, ym_clock, player->sample_rate);
    micro_opn2_init(&player->opn2_2, ym_clock, player->sample_rate);
    micro_sn76489_init(&player->sn76489, sn_clock, player->sample_rate);
    micro_sn76489_init(&player->sn76489_2, sn_clock, player->sample_rate);

    scan_vgm_data_blocks(player);

    player->pcm_interp_enabled = 0;

    micro_vgm_restart(player);

    return 0;
}

void micro_vgm_restart(MicroVGM *player) {
    if (!player) return;

    micro_opn2_reset(&player->opn2);
    micro_opn2_reset(&player->opn2_2);
    micro_sn76489_reset(&player->sn76489);
    micro_sn76489_reset(&player->sn76489_2);

    player->pc = player->info.data_offset;
    player->samples_rendered = 0;
    player->samples_to_wait = 0;
    player->vgm_tick_acc = 0;
    player->pcm_bank_pos = 0;
    player->loop_count = 0;
    player->ended = 0;

    memset(player->streams, 0, sizeof(player->streams));
}

void micro_vgm_set_loop(MicroVGM *player, uint8_t loop_enabled) {
    if (!player) return;
    player->loop_enabled = loop_enabled;
}

// Execute VGM commands until a wait command or end of stream is reached
static void execute_vgm_commands(MicroVGM *player) {
    while (!player->ended && player->samples_to_wait == 0 && player->pc < player->vgm_size) {
        uint8_t cmd = player->vgm_data[player->pc++];

        switch (cmd) {
            case 0x30: // 2nd SN76489 write
            {
                uint8_t val = player->vgm_data[player->pc++];
                if (player->info.sn76489_count < 2) player->info.sn76489_count = 2;
                micro_sn76489_write(&player->sn76489_2, val);
                if (player->reg_write_hook) {
                    player->reg_write_hook(player->reg_write_data, MICRO_VGM_CHIP_SN76489_2, 0, 0, val);
                }
                break;
            }

            case 0x50: // SN76489 write
            {
                uint8_t val = player->vgm_data[player->pc++];
                if (player->info.sn76489_count < 1) player->info.sn76489_count = 1;
                micro_sn76489_write(&player->sn76489, val);
                if (player->reg_write_hook) {
                    player->reg_write_hook(player->reg_write_data, MICRO_VGM_CHIP_SN76489, 0, 0, val);
                }
                break;
            }

            case 0x52: // YM2612 Port 0 write
            {
                uint8_t reg = player->vgm_data[player->pc++];
                uint8_t val = player->vgm_data[player->pc++];
                if (player->info.opn2_count < 1) player->info.opn2_count = 1;
                micro_opn2_write_p0(&player->opn2, reg, val);
                if (player->reg_write_hook) {
                    player->reg_write_hook(player->reg_write_data, MICRO_VGM_CHIP_YM2612, 0, reg, val);
                }
                break;
            }

            case 0x53: // YM2612 Port 1 write
            {
                uint8_t reg = player->vgm_data[player->pc++];
                uint8_t val = player->vgm_data[player->pc++];
                if (player->info.opn2_count < 1) player->info.opn2_count = 1;
                micro_opn2_write_p1(&player->opn2, reg, val);
                if (player->reg_write_hook) {
                    player->reg_write_hook(player->reg_write_data, MICRO_VGM_CHIP_YM2612, 1, reg, val);
                }
                break;
            }

            case 0xA2: // 2nd YM2612 Port 0 write
            {
                uint8_t reg = player->vgm_data[player->pc++];
                uint8_t val = player->vgm_data[player->pc++];
                if (player->info.opn2_count < 2) player->info.opn2_count = 2;
                micro_opn2_write_p0(&player->opn2_2, reg, val);
                if (player->reg_write_hook) {
                    player->reg_write_hook(player->reg_write_data, MICRO_VGM_CHIP_YM2612_2, 0, reg, val);
                }
                break;
            }

            case 0xA3: // 2nd YM2612 Port 1 write
            {
                uint8_t reg = player->vgm_data[player->pc++];
                uint8_t val = player->vgm_data[player->pc++];
                if (player->info.opn2_count < 2) player->info.opn2_count = 2;
                micro_opn2_write_p1(&player->opn2_2, reg, val);
                if (player->reg_write_hook) {
                    player->reg_write_hook(player->reg_write_data, MICRO_VGM_CHIP_YM2612_2, 1, reg, val);
                }
                break;
            }

            case 0x61: // Wait N samples (at 44100 Hz)
            {
                uint16_t samples = read_u16_le(&player->vgm_data[player->pc]);
                player->pc += 2;
                player->samples_to_wait = samples;
                break;
            }

            case 0x62: // Wait 735 samples (60 Hz frame)
            {
                player->samples_to_wait = 735;
                break;
            }

            case 0x63: // Wait 882 samples (50 Hz frame)
            {
                player->samples_to_wait = 882;
                break;
            }

            case 0x67: // Data block (already indexed at init)
            {
                if (player->pc + 6 <= player->vgm_size) {
                    player->pc++; // 0x66
                    player->pc++; // type
                    uint32_t bsize = read_u32_le(&player->vgm_data[player->pc]);
                    player->pc += 4 + bsize;
                }
                break;
            }

            case 0x90: // DAC stream setup
            {
                uint8_t stream_id = player->vgm_data[player->pc++];
                uint8_t chip_type = player->vgm_data[player->pc++];
                uint8_t port      = player->vgm_data[player->pc++];
                uint8_t cmd_reg   = player->vgm_data[player->pc++];
                if (stream_id < MICRO_VGM_MAX_STREAMS) {
                    MicroVGMDACStream *s = &player->streams[stream_id];
                    s->chip_type = chip_type;
                    s->port = port;
                    s->cmd_reg = cmd_reg;
                }
                break;
            }

            case 0x91: // DAC stream set data bank
            {
                uint8_t stream_id = player->vgm_data[player->pc++];
                uint8_t bank_id   = player->vgm_data[player->pc++];
                uint8_t step_size = player->vgm_data[player->pc++];
                uint8_t step_base = player->vgm_data[player->pc++];
                if (stream_id < MICRO_VGM_MAX_STREAMS) {
                    MicroVGMDACStream *s = &player->streams[stream_id];
                    s->bank_id = bank_id;
                    s->step_size = step_size ? step_size : 1;
                    s->step_base = step_base;
                }
                break;
            }

            case 0x92: // DAC stream set frequency
            {
                uint8_t stream_id = player->vgm_data[player->pc++];
                uint32_t freq     = read_u32_le(&player->vgm_data[player->pc]);
                player->pc += 4;
                if (stream_id < MICRO_VGM_MAX_STREAMS && player->sample_rate > 0) {
                    MicroVGMDACStream *s = &player->streams[stream_id];
                    s->freq = freq;
                    if (freq == player->sample_rate) {
                        s->step_fp = 65536U;
                    } else if ((freq << 1) == player->sample_rate) {
                        s->step_fp = 32768U;
                    } else if ((freq << 2) == player->sample_rate) {
                        s->step_fp = 16384U;
                    } else {
                        uint32_t div = micro_opn_udiv32(freq, player->sample_rate);
#if MICRO_OPN_HAS_HW_DIV
                        uint32_t rem = freq % player->sample_rate;
#else
                        uint32_t prod = 0U;
                        uint32_t a = div, b = player->sample_rate;
                        while (b > 0U) {
                            if (b & 1U) prod += a;
                            a <<= 1;
                            b >>= 1;
                        }
                        uint32_t rem = freq - prod;
#endif
                        s->step_fp = (div << 16) + micro_opn_udiv32(rem << 16, player->sample_rate);
                    }
                }
                break;
            }

            case 0x93: // DAC stream start
            {
                uint8_t stream_id = player->vgm_data[player->pc++];
                uint32_t offset   = read_u32_le(&player->vgm_data[player->pc]); player->pc += 4;
                uint8_t mode      = player->vgm_data[player->pc++];
                uint32_t length   = read_u32_le(&player->vgm_data[player->pc]); player->pc += 4;
                if (stream_id < MICRO_VGM_MAX_STREAMS) {
                    MicroVGMDACStream *s = &player->streams[stream_id];
                    s->start_bank_offset = offset;
                    s->length = length;
                    s->pos_fp = 0;
                    s->current_byte_idx = 0;
                    s->loop = (mode & 0x80) ? 1 : 0;
                    s->active = 1;
                }
                break;
            }

            case 0x94: // DAC stream stop
            {
                uint8_t stream_id = player->vgm_data[player->pc++];
                if (stream_id < MICRO_VGM_MAX_STREAMS) {
                    player->streams[stream_id].active = 0;
                }
                break;
            }

            case 0x95: // DAC stream fast call
            {
                uint8_t stream_id = player->vgm_data[player->pc++];
                uint16_t block_id = read_u16_le(&player->vgm_data[player->pc]); player->pc += 2;
                uint8_t flags     = player->vgm_data[player->pc++];
                if (stream_id < MICRO_VGM_MAX_STREAMS && block_id < player->num_data_blocks) {
                    MicroVGMDACStream *s = &player->streams[stream_id];
                    const MicroVGMDataBlock *b = &player->data_blocks[block_id];
                    s->start_bank_offset = b->bank_offset;
                    s->length = b->size;
                    s->pos_fp = 0;
                    s->current_byte_idx = 0;
                    s->loop = (flags & 0x01) ? 1 : 0;
                    s->active = 1;
                }
                break;
            }

            case 0x66: // End of sound data
            {
                if (player->loop_enabled && player->info.loop_offset != 0 && player->info.loop_offset < player->vgm_size) {
                    player->pc = player->info.loop_offset;
                    player->loop_count++;
                    if (player->event_hook) {
                        player->event_hook(player->event_data, MICRO_VGM_EVENT_LOOP);
                    }
                } else {
                    player->ended = 1;
                    if (player->event_hook) {
                        player->event_hook(player->event_data, MICRO_VGM_EVENT_END);
                    }
                }
                break;
            }

            default:
                if (cmd >= 0x70 && cmd <= 0x7F) {
                    player->samples_to_wait = (cmd & 0x0F) + 1;
                } else if (cmd >= 0x80 && cmd <= 0x8F) {
                    // YM2612 DAC write from bank + wait 0..15 samples
                    uint8_t dac_val = vgm_read_bank_byte(player, player->pcm_bank_pos++);
                    micro_opn2_write_p0(&player->opn2, 0x2A, dac_val);
                    if (player->reg_write_hook) {
                        player->reg_write_hook(player->reg_write_data, MICRO_VGM_CHIP_YM2612, 0, 0x2A, dac_val);
                    }
                    player->samples_to_wait = (cmd & 0x0F);
                } else if (cmd >= 0x30 && cmd <= 0x4F) {
                    player->pc++;
                } else if ((cmd >= 0x51 && cmd <= 0x5F) || (cmd >= 0xA0 && cmd <= 0xBF)) {
                    player->pc += 2;
                } else if (cmd == 0xE0) {
                    player->pcm_bank_pos = read_u32_le(&player->vgm_data[player->pc]);
                    player->pc += 4;
                }
                break;
        }
    }
}

// Dispatch one DAC stream byte to target YM2612 chip (bit 7 selects 2nd chip)
static inline void write_dac_stream_target(MicroVGM *player, const MicroVGMDACStream *s, uint8_t dac_val) {
    uint8_t base_type = s->chip_type & 0x7F;
    if (base_type == 0x02 || base_type == 0x00) {
        uint8_t is_second = (s->chip_type & 0x80) ? 1 : 0;
        MicroOPN2 *target_opn = is_second ? &player->opn2_2 : &player->opn2;
        if (is_second) {
            if (player->info.opn2_count < 2) player->info.opn2_count = 2;
        } else if (player->info.opn2_count < 1) {
            player->info.opn2_count = 1;
        }
        if (s->port == 0) {
            micro_opn2_write_p0(target_opn, s->cmd_reg ? s->cmd_reg : 0x2A, dac_val);
        } else {
            micro_opn2_write_p1(target_opn, s->cmd_reg, dac_val);
        }
    }
}

// Advance active DAC stream controllers by one audio sample
static inline void update_dac_streams(MicroVGM *player) {
    for (uint32_t i = 0; i < MICRO_VGM_MAX_STREAMS; i++) {
        MicroVGMDACStream *s = &player->streams[i];
        if (!s->active) continue;

        if (player->pcm_interp_enabled) {
            uint32_t curr_idx = s->pos_fp >> 16;
            uint32_t frac = s->pos_fp & 0xFFFF;
            if (curr_idx < s->length) {
                uint8_t b0 = vgm_read_bank_byte(player, s->start_bank_offset + curr_idx);
                uint8_t b1;
                if (curr_idx + 1 < s->length) {
                    b1 = vgm_read_bank_byte(player, s->start_bank_offset + curr_idx + 1);
                } else if (s->loop) {
                    b1 = vgm_read_bank_byte(player, s->start_bank_offset);
                } else {
                    b1 = b0;
                }
                int32_t diff = (int32_t)b1 - (int32_t)b0;
#if MICRO_OPN_HAS_HW_MUL
                int32_t interp = (int32_t)b0 + ((diff * (int32_t)frac) >> 16);
#else
                uint8_t f4 = (uint8_t)(frac >> 12);
                int32_t delta = 0;
                if (f4 & 8U) delta += (diff >> 1);
                if (f4 & 4U) delta += (diff >> 2);
                if (f4 & 2U) delta += (diff >> 3);
                if (f4 & 1U) delta += (diff >> 4);
                int32_t interp = (int32_t)b0 + delta;
#endif
                if (interp < 0) interp = 0;
                if (interp > 255) interp = 255;
                write_dac_stream_target(player, s, (uint8_t)interp);
            }
            s->pos_fp += s->step_fp;
            if ((s->pos_fp >> 16) >= s->length) {
                if (s->loop) {
                    s->pos_fp = 0;
                } else {
                    s->active = 0;
                }
            }
        } else {
            uint32_t old_byte = s->pos_fp >> 16;
            s->pos_fp += s->step_fp;
            uint32_t new_byte = s->pos_fp >> 16;

            if (new_byte != old_byte) {
                if (new_byte < s->length) {
                    uint8_t dac_val = vgm_read_bank_byte(player, s->start_bank_offset + new_byte);
                    write_dac_stream_target(player, s, dac_val);
                } else {
                    if (s->loop) {
                        s->pos_fp = 0;
                    } else {
                        s->active = 0;
                    }
                }
            }
        }
    }
}

int micro_vgm_render_sample(MicroVGM *player, int16_t *out_left, int16_t *out_right) {
    if (!player || player->ended) {
        if (out_left)  *out_left  = 0;
        if (out_right) *out_right = 0;
        return 0;
    }

    // Advance 44100 Hz VGM command timeline
    player->vgm_tick_acc += 44100;
    while (player->vgm_tick_acc >= player->sample_rate && !player->ended) {
        player->vgm_tick_acc -= player->sample_rate;

        if (player->samples_to_wait == 0) {
            execute_vgm_commands(player);
        }
        if (player->samples_to_wait > 0) {
            player->samples_to_wait--;
        }
    }

    update_dac_streams(player);

    int32_t mix_l = 0;
    int32_t mix_r = 0;

    if (player->info.opn2_count >= 1) {
        int16_t l1 = 0, r1 = 0;
        micro_opn2_render_sample(&player->opn2, &l1, &r1);
        mix_l += (int32_t)l1;
        mix_r += (int32_t)r1;
    }
    if (player->info.opn2_count >= 2) {
        int16_t l2 = 0, r2 = 0;
        micro_opn2_render_sample(&player->opn2_2, &l2, &r2);
        mix_l += (int32_t)l2;
        mix_r += (int32_t)r2;
    }
    if (player->info.sn76489_count >= 1) {
        int16_t psg1 = micro_sn76489_render_sample(&player->sn76489);
        mix_l += (int32_t)psg1;
        mix_r += (int32_t)psg1;
    }
    if (player->info.sn76489_count >= 2) {
        int16_t psg2 = micro_sn76489_render_sample(&player->sn76489_2);
        mix_l += (int32_t)psg2;
        mix_r += (int32_t)psg2;
    }

    if (mix_l > 32767) mix_l = 32767;
    else if (mix_l < -32768) mix_l = -32768;

    if (mix_r > 32767) mix_r = 32767;
    else if (mix_r < -32768) mix_r = -32768;

    if (out_left)  *out_left  = (int16_t)mix_l;
    if (out_right) *out_right = (int16_t)mix_r;

    player->samples_rendered++;
    return 1;
}

size_t micro_vgm_render(MicroVGM *player, int16_t *left_buf, int16_t *right_buf, size_t num_samples) {
    if (!player) return 0;
    size_t count = 0;
    for (size_t i = 0; i < num_samples; i++) {
        int16_t l, r;
        if (!micro_vgm_render_sample(player, &l, &r)) {
            break;
        }
        if (left_buf)  left_buf[i]  = l;
        if (right_buf) right_buf[i] = r;
        count++;
    }
    return count;
}

size_t micro_vgm_render_interleaved(MicroVGM *player, int16_t *interleaved_buf, size_t num_samples) {
    if (!player || !interleaved_buf) return 0;
    size_t count = 0;
    for (size_t i = 0; i < num_samples; i++) {
        int16_t l, r;
        if (!micro_vgm_render_sample(player, &l, &r)) {
            break;
        }
        interleaved_buf[i * 2]     = l;
        interleaved_buf[i * 2 + 1] = r;
        count++;
    }
    return count;
}

void micro_vgm_get_info(const MicroVGM *player, MicroVGMInfo *info) {
    if (!player || !info) return;
    *info = player->info;
}

static inline uint32_t scale_samples_to_rate(uint32_t total_samples_44k, uint32_t sample_rate) {
    if (sample_rate == 44100U || sample_rate == 0U) return total_samples_44k;
#if MICRO_OPN_HAS_HW_DIV && MICRO_OPN_HAS_HW_MUL
    uint32_t div = total_samples_44k / 44100U;
    uint32_t rem = total_samples_44k % 44100U;
    if (sample_rate % 100U == 0U) {
        return div * sample_rate + (rem * (sample_rate / 100U)) / 441U;
    } else if (sample_rate % 25U == 0U) {
        return div * sample_rate + (rem * (sample_rate / 25U)) / 1764U;
    } else {
        return div * sample_rate + (rem * (sample_rate / 5U)) / 8820U;
    }
#else
    uint32_t ratio_fp = micro_opn_udiv32(sample_rate << 12, 44100U);
    uint32_t a = total_samples_44k;
    uint32_t b = ratio_fp;
    uint32_t res_hi = 0U, res_lo = 0U;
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
    return (res_hi << 20) | (res_lo >> 12);
#endif
}

void micro_vgm_get_playback_status(const MicroVGM *player, MicroVGMPlaybackStatus *status) {
    if (!player || !status) return;
    status->current_sample = player->samples_rendered;
    status->total_samples = scale_samples_to_rate(player->info.total_samples, player->sample_rate);
    status->loop_count = player->loop_count;
    status->stream_pc = player->pc;
    status->is_ended = player->ended;
    status->dac_stream_active = player->streams[0].active;
    status->dac_stream_freq = player->streams[0].freq;
}

MicroOPN2 *micro_vgm_get_opn2(MicroVGM *player) {
    return player ? &player->opn2 : NULL;
}

MicroOPN2 *micro_vgm_get_opn2_ex(MicroVGM *player, uint8_t chip_idx) {
    if (!player) return NULL;
    if (chip_idx == 0) return &player->opn2;
    if (chip_idx == 1) return &player->opn2_2;
    return NULL;
}

MicroSN76489 *micro_vgm_get_sn76489(MicroVGM *player) {
    return player ? &player->sn76489 : NULL;
}

MicroSN76489 *micro_vgm_get_sn76489_ex(MicroVGM *player, uint8_t chip_idx) {
    if (!player) return NULL;
    if (chip_idx == 0) return &player->sn76489;
    if (chip_idx == 1) return &player->sn76489_2;
    return NULL;
}

void micro_vgm_set_event_hook(MicroVGM *player, MicroVGMEventHook hook, void *user_data) {
    if (!player) return;
    player->event_hook = hook;
    player->event_data = user_data;
}

void micro_vgm_set_reg_write_hook(MicroVGM *player, MicroVGMRegWriteHook hook, void *user_data) {
    if (!player) return;
    player->reg_write_hook = hook;
    player->reg_write_data = user_data;
}

void micro_vgm_set_pcm_interpolation(MicroVGM *player, uint8_t enabled) {
    if (!player) return;
    player->pcm_interp_enabled = enabled ? 1 : 0;
    micro_opn2_set_dac_interpolation(&player->opn2, enabled);
    micro_opn2_set_dac_interpolation(&player->opn2_2, enabled);
}

uint8_t micro_vgm_get_pcm_interpolation(const MicroVGM *player) {
    return player ? player->pcm_interp_enabled : 0;
}
