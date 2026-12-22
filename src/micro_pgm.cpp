// 6502-driven Programmable Music (.pgm) player engine implementation.
// MCU-optimized: zero heap allocations during init/playback, zero init PCM decompression,
// zero-copy Flash/ROM reads for PRG, Data, PBC1 PCM bank, DTG1 rules/codebook, and DACM spans.
// SPDX-License-Identifier: MIT

#include "micro_pgm.h"
#include "cpu6502.hpp"
#include <cstring>
#include <new>

namespace {

inline uint16_t read_u16_le(const uint8_t *p) {
    return (uint16_t)p[0] | ((uint16_t)p[1] << 8);
}

inline uint32_t read_u32_le(const uint8_t *p) {
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) |
           ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

inline uint32_t scale_samples_to_rate(uint32_t total_samples_44k, uint32_t sample_rate) {
    if (sample_rate == 44100U || sample_rate == 0U) return total_samples_44k;
    return (uint32_t)(((uint64_t)total_samples_44k * sample_rate) / 44100U);
}

// Optional 8-bit canonical Huffman fast prefix lookup table (768 B/ch in RAM, zero heap).
// Set -DMICRO_PGM_HUFF_FAST_LUT=0 on ultra-tiny RAM targets to save 768 B per DACM channel.
#ifndef MICRO_PGM_HUFF_FAST_LUT
#define MICRO_PGM_HUFF_FAST_LUT 1
#endif

// Fast 32-bit MSB-first streaming bit reader directly over Flash/ROM (zero allocations).
struct BitReader {
    const uint8_t *ptr = nullptr;
    const uint8_t *end = nullptr;
    uint32_t buf = 0;
    uint8_t  cnt = 0;

    inline void init(const uint8_t *p, const uint8_t *e) {
        ptr = p;
        end = e;
        buf = 0;
        cnt = 0;
    }

    inline void refill() {
        while (cnt <= 24U && ptr < end) {
            buf |= ((uint32_t)(*ptr++)) << (24U - cnt);
            cnt += 8U;
        }
    }

    inline uint32_t readBit() {
        if (cnt == 0U) refill();
        if (cnt == 0U) return 0U;
        uint32_t b = buf >> 31;
        buf <<= 1;
        cnt--;
        return b;
    }

    inline uint32_t readBits(uint8_t n) {
        if (n == 0U) return 0U;
        if (cnt < n) refill();
        if (cnt < n) {
            // Near end-of-buffer fallback (safe zero pad)
            uint32_t v = 0U;
            for (uint8_t i = 0; i < n; ++i) v = (v << 1) | readBit();
            return v;
        }
        uint32_t v = buf >> (32U - n);
        buf <<= n;
        cnt -= n;
        return v;
    }

#if MICRO_PGM_HUFF_FAST_LUT
    inline uint8_t peek8() {
        if (cnt < 8U) refill();
        return (uint8_t)(buf >> 24);
    }

    inline void drop(uint8_t n) {
        buf <<= n;
        cnt -= n;
    }
#endif
};

// Streaming varint readers directly over Flash/ROM.
inline uint32_t read_uvar32(const uint8_t *base, uint32_t size, uint32_t &pos) {
    uint32_t v = 0U;
    uint8_t shift = 0U;
    while (pos < size && shift < 32U) {
        uint8_t b = base[pos++];
        v |= (uint32_t)(b & 0x7FU) << shift;
        if (!(b & 0x80U)) break;
        shift += 7U;
    }
    return v;
}

inline int32_t read_svar32(const uint8_t *base, uint32_t size, uint32_t &pos) {
    uint32_t zz = read_uvar32(base, size, pos);
    return (int32_t)((zz >> 1) ^ (uint32_t)(-(int32_t)(zz & 1U)));
}

// Fixed-SRAM paged block cache for PBC1 random-access PCM bank (zero heap!).
struct Pbc1Cache {
    const uint8_t *base = nullptr;      // points to "PBC1" in Flash/ROM
    const uint8_t *offsets_ptr = nullptr;
    const uint8_t *blocks_ptr = nullptr;
    uint32_t blob_size = 0;
    uint32_t raw_size = 0;
    uint32_t num_blocks = 0;
    uint16_t block_size = 1024;
    uint8_t  block_shift = 10;
    uint16_t block_mask = 1023;
    uint8_t  valid = 0;
    uint8_t  raw_fallback = 0;          // 1 if legacy uncompressed PCM bank

    uint32_t slot_blk[MICRO_PGM_PCM_CACHE_SLOTS]{};
    uint32_t slot_age[MICRO_PGM_PCM_CACHE_SLOTS]{};
    uint8_t  slot_used[MICRO_PGM_PCM_CACHE_SLOTS]{};
    uint8_t  slot_data[MICRO_PGM_PCM_CACHE_SLOTS][MICRO_PGM_PCM_BLOCK_MAX]{};
    uint32_t age_ctr = 0;
    // Fast 1-entry MRU hint avoids loop in >99% sequential accesses
    uint32_t last_blk = 0xFFFFFFFFU;
    uint8_t  last_slot = 0;

    void clear() {
        base = nullptr;
        offsets_ptr = nullptr;
        blocks_ptr = nullptr;
        blob_size = 0;
        raw_size = 0;
        num_blocks = 0;
        block_size = 1024;
        block_shift = 10;
        block_mask = 1023;
        valid = 0;
        raw_fallback = 0;
        age_ctr = 0;
        last_blk = 0xFFFFFFFFU;
        last_slot = 0;
        std::memset(slot_used, 0, sizeof(slot_used));
        std::memset(slot_age, 0, sizeof(slot_age));
    }

    bool init(const uint8_t *src, uint32_t len) {
        clear();
        if (!src || len == 0U) return true;
        base = src;
        blob_size = len;
        if (len >= 16U && std::memcmp(src, "PBC1", 4) == 0) {
            uint16_t bsz = read_u16_le(src + 4);
            if (bsz == 0U || bsz > MICRO_PGM_PCM_BLOCK_MAX || (bsz & (bsz - 1U)) != 0U) {
                return false;
            }
            raw_size = read_u32_le(src + 8);
            num_blocks = read_u32_le(src + 12);
            if ((uint64_t)16U + (uint64_t)num_blocks * 4ULL > len) return false;
            block_size = bsz;
            block_mask = (uint16_t)(bsz - 1U);
            uint8_t sh = 0;
            while ((1U << sh) < bsz) sh++;
            block_shift = sh;
            offsets_ptr = src + 16U;
            blocks_ptr = offsets_ptr + num_blocks * 4U;
            valid = 1U;
            raw_fallback = 0U;
            return true;
        }
        // Raw uncompressed PCM fallback
        raw_size = len;
        valid = 1U;
        raw_fallback = 1U;
        return true;
    }

    void decodeBlock(uint32_t bi, uint8_t *dst) const {
        uint32_t rel_off = read_u32_le(offsets_ptr + bi * 4U);
        const uint8_t *bptr = blocks_ptr + rel_off;
        const uint8_t *bend = base + blob_size;
        uint32_t rem = raw_size - (bi << block_shift);
        uint32_t blen = (rem < block_size) ? rem : block_size;
        if (bptr >= bend) {
            std::memset(dst, 0x80, blen);
            return;
        }
        uint8_t hdr = *bptr++;
        if (hdr == 0xFEU) {
            uint8_t fill = (bptr < bend) ? *bptr : 0x80U;
            std::memset(dst, fill, blen);
        } else if (hdr == 0xFFU) {
            uint32_t avail = (uint32_t)(bend - bptr);
            uint32_t cp = (avail < blen) ? avail : blen;
            if (cp > 0U) std::memcpy(dst, bptr, cp);
            if (cp < blen) std::memset(dst + cp, 0x80, blen - cp);
        } else {
            const bool is_delta = (hdr < 0x80U);
            const uint8_t k = (uint8_t)(hdr & 7U);
            BitReader br;
            br.init(bptr, bend);
            uint8_t acc = 0U;
            for (uint32_t i = 0; i < blen; ++i) {
                uint32_t q = 0U;
                while (br.readBit() == 0U && q < 512U) q++;
                uint32_t r = (k > 0U) ? br.readBits(k) : 0U;
                uint32_t zz = (q << k) | r;
                int32_t sv = (int32_t)((zz >> 1) ^ (uint32_t)(-(int32_t)(zz & 1U)));
                if (is_delta) {
                    acc = (uint8_t)(acc + (uint8_t)sv);
                    dst[i] = acc;
                } else {
                    dst[i] = (uint8_t)((uint8_t)sv + 128U);
                }
            }
        }
    }

    inline uint8_t readByte(uint32_t offset) {
        if (!valid || offset >= raw_size) return 0x80U;
        if (raw_fallback) return base[offset];

        uint32_t bi = offset >> block_shift;
        uint32_t in_blk = offset & block_mask;

        // Ultra-fast MRU hit (no loop!)
        if (bi == last_blk) {
            return slot_data[last_slot][in_blk];
        }

        // Check remaining cache slots
        uint8_t lru_slot = 0;
        uint32_t oldest = 0xFFFFFFFFU;
        for (uint8_t s = 0; s < MICRO_PGM_PCM_CACHE_SLOTS; ++s) {
            if (slot_used[s] && slot_blk[s] == bi) {
                slot_age[s] = ++age_ctr;
                last_blk = bi;
                last_slot = s;
                return slot_data[s][in_blk];
            }
            if (!slot_used[s]) {
                lru_slot = s;
                oldest = 0U;
                break;
            }
            if (slot_age[s] < oldest) {
                oldest = slot_age[s];
                lru_slot = s;
            }
        }

        decodeBlock(bi, slot_data[lru_slot]);
        slot_used[lru_slot] = 1U;
        slot_blk[lru_slot] = bi;
        slot_age[lru_slot] = ++age_ctr;
        last_blk = bi;
        last_slot = lru_slot;
        return slot_data[lru_slot][in_blk];
    }
};

// Zero-copy DACM channel state (reads spans, DTG1 rules/codebook, and long_dts directly from Flash/ROM).
struct DacmChannel {
    uint8_t  loaded = 0;
    uint8_t  active = 0;
    uint8_t  in_loop = 0;
    uint8_t  chip_id = 0;

    // Header metadata
    uint32_t num_spans = 0;
    uint32_t loop_span = 0xFFFFFFFFU;
    uint32_t first_dt = 0;
    uint32_t loop_first_dt = 0;
    uint32_t bridge_dt = 0;

    // Zero-copy Flash pointers (0 B copied to RAM!)
    const uint8_t *spans_ptr = nullptr;
    uint32_t       spans_sz = 0;
    const uint8_t *long_dts_ptr = nullptr;
    uint32_t       long_dts_cnt = 0;
    const uint8_t *dtg_ptr = nullptr;
    uint32_t       dtg_sz = 0;
    const uint8_t *dt_rules_ptr = nullptr;
    uint16_t       dt_rules_cnt = 0;
    const uint8_t *huff_tbl_ptr = nullptr;
    uint16_t       huff_syms_cnt = 0;
    uint32_t       intro_dt_off = 0;
    uint32_t       loop_dt_off = 0;

    // Compact canonical Huffman lookup metadata (~140 B SRAM + optional 768 B fast LUT)
    uint8_t  huff_max_len = 0;
    uint16_t huff_count[17]{};
    uint32_t huff_first_code[17]{};
    uint32_t huff_first_sym[17]{};
#if MICRO_PGM_HUFF_FAST_LUT
    uint16_t huff_lut_sym[256]{};
    uint8_t  huff_lut_len[256]{};
#endif

    // Runtime streaming cursors
    uint32_t span_idx = 0;
    uint32_t span_pos = 0;      // byte offset inside spans_ptr
    int32_t  prev_end = 0;      // delta-off accumulator
    uint32_t cur_pcm_off = 0;
    uint32_t cur_span_len = 0;
    uint32_t byte_in_span = 0;
    uint32_t loop_span_pos = 0; // cached Flash offset of loop_span entry
    int32_t  loop_prev_end = 0; // cached prev_end right before loop_span
    uint32_t long_dt_idx = 0;
    uint32_t loop_long_dt_idx = 0;
    uint32_t wait_44k = 0;
    uint32_t bytes_emitted = 0;
    uint32_t total_bytes = 0;
    BitReader br;
    uint16_t stack[36]{};
    uint8_t  sp = 0;

    void clear() {
        *this = DacmChannel{};
    }

    void fetchNextSpan() {
        if (span_idx >= num_spans) {
            cur_span_len = 0U;
            return;
        }
        int32_t delta = read_svar32(spans_ptr, spans_sz, span_pos);
        uint32_t len = read_uvar32(spans_ptr, spans_sz, span_pos);
        int32_t off = prev_end + delta;
        cur_pcm_off = (uint32_t)off;
        cur_span_len = len;
        byte_in_span = 0U;
        prev_end = off + (int32_t)len;
    }

    bool initFromFlash(const uint8_t *base, uint32_t avail, uint32_t &consumed) {
        clear();
        if (avail < 48U) return false;
        chip_id        = base[0] ? 1U : 0U;
        num_spans      = read_u32_le(base + 4);
        loop_span      = read_u32_le(base + 8);
        first_dt       = read_u32_le(base + 12);
        loop_first_dt  = read_u32_le(base + 16);
        bridge_dt      = read_u32_le(base + 20);
        intro_dt_off   = read_u32_le(base + 24);
        loop_dt_off    = read_u32_le(base + 28);
        spans_sz       = read_u32_le(base + 32);
        dtg_sz         = read_u32_le(base + 36);
        long_dts_cnt   = read_u32_le(base + 40);

        uint32_t hdr_and_longs = 48U + long_dts_cnt * 4U;
        if ((uint64_t)hdr_and_longs + spans_sz + dtg_sz > avail) return false;

        long_dts_ptr = base + 48U;
        spans_ptr    = base + hdr_and_longs;
        dtg_ptr      = spans_ptr + spans_sz;
        consumed     = hdr_and_longs + spans_sz + dtg_sz;

        // Parse DTG1 header zero-copy (rules & Huffman table stay in Flash!)
        if (dtg_sz < 10U || std::memcmp(dtg_ptr, "DTG1", 4) != 0) return false;
        dt_rules_cnt  = read_u16_le(dtg_ptr + 4);
        huff_syms_cnt = read_u16_le(dtg_ptr + 6);
        uint8_t ml    = dtg_ptr[8];
        if (huff_syms_cnt == 0U || ml == 0U || ml > 16U) return false;
        uint32_t tbl_off = 10U + (uint32_t)dt_rules_cnt * 4U;
        if (tbl_off + (uint32_t)huff_syms_cnt * 3U > dtg_sz) return false;

        dt_rules_ptr = dtg_ptr + 10U;
        huff_tbl_ptr = dtg_ptr + tbl_off;

        for (uint16_t i = 0; i < huff_syms_cnt; ++i) {
            uint8_t blen = huff_tbl_ptr[(uint32_t)i * 3U + 2U];
            if (blen >= 1U && blen <= 16U) {
                huff_count[blen]++;
                if (blen > huff_max_len) huff_max_len = blen;
            }
        }
        uint32_t code = 0U, spos = 0U;
        for (uint8_t len = 1U; len <= huff_max_len; ++len) {
            code <<= 1;
            huff_first_code[len] = code;
            huff_first_sym[len] = spos;
            code += huff_count[len];
            spos += huff_count[len];
        }

#if MICRO_PGM_HUFF_FAST_LUT
        std::memset(huff_lut_len, 0, sizeof(huff_lut_len));
        uint32_t tbl_idx = 0U;
        for (uint8_t len = 1U; len <= huff_max_len && len <= 8U; ++len) {
            uint32_t c0 = huff_first_code[len];
            uint32_t fill_shift = 8U - len;
            uint32_t fill_cnt = 1U << fill_shift;
            for (uint16_t j = 0; j < huff_count[len]; ++j) {
                uint16_t sym = read_u16_le(huff_tbl_ptr + (tbl_idx + j) * 3U);
                uint32_t pfx = (c0 + j) << fill_shift;
                for (uint32_t k = 0; k < fill_cnt; ++k) {
                    huff_lut_sym[pfx + k] = sym;
                    huff_lut_len[pfx + k] = len;
                }
            }
            tbl_idx += huff_count[len];
        }
#endif

        // Single zero-RAM pass over Flash varints to cache total_bytes & loop_span cursor
        uint32_t pos = 0U;
        int32_t pe = 0;
        total_bytes = 0U;
        loop_span_pos = 0U;
        loop_prev_end = 0;
        for (uint32_t i = 0; i < num_spans; ++i) {
            if (i == loop_span) {
                loop_span_pos = pos;
                loop_prev_end = pe;
            }
            int32_t delta = read_svar32(spans_ptr, spans_sz, pos);
            uint32_t len  = read_uvar32(spans_ptr, spans_sz, pos);
            pe = pe + delta + (int32_t)len;
            total_bytes += len;
        }
        loaded = 1U;
        resetToStart();
        return true;
    }

    void resetToStart() {
        if (!loaded || num_spans == 0U) { active = 0U; return; }
        span_idx = 0U;
        span_pos = 0U;
        prev_end = 0;
        bytes_emitted = 0U;
        long_dt_idx = 0U;
        loop_long_dt_idx = 0U;
        wait_44k = first_dt;
        br.init(dtg_ptr + intro_dt_off, dtg_ptr + dtg_sz);
        sp = 0U;
        in_loop = (loop_span == 0U) ? 1U : 0U;
        fetchNextSpan();
        active = 1U;
    }

    void resetToLoop() {
        if (!loaded || loop_span >= num_spans) return;
        span_idx = loop_span;
        span_pos = loop_span_pos;
        prev_end = loop_prev_end;
        long_dt_idx = loop_long_dt_idx;
        wait_44k = loop_first_dt;
        br.init(dtg_ptr + loop_dt_off, dtg_ptr + dtg_sz);
        sp = 0U;
        in_loop = 1U;
        fetchNextSpan();
        active = 1U;
    }

    inline uint32_t decodeDt() {
        uint16_t sym = 0U;
        if (sp > 0U) {
            sym = stack[--sp];
        } else {
#if MICRO_PGM_HUFF_FAST_LUT
            uint8_t pfx = br.peek8();
            uint8_t llen = huff_lut_len[pfx];
            if (llen > 0U && br.cnt >= llen) {
                sym = huff_lut_sym[pfx];
                br.drop(llen);
            } else
#endif
            {
                uint32_t code = 0U;
                bool found = false;
                for (uint8_t len = 1U; len <= huff_max_len; ++len) {
                    code = (code << 1) | br.readBit();
                    uint32_t diff = code - huff_first_code[len];
                    if (diff < huff_count[len]) {
                        uint32_t idx = huff_first_sym[len] + diff;
                        sym = read_u16_le(huff_tbl_ptr + idx * 3U);
                        found = true;
                        break;
                    }
                }
                if (!found) return 1U;
            }
        }
        while (sym >= 256U) {
            uint32_t ri = (uint32_t)(sym - 256U);
            if (ri >= dt_rules_cnt) return 1U;
            const uint8_t *rp = dt_rules_ptr + ri * 4U;
            if (sp < 36U) stack[sp++] = read_u16_le(rp + 2);
            sym = read_u16_le(rp);
        }
        uint32_t val = sym;
        if (sym == 255U) {
            val = br.readBits(16);
        }
        if (val == 65535U && long_dt_idx < long_dts_cnt) {
            val = read_u32_le(long_dts_ptr + long_dt_idx * 4U);
            long_dt_idx++;
        }
        return val;
    }
};

} // namespace

struct MicroPGM {
    MicroOPN2    opn2;
    MicroOPN2    opn2_2;
    MicroSN76489 sn76489;
    MicroSN76489 sn76489_2;

    const uint8_t *pgm_data = nullptr;
    uint32_t       pgm_size = 0;
    MicroPGMInfo   info{};

    // 6502 core and 4 KB Work RAM (ZP $0000-$00FF, Stack $0100-$01FF, RAM $0200-$0FFF)
    sid6581::Cpu6502 cpu;
    uint8_t ram[MICRO_PGM_RAM_SIZE]{};

    // Cached Flash/ROM section base pointers (zero-copy fast path)
    const uint8_t *prg_ptr = nullptr;
    const uint8_t *data_ptr = nullptr;

    // MMIO latches
    uint8_t  ym_addr[2][2]{};
    uint8_t  wait_lo = 0;
    uint8_t  wait_triggered = 0;
    uint16_t wait_override = 0;
    uint16_t frame_samples = 735;
    uint32_t data_bank = 0;

    // Stream controller latches (used for STR_CMD=0x04 load & 0x10 single write)
    uint8_t  str_sel = 0;
    uint8_t  str_chip = 0x02;
    uint8_t  str_port = 0;
    uint8_t  str_reg = 0x2A;
    uint32_t str_off = 0;
    uint32_t str_len = 0;
    uint32_t str_freq = 0;
    uint8_t  str_mode = 0;

    // Fixed-SRAM PBC1 PCM block cache (zero init decompression, zero heap!)
    Pbc1Cache pcm_cache;

    // Zero-copy asynchronous DACM channels (supports 1 or 2 OPN2 chips!)
    DacmChannel dacm[MICRO_PGM_MAX_DACM_CH]{};
    uint8_t     dacm_count = 0;

    // Playback timing state
    uint32_t sample_rate = 44100;
    uint32_t samples_rendered = 0;
    uint32_t samples_to_wait = 0;
    uint32_t tick_acc = 0;
    uint32_t loop_count = 0;
    uint32_t tick_count = 0;
    uint32_t last_play_cycles = 0;
    uint64_t total_cpu_cycles = 0;
    uint8_t  ended = 0;
    uint8_t  restart_pending = 0;
    uint8_t  cpu_fault = 0;
    uint16_t fault_pc = 0;
    uint8_t  loop_enabled = 1;
    uint8_t  pcm_interp_enabled = 0;

    MicroPGMEventHook    event_hook = nullptr;
    void                *event_data = nullptr;
    MicroPGMRegWriteHook reg_write_hook = nullptr;
    void                *reg_write_data = nullptr;

    MicroPGM() : cpu(this, &MicroPGM::busRead, &MicroPGM::busWrite) {}

    inline uint8_t readPcmByte(uint32_t offset) {
        return pcm_cache.readByte(offset);
    }

    inline void writeYm(uint8_t chip, uint8_t port, uint8_t reg, uint8_t val) {
        MicroOPN2 *target = chip ? &opn2_2 : &opn2;
        if (chip) {
            if (info.opn2_count < 2) info.opn2_count = 2;
        } else {
            if (info.opn2_count < 1) info.opn2_count = 1;
        }
        if (port == 0) {
            micro_opn2_write_p0(target, reg, val);
        } else {
            micro_opn2_write_p1(target, reg, val);
        }
        if (reg_write_hook) {
            reg_write_hook(reg_write_data,
                           chip ? MICRO_PGM_CHIP_YM2612_2 : MICRO_PGM_CHIP_YM2612,
                           port, reg, val);
        }
    }

    inline void writeSn(uint8_t chip, uint8_t val) {
        MicroSN76489 *target = chip ? &sn76489_2 : &sn76489;
        if (chip) {
            if (info.sn76489_count < 2) info.sn76489_count = 2;
        } else {
            if (info.sn76489_count < 1) info.sn76489_count = 1;
        }
        micro_sn76489_write(target, val);
        if (reg_write_hook) {
            reg_write_hook(reg_write_data,
                           chip ? MICRO_PGM_CHIP_SN76489_2 : MICRO_PGM_CHIP_SN76489,
                           0, 0, val);
        }
    }

    void loadDacm(uint32_t data_off) {
        dacm_count = 0U;
        for (uint8_t i = 0; i < MICRO_PGM_MAX_DACM_CH; ++i) dacm[i].clear();
        if (!data_ptr || data_off + 8U > info.data_size) return;
        const uint8_t *base = data_ptr + data_off;
        if (std::memcmp(base, "DACM", 4) != 0) return;
        uint8_t nch = base[4];
        if (nch == 0U || nch > MICRO_PGM_MAX_DACM_CH) return;

        uint32_t pos = 8U;
        uint32_t avail = info.data_size - data_off;
        for (uint8_t i = 0; i < nch; ++i) {
            uint32_t consumed = 0U;
            if (!dacm[i].initFromFlash(base + pos, avail - pos, consumed)) {
                dacm_count = 0U;
                return;
            }
            pos += consumed;
        }
        dacm_count = nch;
    }

    inline void dacmResetToLoop() {
        for (uint8_t i = 0; i < dacm_count; ++i) {
            dacm[i].resetToLoop();
        }
    }

    inline void updateDacmAt44k() {
        for (uint8_t i = 0; i < dacm_count; ++i) {
            DacmChannel &c = dacm[i];
            while (c.active && c.wait_44k == 0U) {
                if (c.span_idx >= c.num_spans) {
                    c.active = 0U;
                    break;
                }
                if (c.byte_in_span < c.cur_span_len) {
                    writeYm(c.chip_id, 0, 0x2AU, readPcmByte(c.cur_pcm_off + c.byte_in_span));
                    c.bytes_emitted++;
                    c.byte_in_span++;
                }
                if (c.byte_in_span >= c.cur_span_len) {
                    c.span_idx++;
                    if (c.span_idx >= c.num_spans) {
                        c.active = 0U;
                        break;
                    }
                    c.fetchNextSpan();
                }
                if (!c.in_loop && c.loop_span != 0xFFFFFFFFU &&
                    c.span_idx == c.loop_span && c.byte_in_span == 0U) {
                    c.in_loop = 1U;
                    c.loop_long_dt_idx = c.long_dt_idx;
                    c.br.init(c.dtg_ptr + c.loop_dt_off, c.dtg_ptr + c.dtg_sz);
                    c.sp = 0U;
                    c.wait_44k = c.bridge_dt;
                } else {
                    c.wait_44k = c.decodeDt();
                }
            }
            if (c.active && c.wait_44k > 0U) {
                c.wait_44k--;
            }
        }
    }

    void handleStreamCmd(uint8_t cmd) {
        switch (cmd) {
            case 0x00U: // Stop all DACM streams
                for (uint8_t i = 0; i < dacm_count; ++i) dacm[i].active = 0U;
                break;
            case 0x04U: // Load zero-copy DACM timeline from Data section[str_off]
                loadDacm(str_off);
                break;
            case 0x10U: // Direct single PCM byte write
                if (pcm_cache.valid) {
                    uint8_t val = readPcmByte(str_off++);
                    uint8_t chip = (str_chip & 0x80U) ? 1U : 0U;
                    writeYm(chip, str_port ? 1U : 0U, str_reg ? str_reg : 0x2AU, val);
                }
                break;
            default:
                break;
        }
    }

    static uint8_t busRead(void *ctx, uint16_t addr) {
        MicroPGM *self = static_cast<MicroPGM *>(ctx);
        if (addr < MICRO_PGM_RAM_SIZE) {
            return self->ram[addr];
        }
        if (addr >= self->info.load_addr && addr < 0xD000U) {
            uint32_t rel = (uint32_t)(addr - self->info.load_addr);
            if (rel < self->info.prg_size) {
                return self->prg_ptr[rel];
            }
        }
        if (addr >= 0xE000U) {
            uint32_t off = (self->data_bank << 13) + (uint32_t)(addr - 0xE000U);
            if (off < self->info.data_size) {
                return self->data_ptr[off];
            }
            return 0x00U;
        }
        if (addr >= 0xD000U && addr <= 0xD0FFU) {
            switch (addr) {
                case MICRO_PGM_MMIO_WAIT_LO:  return self->wait_lo;
                case MICRO_PGM_MMIO_STATUS: {
                    uint8_t st = 0;
                    if (self->loop_enabled) st |= 0x01U;
                    if (self->dacm_count > 0U && self->dacm[0].active) st |= 0x02U;
                    return st;
                }
                case MICRO_PGM_MMIO_FRAME_LO: return (uint8_t)(self->frame_samples & 0xFFU);
                case MICRO_PGM_MMIO_FRAME_HI: return (uint8_t)(self->frame_samples >> 8);
                case MICRO_PGM_MMIO_BANK_LO:  return (uint8_t)(self->data_bank & 0xFFU);
                case MICRO_PGM_MMIO_BANK_MID: return (uint8_t)((self->data_bank >> 8) & 0xFFU);
                case MICRO_PGM_MMIO_BANK_HI:  return (uint8_t)((self->data_bank >> 16) & 0xFFU);
                case MICRO_PGM_MMIO_STR_ID:   return self->str_sel;
                case MICRO_PGM_MMIO_STR_OFF_0:return (uint8_t)(self->str_off & 0xFFU);
                case MICRO_PGM_MMIO_STR_OFF_1:return (uint8_t)((self->str_off >> 8) & 0xFFU);
                case MICRO_PGM_MMIO_STR_OFF_2:return (uint8_t)((self->str_off >> 16) & 0xFFU);
                case MICRO_PGM_MMIO_STR_OFF_3:return (uint8_t)((self->str_off >> 24) & 0xFFU);
                default: return 0x00U;
            }
        }
        return 0x00U;
    }

    static void busWrite(void *ctx, uint16_t addr, uint8_t val) {
        MicroPGM *self = static_cast<MicroPGM *>(ctx);
        if (addr < MICRO_PGM_RAM_SIZE) {
            self->ram[addr] = val;
            return;
        }
        // Direct YM2612 register mirrors ($D400-$D7FF)
        if (addr >= 0xD400U && addr <= 0xD7FFU) {
            uint8_t chip = (uint8_t)((addr >> 9) & 1U);
            uint8_t port = (uint8_t)((addr >> 8) & 1U);
            uint8_t reg  = (uint8_t)(addr & 0xFFU);
            self->writeYm(chip, port, reg, val);
            return;
        }
        if (addr >= 0xD000U && addr <= 0xD0FFU) {
            switch (addr) {
                case MICRO_PGM_MMIO_YM1_P0_ADDR: self->ym_addr[0][0] = val; break;
                case MICRO_PGM_MMIO_YM1_P0_DATA: self->writeYm(0, 0, self->ym_addr[0][0], val); break;
                case MICRO_PGM_MMIO_YM1_P1_ADDR: self->ym_addr[0][1] = val; break;
                case MICRO_PGM_MMIO_YM1_P1_DATA: self->writeYm(0, 1, self->ym_addr[0][1], val); break;
                case MICRO_PGM_MMIO_YM2_P0_ADDR: self->ym_addr[1][0] = val; break;
                case MICRO_PGM_MMIO_YM2_P0_DATA: self->writeYm(1, 0, self->ym_addr[1][0], val); break;
                case MICRO_PGM_MMIO_YM2_P1_ADDR: self->ym_addr[1][1] = val; break;
                case MICRO_PGM_MMIO_YM2_P1_DATA: self->writeYm(1, 1, self->ym_addr[1][1], val); break;
                case MICRO_PGM_MMIO_SN1_DATA:    self->writeSn(0, val); break;
                case MICRO_PGM_MMIO_SN2_DATA:    self->writeSn(1, val); break;

                case MICRO_PGM_MMIO_WAIT_LO:
                    self->wait_lo = val;
                    break;
                case MICRO_PGM_MMIO_WAIT_HI:
                    self->wait_override = (uint16_t)(((uint16_t)val << 8) | self->wait_lo);
                    self->wait_triggered = 1U;
                    break;
                case MICRO_PGM_MMIO_WAIT_FRAMES: {
                    uint32_t w = (uint32_t)(val ? val : 1U) * (uint32_t)self->frame_samples;
                    self->wait_override = (w > 65535U) ? 65535U : (uint16_t)w;
                    self->wait_triggered = 1U;
                    break;
                }
                case MICRO_PGM_MMIO_CTRL:
                    if (val == 0x01U) {
                        if (self->loop_enabled && (self->info.flags & MICRO_PGM_FLAG_AUTO_RESTART)) {
                            self->restart_pending = 1U;
                            self->loop_count++;
                            if (self->event_hook) self->event_hook(self->event_data, MICRO_PGM_EVENT_LOOP);
                        } else {
                            self->ended = 1U;
                            if (self->event_hook) self->event_hook(self->event_data, MICRO_PGM_EVENT_END);
                        }
                    } else if (val == 0x02U) {
                        self->loop_count++;
                        self->dacmResetToLoop();
                        if (self->event_hook) self->event_hook(self->event_data, MICRO_PGM_EVENT_LOOP);
                    } else if (val == 0x03U) {
                        micro_opn2_reset(&self->opn2);
                        micro_opn2_reset(&self->opn2_2);
                        micro_sn76489_reset(&self->sn76489);
                        micro_sn76489_reset(&self->sn76489_2);
                    }
                    break;
                case MICRO_PGM_MMIO_FRAME_LO:
                    self->frame_samples = (uint16_t)((self->frame_samples & 0xFF00U) | val);
                    break;
                case MICRO_PGM_MMIO_FRAME_HI:
                    self->frame_samples = (uint16_t)((self->frame_samples & 0x00FFU) | ((uint16_t)val << 8));
                    break;
                case MICRO_PGM_MMIO_BANK_LO:
                    self->data_bank = (self->data_bank & 0xFFFF00U) | val;
                    break;
                case MICRO_PGM_MMIO_BANK_MID:
                    self->data_bank = (self->data_bank & 0xFF00FFU) | ((uint32_t)val << 8);
                    break;
                case MICRO_PGM_MMIO_BANK_HI:
                    self->data_bank = (self->data_bank & 0x00FFFFU) | ((uint32_t)val << 16);
                    break;
                case MICRO_PGM_MMIO_STR_ID:
                    self->str_sel = val;
                    break;
                case MICRO_PGM_MMIO_STR_CHIP:
                    self->str_chip = val;
                    break;
                case MICRO_PGM_MMIO_STR_PORT:
                    self->str_port = val;
                    break;
                case MICRO_PGM_MMIO_STR_REG:
                    self->str_reg = val;
                    break;
                case MICRO_PGM_MMIO_STR_OFF_0:
                    self->str_off = (self->str_off & 0xFFFFFF00U) | val;
                    break;
                case MICRO_PGM_MMIO_STR_OFF_1:
                    self->str_off = (self->str_off & 0xFFFF00FFU) | ((uint32_t)val << 8);
                    break;
                case MICRO_PGM_MMIO_STR_OFF_2:
                    self->str_off = (self->str_off & 0xFF00FFFFU) | ((uint32_t)val << 16);
                    break;
                case MICRO_PGM_MMIO_STR_OFF_3:
                    self->str_off = (self->str_off & 0x00FFFFFFU) | ((uint32_t)val << 24);
                    break;
                case MICRO_PGM_MMIO_STR_LEN_0:
                    self->str_len = (self->str_len & 0xFFFF00U) | val;
                    break;
                case MICRO_PGM_MMIO_STR_LEN_1:
                    self->str_len = (self->str_len & 0xFF00FFU) | ((uint32_t)val << 8);
                    break;
                case MICRO_PGM_MMIO_STR_LEN_2:
                    self->str_len = (self->str_len & 0x00FFFFU) | ((uint32_t)val << 16);
                    break;
                case MICRO_PGM_MMIO_STR_FREQ_0:
                    self->str_freq = (self->str_freq & 0xFFFF00U) | val;
                    break;
                case MICRO_PGM_MMIO_STR_FREQ_1:
                    self->str_freq = (self->str_freq & 0xFF00FFU) | ((uint32_t)val << 8);
                    break;
                case MICRO_PGM_MMIO_STR_FREQ_2:
                    self->str_freq = (self->str_freq & 0x00FFFFU) | ((uint32_t)val << 16);
                    break;
                case MICRO_PGM_MMIO_STR_MODE:
                    self->str_mode = val;
                    break;
                case MICRO_PGM_MMIO_STR_CMD:
                    self->handleStreamCmd(val);
                    break;
                default:
                    break;
            }
        }
    }

    uint32_t runSubroutine(uint16_t entry, uint32_t max_cycles) {
        if (cpu_fault || entry == 0U) return 0U;
        cpu.stopped = false;
        cpu.sp = 0xFFU;
        // Synthetic RTS trampoline at $FFFE -> returns to $FFFF
        cpu.push(0xFFU);
        cpu.push(0xFEU);
        cpu.pc = entry;

        uint32_t cyc = 0U;
        while (cyc < max_cycles) {
            if (cpu.pc == 0xFFFFU || cpu.stopped || ended || restart_pending) break;
            uint32_t step_c = cpu.step();
            cyc += step_c;
            total_cpu_cycles += step_c;
        }
        if (cyc >= max_cycles && cpu.pc != 0xFFFFU && !cpu.stopped) {
            cpu_fault = 1U;
            fault_pc = cpu.pc;
            ended = 1U;
        }
        return cyc;
    }

    void resetPlayback() {
        micro_opn2_reset(&opn2);
        micro_opn2_reset(&opn2_2);
        micro_sn76489_reset(&sn76489);
        micro_sn76489_reset(&sn76489_2);

        std::memset(ram, 0, sizeof(ram));
        std::memset(ym_addr, 0, sizeof(ym_addr));
        dacm_count = 0U;
        for (uint8_t i = 0; i < MICRO_PGM_MAX_DACM_CH; ++i) dacm[i].clear();

        wait_lo = 0;
        wait_triggered = 0;
        wait_override = 0;
        frame_samples = info.frame_samples ? info.frame_samples : 735U;
        data_bank = 0;
        str_sel = 0;
        str_chip = 0x02;
        str_port = 0;
        str_reg = 0x2A;
        str_off = 0;
        str_len = 0;
        str_freq = 0;
        str_mode = 0;

        samples_rendered = 0;
        samples_to_wait = 0;
        tick_acc = 0;
        tick_count = 0;
        last_play_cycles = 0;
        ended = 0;
        restart_pending = 0;
        cpu_fault = 0;
        fault_pc = 0;

        cpu.reset();
        uint32_t max_cyc = info.max_cycles ? info.max_cycles : MICRO_PGM_DEFAULT_MAX_CYC;
        runSubroutine(info.init_addr, max_cyc);
        if (restart_pending) restart_pending = 0;
    }
};

extern "C" {

int micro_pgm_is_pgm(const uint8_t *data, uint32_t size) {
    if (!data || size < MICRO_PGM_HEADER_SIZE) return 0;
    return (data[0] == MICRO_PGM_MAGIC_0 &&
            data[1] == MICRO_PGM_MAGIC_1 &&
            data[2] == MICRO_PGM_MAGIC_2 &&
            data[3] == MICRO_PGM_MAGIC_3) ? 1 : 0;
}

size_t micro_pgm_sizeof(void) {
    return sizeof(MicroPGM);
}

MicroPGM *micro_pgm_construct(void *storage, size_t storage_size) {
    if (!storage || storage_size < sizeof(MicroPGM)) return nullptr;
    return new (storage) MicroPGM();
}

MicroPGM *micro_pgm_create(void) {
    return new (std::nothrow) MicroPGM();
}

void micro_pgm_destroy(MicroPGM *player) {
    delete player;
}

int micro_pgm_init(MicroPGM *player, const uint8_t *pgm_data, uint32_t pgm_size, uint32_t output_sample_rate) {
    if (!player || !pgm_data || pgm_size < MICRO_PGM_HEADER_SIZE) return -1;
    if (!micro_pgm_is_pgm(pgm_data, pgm_size)) return -2;

    player->pgm_data = pgm_data;
    player->pgm_size = pgm_size;
    player->sample_rate = output_sample_rate ? output_sample_rate : 44100U;
    player->loop_enabled = 1U;
    player->loop_count = 0U;
    player->total_cpu_cycles = 0U;
    player->pcm_interp_enabled = 0U;

    MicroPGMInfo &in = player->info;
    std::memset(&in, 0, sizeof(in));
    in.version       = read_u16_le(pgm_data + 0x04);
    in.flags         = read_u16_le(pgm_data + 0x06);
    in.ym2612_clock  = read_u32_le(pgm_data + 0x08);
    in.sn76489_clock = read_u32_le(pgm_data + 0x0C);
    in.total_samples = read_u32_le(pgm_data + 0x10);
    in.loop_samples  = read_u32_le(pgm_data + 0x14);
    in.frame_samples = read_u16_le(pgm_data + 0x18);
    in.load_addr     = read_u16_le(pgm_data + 0x1A);
    in.init_addr     = read_u16_le(pgm_data + 0x1C);
    in.play_addr     = read_u16_le(pgm_data + 0x1E);
    in.prg_offset    = read_u32_le(pgm_data + 0x20);
    in.prg_size      = read_u32_le(pgm_data + 0x24);
    in.data_offset   = read_u32_le(pgm_data + 0x28);
    in.data_size     = read_u32_le(pgm_data + 0x2C);
    in.pcm_offset    = read_u32_le(pgm_data + 0x30);
    in.pcm_size      = read_u32_le(pgm_data + 0x34);
    in.max_cycles    = read_u32_le(pgm_data + 0x38);
    in.file_size     = pgm_size;

    if ((uint64_t)in.prg_offset + in.prg_size > pgm_size) return -3;
    if ((uint64_t)in.data_offset + in.data_size > pgm_size) return -4;
    if ((uint64_t)in.pcm_offset + in.pcm_size > pgm_size) return -5;

    player->prg_ptr  = pgm_data + in.prg_offset;
    player->data_ptr = pgm_data + in.data_offset;

    in.opn2_count = (in.ym2612_clock == 0U) ? 0U : ((in.flags & MICRO_PGM_FLAG_DUAL_OPN2) ? 2U : 1U);
    in.sn76489_count = (in.sn76489_clock == 0U) ? 0U : ((in.flags & MICRO_PGM_FLAG_DUAL_SN) ? 2U : 1U);

    uint32_t sn_clock = in.sn76489_clock ? in.sn76489_clock : MICRO_SN76489_CLOCK_NTSC;
    uint32_t ym_clock = in.ym2612_clock ? in.ym2612_clock : MICRO_OPN2_CLOCK_NTSC;

    micro_opn2_init(&player->opn2, ym_clock, player->sample_rate);
    micro_opn2_init(&player->opn2_2, ym_clock, player->sample_rate);
    micro_sn76489_init(&player->sn76489, sn_clock, player->sample_rate);
    micro_sn76489_init(&player->sn76489_2, sn_clock, player->sample_rate);

    if (!player->pcm_cache.init(in.pcm_size ? (pgm_data + in.pcm_offset) : nullptr, in.pcm_size)) {
        return -6;
    }

    player->resetPlayback();
    return 0;
}

void micro_pgm_restart(MicroPGM *player) {
    if (!player) return;
    player->loop_count = 0U;
    player->total_cpu_cycles = 0U;
    player->resetPlayback();
}

void micro_pgm_set_loop(MicroPGM *player, uint8_t loop_enabled) {
    if (!player) return;
    player->loop_enabled = loop_enabled ? 1U : 0U;
}

void micro_pgm_set_pcm_interpolation(MicroPGM *player, uint8_t enabled) {
    if (!player) return;
    player->pcm_interp_enabled = enabled ? 1U : 0U;
    micro_opn2_set_dac_interpolation(&player->opn2, enabled);
    micro_opn2_set_dac_interpolation(&player->opn2_2, enabled);
}

uint8_t micro_pgm_get_pcm_interpolation(const MicroPGM *player) {
    return player ? player->pcm_interp_enabled : 0U;
}

int micro_pgm_render_sample(MicroPGM *player, int16_t *out_left, int16_t *out_right) {
    if (!player || player->ended) {
        if (out_left) *out_left = 0;
        if (out_right) *out_right = 0;
        return 0;
    }

    player->tick_acc += 44100U;
    while (player->tick_acc >= player->sample_rate && !player->ended) {
        player->tick_acc -= player->sample_rate;

        if (player->samples_to_wait == 0U) {
            uint32_t max_cyc = player->info.max_cycles ? player->info.max_cycles : MICRO_PGM_DEFAULT_MAX_CYC;
            player->wait_triggered = 0U;
            player->last_play_cycles = player->runSubroutine(player->info.play_addr, max_cyc);
            player->tick_count++;

            if (player->restart_pending) {
                uint32_t saved_loops = player->loop_count;
                player->resetPlayback();
                player->loop_count = saved_loops;
                continue;
            }
            if (player->ended) break;

            if (player->wait_triggered) {
                player->samples_to_wait = player->wait_override;
            } else {
                player->samples_to_wait = player->frame_samples ? player->frame_samples : 735U;
            }
        }
        if (player->dacm_count > 0U) {
            player->updateDacmAt44k();
        }
        if (player->samples_to_wait > 0U) {
            player->samples_to_wait--;
        }
    }

    int32_t mix_l = 0;
    int32_t mix_r = 0;
    if (player->info.opn2_count >= 1U) {
        int16_t l1 = 0, r1 = 0;
        micro_opn2_render_sample(&player->opn2, &l1, &r1);
        mix_l += l1; mix_r += r1;
    }
    if (player->info.opn2_count >= 2U) {
        int16_t l2 = 0, r2 = 0;
        micro_opn2_render_sample(&player->opn2_2, &l2, &r2);
        mix_l += l2; mix_r += r2;
    }
    if (player->info.sn76489_count >= 1U) {
        int16_t p1 = micro_sn76489_render_sample(&player->sn76489);
        mix_l += p1; mix_r += p1;
    }
    if (player->info.sn76489_count >= 2U) {
        int16_t p2 = micro_sn76489_render_sample(&player->sn76489_2);
        mix_l += p2; mix_r += p2;
    }

    if (mix_l > 32767) mix_l = 32767;
    else if (mix_l < -32768) mix_l = -32768;
    if (mix_r > 32767) mix_r = 32767;
    else if (mix_r < -32768) mix_r = -32768;

    if (out_left) *out_left = (int16_t)mix_l;
    if (out_right) *out_right = (int16_t)mix_r;

    player->samples_rendered++;
    return 1;
}

size_t micro_pgm_render(MicroPGM *player, int16_t *left_buf, int16_t *right_buf, size_t num_samples) {
    if (!player) return 0;
    size_t count = 0;
    for (size_t i = 0; i < num_samples; i++) {
        int16_t l, r;
        if (!micro_pgm_render_sample(player, &l, &r)) break;
        if (left_buf) left_buf[i] = l;
        if (right_buf) right_buf[i] = r;
        count++;
    }
    return count;
}

size_t micro_pgm_render_interleaved(MicroPGM *player, int16_t *interleaved_buf, size_t num_samples) {
    if (!player || !interleaved_buf) return 0;
    size_t count = 0;
    for (size_t i = 0; i < num_samples; i++) {
        int16_t l, r;
        if (!micro_pgm_render_sample(player, &l, &r)) break;
        interleaved_buf[i * 2] = l;
        interleaved_buf[i * 2 + 1] = r;
        count++;
    }
    return count;
}

void micro_pgm_get_info(const MicroPGM *player, MicroPGMInfo *info) {
    if (!player || !info) return;
    *info = player->info;
}

void micro_pgm_get_playback_status(const MicroPGM *player, MicroPGMPlaybackStatus *status) {
    if (!player || !status) return;
    status->current_sample = player->samples_rendered;
    status->total_samples = scale_samples_to_rate(player->info.total_samples, player->sample_rate);
    status->loop_count = player->loop_count;
    status->tick_count = player->tick_count;
    status->last_play_cycles = player->last_play_cycles;
    status->total_cpu_cycles = player->total_cpu_cycles;
    status->is_ended = player->ended;
    status->cpu_fault = player->cpu_fault;
    status->fault_pc = player->fault_pc;
    if (player->dacm_count > 0U) {
        const DacmChannel &d0 = player->dacm[0];
        status->dac_stream_active = d0.active;
        status->dac_dt_wait = d0.wait_44k;
        status->dac_cur_idx = d0.bytes_emitted;
        status->dac_length = d0.total_bytes;
        status->dac_dt_sp = d0.sp;
        status->dac_mode = 5U; // DACM unified zero-RAM
        status->huff_ready = d0.loaded;
        status->dt_rule_count = d0.dt_rules_cnt;
        status->dt_huff_syms = d0.huff_syms_cnt;
    } else {
        status->dac_stream_active = 0U;
        status->dac_dt_wait = 0U;
        status->dac_cur_idx = 0U;
        status->dac_length = 0U;
        status->dac_dt_sp = 0U;
        status->dac_mode = 0U;
        status->huff_ready = 0U;
        status->dt_rule_count = 0U;
        status->dt_huff_syms = 0U;
    }
    status->dac_stream_freq = 0U;
    status->cpu_pc = player->cpu.pc;
    status->cpu_a = player->cpu.a;
    status->cpu_x = player->cpu.x;
    status->cpu_y = player->cpu.y;
    status->cpu_sp = player->cpu.sp;
    status->cpu_p = player->cpu.p;
    status->cpu_stopped = player->cpu.stopped ? 1U : 0U;
    status->data_bank = player->data_bank;
    status->samples_to_wait = player->samples_to_wait;
    status->pcm_raw_size = player->pcm_cache.raw_size;
    status->pcm_transform = player->pcm_cache.valid ? (player->pcm_cache.raw_fallback ? 2U : 3U) : 0xFFU;
    status->loop_enabled = player->loop_enabled;
}

MicroOPN2 *micro_pgm_get_opn2(MicroPGM *player) { return player ? &player->opn2 : nullptr; }
MicroOPN2 *micro_pgm_get_opn2_ex(MicroPGM *player, uint8_t idx) {
    if (!player) return nullptr;
    return idx == 0 ? &player->opn2 : (idx == 1 ? &player->opn2_2 : nullptr);
}
MicroSN76489 *micro_pgm_get_sn76489(MicroPGM *player) { return player ? &player->sn76489 : nullptr; }
MicroSN76489 *micro_pgm_get_sn76489_ex(MicroPGM *player, uint8_t idx) {
    if (!player) return nullptr;
    return idx == 0 ? &player->sn76489 : (idx == 1 ? &player->sn76489_2 : nullptr);
}

void micro_pgm_set_event_hook(MicroPGM *player, MicroPGMEventHook hook, void *user_data) {
    if (!player) return;
    player->event_hook = hook;
    player->event_data = user_data;
}

void micro_pgm_set_reg_write_hook(MicroPGM *player, MicroPGMRegWriteHook hook, void *user_data) {
    if (!player) return;
    player->reg_write_hook = hook;
    player->reg_write_data = user_data;
}

} // extern "C"
