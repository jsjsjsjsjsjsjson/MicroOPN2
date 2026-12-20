// Compile-time hardware capability and memory placement configuration for MicroOPN.
// SPDX-License-Identifier: MIT

#ifndef MICRO_OPN_CONFIG_H
#define MICRO_OPN_CONFIG_H

#include <stdint.h>

// Hardware multiplier availability (1 = HW MUL, 0 = shift-add fallback)
#ifndef MICRO_OPN_HAS_HW_MUL
#define MICRO_OPN_HAS_HW_MUL 1
#endif

// Hardware divider availability (1 = HW DIV, 0 = integer/LUT fallback)
#ifndef MICRO_OPN_HAS_HW_DIV
#define MICRO_OPN_HAS_HW_DIV 1
#endif

// Hot-path LUT placement (0 = Flash .rodata, 1 = internal SRAM .data)
#ifndef MICRO_OPN_LUT_IN_RAM
#define MICRO_OPN_LUT_IN_RAM 0
#endif

// Section attribute for hot-path LUTs when MICRO_OPN_LUT_IN_RAM == 1
#ifndef MICRO_OPN_HOT_LUT_ATTR
#  if MICRO_OPN_LUT_IN_RAM
#    if defined(ESP_PLATFORM)
#      include "esp_attr.h"
#      define MICRO_OPN_HOT_LUT_ATTR DRAM_ATTR
#    elif defined(__GNUC__)
#      define MICRO_OPN_HOT_LUT_ATTR __attribute__((section(".data")))
#    else
#      define MICRO_OPN_HOT_LUT_ATTR
#    endif
#  else
#    define MICRO_OPN_HOT_LUT_ATTR
#  endif
#endif

#if MICRO_OPN_LUT_IN_RAM
#  define MICRO_OPN_HOT_LUT static MICRO_OPN_HOT_LUT_ATTR
#else
#  define MICRO_OPN_HOT_LUT static const
#endif

// FM operator synthesis algorithm: 0 = log-sine/exp LUT, 1 = LUT-free polynomial (requires HW MUL)
#define MICRO_OPN_OP_ALGO_LUT  0
#define MICRO_OPN_OP_ALGO_POLY 1

#ifndef MICRO_OPN_OP_ALGO
#define MICRO_OPN_OP_ALGO MICRO_OPN_OP_ALGO_LUT
#endif

#if (MICRO_OPN_OP_ALGO == MICRO_OPN_OP_ALGO_POLY) && !MICRO_OPN_HAS_HW_MUL
#error "MICRO_OPN_OP_ALGO_POLY requires MICRO_OPN_HAS_HW_MUL == 1"
#endif

// Unsigned 32-bit integer division helper
#if MICRO_OPN_HAS_HW_DIV
static inline uint32_t micro_opn_udiv32(uint32_t num, uint32_t den) {
    return (den != 0U) ? (num / den) : 0U;
}
#else
static inline uint32_t micro_opn_udiv32(uint32_t num, uint32_t den) {
    if (den == 0U) return 0U;
    if (num < den) return 0U;
    if (den == 1U) return num;
    uint32_t quot = 0U;
    uint32_t rem  = 0U;
    for (int i = 31; i >= 0; i--) {
        rem = (rem << 1) | ((num >> i) & 1U);
        if (rem >= den) {
            rem -= den;
            quot |= (1U << i);
        }
    }
    return quot;
}
#endif

#endif // MICRO_OPN_CONFIG_H
