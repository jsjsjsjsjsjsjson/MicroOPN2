#pragma once
#include <cstdint>

namespace sid6581 {

// Standalone NMOS 6502 execution core used by the PSID player.
// The bus is supplied through C-style callbacks, avoiding std::function and
// keeping the core independent from C64/SID-specific classes.
class Cpu6502 {
public:
    using ReadCallback = uint8_t (*)(void* context, uint16_t address);
    using WriteCallback = void (*)(void* context, uint16_t address, uint8_t value);

    Cpu6502(void* context, ReadCallback read_cb, WriteCallback write_cb)
        : context_(context), read_cb_(read_cb), write_cb_(write_cb) {
        reset();
    }

    void reset() {
        pc = 0;
        a = x = y = 0;
        sp = 0xff;
        p = 0x24;
        stopped = false;
    }

    uint32_t step();

    // Kept public because the PSID routine trampoline seeds a synthetic return
    // address before running init/play entry points.
    void push(uint8_t value) {
        wr((uint16_t)(0x0100u | sp), value);
        --sp;
    }

    uint16_t pc = 0;
    uint8_t a = 0;
    uint8_t x = 0;
    uint8_t y = 0;
    uint8_t sp = 0xff;
    uint8_t p = 0x24;
    bool stopped = false;

private:
    enum Flag : uint8_t {
        C = 1, Z = 2, I = 4, D = 8,
        B = 16, U = 32, V = 64, N = 128
    };

    void* context_ = nullptr;
    ReadCallback read_cb_ = nullptr;
    WriteCallback write_cb_ = nullptr;

    uint8_t rd(uint16_t address) const {
        return read_cb_ ? read_cb_(context_, address) : 0xffu;
    }

    void wr(uint16_t address, uint8_t value) {
        if (write_cb_) write_cb_(context_, address, value);
    }

    uint8_t fetch() { return rd(pc++); }

    void setZN(uint8_t value) {
        if (value) p &= (uint8_t)~Z; else p |= Z;
        if (value & 0x80u) p |= N; else p &= (uint8_t)~N;
    }

    uint8_t pop() {
        ++sp;
        return rd((uint16_t)(0x0100u | sp));
    }

    uint16_t imm() { return pc++; }
    uint16_t zp() { return fetch(); }
    uint16_t zpx() { return (uint8_t)(fetch() + x); }
    uint16_t zpy() { return (uint8_t)(fetch() + y); }

    uint16_t abs() {
        const uint8_t lo = fetch();
        const uint8_t hi = fetch();
        return (uint16_t)(lo | ((uint16_t)hi << 8u));
    }

    uint16_t absx() { return (uint16_t)(abs() + x); }
    uint16_t absy() { return (uint16_t)(abs() + y); }

    uint16_t ind() {
        const uint16_t pointer = abs();
        const uint8_t lo = rd(pointer);
        // Preserve the original NMOS 6502 JMP ($xxFF) page-wrap bug.
        const uint8_t hi = rd((uint16_t)((pointer & 0xff00u) |
                                        ((pointer + 1u) & 0x00ffu)));
        return (uint16_t)(lo | ((uint16_t)hi << 8u));
    }

    uint16_t indx() {
        const uint8_t z = (uint8_t)(fetch() + x);
        return (uint16_t)(rd(z) | ((uint16_t)rd((uint8_t)(z + 1u)) << 8u));
    }

    uint16_t indy() {
        const uint8_t z = fetch();
        const uint16_t base = (uint16_t)(rd(z) |
            ((uint16_t)rd((uint8_t)(z + 1u)) << 8u));
        return (uint16_t)(base + y);
    }

    void adc(uint8_t value) {
        const uint32_t sum = (uint32_t)a + value + (uint32_t)((p & C) ? 1u : 0u);
        if (sum > 255u) p |= C; else p &= (uint8_t)~C;
        const uint8_t result = (uint8_t)sum;
        if ((~(a ^ value) & (a ^ result) & 0x80u) != 0) p |= V;
        else p &= (uint8_t)~V;
        a = result;
        setZN(a);
    }

    void sbc(uint8_t value) { adc((uint8_t)(value ^ 0xffu)); }

    void cmp(uint8_t reg, uint8_t value) {
        const uint32_t result = (uint32_t)reg - (uint32_t)value;
        if (reg >= value) p |= C; else p &= (uint8_t)~C;
        setZN((uint8_t)result);
    }

    uint8_t aslV(uint8_t value) {
        if (value & 0x80u) p |= C; else p &= (uint8_t)~C;
        value = (uint8_t)(value << 1u);
        setZN(value);
        return value;
    }

    uint8_t lsrV(uint8_t value) {
        if (value & 1u) p |= C; else p &= (uint8_t)~C;
        value = (uint8_t)(value >> 1u);
        setZN(value);
        return value;
    }

    uint8_t rolV(uint8_t value) {
        const uint8_t carry = (p & C) ? 1u : 0u;
        if (value & 0x80u) p |= C; else p &= (uint8_t)~C;
        value = (uint8_t)((value << 1u) | carry);
        setZN(value);
        return value;
    }

    uint8_t rorV(uint8_t value) {
        const uint8_t carry = (p & C) ? 0x80u : 0u;
        if (value & 1u) p |= C; else p &= (uint8_t)~C;
        value = (uint8_t)((value >> 1u) | carry);
        setZN(value);
        return value;
    }

    void branch(bool take) {
        const int8_t offset = (int8_t)fetch();
        if (take) pc = (uint16_t)(pc + offset);
    }

    void lda(uint8_t value) { a = value; setZN(a); }
    void ldx(uint8_t value) { x = value; setZN(x); }
    void ldy(uint8_t value) { y = value; setZN(y); }
    void ora(uint8_t value) { a = (uint8_t)(a | value); setZN(a); }
    void and_(uint8_t value) { a = (uint8_t)(a & value); setZN(a); }
    void eor(uint8_t value) { a = (uint8_t)(a ^ value); setZN(a); }

    void lax(uint8_t value) { a = x = value; setZN(value); }
    void sax(uint16_t address) { wr(address, (uint8_t)(a & x)); }
    void dcp(uint16_t address) {
        const uint8_t value = (uint8_t)(rd(address) - 1u);
        wr(address, value);
        cmp(a, value);
    }
    void isc(uint16_t address) {
        const uint8_t value = (uint8_t)(rd(address) + 1u);
        wr(address, value);
        sbc(value);
    }
    void slo(uint16_t address) {
        const uint8_t value = aslV(rd(address));
        wr(address, value);
        ora(value);
    }
    void rla(uint16_t address) {
        const uint8_t value = rolV(rd(address));
        wr(address, value);
        and_(value);
    }
    void sre(uint16_t address) {
        const uint8_t value = lsrV(rd(address));
        wr(address, value);
        eor(value);
    }
    void rra(uint16_t address) {
        const uint8_t value = rorV(rd(address));
        wr(address, value);
        adc(value);
    }
};

} // namespace sid6581
