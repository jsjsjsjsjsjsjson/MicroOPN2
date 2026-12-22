#include "cpu6502.hpp"

namespace sid6581 {

#define R(a) rd(a)
#define W(a,v) wr(a,v)
static uint8_t c6502Cycles(uint8_t op) {
    switch (op) {
    case 0x00: case 0x20: case 0x40: case 0x60: return 6;
    case 0x48: case 0x08: return 3;
    case 0x68: case 0x28: return 4;
    case 0x4c: return 3; case 0x6c: return 5;
    case 0x10: case 0x30: case 0x50: case 0x70: case 0x90: case 0xb0: case 0xd0: case 0xf0: return 3;
    case 0x0a: case 0x2a: case 0x4a: case 0x6a: return 2;
    case 0x06: case 0x26: case 0x46: case 0x66: case 0xc6: case 0xe6: return 5;
    case 0x16: case 0x36: case 0x56: case 0x76: case 0xd6: case 0xf6: return 6;
    case 0x0e: case 0x2e: case 0x4e: case 0x6e: case 0xce: case 0xee: return 6;
    case 0x1e: case 0x3e: case 0x5e: case 0x7e: case 0xde: case 0xfe: return 7;
    case 0x81: case 0x01: case 0x21: case 0x41: case 0x61: case 0xa1: case 0xc1: case 0xe1: return 6;
    case 0x91: return 6;
    case 0x11: case 0x31: case 0x51: case 0x71: case 0xb1: case 0xd1: case 0xf1: return 5;
    case 0x85: case 0x86: case 0x84: return 3;
    case 0x95: case 0x96: case 0x94: return 4;
    case 0x8d: case 0x8e: case 0x8c: return 4;
    case 0x9d: case 0x99: return 5;
    case 0xa9: case 0xa2: case 0xa0: case 0x09: case 0x29: case 0x49: case 0x69: case 0xe9: case 0xeb: case 0xc9: case 0xe0: case 0xc0: return 2;
    case 0xa5: case 0xa6: case 0xa4: case 0x05: case 0x25: case 0x45: case 0x65: case 0xe5: case 0xc5: case 0xe4: case 0xc4: case 0x24: return 3;
    case 0xb5: case 0xb6: case 0xb4: case 0x15: case 0x35: case 0x55: case 0x75: case 0xf5: case 0xd5: return 4;
    case 0xad: case 0xae: case 0xac: case 0x0d: case 0x2d: case 0x4d: case 0x6d: case 0xed: case 0xcd: case 0xec: case 0xcc: case 0x2c: return 4;
    case 0xbd: case 0xbe: case 0xbc: case 0xb9: case 0x1d: case 0x19: case 0x3d: case 0x39: case 0x5d: case 0x59: case 0x7d: case 0x79: case 0xfd: case 0xf9: case 0xdd: case 0xd9: return 4;
    case 0xe8: case 0xca: case 0xc8: case 0x88: case 0xaa: case 0x8a: case 0xa8: case 0x98: case 0xba: case 0x9a:
    case 0x18: case 0x38: case 0x58: case 0x78: case 0xb8: case 0xd8: case 0xf8: case 0xea:
    case 0x1a: case 0x3a: case 0x5a: case 0x7a: case 0xda: case 0xfa: return 2;
    default: return 4;
    }
}
uint32_t Cpu6502::step() {
    if (stopped) return 0;
    uint8_t op = fetch();
    switch (op) {
    // ORA
    case 0x09: ora(R(imm())); break; case 0x05: ora(R(zp())); break; case 0x15: ora(R(zpx())); break; case 0x0d: ora(R(abs())); break; case 0x1d: ora(R(absx())); break; case 0x19: ora(R(absy())); break; case 0x01: ora(R(indx())); break; case 0x11: ora(R(indy())); break;
    // AND
    case 0x29: and_(R(imm())); break; case 0x25: and_(R(zp())); break; case 0x35: and_(R(zpx())); break; case 0x2d: and_(R(abs())); break; case 0x3d: and_(R(absx())); break; case 0x39: and_(R(absy())); break; case 0x21: and_(R(indx())); break; case 0x31: and_(R(indy())); break;
    // EOR
    case 0x49: eor(R(imm())); break; case 0x45: eor(R(zp())); break; case 0x55: eor(R(zpx())); break; case 0x4d: eor(R(abs())); break; case 0x5d: eor(R(absx())); break; case 0x59: eor(R(absy())); break; case 0x41: eor(R(indx())); break; case 0x51: eor(R(indy())); break;
    // ADC/SBC
    case 0x69: adc(R(imm())); break; case 0x65: adc(R(zp())); break; case 0x75: adc(R(zpx())); break; case 0x6d: adc(R(abs())); break; case 0x7d: adc(R(absx())); break; case 0x79: adc(R(absy())); break; case 0x61: adc(R(indx())); break; case 0x71: adc(R(indy())); break;
    case 0xe9: case 0xeb: sbc(R(imm())); break; case 0xe5: sbc(R(zp())); break; case 0xf5: sbc(R(zpx())); break; case 0xed: sbc(R(abs())); break; case 0xfd: sbc(R(absx())); break; case 0xf9: sbc(R(absy())); break; case 0xe1: sbc(R(indx())); break; case 0xf1: sbc(R(indy())); break;
    // LDA/LDX/LDY
    case 0xa9: lda(R(imm())); break; case 0xa5: lda(R(zp())); break; case 0xb5: lda(R(zpx())); break; case 0xad: lda(R(abs())); break; case 0xbd: lda(R(absx())); break; case 0xb9: lda(R(absy())); break; case 0xa1: lda(R(indx())); break; case 0xb1: lda(R(indy())); break;
    case 0xa2: ldx(R(imm())); break; case 0xa6: ldx(R(zp())); break; case 0xb6: ldx(R(zpy())); break; case 0xae: ldx(R(abs())); break; case 0xbe: ldx(R(absy())); break;
    case 0xa0: ldy(R(imm())); break; case 0xa4: ldy(R(zp())); break; case 0xb4: ldy(R(zpx())); break; case 0xac: ldy(R(abs())); break; case 0xbc: ldy(R(absx())); break;
    // STA/STX/STY
    case 0x85: W(zp(),a); break; case 0x95: W(zpx(),a); break; case 0x8d: W(abs(),a); break; case 0x9d: W(absx(),a); break; case 0x99: W(absy(),a); break; case 0x81: W(indx(),a); break; case 0x91: W(indy(),a); break;
    case 0x86: W(zp(),x); break; case 0x96: W(zpy(),x); break; case 0x8e: W(abs(),x); break;
    case 0x84: W(zp(),y); break; case 0x94: W(zpx(),y); break; case 0x8c: W(abs(),y); break;
    // CMP/CPX/CPY
    case 0xc9: cmp(a,R(imm())); break; case 0xc5: cmp(a,R(zp())); break; case 0xd5: cmp(a,R(zpx())); break; case 0xcd: cmp(a,R(abs())); break; case 0xdd: cmp(a,R(absx())); break; case 0xd9: cmp(a,R(absy())); break; case 0xc1: cmp(a,R(indx())); break; case 0xd1: cmp(a,R(indy())); break;
    case 0xe0: cmp(x,R(imm())); break; case 0xe4: cmp(x,R(zp())); break; case 0xec: cmp(x,R(abs())); break;
    case 0xc0: cmp(y,R(imm())); break; case 0xc4: cmp(y,R(zp())); break; case 0xcc: cmp(y,R(abs())); break;
    // INC/DEC
    case 0xe6: {uint16_t m=zp(); uint8_t v=(uint8_t)(R(m)+1u); W(m,v); setZN(v);} break; case 0xf6: {uint16_t m=zpx(); uint8_t v=(uint8_t)(R(m)+1u); W(m,v); setZN(v);} break; case 0xee: {uint16_t m=abs(); uint8_t v=(uint8_t)(R(m)+1u); W(m,v); setZN(v);} break; case 0xfe: {uint16_t m=absx(); uint8_t v=(uint8_t)(R(m)+1u); W(m,v); setZN(v);} break;
    case 0xc6: {uint16_t m=zp(); uint8_t v=(uint8_t)(R(m)-1u); W(m,v); setZN(v);} break; case 0xd6: {uint16_t m=zpx(); uint8_t v=(uint8_t)(R(m)-1u); W(m,v); setZN(v);} break; case 0xce: {uint16_t m=abs(); uint8_t v=(uint8_t)(R(m)-1u); W(m,v); setZN(v);} break; case 0xde: {uint16_t m=absx(); uint8_t v=(uint8_t)(R(m)-1u); W(m,v); setZN(v);} break;
    case 0xe8: x=(uint8_t)(x+1u); setZN(x); break; case 0xca: x=(uint8_t)(x-1u); setZN(x); break; case 0xc8: y=(uint8_t)(y+1u); setZN(y); break; case 0x88: y=(uint8_t)(y-1u); setZN(y); break;
    // shifts
    case 0x0a: a=aslV(a); break; case 0x06: {uint16_t m=zp(); uint8_t v=aslV(R(m)); W(m,v);} break; case 0x16: {uint16_t m=zpx(); uint8_t v=aslV(R(m)); W(m,v);} break; case 0x0e: {uint16_t m=abs(); uint8_t v=aslV(R(m)); W(m,v);} break; case 0x1e: {uint16_t m=absx(); uint8_t v=aslV(R(m)); W(m,v);} break;
    case 0x4a: a=lsrV(a); break; case 0x46: {uint16_t m=zp(); uint8_t v=lsrV(R(m)); W(m,v);} break; case 0x56: {uint16_t m=zpx(); uint8_t v=lsrV(R(m)); W(m,v);} break; case 0x4e: {uint16_t m=abs(); uint8_t v=lsrV(R(m)); W(m,v);} break; case 0x5e: {uint16_t m=absx(); uint8_t v=lsrV(R(m)); W(m,v);} break;
    case 0x2a: a=rolV(a); break; case 0x26: {uint16_t m=zp(); uint8_t v=rolV(R(m)); W(m,v);} break; case 0x36: {uint16_t m=zpx(); uint8_t v=rolV(R(m)); W(m,v);} break; case 0x2e: {uint16_t m=abs(); uint8_t v=rolV(R(m)); W(m,v);} break; case 0x3e: {uint16_t m=absx(); uint8_t v=rolV(R(m)); W(m,v);} break;
    case 0x6a: a=rorV(a); break; case 0x66: {uint16_t m=zp(); uint8_t v=rorV(R(m)); W(m,v);} break; case 0x76: {uint16_t m=zpx(); uint8_t v=rorV(R(m)); W(m,v);} break; case 0x6e: {uint16_t m=abs(); uint8_t v=rorV(R(m)); W(m,v);} break; case 0x7e: {uint16_t m=absx(); uint8_t v=rorV(R(m)); W(m,v);} break;
    // transfer
    case 0xaa: x=a; setZN(x); break; case 0x8a: a=x; setZN(a); break; case 0xa8: y=a; setZN(y); break; case 0x98: a=y; setZN(a); break; case 0xba: x=sp; setZN(x); break; case 0x9a: sp=x; break;
    // stack
    case 0x48: push(a); break; case 0x68: a=pop(); setZN(a); break; case 0x08: push((uint8_t)(p|B|U)); break; case 0x28: p=(uint8_t)((pop()|U)&(uint8_t)~B); break;
    // flags
    case 0x18: p&=(uint8_t)~C; break; case 0x38: p|=C; break; case 0x58: p&=(uint8_t)~I; break; case 0x78: p|=I; break; case 0xb8: p&=(uint8_t)~V; break; case 0xd8: p&=(uint8_t)~D; break; case 0xf8: p|=D; break;
    // branches
    case 0x10: branch((p&N)==0); break; case 0x30: branch((p&N)!=0); break; case 0x50: branch((p&V)==0); break; case 0x70: branch((p&V)!=0); break; case 0x90: branch((p&C)==0); break; case 0xb0: branch((p&C)!=0); break; case 0xd0: branch((p&Z)==0); break; case 0xf0: branch((p&Z)!=0); break;
    // jumps/subroutines
    case 0x4c: pc=abs(); break; case 0x6c: pc=ind(); break;
    case 0x20: { uint16_t t=abs(); uint16_t ret=(uint16_t)(pc-1u); push((uint8_t)(ret>>8u)); push((uint8_t)ret); pc=t; } break;
    case 0x60: { uint8_t l=pop(); uint8_t h=pop(); pc=(uint16_t)(((uint16_t)h<<8u)|l); pc=(uint16_t)(pc+1u); } break;
    case 0x40: { p=(uint8_t)((pop()|U)&(uint8_t)~B); uint8_t l=pop(); uint8_t h=pop(); pc=(uint16_t)(l|((uint16_t)h<<8u)); } break;
    case 0x00: stopped=true; pc=(uint16_t)(pc+1u); break;
    // BIT
    case 0x24: { uint8_t v=R(zp()); if((a&v)==0)p|=Z;else p&=(uint8_t)~Z; p=(uint8_t)((p&~(N|V))|(v&(N|V))); } break;
    case 0x2c: { uint8_t v=R(abs()); if((a&v)==0)p|=Z;else p&=(uint8_t)~Z; p=(uint8_t)((p&~(N|V))|(v&(N|V))); } break;
    // NOPs
    case 0xea: break; case 0x1a: case 0x3a: case 0x5a: case 0x7a: case 0xda: case 0xfa: break;
    case 0x80: case 0x82: case 0x89: case 0xc2: case 0xe2: (void)fetch(); break;
    case 0x04: case 0x44: case 0x64: (void)fetch(); break;
    case 0x14: case 0x34: case 0x54: case 0x74: case 0xd4: case 0xf4: (void)fetch(); break;
    case 0x0c: (void)abs(); break;
    case 0x1c: case 0x3c: case 0x5c: case 0x7c: case 0xdc: case 0xfc: (void)abs(); break;
    // Unofficial LAX
    case 0xa7: lax(R(zp())); break; case 0xb7: lax(R(zpy())); break; case 0xaf: lax(R(abs())); break; case 0xbf: lax(R(absy())); break; case 0xa3: lax(R(indx())); break; case 0xb3: lax(R(indy())); break;
    // SAX
    case 0x87: sax(zp()); break; case 0x97: sax(zpy()); break; case 0x8f: sax(abs()); break; case 0x83: sax(indx()); break;
    // DCP
    case 0xc7: dcp(zp()); break; case 0xd7: dcp(zpx()); break; case 0xcf: dcp(abs()); break; case 0xdf: dcp(absx()); break; case 0xdb: dcp(absy()); break; case 0xc3: dcp(indx()); break; case 0xd3: dcp(indy()); break;
    // ISC
    case 0xe7: isc(zp()); break; case 0xf7: isc(zpx()); break; case 0xef: isc(abs()); break; case 0xff: isc(absx()); break; case 0xfb: isc(absy()); break; case 0xe3: isc(indx()); break; case 0xf3: isc(indy()); break;
    // SLO
    case 0x07: slo(zp()); break; case 0x17: slo(zpx()); break; case 0x0f: slo(abs()); break; case 0x1f: slo(absx()); break; case 0x1b: slo(absy()); break; case 0x03: slo(indx()); break; case 0x13: slo(indy()); break;
    // RLA
    case 0x27: rla(zp()); break; case 0x37: rla(zpx()); break; case 0x2f: rla(abs()); break; case 0x3f: rla(absx()); break; case 0x3b: rla(absy()); break; case 0x23: rla(indx()); break; case 0x33: rla(indy()); break;
    // SRE
    case 0x47: sre(zp()); break; case 0x57: sre(zpx()); break; case 0x4f: sre(abs()); break; case 0x5f: sre(absx()); break; case 0x5b: sre(absy()); break; case 0x43: sre(indx()); break; case 0x53: sre(indy()); break;
    // RRA
    case 0x67: rra(zp()); break; case 0x77: rra(zpx()); break; case 0x6f: rra(abs()); break; case 0x7f: rra(absx()); break; case 0x7b: rra(absy()); break; case 0x63: rra(indx()); break; case 0x73: rra(indy()); break;
    // Other common unofficials
    case 0x0b: case 0x2b: and_(R(imm())); if(a&0x80u)p|=C;else p&=(uint8_t)~C; break;
    case 0x4b: and_(R(imm())); a=lsrV(a); break;
    case 0x6b: and_(R(imm())); a=rorV(a); if(((a>>5u)^(a>>6u))&1u)p|=V;else p&=(uint8_t)~V; if(a&0x40u)p|=C;else p&=(uint8_t)~C; break;
    case 0xcb: { uint8_t v=R(imm()); uint8_t t=(uint8_t)(a&x); uint32_t r=(uint32_t)t-v; if(t>=v)p|=C;else p&=(uint8_t)~C; x=(uint8_t)r; setZN(x); } break;
    case 0xab: lax(R(imm())); break;
    default:
        // Unknown unstable opcodes: consume no operands. Stop instead of silently corrupting playback.
        stopped = true;
        break;
    }
    p |= U;
    return c6502Cycles(op);
}
#undef R
#undef W


} // namespace sid6581
