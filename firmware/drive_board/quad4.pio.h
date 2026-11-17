// quad4.pio assembled by hand (CP-R8). Encoding: JMP 000|delay(5)|cond(3)|addr(5); MOV 101|delay|dst(3)|op(2)|src(3);
// OUT 011|delay|dst(3)|n(5); IN 010|delay|src(3)|n(5); PUSH 100|delay|0|iffull|block|00000.
#pragma once
#include <stdint.h>

namespace quad4 {
constexpr uint16_t kJmpSample = 0x0010, kJmpDec = 0x0017, kJmpInc = 0x0019;
constexpr uint16_t kProgram[29] = {
    kJmpSample, kJmpInc,    kJmpDec,    kJmpSample,   // 0-3   from state 00
    kJmpDec,    kJmpSample, kJmpSample, kJmpInc,      // 4-7   from state 01
    kJmpInc,    kJmpSample, kJmpSample, kJmpDec,      // 8-11  from state 10
    kJmpSample, kJmpDec,    kJmpInc,    kJmpSample,   // 12-15 from state 11
    0x6042,  // 16 out y, 2
    0xA0C1,  // 17 mov isr, x
    0x8000,  // 18 push noblock
    0xA0C2,  // 19 mov isr, y
    0x4002,  // 20 in pins, 2
    0xA0E6,  // 21 mov osr, isr
    0xA0A6,  // 22 mov pc, isr
    0x0050,  // 23 jmp x-- 16
    0x0010,  // 24 jmp 16
    0xA029,  // 25 mov x, ~x
    0x005B,  // 26 jmp x-- 27
    0xA029,  // 27 mov x, ~x
    0x0010,  // 28 jmp 16
};
constexpr int kStart = 16;
constexpr int kWrap = 28;
// Forward (A leads B) state order with s = B << 1 | A: 0 -> 1 -> 3 -> 2 -> 0.
}  // namespace quad4
