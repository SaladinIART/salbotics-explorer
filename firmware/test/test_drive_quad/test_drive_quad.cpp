// CP-R8: the drive board's PIO quadrature program (drive_board/quad4.pio.h), run on a small interpreter of the
// PIO instructions it uses: it must count +1 per forward step, -1 per backward step, and ignore no-change samples.
#include <stdint.h>
#include <unity.h>

#include "../../drive_board/quad4.pio.h"

void setUp() {}
void tearDown() {}

struct Sm {
  uint32_t x = 0, y = 0, isr = 0, osr = 0;
  int pc = quad4::kStart;
  int32_t pushed = 0;
  int pushes = 0;
  void exec(uint16_t ins, uint32_t pins) {
    const int op = ins >> 13;
    int next = pc + 1 > quad4::kWrap ? 0 : pc + 1;
    if (op == 0) {                                     // JMP
      const int cond = (ins >> 5) & 7, addr = ins & 31;
      bool take = true;
      if (cond == 2) {                                 // x--
        take = x != 0;
        --x;
      }
      if (take) next = addr;
    } else if (op == 5) {                              // MOV
      const int dst = (ins >> 5) & 7, mop = (ins >> 3) & 3, src = ins & 7;
      uint32_t v = src == 1 ? x : src == 2 ? y : src == 6 ? isr : src == 7 ? osr : 0;
      if (mop == 1) v = ~v;
      if (dst == 1) x = v;
      else if (dst == 2) y = v;
      else if (dst == 5) next = (int)v;
      else if (dst == 6) isr = v;
      else if (dst == 7) osr = v;
    } else if (op == 3) {                              // OUT y, n (shift right)
      const int n = ins & 31;
      y = osr & ((1u << n) - 1);
      osr >>= n;
    } else if (op == 2) {                              // IN pins, n (shift left)
      const int n = ins & 31;
      isr = (isr << n) | (pins & ((1u << n) - 1));
    } else if (op == 4) {                              // PUSH noblock
      pushed = (int32_t)isr;
      ++pushes;
    }
    pc = next;
  }
  void run(uint32_t pins, int steps) {
    for (int i = 0; i < steps; ++i) exec(quad4::kProgram[pc], pins);
  }
};

static const uint32_t kFwd[4] = {0, 1, 3, 2};          // s = B << 1 | A, A leads B

void test_forward_steps_count_up() {
  Sm sm;
  sm.run(0, 40);
  const int32_t c0 = sm.pushed;
  for (int i = 1; i <= 400; ++i) sm.run(kFwd[i % 4], 40);
  TEST_ASSERT_EQUAL_INT32(400, sm.pushed - c0);
}

void test_backward_steps_count_down() {
  Sm sm;
  sm.run(0, 40);
  const int32_t c0 = sm.pushed;
  for (int i = 1; i <= 300; ++i) sm.run(kFwd[(4 - i % 4) % 4], 40);
  TEST_ASSERT_EQUAL_INT32(-300, sm.pushed - c0);
}

void test_back_and_forth_and_holding_still() {
  Sm sm;
  sm.run(0, 40);
  const int32_t c0 = sm.pushed;
  sm.run(1, 40);
  sm.run(0, 40);
  sm.run(1, 40);
  sm.run(1, 200);                                       // still: no counts
  TEST_ASSERT_EQUAL_INT32(1, sm.pushed - c0);
  TEST_ASSERT_TRUE(sm.pushes > 10);                     // it keeps reporting
}

void test_program_fits_and_table_is_at_zero() {
  TEST_ASSERT_TRUE(sizeof quad4::kProgram / sizeof quad4::kProgram[0] <= 32);
  TEST_ASSERT_EQUAL_HEX16(quad4::kJmpSample, quad4::kProgram[0]);
  TEST_ASSERT_EQUAL_INT(quad4::kWrap + 1, (int)(sizeof quad4::kProgram / sizeof quad4::kProgram[0]));
}

int main(int, char**) {
  UNITY_BEGIN();
  RUN_TEST(test_forward_steps_count_up);
  RUN_TEST(test_backward_steps_count_down);
  RUN_TEST(test_back_and_forth_and_holding_still);
  RUN_TEST(test_program_fits_and_table_is_at_zero);
  return UNITY_END();
}
