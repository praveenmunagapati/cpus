/**
 * @file test_8086.c
 * @brief Industrial compliance and edge-case test suite for Intel 8086 CPU.
 */

#define CPU_NO_MAIN
#include "../8086.c"

static int g_tests_run = 0;
static int g_tests_failed = 0;

#define ASSERT_EQ(actual, expected, msg)                                       \
  do {                                                                         \
    g_tests_run++;                                                             \
    uint64_t _a = (uint64_t)(actual);                                          \
    uint64_t _e = (uint64_t)(expected);                                        \
    if (_a != _e) {                                                            \
      fprintf(stderr, "FAIL [%s:%d] %s: actual=0x%llX expected=0x%llX\n",      \
              __FILE__, __LINE__, (msg), (unsigned long long)_a,               \
              (unsigned long long)_e);                                         \
      g_tests_failed++;                                                        \
    }                                                                          \
  } while (0)

static void setup_flat_program(Intel8086 *cpu, const uint8_t *code, size_t len) {
  cpu8086_init(cpu);
  reg16_write(&cpu->segs[1], 0x0000u);
  reg16_write(&cpu->segs[2], 0x1000u);
  reg16_write(&cpu->segs[3], 0x2000u);
  reg16_write(&cpu->segs[0], 0x3000u);
  reg16_write(&cpu->regs[4], 0x0800u);
  reg16_write(&cpu->ip, 0x0100u);
  memcpy(&cpu->ram[0x00100], code, len);
  biu_flush_prefetch_queue(cpu);
}

static void run_until_hlt(Intel8086 *cpu, int max_steps) {
  for (int i = 0; i < max_steps && !cpu->halted; i++) {
    cpu8086_step(cpu);
  }
}

static void test_alu_and_rotate_flags(void) {
  /* Verify ROL/ROR/RCL/RCR preserve ZF, SF, PF, AF */
  Intel8086 cpu;
  static const uint8_t prog[] = {
      0xB0, 0x00,       /* MOV AL, 0 -> set ZF+PF via TEST AL, AL */
      0x84, 0xC0,       /* TEST AL, AL -> ZF=1, PF=1, SF=0, CF=0, OF=0 */
      0xB0, 0x81,       /* MOV AL, 0x81 (MOV preserves flags!) */
      0xD0, 0xC0,       /* ROL AL, 1 -> AL=0x03, CF=1, OF=1, MUST KEEP ZF=1 PF=1! */
      0xD0, 0xD8,       /* RCR AL, 1 -> AL=0x81, CF=1, OF=1, MUST KEEP ZF=1 PF=1! */
      0xF4              /* HLT */
  };
  setup_flat_program(&cpu, prog, sizeof(prog));
  run_until_hlt(&cpu, 20);
  ASSERT_EQ(cpu.halted, true, "rotate test halted");
  ASSERT_EQ(reg16_read_lo(&cpu.regs[0]), 0x81u, "ROL/RCR roundtrip AL");
  uint16_t f = reg16_read(&cpu.flags);
  ASSERT_EQ((f & FLAG_ZF) != 0, 1u, "Rotate preserved ZF");
  ASSERT_EQ((f & FLAG_PF) != 0, 1u, "Rotate preserved PF");
  ASSERT_EQ((f & FLAG_CF) != 0, 1u, "RCR set CF");
}

static void test_moffs_and_jumps_rel8(void) {
  /* Verify MOV AL, [moffs16] reads full 16-bit offset and JMP rel8 pops 1 byte */
  Intel8086 cpu;
  static const uint8_t prog[] = {
      0xB0, 0x5A,             /* MOV AL, 0x5A */
      0xA2, 0x34, 0x12,       /* MOV [0x1234], AL (full 16-bit offset!) */
      0xB0, 0x00,             /* MOV AL, 0 */
      0xA0, 0x34, 0x12,       /* MOV AL, [0x1234] -> AL=0x5A */
      0xEB, 0x02,             /* JMP +2 (skip next 2 bytes) */
      0xB0, 0xFF,             /* (skipped) MOV AL, 0xFF */
      0xF4                    /* HLT */
  };
  setup_flat_program(&cpu, prog, sizeof(prog));
  run_until_hlt(&cpu, 20);
  ASSERT_EQ(cpu.halted, true, "moffs/jmp rel8 halted");
  ASSERT_EQ(biu_read_byte_phys(&cpu, 0x2000u, 0x1234u), 0x5Au, "MOV [moffs16], AL");
  ASSERT_EQ(reg16_read_lo(&cpu.regs[0]), 0x5Au, "MOV AL, [moffs16] & JMP rel8");
}

static void test_bcd_string_io_and_div0(void) {
  Intel8086 cpu;
  /* Install #DE (INT 0) handler at 0000:0300 setting CX=0xBEEF and halting */
  static const uint8_t de_handler[] = {0xB9, 0xEF, 0xBE, 0xF4};

  static const uint8_t prog[] = {
      /* DAA: 0x28 + 0x34 = 0x5C -> 0x62 */
      0xB0, 0x28,             /* MOV AL, 0x28 */
      0x04, 0x34,             /* ADD AL, 0x34 */
      0x27,                   /* DAA -> AL=0x62 */
      0xE6, 0x40,             /* OUT 0x40, AL */
      0xB0, 0x00,             /* MOV AL, 0 */
      0xE4, 0x40,             /* IN AL, 0x40 -> AL=0x62 */
      /* REP STOSW: write 3 words of 0x1234 to ES:0010 */
      0x88, 0xC3,             /* MOV BL, AL (save 0x62) */
      0xB8, 0x34, 0x12,       /* MOV AX, 0x1234 */
      0xBF, 0x10, 0x00,       /* MOV DI, 0x0010 */
      0xB9, 0x03, 0x00,       /* MOV CX, 3 */
      0xF3, 0xAB,             /* REP STOSW */
      /* Divide by zero -> triggers INT 0 */
      0x31, 0xD2,             /* XOR DX, DX */
      0x31, 0xC9,             /* XOR CX, CX */
      0xF7, 0xF1,             /* DIV CX */
      0xF4
  };
  setup_flat_program(&cpu, prog, sizeof(prog));
  cpu.ram[0x00000] = 0x00;
  cpu.ram[0x00001] = 0x03;
  cpu.ram[0x00002] = 0x00;
  cpu.ram[0x00003] = 0x00;
  memcpy(&cpu.ram[0x00300], de_handler, sizeof(de_handler));

  run_until_hlt(&cpu, 50);
  ASSERT_EQ(cpu.halted, true, "BCD/IO/STOSW/DIV0 halted");
  ASSERT_EQ(reg16_read_lo(&cpu.regs[3]), 0x62u, "DAA + OUT/IN roundtrip");
  ASSERT_EQ(biu_read_word_phys(&cpu, 0x3000u, 0x0010u), 0x1234u, "STOSW[0]");
  ASSERT_EQ(biu_read_word_phys(&cpu, 0x3000u, 0x0014u), 0x1234u, "STOSW[2]");
  ASSERT_EQ(reg16_read(&cpu.regs[1]), 0xBEEFu, "DIV 0 dispatched IVT[0]");
}

int main(void) {
  test_alu_and_rotate_flags();
  test_moffs_and_jumps_rel8();
  test_bcd_string_io_and_div0();

  printf("[test_8086] %d checks run, %d failed\n", g_tests_run, g_tests_failed);
  return (g_tests_failed == 0) ? EXIT_SUCCESS : EXIT_FAILURE;
}
