/**
 * @file test_4040.c
 * @brief Industrial compliance and edge-case test suite for Intel 4040 CPU.
 */

#define CPU_NO_MAIN
#include "../4040.c"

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

static void test_silicon_and_alu(void) {
  ASSERT_EQ(silicon_verify_primitives(), true, "silicon_verify_primitives");

  /* MCS-40 SUB / CMC multi-nibble borrow chain: 0x32 - 0x17 = 0x1B */
  Intel4040 cpu;
  cpu_init(&cpu);
  uint8_t *r = cpu.rom[0];
  int p = 0;
  r[p++] = 0x20; r[p++] = 0x71; /* FIM P0, 0x71 (R0=7, R1=1) */
  r[p++] = 0xF1;                /* CLC (CY=0 -> no borrow) */
  r[p++] = 0xD2;                /* LDM 2 */
  r[p++] = 0x90;                /* SUB R0 (2 - 7 = 0xB, CY=0 borrow!) */
  r[p++] = 0xB2;                /* XCH R2 (R2 = 0xB) */
  r[p++] = 0xF3;                /* CMC (invert borrow: CY=0 -> CY=1 so ~CY=0!) */
  r[p++] = 0xD3;                /* LDM 3 */
  r[p++] = 0x91;                /* SUB R1 (3 - 1 - 1(borrow) = 1, CY=1 no brw) */
  r[p++] = 0xB3;                /* XCH R3 (R3 = 1) */
  r[p++] = 0x01;                /* HLT */
  for (int i = 0; i < 30 && dff_read(&cpu.halted) == LOW; i++) {
    cpu_step(&cpu);
  }
  ASSERT_EQ(cpu_read_reg(&cpu, 2), 0xBu, "4040 multi-nibble SUB low nibble");
  ASSERT_EQ(cpu_read_reg(&cpu, 3), 0x1u, "4040 multi-nibble SUB high nibble");
  ASSERT_EQ(dff_read(&cpu.cy), HIGH, "4040 SUB final CY=1 (no borrow)");
}

static void test_bcd_daa_and_kbp(void) {
  Intel4040 cpu;
  cpu_init(&cpu);
  uint8_t *r = cpu.rom[0];
  int p = 0;
  /* BCD 8 + 7 = 15 (ACC=5, CY=1) */
  r[p++] = 0x20; r[p++] = 0x70; /* FIM P0, 0x70 (R0=7) */
  r[p++] = 0xF1;                /* CLC */
  r[p++] = 0xD8;                /* LDM 8 */
  r[p++] = 0x80;                /* ADD R0 (8+7=15, CY=0) */
  r[p++] = 0xFB;                /* DAA (15+6=21 -> ACC=5, CY=1) */
  r[p++] = 0xB2;                /* XCH R2 (R2=5) */
  r[p++] = 0xF7;                /* TCC (ACC=1, CY=0) */
  r[p++] = 0xB3;                /* XCH R3 (R3=1) */
  /* KBP checks: 4 -> 3, 7 -> 0xF */
  r[p++] = 0xD4;                /* LDM 4 */
  r[p++] = 0xFC;                /* KBP -> 3 */
  r[p++] = 0xB4;                /* XCH R4 */
  r[p++] = 0xD7;                /* LDM 7 */
  r[p++] = 0xFC;                /* KBP -> 0xF */
  r[p++] = 0xB5;                /* XCH R5 */
  r[p++] = 0x01;                /* HLT */
  for (int i = 0; i < 40 && dff_read(&cpu.halted) == LOW; i++) {
    cpu_step(&cpu);
  }
  ASSERT_EQ(cpu_read_reg(&cpu, 2), 5u, "DAA BCD ones digit");
  ASSERT_EQ(cpu_read_reg(&cpu, 3), 1u, "DAA BCD carry out");
  ASSERT_EQ(cpu_read_reg(&cpu, 4), 3u, "KBP single bit 4->3");
  ASSERT_EQ(cpu_read_reg(&cpu, 5), 0xFu, "KBP multi-bit error 7->F");
}

static void test_db1_3rd_cycle_and_fin_jin(void) {
  Intel4040 cpu;
  cpu_init(&cpu);
  /* Verify DB1 takes effect on 3rd cycle: DB1 (c1), NOP (c2), NOP (c3->switch), LDM */
  cpu.rom[0][0x00] = 0x09; /* DB1 */
  cpu.rom[0][0x01] = 0x00; /* NOP (fetched from Bank 0) */
  cpu.rom[0][0x02] = 0x00; /* NOP (fetched from Bank 0 -> switches after!) */
  cpu.rom[0][0x03] = 0xD1; /* Bank 0 decoy LDM 1 */
  cpu.rom[1][0x03] = 0xDA; /* Bank 1 target LDM 0xA */
  cpu.rom[1][0x04] = 0x03; /* LCR -> ACC = 0x8 */
  cpu.rom[1][0x05] = 0xB2; /* XCH R2 (R2 = 0x8) */
  cpu.rom[1][0x06] = 0x20;
  cpu.rom[1][0x07] = 0x20; /* FIM P0, 0x20 */
  cpu.rom[1][0x08] = 0x32; /* FIN P1 (reads rom[1][0x020] -> R2:R3) */
  cpu.rom[1][0x09] = 0x01; /* HLT */
  cpu.rom[1][0x20] = 0x5C;

  for (int i = 0; i < 30 && dff_read(&cpu.halted) == LOW; i++) {
    cpu_step(&cpu);
  }
  ASSERT_EQ(dff_read(&cpu.rom_bank), HIGH, "DB1 switched to ROM Bank 1");
  ASSERT_EQ(cpu_read_reg(&cpu, 2), 5u, "FIN read high nibble from Bank 1");
  ASSERT_EQ(cpu_read_reg(&cpu, 3), 0xCu, "FIN read low nibble from Bank 1");
}

static void test_stack_jcn_and_hlt_wake(void) {
  Intel4040 cpu;
  cpu_init(&cpu);
  cpu_set_test_pin(&cpu, LOW); /* TEST pin active-LOW */

  /* ISR at 0x003 wakes HLT and sets R7=0xE */
  cpu.rom[0][0x003] = 0xDE; /* LDM 0xE */
  cpu.rom[0][0x004] = 0xB7; /* XCH R7 */
  cpu.rom[0][0x005] = 0x02; /* BBS */

  /* Main at 0x010 */
  cpu.rom[0][0x000] = 0x40;
  cpu.rom[0][0x001] = 0x10; /* JUN 0x010 */
  int p = 0x010;
  cpu.rom[0][p++] = 0x0C; /* EIN */
  cpu.rom[0][p++] = 0x11;
  cpu.rom[0][p++] = 0x16; /* JCN TEST==0 -> 0x016 */
  cpu.rom[0][p++] = 0xD9; /* skipped */
  cpu.rom[0][p++] = 0x01; /* HLT */
  cpu.rom[0][0x016] = 0x50;
  cpu.rom[0][0x017] = 0x30; /* JMS 0x030 */
  cpu.rom[0][0x018] = 0xB6; /* XCH R6 (R6 = 0x4 from BBL) */
  cpu.rom[0][0x019] = 0x01; /* HLT (woken by INT later!) */
  cpu.rom[0][0x01A] = 0x01; /* HLT after BBS */

  cpu.rom[0][0x030] = 0xC4; /* BBL 4 */

  for (int i = 0; i < 12 && dff_read(&cpu.halted) == LOW; i++) {
    cpu_step(&cpu);
  }
  ASSERT_EQ(dff_read(&cpu.halted), HIGH, "CPU halted after JMS/BBL");
  ASSERT_EQ(cpu_read_reg(&cpu, 6), 4u, "BBL loaded 4 into ACC->R6");

  /* Trigger INT while halted -> wakes CPU, executes ISR, returns & halts */
  cpu_trigger_interrupt(&cpu);
  for (int i = 0; i < 10; i++) {
    cpu_step(&cpu);
  }
  ASSERT_EQ(cpu_read_reg(&cpu, 7), 0xEu, "INT woke HLT and ran ISR");

  char dis[32];
  ASSERT_EQ(intel4040_disasm(&cpu, 0, 0x016, dis, sizeof(dis)), 2,
            "disasm JMS len=2");
}

int main(void) {
  test_silicon_and_alu();
  test_bcd_daa_and_kbp();
  test_db1_3rd_cycle_and_fin_jin();
  test_stack_jcn_and_hlt_wake();

  printf("[test_4040] %d checks run, %d failed\n", g_tests_run, g_tests_failed);
  return (g_tests_failed == 0) ? EXIT_SUCCESS : EXIT_FAILURE;
}
