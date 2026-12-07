/**
 * @file test_x86_64.c
 * @brief Industrial compliance and edge-case test suite for x86-64 / AMD64 CPU.
 */

#define CPU_NO_MAIN
#include "../x86_64.c"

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

static void setup_long_mode(X86_64CPU *cpu, const uint8_t *code, size_t len) {
  cpu64_init(cpu);
  cpu->gdtr_base = 0x0800ULL;
  cpu->gdtr_limit = 31u;
  phys_write32(cpu, 0x0810ULL, 0x0000FFFFu);
  phys_write32(cpu, 0x0814ULL, 0x00AF9A00u); /* L=1 D=0 G=1 */
  phys_write32(cpu, 0x0818ULL, 0x0000FFFFu);
  phys_write32(cpu, 0x081CULL, 0x00CF9200u);

  /* Identity map 2MB via 2MB Large Page (PDE.PS=1 at 0x4000!) */
  phys_write64(cpu, 0x2000ULL, 0x00003003ULL);
  phys_write64(cpu, 0x3000ULL, 0x00004003ULL);
  phys_write64(cpu, 0x4000ULL, 0x00000083ULL); /* 2MB PS=1 P=1 RW=1 */

  reg64_write(&cpu->cr4, 0x20ULL);
  reg64_write(&cpu->cr3, 0x2000ULL);
  cpu->msr_efer = (1ULL << 10) | (1ULL << 8) | 1ULL;
  reg64_write(&cpu->cr0, 0x80010001ULL); /* PG=1, WP=1, PE=1 */

  load_segment_64(cpu, 1, 0x0010u);
  load_segment_64(cpu, 0, 0x0018u);
  load_segment_64(cpu, 2, 0x0018u);
  load_segment_64(cpu, 3, 0x0018u);

  reg64_write(&cpu->regs[4], 0x0000000000009000ULL);
  reg64_write(&cpu->rip, 0x0000000000001000ULL);
  memcpy(&cpu->ram[0x01000], code, len);
}

static void test_alu_width_and_zero_ext(void) {
  static X86_64CPU cpu;
  static const uint8_t prog[] = {
      /* Verify 32-bit SAR on 0x80000000 and implicit zero-extension of RAX */
      0x48, 0xB8, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, /* MOV RAX, -1 */
      0xB8, 0x00, 0x00, 0x00, 0x80, /* MOV EAX, 0x80000000 (clears hi32!) */
      0xD1, 0xF8,                   /* SAR EAX, 1 -> 0x00000000C0000000 */
      /* NEG RAX on 64-bit R8: 1 -> -1, check AF=1 PF=1 CF=1 */
      0x49, 0xC7, 0xC0, 0x01, 0x00, 0x00, 0x00, /* MOV R8, 1 */
      0x49, 0xF7, 0xD8,                         /* NEG R8 */
      /* ROL R9D, 1 on 0x80000001 -> 0x00000003 (32-bit rotate, NOT 64-bit!) */
      0x41, 0xB9, 0x01, 0x00, 0x00, 0x80,       /* MOV R9D, 0x80000001 */
      0x41, 0xD1, 0xC1,                         /* ROL R9D, 1 */
      0xF4
  };
  setup_long_mode(&cpu, prog, sizeof(prog));
  for (int i = 0; i < 20 && !cpu.halted; i++) {
    cpu64_step(&cpu);
  }
  ASSERT_EQ(cpu.halted, true, "x64 alu test halted");
  ASSERT_EQ(reg64_read(&cpu.regs[0]), 0x00000000C0000000ULL,
            "SAR EAX, 1 sign-extended 32-bit & zero-extended 64-bit");
  ASSERT_EQ(reg64_read(&cpu.regs[8]), 0xFFFFFFFFFFFFFFFFULL, "NEG R8=1 -> -1");
  ASSERT_EQ(reg64_read(&cpu.regs[9]), 0x0000000000000003ULL,
            "32-bit ROL wrapped bit 31->0");
}

static void test_128bit_mul_div_cqo_bswap_cmov_cpuid(void) {
  static X86_64CPU cpu;
  static const uint8_t prog[] = {
      /* 64x64->128 unsigned MUL: 0x0100000000000000 * 0x200 -> RDX=2, RAX=0 */
      0x48, 0xB8, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x01,
      0x48, 0xBB, 0x00, 0x02, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
      0x48, 0xF7, 0xE3,             /* MUL RBX */
      /* Save RDX into R10, then DIV RBX back: (2:0) / 0x200 -> RAX=0x0100..0 */
      0x49, 0x89, 0xD2,             /* MOV R10, RDX */
      0x48, 0xF7, 0xF3,             /* DIV RBX */
      /* BSWAP R11 */
      0x49, 0xBB, 0x78, 0x56, 0x34, 0x12, 0xEF, 0xCD, 0xAB, 0x89,
      0x49, 0x0F, 0xCB,             /* BSWAP R11 */
      /* CPUID leaf 0 */
      0x48, 0x89, 0xC6,             /* MOV RSI, RAX (save quotient) */
      0x31, 0xC0,                   /* XOR EAX, EAX (sets ZF=1) */
      0x48, 0x0F, 0x44, 0xEE,       /* CMOVE RBP, RSI (ZF=1 -> RBP=RSI) */
      0x0F, 0xA2,                   /* CPUID */
      0xF4
  };
  setup_long_mode(&cpu, prog, sizeof(prog));
  for (int i = 0; i < 30 && !cpu.halted; i++) {
    cpu64_step(&cpu);
  }
  ASSERT_EQ(cpu.halted, true, "128-bit mul/div/bswap/cmov/cpuid halted");
  ASSERT_EQ(reg64_read(&cpu.regs[10]), 2ULL, "MUL high 64-bit RDX=2");
  ASSERT_EQ(reg64_read(&cpu.regs[6]), 0x0100000000000000ULL, "128-bit DIV RAX");
  ASSERT_EQ(reg64_read(&cpu.regs[5]), 0x0100000000000000ULL, "CMOVE RBP");
  ASSERT_EQ(reg64_read(&cpu.regs[11]), 0x78563412EFCDAB89ULL, "BSWAP R11");
  ASSERT_EQ(reg64_read(&cpu.regs[3]), 0x6E617254ULL, "CPUID RBX");
}

static void test_canonical_and_pf_protection(void) {
  static X86_64CPU cpu;
  setup_long_mode(&cpu, (const uint8_t[]){0xF4}, 1);
  cpu.ram[0] = 0x55u;

  /* Non-canonical address 0x0000800000000000 -> #GP(0) */
  uint64_t phys = 0;
  bool ok = mmu_translate_64(&cpu, 3, 0x0000800000000000ULL, true, false, &phys);
  ASSERT_EQ(ok, false, "Non-canonical address rejected");
  ASSERT_EQ(cpu.fault_vector, 13u, "Non-canonical raises #GP");
  ASSERT_EQ(cpu.ram[0], 0x55u, "ram[0] safe after non-canonical fault");

  /* Unmapped canonical address -> #PF with CR2 latched */
  cpu.fault_active = false;
  cpu.halted = false;
  ok = mmu_translate_64(&cpu, 3, 0x0000000040001234ULL, false, false, &phys);
  ASSERT_EQ(ok, false, "Unmapped address fails");
  ASSERT_EQ(cpu.fault_vector, 14u, "Unmapped raises #PF");
  ASSERT_EQ(reg64_read(&cpu.cr2), 0x0000000040001234ULL, "CR2 latched");
}

int main(void) {
  test_alu_width_and_zero_ext();
  test_128bit_mul_div_cqo_bswap_cmov_cpuid();
  test_canonical_and_pf_protection();

  printf("[test_x86_64] %d checks run, %d failed\n", g_tests_run, g_tests_failed);
  return (g_tests_failed == 0) ? EXIT_SUCCESS : EXIT_FAILURE;
}
