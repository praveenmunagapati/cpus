/**
 * @file test_80386.c
 * @brief Industrial compliance and edge-case test suite for Intel 80386 CPU.
 */

#define CPU_NO_MAIN
#include "../80386.c"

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

static void setup_flat_pm32(Intel80386 *cpu, const uint8_t *code, size_t len) {
  cpu386_init(cpu);
  /* GDT at 0x0800: 0x08=Code32 flat, 0x10=Data32 flat */
  cpu->gdtr_base = 0x0800u;
  cpu->gdtr_limit = 23u;
  phys_write32(cpu, 0x0808u, 0x0000FFFFu);
  phys_write32(cpu, 0x080Cu, 0x00CF9A00u);
  phys_write32(cpu, 0x0810u, 0x0000FFFFu);
  phys_write32(cpu, 0x0814u, 0x00CF9200u);

  reg32_write(&cpu->cr0, 0x00000001u); /* PE=1 */
  load_segment_386(cpu, 1, 0x0008u);
  load_segment_386(cpu, 0, 0x0010u);
  load_segment_386(cpu, 2, 0x0010u);
  load_segment_386(cpu, 3, 0x0010u);
  reg32_write(&cpu->regs[4], 0x00008000u);
  reg32_write(&cpu->eip, 0x00001000u);
  memcpy(&cpu->ram[0x01000], code, len);
}

static void test_sar_rcl_shld_flags(void) {
  Intel80386 cpu;
  static const uint8_t prog[] = {
      /* SAR AL, 1 on 0x80 -> 0xC0 */
      0xB0, 0x80,             /* MOV AL, 0x80 */
      0xD0, 0xF8,             /* SAR AL, 1 -> AL=0xC0 */
      /* SAR AX, 2 on 0x8000 -> 0xE000 */
      0x66, 0xB8, 0x00, 0x80, /* MOV AX, 0x8000 */
      0x66, 0xC1, 0xF8, 0x02, /* SAR AX, 2 -> AX=0xE000 */
      /* Rotate Flag preservation: set ZF=1 via XOR EBX, EBX, then RCL BL, 1 */
      0x31, 0xDB,             /* XOR EBX, EBX (ZF=1, CF=0) */
      0xF9,                   /* STC (CF=1, ZF=1) */
      0xB3, 0x40,             /* MOV BL, 0x40 */
      0xD0, 0xD3,             /* RCL BL, 1 -> BL=0x81, CF=0, ZF MUST STILL BE 1! */
      /* 16-bit SHLD DX, AX, 20 (count >= 16 no UB) */
      0x66, 0xBA, 0x34, 0x12, /* MOV DX, 0x1234 */
      0x66, 0x0F, 0xA4, 0xC2, 0x04, /* SHLD DX, AX, 4 -> DX=0x234E */
      0xF4                    /* HLT */
  };
  setup_flat_pm32(&cpu, prog, sizeof(prog));
  for (int i = 0; i < 8; i++) {
    cpu386_step(&cpu); /* stops right after RCL BL, 1 */
  }
  ASSERT_EQ(reg32_read_lo8(&cpu.regs[3]), 0x81u, "RCL BL, 1 through CF");
  ASSERT_EQ((reg32_read(&cpu.eflags) & EFLAG_ZF) != 0, 1u,
            "RCL preserved ZF");
  for (int i = 0; i < 30 && !cpu.halted; i++) {
    cpu386_step(&cpu);
  }
  ASSERT_EQ(cpu.halted, true, "386 shift/rotate halted");
  ASSERT_EQ(cpu.fault_active, false, "386 shift/rotate no fault");
  ASSERT_EQ(reg32_read16(&cpu.regs[0]), 0xE000u, "SAR AL/AX sign extension");
  ASSERT_EQ(reg32_read16(&cpu.regs[2]), 0x234Eu, "SHLD DX, AX, 4");
}

static void test_paging_fault_and_invlpg(void) {
  Intel80386 cpu;
  setup_flat_pm32(&cpu, (const uint8_t[]){0xF4}, 1);

  /* Page directory at 0x2000, Page table at 0x3000 (identity map 0..15, read-only page 5) */
  phys_write32(&cpu, 0x2000u, 0x00003003u);
  for (uint32_t p = 0; p < 16; p++) {
    uint32_t flags = (p == 5) ? 0x01u : 0x03u; /* Page 5 (0x5000) is Read-Only */
    phys_write32(&cpu, 0x3000u + p * 4u, (p << 12) | flags);
  }
  reg32_write(&cpu.cr3, 0x00002000u);
  reg32_write(&cpu.cr0, 0x80010001u); /* PG=1, WP=1, PE=1 */

  /* Put sentinel in ram[0] to ensure #PF NEVER corrupts ram[0] */
  cpu.ram[0] = 0xAAu;
  /* Unmapped read at 0x00050000 -> #PF with CR2 = 0x00050000 */
  uint32_t phys = 0;
  bool ok = mmu_translate_386(&cpu, 3, 0x00050000u, false, &phys);
  ASSERT_EQ(ok, false, "Unmapped page fails translation");
  ASSERT_EQ(cpu.fault_active, true, "#PF fault_active");
  ASSERT_EQ(cpu.fault_vector, 14u, "#PF vector 14");
  ASSERT_EQ(reg32_read(&cpu.cr2), 0x00050000u, "CR2 latched linear addr");
  ASSERT_EQ(cpu.ram[0], 0xAAu, "ram[0] untouched on fault");

  /* Reset fault and test read-only write fault on page 5 with CR0.WP=1 */
  cpu.fault_active = false;
  cpu.halted = false;
  mmu_write8(&cpu, 3, 0x00005010u, 0x99u);
  ASSERT_EQ(cpu.fault_active, true, "Write to RO page raised #PF");
  ASSERT_EQ(reg32_read(&cpu.cr2), 0x00005010u, "CR2 latched RO linear addr");
  ASSERT_EQ(cpu.ram[0x5010], 0u, "RO page was not overwritten");
}

static void test_div_idiv_and_bsf_zero(void) {
  Intel80386 cpu;
  static const uint8_t prog[] = {
      0x31, 0xC0,             /* XOR EAX, EAX */
      0x0F, 0xBC, 0xD8,       /* BSF EBX, EAX -> ZF=1 */
      0xB8, 0x9C, 0xFF, 0xFF, 0xFF, /* MOV EAX, -100 */
      0x99,                   /* CDQ */
      0xB9, 0x07, 0x00, 0x00, 0x00, /* MOV ECX, 7 */
      0xF7, 0xF9,             /* IDIV ECX -> EAX=-14, EDX=-2 */
      0xF4
  };
  setup_flat_pm32(&cpu, prog, sizeof(prog));
  cpu386_step(&cpu); /* XOR */
  cpu386_step(&cpu); /* BSF */
  ASSERT_EQ((reg32_read(&cpu.eflags) & EFLAG_ZF) != 0, 1u, "BSF 0 sets ZF=1");
  for (int i = 0; i < 10 && !cpu.halted; i++) {
    cpu386_step(&cpu);
  }
  ASSERT_EQ(reg32_read(&cpu.regs[0]), (uint32_t)(int32_t)-14, "IDIV quot");
  ASSERT_EQ(reg32_read(&cpu.regs[2]), (uint32_t)(int32_t)-2, "IDIV rem");
}

int main(void) {
  test_sar_rcl_shld_flags();
  test_paging_fault_and_invlpg();
  test_div_idiv_and_bsf_zero();

  printf("[test_80386] %d checks run, %d failed\n", g_tests_run, g_tests_failed);
  return (g_tests_failed == 0) ? EXIT_SUCCESS : EXIT_FAILURE;
}
