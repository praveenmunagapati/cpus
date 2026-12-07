/**
 * @file 80386.c
 * @brief Transistor-to-MMU-to-Microcode Intel 80386 32-Bit Microprocessor Simulator.
 *
 * Implements a complete bottom-up hardware simulation:
 *   - Layer 1 & 2: Switch-level PMOS/NMOS MOSFETs and CMOS gates (via include/silicon.h)
 *   - Layer 3: 32-bit ripple-carry adder, width-aware logarithmic barrel shifters,
 *              and spec-exact 8/16/32-bit ALU with EFLAGS
 *   - Layer 4: Master-slave D-Flip-Flops -> 32-bit hierarchical register file
 *   - Layer 5: 80386 MMU: GDT/LDT protected-mode segmentation, 2-level paging,
 *              32-entry TLB, and #PF/#GP/#DE/#UD IDT fault dispatch
 *   - Layer 6: 80386 32-bit Microcode Engine, SIB addressing, and 0x0F extensions
 */

#include "include/silicon.h"

#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/* ============================================================================
 * LAYER 3: 32-BIT COMBINATIONAL LOGIC, BARREL SHIFTERS & 80386 ALU
 * ============================================================================
 */

typedef struct {
  Wire b[32];
} Word32;

static inline Word32 word32_from_u32(uint32_t val) {
  Word32 w;
  for (int i = 0; i < 32; i++) {
    w.b[i] = ((val >> i) & 1u) ? HIGH : LOW;
  }
  return w;
}

static inline uint32_t word32_to_u32(Word32 w) {
  uint32_t val = 0;
  for (int i = 0; i < 32; i++) {
    if (w.b[i] == HIGH) {
      val |= (1u << i);
    }
  }
  return val;
}

static inline Word32 adder_32bit(Word32 a, Word32 b, Wire cin,
                                 Wire carries[32]) {
  Word32 sum;
  Wire c = cin;
  for (int i = 0; i < 32; i++) {
    full_adder(a.b[i], b.b[i], c, &sum.b[i], &c);
    carries[i] = c;
  }
  return sum;
}

/** 32-bit Logarithmic Multiplexer Left Shifter (0..31 bits). */
static inline Word32 barrel_shifter_left_32bit(Word32 in, uint8_t shift_amt) {
  Word32 stage = in;
  for (int s = 0; s < 5; s++) {
    int step = 1 << s;
    Wire sel = (((unsigned)shift_amt >> s) & 1u) ? HIGH : LOW;
    Word32 next;
    for (int i = 0; i < 32; i++) {
      Wire shifted_bit = (i >= step) ? stage.b[i - step] : LOW;
      next.b[i] = gate_mux2(stage.b[i], shifted_bit, sel);
    }
    stage = next;
  }
  return stage;
}

/**
 * @brief Width-aware 32-bit Logarithmic Multiplexer Right Shifter.
 * Bits >= width_bits are filled with fill_bit so 8-bit and 16-bit SAR/SHR
 * never pull zeroes from unmasked upper lanes into the active sign position.
 */
static inline Word32 barrel_shifter_right_32bit(Word32 in, uint8_t shift_amt,
                                                Wire fill_bit, int width_bits) {
  Word32 stage = in;
  for (int i = width_bits; i < 32; i++) {
    stage.b[i] = fill_bit;
  }
  for (int s = 0; s < 5; s++) {
    int step = 1 << s;
    Wire sel = (((unsigned)shift_amt >> s) & 1u) ? HIGH : LOW;
    Word32 next;
    for (int i = 0; i < width_bits; i++) {
      Wire shifted_bit =
          (i + step < width_bits) ? stage.b[i + step] : fill_bit;
      next.b[i] = gate_mux2(stage.b[i], shifted_bit, sel);
    }
    for (int i = width_bits; i < 32; i++) {
      next.b[i] = LOW;
    }
    stage = next;
  }
  return stage;
}

/** 32-bit Logarithmic Multiplexer Rotate Shifter (ROL / ROR across width_bits). */
static inline Word32 barrel_shifter_rot_32bit(Word32 in, uint8_t shift_amt,
                                              bool dir_right, int width_bits) {
  Word32 stage = in;
  if (width_bits <= 0) {
    width_bits = 32;
  }
  uint8_t amt = (uint8_t)(shift_amt & (uint8_t)(width_bits - 1));
  for (int s = 0; s < 5; s++) {
    int step = 1 << s;
    Wire sel = (((unsigned)amt >> s) & 1u) ? HIGH : LOW;
    Word32 next;
    for (int i = 0; i < width_bits; i++) {
      int src_idx = dir_right ? ((i + step) % width_bits)
                              : ((i - step + width_bits) % width_bits);
      next.b[i] = gate_mux2(stage.b[i], stage.b[src_idx], sel);
    }
    for (int i = width_bits; i < 32; i++) {
      next.b[i] = LOW;
    }
    stage = next;
  }
  return stage;
}

/* 80386 EFLAGS Bit Definitions */
#define EFLAG_CF (1u << 0)
#define EFLAG_PF (1u << 2)
#define EFLAG_AF (1u << 4)
#define EFLAG_ZF (1u << 6)
#define EFLAG_SF (1u << 7)
#define EFLAG_TF (1u << 8)
#define EFLAG_IF (1u << 9)
#define EFLAG_DF (1u << 10)
#define EFLAG_OF (1u << 11)
#define EFLAG_NT (1u << 14)
#define EFLAG_RF (1u << 16)
#define EFLAG_VM (1u << 17)

static inline uint32_t sanitize_386_eflags(uint32_t f) {
  return (f & 0x00037FD5u) | 0x00000002u;
}

static inline uint32_t set_eflag_bit(uint32_t f, uint32_t mask, bool cond) {
  return cond ? (f | mask) : (f & ~mask);
}

static inline Wire parity_even_low8(Word32 w) {
  Wire x01 = gate_xor(w.b[0], w.b[1]);
  Wire x23 = gate_xor(w.b[2], w.b[3]);
  Wire x45 = gate_xor(w.b[4], w.b[5]);
  Wire x67 = gate_xor(w.b[6], w.b[7]);
  return gate_xnor(gate_xor(x01, x23), gate_xor(x45, x67));
}

static inline Wire zero_detect_32(Word32 w, int width_bits) {
  Wire acc = LOW;
  for (int i = 0; i < width_bits; i++) {
    acc = gate_or(acc, w.b[i]);
  }
  return gate_not(acc);
}

typedef enum {
  ALU386_NONE = 0,
  ALU386_ADD,
  ALU386_OR,
  ALU386_ADC,
  ALU386_SBB,
  ALU386_AND,
  ALU386_SUB,
  ALU386_XOR,
  ALU386_CMP,
  ALU386_INC,
  ALU386_DEC,
  ALU386_NOT,
  ALU386_NEG,
  ALU386_SHL,
  ALU386_SHR,
  ALU386_SAR,
  ALU386_ROL,
  ALU386_ROR,
  ALU386_RCL,
  ALU386_RCR,
  ALU386_TEST
} Alu386Op;

/**
 * @brief Spec-Exact Intel 80386 8/16/32-Bit Transistor ALU (Computes SIGMA & EFLAGS).
 */
static Word32 alu_386_execute(Alu386Op op, Word32 a, Word32 b, int width_bits,
                              uint32_t *eflags, bool update_flags) {
  Word32 sigma = word32_from_u32(0);
  Wire carries[32] = {LOW};
  int msb = width_bits - 1;

  Wire cf_in = ((*eflags) & EFLAG_CF) ? HIGH : LOW;
  Wire new_cf = cf_in;
  Wire new_af = ((*eflags) & EFLAG_AF) ? HIGH : LOW;
  Wire new_of = ((*eflags) & EFLAG_OF) ? HIGH : LOW;
  bool preserve_cf = false;
  bool is_logical = false;
  bool is_rotate = false;
  bool is_shift = false;

  switch (op) {
  case ALU386_ADD:
    sigma = adder_32bit(a, b, LOW, carries);
    new_cf = carries[msb];
    new_af = carries[3];
    new_of = gate_xor(carries[msb - 1], carries[msb]);
    break;

  case ALU386_ADC:
    sigma = adder_32bit(a, b, cf_in, carries);
    new_cf = carries[msb];
    new_af = carries[3];
    new_of = gate_xor(carries[msb - 1], carries[msb]);
    break;

  case ALU386_SUB:
  case ALU386_CMP: {
    Word32 inv_b;
    for (int i = 0; i < 32; i++) {
      inv_b.b[i] = gate_not(b.b[i]);
    }
    sigma = adder_32bit(a, inv_b, HIGH, carries);
    new_cf = gate_not(carries[msb]);
    new_af = gate_not(carries[3]);
    new_of = gate_xor(carries[msb - 1], carries[msb]);
    break;
  }

  case ALU386_SBB: {
    Word32 inv_b;
    for (int i = 0; i < 32; i++) {
      inv_b.b[i] = gate_not(b.b[i]);
    }
    sigma = adder_32bit(a, inv_b, gate_not(cf_in), carries);
    new_cf = gate_not(carries[msb]);
    new_af = gate_not(carries[3]);
    new_of = gate_xor(carries[msb - 1], carries[msb]);
    break;
  }

  case ALU386_INC:
    sigma = adder_32bit(a, word32_from_u32(1), LOW, carries);
    new_af = carries[3];
    new_of = gate_xor(carries[msb - 1], carries[msb]);
    preserve_cf = true;
    break;

  case ALU386_DEC:
    sigma = adder_32bit(a, word32_from_u32(0xFFFFFFFFu), LOW, carries);
    new_af = gate_not(carries[3]);
    new_of = gate_xor(carries[msb - 1], carries[msb]);
    preserve_cf = true;
    break;

  case ALU386_NEG: {
    Word32 inv_a;
    for (int i = 0; i < 32; i++) {
      inv_a.b[i] = gate_not(a.b[i]);
    }
    sigma = adder_32bit(word32_from_u32(0), inv_a, HIGH, carries);
    new_cf = gate_not(zero_detect_32(a, width_bits));
    new_af = gate_not(carries[3]);
    new_of = gate_xor(carries[msb - 1], carries[msb]);
    break;
  }

  case ALU386_NOT:
    for (int i = 0; i < 32; i++) {
      sigma.b[i] = gate_not(a.b[i]);
    }
    update_flags = false;
    break;

  case ALU386_AND:
  case ALU386_TEST:
    for (int i = 0; i < 32; i++) {
      sigma.b[i] = gate_and(a.b[i], b.b[i]);
    }
    is_logical = true;
    break;

  case ALU386_OR:
    for (int i = 0; i < 32; i++) {
      sigma.b[i] = gate_or(a.b[i], b.b[i]);
    }
    is_logical = true;
    break;

  case ALU386_XOR:
    for (int i = 0; i < 32; i++) {
      sigma.b[i] = gate_xor(a.b[i], b.b[i]);
    }
    is_logical = true;
    break;

  case ALU386_SHL: {
    uint8_t cnt = (uint8_t)(word32_to_u32(b) & 0x1Fu);
    if (cnt == 0) {
      sigma = a;
      update_flags = false;
    } else {
      sigma = barrel_shifter_left_32bit(a, cnt);
      new_cf = (cnt <= (uint8_t)width_bits) ? a.b[width_bits - (int)cnt] : LOW;
      new_of = gate_xor(sigma.b[msb], new_cf);
      is_shift = true;
    }
    break;
  }

  case ALU386_SHR: {
    uint8_t cnt = (uint8_t)(word32_to_u32(b) & 0x1Fu);
    if (cnt == 0) {
      sigma = a;
      update_flags = false;
    } else {
      sigma = barrel_shifter_right_32bit(a, cnt, LOW, width_bits);
      new_cf = (cnt <= (uint8_t)width_bits) ? a.b[(int)cnt - 1] : LOW;
      new_of = a.b[msb];
      is_shift = true;
    }
    break;
  }

  case ALU386_SAR: {
    uint8_t cnt = (uint8_t)(word32_to_u32(b) & 0x1Fu);
    if (cnt == 0) {
      sigma = a;
      update_flags = false;
    } else {
      Wire sign_in = a.b[msb];
      sigma = barrel_shifter_right_32bit(a, cnt, sign_in, width_bits);
      new_cf = (cnt <= (uint8_t)width_bits) ? a.b[(int)cnt - 1] : sign_in;
      new_of = LOW;
      is_shift = true;
    }
    break;
  }

  case ALU386_ROL: {
    uint8_t raw_cnt = (uint8_t)(word32_to_u32(b) & 0x1Fu);
    if (raw_cnt == 0) {
      sigma = a;
      update_flags = false;
    } else {
      sigma = barrel_shifter_rot_32bit(a, raw_cnt, false, width_bits);
      new_cf = sigma.b[0];
      new_of = gate_xor(sigma.b[msb], new_cf);
      is_rotate = true;
    }
    break;
  }

  case ALU386_ROR: {
    uint8_t raw_cnt = (uint8_t)(word32_to_u32(b) & 0x1Fu);
    if (raw_cnt == 0) {
      sigma = a;
      update_flags = false;
    } else {
      sigma = barrel_shifter_rot_32bit(a, raw_cnt, true, width_bits);
      new_cf = sigma.b[msb];
      new_of = gate_xor(sigma.b[msb], sigma.b[msb - 1]);
      is_rotate = true;
    }
    break;
  }

  case ALU386_RCL: {
    uint8_t raw_cnt = (uint8_t)(word32_to_u32(b) & 0x1Fu);
    if (raw_cnt == 0) {
      sigma = a;
      update_flags = false;
    } else {
      uint8_t steps = (uint8_t)(raw_cnt % (uint8_t)(width_bits + 1));
      Word32 cur = a;
      Wire c = cf_in;
      for (uint8_t k = 0; k < steps; k++) {
        Wire top = cur.b[msb];
        for (int i = msb; i >= 1; i--) {
          cur.b[i] = cur.b[i - 1];
        }
        cur.b[0] = c;
        c = top;
      }
      sigma = cur;
      new_cf = c;
      new_of = gate_xor(sigma.b[msb], new_cf);
      is_rotate = true;
    }
    break;
  }

  case ALU386_RCR: {
    uint8_t raw_cnt = (uint8_t)(word32_to_u32(b) & 0x1Fu);
    if (raw_cnt == 0) {
      sigma = a;
      update_flags = false;
    } else {
      uint8_t steps = (uint8_t)(raw_cnt % (uint8_t)(width_bits + 1));
      Word32 cur = a;
      Wire c = cf_in;
      for (uint8_t k = 0; k < steps; k++) {
        Wire bot = cur.b[0];
        for (int i = 0; i < msb; i++) {
          cur.b[i] = cur.b[i + 1];
        }
        cur.b[msb] = c;
        c = bot;
      }
      sigma = cur;
      new_cf = c;
      new_of = gate_xor(sigma.b[msb], sigma.b[msb - 1]);
      is_rotate = true;
    }
    break;
  }

  default:
    sigma = a;
    break;
  }

  for (int i = width_bits; i < 32; i++) {
    sigma.b[i] = LOW;
  }

  if (update_flags) {
    uint32_t f = *eflags;
    if (is_rotate) {
      /* 80386 rotates ONLY update CF and OF; SF/ZF/AF/PF are preserved. */
      f = set_eflag_bit(f, EFLAG_CF, new_cf == HIGH);
      f = set_eflag_bit(f, EFLAG_OF, new_of == HIGH);
    } else {
      if (is_logical) {
        new_cf = LOW;
        new_of = LOW;
        new_af = LOW;
      }
      Wire zf = zero_detect_32(sigma, width_bits);
      Wire sf = sigma.b[msb];
      Wire pf = parity_even_low8(sigma);

      if (!preserve_cf) {
        f = set_eflag_bit(f, EFLAG_CF, new_cf == HIGH);
      }
      f = set_eflag_bit(f, EFLAG_PF, pf == HIGH);
      if (!is_shift) {
        f = set_eflag_bit(f, EFLAG_AF, new_af == HIGH);
      }
      f = set_eflag_bit(f, EFLAG_ZF, zf == HIGH);
      f = set_eflag_bit(f, EFLAG_SF, sf == HIGH);
      f = set_eflag_bit(f, EFLAG_OF, new_of == HIGH);
    }
    *eflags = sanitize_386_eflags(f);
  }

  return sigma;
}

/* ============================================================================
 * LAYER 4: 32-BIT TRANSISTOR-BACKED REGISTER FILE
 * ============================================================================
 */

typedef struct {
  DFF bit[32];
} Reg32;

static inline void reg32_init(Reg32 *r) {
  for (int i = 0; i < 32; i++) {
    dff_init(&r->bit[i]);
  }
}

static inline void reg32_write_word(Reg32 *r, Word32 w) {
  for (int i = 0; i < 32; i++) {
    dff_write(&r->bit[i], w.b[i]);
  }
}

static inline Word32 reg32_read_word(const Reg32 *r) {
  Word32 w;
  for (int i = 0; i < 32; i++) {
    w.b[i] = dff_read(&r->bit[i]);
  }
  return w;
}

static inline void reg32_write(Reg32 *r, uint32_t val) {
  reg32_write_word(r, word32_from_u32(val));
}

static inline uint32_t reg32_read(const Reg32 *r) {
  return word32_to_u32(reg32_read_word(r));
}

static inline void reg32_write16(Reg32 *r, uint16_t val) {
  for (int i = 0; i < 16; i++) {
    dff_write(&r->bit[i], (((unsigned)val >> i) & 1u) ? HIGH : LOW);
  }
}

static inline uint16_t reg32_read16(const Reg32 *r) {
  uint16_t v = 0;
  for (int i = 0; i < 16; i++) {
    if (dff_read(&r->bit[i]) == HIGH) {
      v = (uint16_t)(v | (uint16_t)(1u << i));
    }
  }
  return v;
}

static inline void reg32_write_lo8(Reg32 *r, uint8_t val) {
  for (int i = 0; i < 8; i++) {
    dff_write(&r->bit[i], (((unsigned)val >> i) & 1u) ? HIGH : LOW);
  }
}

static inline void reg32_write_hi8(Reg32 *r, uint8_t val) {
  for (int i = 0; i < 8; i++) {
    dff_write(&r->bit[i + 8], (((unsigned)val >> i) & 1u) ? HIGH : LOW);
  }
}

static inline uint8_t reg32_read_lo8(const Reg32 *r) {
  uint8_t v = 0;
  for (int i = 0; i < 8; i++) {
    if (dff_read(&r->bit[i]) == HIGH) {
      v = (uint8_t)(v | (uint8_t)(1u << i));
    }
  }
  return v;
}

static inline uint8_t reg32_read_hi8(const Reg32 *r) {
  uint8_t v = 0;
  for (int i = 0; i < 8; i++) {
    if (dff_read(&r->bit[i + 8]) == HIGH) {
      v = (uint8_t)(v | (uint8_t)(1u << i));
    }
  }
  return v;
}

/* ============================================================================
 * LAYER 5 & 6: 80386 SEGMENTATION, 2-LEVEL PAGING MMU, TLB & MICROCODE
 * ============================================================================
 */

typedef struct {
  uint16_t selector;
  uint32_t base;
  uint32_t limit;
  uint8_t access;
  bool d_bit;
  bool g_bit;
} SegDescCache;

typedef struct {
  bool valid;
  bool writable;
  uint32_t vpn;
  uint32_t ppn;
  uint32_t pde_phys;
  uint32_t pte_phys;
} TLBEntry;

typedef enum {
  MB386_NONE = 0,
  MB386_EAX,
  MB386_ECX,
  MB386_EDX,
  MB386_EBX,
  MB386_ESP,
  MB386_EBP,
  MB386_ESI,
  MB386_EDI,
  MB386_EIP,
  MB386_EFLAGS,
  MB386_R,
  MB386_M,
  MB386_TMPa,
  MB386_TMPb,
  MB386_TMPc,
  MB386_SIGMA,
  MB386_IND,
  MB386_OPR,
  MB386_IMM,
  MB386_IMM_SXT,
  MB386_STEP_SZ
} MicroBus386;

typedef enum {
  MACT386_NONE = 0,
  MACT386_ALU,
  MACT386_MEM_WRITE_M,
  MACT386_MEM_PUSH,
  MACT386_MEM_POP,
  MACT386_MEM_READ
} MicroAct386;

typedef struct {
  MicroBus386 src;
  MicroBus386 dst;
  MicroAct386 act;
  Alu386Op alu_op;
  bool use_xi;
  bool update_flags;
  bool rni;
  const char *comment;
} MicroInstr386;

enum {
  MC386_ALU_RM_R = 0x00,
  MC386_ALU_R_RM = 0x04,
  MC386_CMP_RM_R = 0x08,
  MC386_CMP_R_RM = 0x0C,
  MC386_ALU_ACC_IMM = 0x10,
  MC386_CMP_ACC_IMM = 0x14,
  MC386_GRP1_RM_IMM = 0x18,
  MC386_GRP1_CMP_IMM = 0x1C,
  MC386_MOV_RM_R = 0x20,
  MC386_MOV_R_RM = 0x24,
  MC386_MOV_R_IMM = 0x28,
  MC386_MOV_RM_IMM = 0x2C,
  MC386_INC_R = 0x30,
  MC386_DEC_R = 0x34,
  MC386_PUSH_R = 0x38,
  MC386_POP_R = 0x40,
  MC386_LEA_R_M = 0x48,
  MC386_CALL_REL = 0x50,
  MC386_RET_NEAR = 0x58,
  MC386_JMP_REL = 0x60,
  MC386_XCHG_R_RM = 0x68,
  MC386_XCHG_EAX_R = 0x70,
  MC386_TEST_RM_R = 0x78,
  MC386_TEST_ACC_IMM = 0x80,
  MC386_NOT_RM = 0x88,
  MC386_NEG_RM = 0x90,
  MC386_SHL_RM = 0x98,
  MC386_SHR_RM = 0xA0,
  MC386_SAR_RM = 0xA8,
  MC386_PUSH_IMM = 0xB0,
  MC386_PUSH_MEM = 0xB8,
  MC386_POP_MEM = 0xC0,
  MC386_MOV_ACC_MEM = 0xC8,
  MC386_MOV_MEM_ACC = 0xD0,
  MC386_ROL_RM = 0xD8,
  MC386_ROR_RM = 0xE0,
  MC386_RCL_RM = 0xE8,
  MC386_RCR_RM = 0xF0
};

#define PHYS_RAM_SIZE_386 (1024u * 1024u)

typedef struct {
  Reg32 regs[8];
  Reg32 eip;
  Reg32 eflags;

  SegDescCache segs[6];

  Reg32 cr0;
  Reg32 cr2;
  Reg32 cr3;
  uint32_t gdtr_base;
  uint16_t gdtr_limit;
  uint32_t idtr_base;
  uint16_t idtr_limit;
  uint32_t ldtr_base;
  uint16_t ldtr_limit;
  uint32_t tr_base;
  uint16_t tr_limit;

  Reg32 tmp_a;
  Reg32 tmp_b;
  Reg32 tmp_c;
  Reg32 sigma;
  Reg32 ind;
  Reg32 opr;

  TLBEntry tlb[32];
  uint64_t tlb_hits;
  uint64_t page_walks;
  uint32_t last_linear_addr;
  uint32_t last_phys_addr;

  MicroInstr386 mc_rom[256];
  uint16_t mc_pc;
  int op_bits;
  int addr_bits;
  int seg_override;
  int default_seg;
  uint8_t rep_prefix;
  uint8_t modrm, mod, reg_field, rm_field;
  bool s_bit;
  Alu386Op xi_alu_op;

  bool halted;
  bool fault_active;
  uint8_t fault_vector;
  uint32_t fault_error_code;
  bool trace_mc;
  uint64_t macro_instructions;
  uint64_t micro_cycles;
  uint64_t transistor_switches;
  uint8_t ram[PHYS_RAM_SIZE_386];
} Intel80386;

static void tlb_flush(Intel80386 *cpu) {
  memset(cpu->tlb, 0, sizeof(cpu->tlb));
}

static void tlb_invalidate_page(Intel80386 *cpu, uint32_t linear_addr) {
  uint32_t vpn = linear_addr >> 12;
  uint32_t tlb_idx = vpn & 31u;
  if (cpu->tlb[tlb_idx].valid && cpu->tlb[tlb_idx].vpn == vpn) {
    cpu->tlb[tlb_idx].valid = false;
  }
}

static uint32_t phys_read32(const Intel80386 *cpu, uint32_t phys) {
  phys &= (PHYS_RAM_SIZE_386 - 1u);
  return (uint32_t)cpu->ram[phys] |
         ((uint32_t)cpu->ram[(phys + 1u) & (PHYS_RAM_SIZE_386 - 1u)] << 8) |
         ((uint32_t)cpu->ram[(phys + 2u) & (PHYS_RAM_SIZE_386 - 1u)] << 16) |
         ((uint32_t)cpu->ram[(phys + 3u) & (PHYS_RAM_SIZE_386 - 1u)] << 24);
}

static void phys_write32(Intel80386 *cpu, uint32_t phys, uint32_t val) {
  phys &= (PHYS_RAM_SIZE_386 - 1u);
  cpu->ram[(phys + 0u) & (PHYS_RAM_SIZE_386 - 1u)] = (uint8_t)(val & 0xFFu);
  cpu->ram[(phys + 1u) & (PHYS_RAM_SIZE_386 - 1u)] =
      (uint8_t)((val >> 8) & 0xFFu);
  cpu->ram[(phys + 2u) & (PHYS_RAM_SIZE_386 - 1u)] =
      (uint8_t)((val >> 16) & 0xFFu);
  cpu->ram[(phys + 3u) & (PHYS_RAM_SIZE_386 - 1u)] =
      (uint8_t)((val >> 24) & 0xFFu);
}

static void cpu386_record_fault(Intel80386 *cpu, uint8_t vec, uint32_t err) {
  cpu->fault_active = true;
  cpu->fault_vector = vec;
  cpu->fault_error_code = err;
  cpu->halted = true;
}

static bool mmu_translate_386(Intel80386 *cpu, int seg_idx, uint32_t offset,
                              bool is_write, uint32_t *phys_out) {
  uint32_t cr0 = reg32_read(&cpu->cr0);
  if ((cr0 & 1u) != 0 && offset > cpu->segs[seg_idx].limit) {
    cpu386_record_fault(cpu, 13u, 0u); /* #GP */
    return false;
  }

  Wire carries[32];
  Word32 base_w = word32_from_u32(cpu->segs[seg_idx].base);
  Word32 off_w = word32_from_u32(offset);
  uint32_t linear = word32_to_u32(adder_32bit(base_w, off_w, LOW, carries));
  cpu->last_linear_addr = linear;

  if ((cr0 & 0x80000000u) == 0) {
    cpu->last_phys_addr = linear & (PHYS_RAM_SIZE_386 - 1u);
    *phys_out = cpu->last_phys_addr;
    return true;
  }

  uint32_t vpn = linear >> 12;
  uint32_t page_off = linear & 0xFFFu;
  uint32_t tlb_idx = vpn & 31u;

  if (cpu->tlb[tlb_idx].valid && cpu->tlb[tlb_idx].vpn == vpn) {
    if (is_write && !cpu->tlb[tlb_idx].writable && (cr0 & (1u << 16))) {
      reg32_write(&cpu->cr2, linear);
      cpu386_record_fault(cpu, 14u, 3u); /* #PF P=1 W=1 */
      return false;
    }
    cpu->tlb_hits++;
    if (is_write) {
      uint32_t pte = phys_read32(cpu, cpu->tlb[tlb_idx].pte_phys);
      phys_write32(cpu, cpu->tlb[tlb_idx].pte_phys, pte | 0x40u);
    }
    uint32_t phys = (cpu->tlb[tlb_idx].ppn << 12) | page_off;
    cpu->last_phys_addr = phys;
    *phys_out = phys;
    return true;
  }

  cpu->page_walks++;
  uint32_t pdbr = reg32_read(&cpu->cr3) & 0xFFFFF000u;
  uint32_t dir_idx = (linear >> 22) & 0x3FFu;
  uint32_t tbl_idx = (linear >> 12) & 0x3FFu;

  uint32_t pde_phys = pdbr + (dir_idx * 4u);
  uint32_t pde = phys_read32(cpu, pde_phys);
  if ((pde & 1u) == 0) {
    reg32_write(&cpu->cr2, linear);
    cpu386_record_fault(cpu, 14u, is_write ? 2u : 0u);
    return false;
  }
  phys_write32(cpu, pde_phys, pde | 0x20u);

  uint32_t pt_base = pde & 0xFFFFF000u;
  uint32_t pte_phys = pt_base + (tbl_idx * 4u);
  uint32_t pte = phys_read32(cpu, pte_phys);
  if ((pte & 1u) == 0) {
    reg32_write(&cpu->cr2, linear);
    cpu386_record_fault(cpu, 14u, is_write ? 2u : 0u);
    return false;
  }

  bool writable = ((pde & 2u) != 0) && ((pte & 2u) != 0);
  if (is_write && !writable && (cr0 & (1u << 16))) {
    reg32_write(&cpu->cr2, linear);
    cpu386_record_fault(cpu, 14u, 3u);
    return false;
  }

  pte |= 0x20u | (is_write ? 0x40u : 0x00u);
  phys_write32(cpu, pte_phys, pte);

  uint32_t ppn = pte >> 12;
  cpu->tlb[tlb_idx] =
      (TLBEntry){true, writable, vpn, ppn, pde_phys, pte_phys};

  uint32_t phys = (ppn << 12) | page_off;
  cpu->last_phys_addr = phys;
  *phys_out = phys;
  return true;
}

static void load_segment_386(Intel80386 *cpu, int seg_idx, uint16_t selector) {
  SegDescCache *sc = &cpu->segs[seg_idx];
  sc->selector = selector;

  if ((reg32_read(&cpu->cr0) & 1u) == 0) {
    sc->base = (uint32_t)selector << 4;
    sc->limit = 0xFFFFu;
    sc->access = 0x92u;
    sc->d_bit = false;
    sc->g_bit = false;
  } else {
    if ((selector & 0xFFFCu) == 0) {
      if (seg_idx == 1 || seg_idx == 2) {
        cpu386_record_fault(cpu, 13u, 0u);
        return;
      }
      sc->base = 0;
      sc->limit = 0;
      sc->access = 0;
      sc->d_bit = false;
      sc->g_bit = false;
      return;
    }
    bool is_ldt = (selector & 4u) != 0;
    uint32_t table_base = is_ldt ? cpu->ldtr_base : cpu->gdtr_base;
    uint16_t table_limit = is_ldt ? cpu->ldtr_limit : cpu->gdtr_limit;
    uint32_t index = (uint32_t)(selector >> 3) * 8u;
    if (index + 7u > table_limit) {
      cpu386_record_fault(cpu, 13u, selector & 0xFFFCu);
      return;
    }
    uint32_t desc_addr = table_base + index;
    uint32_t lo = phys_read32(cpu, desc_addr);
    uint32_t hi = phys_read32(cpu, desc_addr + 4u);

    uint32_t limit = (lo & 0xFFFFu) | (hi & 0x000F0000u);
    uint32_t base =
        ((lo >> 16) & 0xFFFFu) | ((hi & 0xFFu) << 16) | (hi & 0xFF000000u);
    uint8_t access = (uint8_t)((hi >> 8) & 0xFFu);
    uint8_t gran = (uint8_t)((hi >> 20) & 0x0Fu);

    sc->g_bit = (gran & 0x8u) != 0;
    sc->d_bit = (gran & 0x4u) != 0;
    sc->base = base;
    sc->limit = sc->g_bit ? ((limit << 12) | 0xFFFu) : limit;
    sc->access = access;
  }
}

static uint8_t mmu_read8(Intel80386 *cpu, int seg, uint32_t off) {
  uint32_t phys = 0;
  if (!mmu_translate_386(cpu, seg, off, false, &phys)) {
    return 0;
  }
  return cpu->ram[phys & (PHYS_RAM_SIZE_386 - 1u)];
}

static uint16_t mmu_read16(Intel80386 *cpu, int seg, uint32_t off) {
  return (uint16_t)((uint16_t)mmu_read8(cpu, seg, off) |
                    ((uint16_t)mmu_read8(cpu, seg, off + 1u) << 8));
}

static uint32_t mmu_read32(Intel80386 *cpu, int seg, uint32_t off) {
  return (uint32_t)mmu_read16(cpu, seg, off) |
         ((uint32_t)mmu_read16(cpu, seg, off + 2u) << 16);
}

static void mmu_write8(Intel80386 *cpu, int seg, uint32_t off, uint8_t val) {
  uint32_t phys = 0;
  if (!mmu_translate_386(cpu, seg, off, true, &phys)) {
    return;
  }
  cpu->ram[phys & (PHYS_RAM_SIZE_386 - 1u)] = val;
}

static void mmu_write16(Intel80386 *cpu, int seg, uint32_t off, uint16_t val) {
  mmu_write8(cpu, seg, off, (uint8_t)(val & 0xFFu));
  mmu_write8(cpu, seg, off + 1u, (uint8_t)((val >> 8) & 0xFFu));
}

static void mmu_write32(Intel80386 *cpu, int seg, uint32_t off, uint32_t val) {
  mmu_write16(cpu, seg, off, (uint16_t)(val & 0xFFFFu));
  mmu_write16(cpu, seg, off + 2u, (uint16_t)((val >> 16) & 0xFFFFu));
}

static uint32_t mmu_read_sized(Intel80386 *cpu, int seg, uint32_t off,
                               int bits) {
  if (bits == 8) {
    return mmu_read8(cpu, seg, off);
  }
  if (bits == 16) {
    return mmu_read16(cpu, seg, off);
  }
  return mmu_read32(cpu, seg, off);
}

static void mmu_write_sized(Intel80386 *cpu, int seg, uint32_t off,
                            uint32_t val, int bits) {
  if (bits == 8) {
    mmu_write8(cpu, seg, off, (uint8_t)val);
  } else if (bits == 16) {
    mmu_write16(cpu, seg, off, (uint16_t)val);
  } else {
    mmu_write32(cpu, seg, off, val);
  }
}

static uint8_t fetch8(Intel80386 *cpu) {
  uint32_t eip = reg32_read(&cpu->eip);
  uint8_t val = mmu_read8(cpu, 1, eip);
  if (!cpu->fault_active) {
    reg32_write(&cpu->eip, eip + 1u);
  }
  return val;
}

static uint16_t fetch16(Intel80386 *cpu) {
  uint16_t lo = fetch8(cpu);
  uint16_t hi = fetch8(cpu);
  return (uint16_t)(lo | (hi << 8));
}

static uint32_t fetch32(Intel80386 *cpu) {
  uint32_t lo = fetch16(cpu);
  uint32_t hi = fetch16(cpu);
  return lo | (hi << 16);
}

static uint32_t fetch_imm_sized(Intel80386 *cpu, int bits) {
  if (bits == 8) {
    return fetch8(cpu);
  }
  if (bits == 16) {
    return fetch16(cpu);
  }
  return fetch32(cpu);
}

static uint32_t eu386_read_reg(const Intel80386 *cpu, int idx, int bits) {
  idx &= 7;
  if (bits == 32) {
    return reg32_read(&cpu->regs[idx]);
  }
  if (bits == 16) {
    return reg32_read16(&cpu->regs[idx]);
  }
  if (idx < 4) {
    return reg32_read_lo8(&cpu->regs[idx]);
  }
  return reg32_read_hi8(&cpu->regs[idx - 4]);
}

static void eu386_write_reg(Intel80386 *cpu, int idx, uint32_t val, int bits) {
  idx &= 7;
  if (bits == 32) {
    reg32_write(&cpu->regs[idx], val);
  } else if (bits == 16) {
    reg32_write16(&cpu->regs[idx], (uint16_t)val);
  } else if (idx < 4) {
    reg32_write_lo8(&cpu->regs[idx], (uint8_t)val);
  } else {
    reg32_write_hi8(&cpu->regs[idx - 4], (uint8_t)val);
  }
}

static void eu386_push(Intel80386 *cpu, uint32_t val) {
  uint32_t esp = reg32_read(&cpu->regs[4]);
  uint32_t step = (cpu->op_bits == 32) ? 4u : 2u;
  esp -= step;
  reg32_write(&cpu->regs[4], esp);
  mmu_write_sized(cpu, 2, esp, val, cpu->op_bits);
  cpu->micro_cycles += 2;
}

static uint32_t eu386_pop(Intel80386 *cpu) {
  uint32_t esp = reg32_read(&cpu->regs[4]);
  uint32_t val = mmu_read_sized(cpu, 2, esp, cpu->op_bits);
  uint32_t step = (cpu->op_bits == 32) ? 4u : 2u;
  reg32_write(&cpu->regs[4], esp + step);
  cpu->micro_cycles += 2;
  return val;
}

static void build_386_microcode_rom(Intel80386 *cpu) {
  memset(cpu->mc_rom, 0, sizeof(cpu->mc_rom));
  MicroInstr386 *rom = cpu->mc_rom;

  rom[MC386_ALU_RM_R + 0] = (MicroInstr386){MB386_M, MB386_TMPa, MACT386_NONE, 0, 0, false, false, "M -> TMPa"};
  rom[MC386_ALU_RM_R + 1] = (MicroInstr386){MB386_R, MB386_TMPb, MACT386_ALU, 0, 1, true, false, "R -> TMPb | XI ALU (F)"};
  rom[MC386_ALU_RM_R + 2] = (MicroInstr386){MB386_SIGMA, MB386_OPR, MACT386_MEM_WRITE_M, 0, 0, false, true, "SIGMA -> M | WB | RNI"};

  rom[MC386_ALU_R_RM + 0] = (MicroInstr386){MB386_R, MB386_TMPa, MACT386_NONE, 0, 0, false, false, "R -> TMPa"};
  rom[MC386_ALU_R_RM + 1] = (MicroInstr386){MB386_M, MB386_TMPb, MACT386_ALU, 0, 1, true, false, "M -> TMPb | XI ALU (F)"};
  rom[MC386_ALU_R_RM + 2] = (MicroInstr386){MB386_SIGMA, MB386_R, MACT386_NONE, 0, 0, false, true, "SIGMA -> R | RNI"};

  rom[MC386_CMP_RM_R + 0] = (MicroInstr386){MB386_M, MB386_TMPa, MACT386_NONE, 0, 0, false, false, "M -> TMPa"};
  rom[MC386_CMP_RM_R + 1] = (MicroInstr386){MB386_R, MB386_TMPb, MACT386_ALU, ALU386_CMP, 0, true, true, "R -> TMPb | CMP (F) | RNI"};

  rom[MC386_CMP_R_RM + 0] = (MicroInstr386){MB386_R, MB386_TMPa, MACT386_NONE, 0, 0, false, false, "R -> TMPa"};
  rom[MC386_CMP_R_RM + 1] = (MicroInstr386){MB386_M, MB386_TMPb, MACT386_ALU, ALU386_CMP, 0, true, true, "M -> TMPb | CMP (F) | RNI"};

  rom[MC386_ALU_ACC_IMM + 0] = (MicroInstr386){MB386_EAX, MB386_TMPa, MACT386_NONE, 0, 0, false, false, "EAX -> TMPa"};
  rom[MC386_ALU_ACC_IMM + 1] = (MicroInstr386){MB386_IMM, MB386_TMPb, MACT386_ALU, 0, 1, true, false, "IMM -> TMPb | XI ALU (F)"};
  rom[MC386_ALU_ACC_IMM + 2] = (MicroInstr386){MB386_SIGMA, MB386_EAX, MACT386_NONE, 0, 0, false, true, "SIGMA -> EAX | RNI"};

  rom[MC386_CMP_ACC_IMM + 0] = (MicroInstr386){MB386_EAX, MB386_TMPa, MACT386_NONE, 0, 0, false, false, "EAX -> TMPa"};
  rom[MC386_CMP_ACC_IMM + 1] = (MicroInstr386){MB386_IMM, MB386_TMPb, MACT386_ALU, ALU386_CMP, 0, true, true, "IMM -> TMPb | CMP (F) | RNI"};

  rom[MC386_GRP1_RM_IMM + 0] = (MicroInstr386){MB386_M, MB386_TMPa, MACT386_NONE, 0, 0, false, false, "M -> TMPa"};
  rom[MC386_GRP1_RM_IMM + 1] = (MicroInstr386){MB386_IMM_SXT, MB386_TMPb, MACT386_ALU, 0, 1, true, false, "IMM -> TMPb | XI ALU (F)"};
  rom[MC386_GRP1_RM_IMM + 2] = (MicroInstr386){MB386_SIGMA, MB386_OPR, MACT386_MEM_WRITE_M, 0, 0, false, true, "SIGMA -> M | WB | RNI"};

  rom[MC386_GRP1_CMP_IMM + 0] = (MicroInstr386){MB386_M, MB386_TMPa, MACT386_NONE, 0, 0, false, false, "M -> TMPa"};
  rom[MC386_GRP1_CMP_IMM + 1] = (MicroInstr386){MB386_IMM_SXT, MB386_TMPb, MACT386_ALU, ALU386_CMP, 0, true, true, "IMM -> TMPb | CMP (F) | RNI"};

  rom[MC386_MOV_RM_R + 0] = (MicroInstr386){MB386_R, MB386_OPR, MACT386_MEM_WRITE_M, 0, 0, false, true, "R -> M | WB | RNI"};
  rom[MC386_MOV_R_RM + 0] = (MicroInstr386){MB386_M, MB386_R, MACT386_NONE, 0, 0, false, true, "M -> R | RNI"};
  rom[MC386_MOV_R_IMM + 0] = (MicroInstr386){MB386_IMM, MB386_R, MACT386_NONE, 0, 0, false, true, "IMM -> R | RNI"};
  rom[MC386_MOV_RM_IMM + 0] = (MicroInstr386){MB386_IMM, MB386_OPR, MACT386_MEM_WRITE_M, 0, 0, false, true, "IMM -> M | WB | RNI"};
  rom[MC386_LEA_R_M + 0] = (MicroInstr386){MB386_IND, MB386_R, MACT386_NONE, 0, 0, false, true, "IND -> R | RNI"};

  rom[MC386_INC_R + 0] = (MicroInstr386){MB386_R, MB386_TMPa, MACT386_ALU, ALU386_INC, 0, true, false, "R -> TMPa | INC (F)"};
  rom[MC386_INC_R + 1] = (MicroInstr386){MB386_SIGMA, MB386_R, MACT386_NONE, 0, 0, false, true, "SIGMA -> R | RNI"};

  rom[MC386_DEC_R + 0] = (MicroInstr386){MB386_R, MB386_TMPa, MACT386_ALU, ALU386_DEC, 0, true, false, "R -> TMPa | DEC (F)"};
  rom[MC386_DEC_R + 1] = (MicroInstr386){MB386_SIGMA, MB386_R, MACT386_NONE, 0, 0, false, true, "SIGMA -> R | RNI"};

  /* 80386 PUSH reg: latches R -> OPR BEFORE decrementing ESP (fixes 8086 PUSH SP!) */
  rom[MC386_PUSH_R + 0] = (MicroInstr386){MB386_R, MB386_OPR, MACT386_NONE, 0, 0, false, false, "R -> OPR (Latches original ESP!)"};
  rom[MC386_PUSH_R + 1] = (MicroInstr386){MB386_ESP, MB386_TMPa, MACT386_NONE, 0, 0, false, false, "ESP -> TMPa"};
  rom[MC386_PUSH_R + 2] = (MicroInstr386){MB386_STEP_SZ, MB386_TMPb, MACT386_ALU, ALU386_SUB, 0, false, false, "STEP -> TMPb | SUB tmpa,tmpb"};
  rom[MC386_PUSH_R + 3] = (MicroInstr386){MB386_SIGMA, MB386_ESP, MACT386_NONE, 0, 0, false, false, "SIGMA -> ESP"};
  rom[MC386_PUSH_R + 4] = (MicroInstr386){MB386_SIGMA, MB386_IND, MACT386_MEM_PUSH, 0, 0, false, true, "SIGMA -> IND | PUSH [SS:IND] | RNI"};

  rom[MC386_POP_R + 0] = (MicroInstr386){MB386_ESP, MB386_IND, MACT386_MEM_POP, 0, 0, false, false, "ESP -> IND | POP [SS:IND]"};
  rom[MC386_POP_R + 1] = (MicroInstr386){MB386_ESP, MB386_TMPa, MACT386_NONE, 0, 0, false, false, "ESP -> TMPa"};
  rom[MC386_POP_R + 2] = (MicroInstr386){MB386_STEP_SZ, MB386_TMPb, MACT386_ALU, ALU386_ADD, 0, false, false, "STEP -> TMPb | ADD tmpa,tmpb"};
  rom[MC386_POP_R + 3] = (MicroInstr386){MB386_SIGMA, MB386_ESP, MACT386_NONE, 0, 0, false, false, "SIGMA -> ESP"};
  rom[MC386_POP_R + 4] = (MicroInstr386){MB386_OPR, MB386_R, MACT386_NONE, 0, 0, false, true, "OPR -> R | RNI"};

  rom[MC386_XCHG_R_RM + 0] = (MicroInstr386){MB386_M, MB386_TMPa, MACT386_NONE, 0, 0, false, false, "M -> TMPa"};
  rom[MC386_XCHG_R_RM + 1] = (MicroInstr386){MB386_R, MB386_OPR, MACT386_MEM_WRITE_M, 0, 0, false, false, "R -> M | WB"};
  rom[MC386_XCHG_R_RM + 2] = (MicroInstr386){MB386_TMPa, MB386_R, MACT386_NONE, 0, 0, false, true, "TMPa -> R | RNI"};

  rom[MC386_XCHG_EAX_R + 0] = (MicroInstr386){MB386_EAX, MB386_TMPa, MACT386_NONE, 0, 0, false, false, "EAX -> TMPa"};
  rom[MC386_XCHG_EAX_R + 1] = (MicroInstr386){MB386_R, MB386_EAX, MACT386_NONE, 0, 0, false, false, "R -> EAX"};
  rom[MC386_XCHG_EAX_R + 2] = (MicroInstr386){MB386_TMPa, MB386_R, MACT386_NONE, 0, 0, false, true, "TMPa -> R | RNI"};

  rom[MC386_TEST_RM_R + 0] = (MicroInstr386){MB386_M, MB386_TMPa, MACT386_NONE, 0, 0, false, false, "M -> TMPa"};
  rom[MC386_TEST_RM_R + 1] = (MicroInstr386){MB386_R, MB386_TMPb, MACT386_ALU, ALU386_AND, 0, true, true, "R -> TMPb | TEST (F) | RNI"};

  rom[MC386_TEST_ACC_IMM + 0] = (MicroInstr386){MB386_EAX, MB386_TMPa, MACT386_NONE, 0, 0, false, false, "EAX -> TMPa"};
  rom[MC386_TEST_ACC_IMM + 1] = (MicroInstr386){MB386_IMM, MB386_TMPb, MACT386_ALU, ALU386_AND, 0, true, true, "IMM -> TMPb | TEST (F) | RNI"};

  rom[MC386_NOT_RM + 0] = (MicroInstr386){MB386_M, MB386_TMPa, MACT386_ALU, ALU386_NOT, 0, false, false, "M -> TMPa | NOT"};
  rom[MC386_NOT_RM + 1] = (MicroInstr386){MB386_SIGMA, MB386_OPR, MACT386_MEM_WRITE_M, 0, 0, false, true, "SIGMA -> M | WB | RNI"};

  rom[MC386_NEG_RM + 0] = (MicroInstr386){MB386_M, MB386_TMPa, MACT386_ALU, ALU386_NEG, 0, true, false, "M -> TMPa | NEG (F)"};
  rom[MC386_NEG_RM + 1] = (MicroInstr386){MB386_SIGMA, MB386_OPR, MACT386_MEM_WRITE_M, 0, 0, false, true, "SIGMA -> M | WB | RNI"};

  rom[MC386_SHL_RM + 0] = (MicroInstr386){MB386_M, MB386_TMPa, MACT386_NONE, 0, 0, false, false, "M -> TMPa"};
  rom[MC386_SHL_RM + 1] = (MicroInstr386){MB386_TMPc, MB386_TMPb, MACT386_ALU, ALU386_SHL, 0, true, false, "TMPc -> TMPb | SHL (F)"};
  rom[MC386_SHL_RM + 2] = (MicroInstr386){MB386_SIGMA, MB386_OPR, MACT386_MEM_WRITE_M, 0, 0, false, true, "SIGMA -> M | WB | RNI"};

  rom[MC386_SHR_RM + 0] = (MicroInstr386){MB386_M, MB386_TMPa, MACT386_NONE, 0, 0, false, false, "M -> TMPa"};
  rom[MC386_SHR_RM + 1] = (MicroInstr386){MB386_TMPc, MB386_TMPb, MACT386_ALU, ALU386_SHR, 0, true, false, "TMPc -> TMPb | SHR (F)"};
  rom[MC386_SHR_RM + 2] = (MicroInstr386){MB386_SIGMA, MB386_OPR, MACT386_MEM_WRITE_M, 0, 0, false, true, "SIGMA -> M | WB | RNI"};

  rom[MC386_SAR_RM + 0] = (MicroInstr386){MB386_M, MB386_TMPa, MACT386_NONE, 0, 0, false, false, "M -> TMPa"};
  rom[MC386_SAR_RM + 1] = (MicroInstr386){MB386_TMPc, MB386_TMPb, MACT386_ALU, ALU386_SAR, 0, true, false, "TMPc -> TMPb | SAR (F)"};
  rom[MC386_SAR_RM + 2] = (MicroInstr386){MB386_SIGMA, MB386_OPR, MACT386_MEM_WRITE_M, 0, 0, false, true, "SIGMA -> M | WB | RNI"};

  rom[MC386_ROL_RM + 0] = (MicroInstr386){MB386_M, MB386_TMPa, MACT386_NONE, 0, 0, false, false, "M -> TMPa"};
  rom[MC386_ROL_RM + 1] = (MicroInstr386){MB386_TMPc, MB386_TMPb, MACT386_ALU, ALU386_ROL, 0, true, false, "TMPc -> TMPb | ROL (F)"};
  rom[MC386_ROL_RM + 2] = (MicroInstr386){MB386_SIGMA, MB386_OPR, MACT386_MEM_WRITE_M, 0, 0, false, true, "SIGMA -> M | WB | RNI"};

  rom[MC386_ROR_RM + 0] = (MicroInstr386){MB386_M, MB386_TMPa, MACT386_NONE, 0, 0, false, false, "M -> TMPa"};
  rom[MC386_ROR_RM + 1] = (MicroInstr386){MB386_TMPc, MB386_TMPb, MACT386_ALU, ALU386_ROR, 0, true, false, "TMPc -> TMPb | ROR (F)"};
  rom[MC386_ROR_RM + 2] = (MicroInstr386){MB386_SIGMA, MB386_OPR, MACT386_MEM_WRITE_M, 0, 0, false, true, "SIGMA -> M | WB | RNI"};

  rom[MC386_RCL_RM + 0] = (MicroInstr386){MB386_M, MB386_TMPa, MACT386_NONE, 0, 0, false, false, "M -> TMPa"};
  rom[MC386_RCL_RM + 1] = (MicroInstr386){MB386_TMPc, MB386_TMPb, MACT386_ALU, ALU386_RCL, 0, true, false, "TMPc -> TMPb | RCL (F)"};
  rom[MC386_RCL_RM + 2] = (MicroInstr386){MB386_SIGMA, MB386_OPR, MACT386_MEM_WRITE_M, 0, 0, false, true, "SIGMA -> M | WB | RNI"};

  rom[MC386_RCR_RM + 0] = (MicroInstr386){MB386_M, MB386_TMPa, MACT386_NONE, 0, 0, false, false, "M -> TMPa"};
  rom[MC386_RCR_RM + 1] = (MicroInstr386){MB386_TMPc, MB386_TMPb, MACT386_ALU, ALU386_RCR, 0, true, false, "TMPc -> TMPb | RCR (F)"};
  rom[MC386_RCR_RM + 2] = (MicroInstr386){MB386_SIGMA, MB386_OPR, MACT386_MEM_WRITE_M, 0, 0, false, true, "SIGMA -> M | WB | RNI"};

  rom[MC386_MOV_ACC_MEM + 0] = (MicroInstr386){MB386_IND, MB386_IND, MACT386_MEM_READ, 0, 0, false, false, "IND -> MEM_READ"};
  rom[MC386_MOV_ACC_MEM + 1] = (MicroInstr386){MB386_OPR, MB386_EAX, MACT386_NONE, 0, 0, false, true, "OPR -> EAX | RNI"};

  rom[MC386_MOV_MEM_ACC + 0] = (MicroInstr386){MB386_EAX, MB386_OPR, MACT386_MEM_WRITE_M, 0, 0, false, true, "EAX -> M | WB | RNI"};
}

static int get_active_seg_386(const Intel80386 *cpu) {
  return (cpu->seg_override >= 0) ? cpu->seg_override : cpu->default_seg;
}

static uint32_t mc386_read_bus(Intel80386 *cpu, MicroBus386 id) {
  if (id >= MB386_EAX && id <= MB386_EDI) {
    int idx = (int)id - (int)MB386_EAX;
    return eu386_read_reg(cpu, idx, (id == MB386_ESP) ? 32 : cpu->op_bits);
  }
  switch (id) {
  case MB386_EIP:
    return reg32_read(&cpu->eip);
  case MB386_EFLAGS:
    return reg32_read(&cpu->eflags);
  case MB386_R:
    return eu386_read_reg(cpu, cpu->reg_field, cpu->op_bits);
  case MB386_M:
    if (cpu->mod == 3) {
      return eu386_read_reg(cpu, cpu->rm_field, cpu->op_bits);
    }
    return reg32_read(&cpu->opr);
  case MB386_TMPa:
    return reg32_read(&cpu->tmp_a);
  case MB386_TMPb:
    return reg32_read(&cpu->tmp_b);
  case MB386_TMPc:
    return reg32_read(&cpu->tmp_c);
  case MB386_SIGMA:
    return reg32_read(&cpu->sigma);
  case MB386_IND:
    return reg32_read(&cpu->ind);
  case MB386_OPR:
    return reg32_read(&cpu->opr);
  case MB386_IMM:
    return fetch_imm_sized(cpu, cpu->op_bits);
  case MB386_IMM_SXT:
    if (cpu->s_bit) {
      return (uint32_t)(int32_t)(int8_t)fetch8(cpu);
    }
    return fetch_imm_sized(cpu, cpu->op_bits);
  case MB386_STEP_SZ:
    return (cpu->op_bits == 32) ? 4u : 2u;
  default:
    return 0u;
  }
}

static void mc386_write_bus(Intel80386 *cpu, MicroBus386 id, uint32_t val) {
  if (id >= MB386_EAX && id <= MB386_EDI) {
    int idx = (int)id - (int)MB386_EAX;
    eu386_write_reg(cpu, idx, val, (id == MB386_ESP) ? 32 : cpu->op_bits);
    return;
  }
  switch (id) {
  case MB386_EIP:
    reg32_write(&cpu->eip, val);
    break;
  case MB386_EFLAGS:
    reg32_write(&cpu->eflags, sanitize_386_eflags(val));
    break;
  case MB386_R:
    eu386_write_reg(cpu, cpu->reg_field, val, cpu->op_bits);
    break;
  case MB386_M:
    if (cpu->mod == 3) {
      eu386_write_reg(cpu, cpu->rm_field, val, cpu->op_bits);
    } else {
      reg32_write(&cpu->opr, val);
    }
    break;
  case MB386_TMPa:
    reg32_write(&cpu->tmp_a, val);
    break;
  case MB386_TMPb:
    reg32_write(&cpu->tmp_b, val);
    break;
  case MB386_TMPc:
    reg32_write(&cpu->tmp_c, val);
    break;
  case MB386_SIGMA:
    reg32_write(&cpu->sigma, val);
    break;
  case MB386_IND:
    reg32_write(&cpu->ind, val);
    break;
  case MB386_OPR:
    reg32_write(&cpu->opr, val);
    break;
  default:
    break;
  }
}

static void execute_386_microcode(Intel80386 *cpu, uint16_t start_upc) {
  cpu->mc_pc = start_upc;
  while (true) {
    const MicroInstr386 *mi = &cpu->mc_rom[cpu->mc_pc];
    cpu->micro_cycles++;

    uint32_t bus_val = 0;
    if (mi->src != MB386_NONE) {
      bus_val = mc386_read_bus(cpu, mi->src);
      mc386_write_bus(cpu, mi->dst, bus_val);
    }

    if (mi->act == MACT386_ALU) {
      Alu386Op op = mi->use_xi ? cpu->xi_alu_op : mi->alu_op;
      uint32_t f = reg32_read(&cpu->eflags);
      int width = (mi->src == MB386_STEP_SZ) ? 32 : cpu->op_bits;
      Word32 res = alu_386_execute(op, reg32_read_word(&cpu->tmp_a),
                                   reg32_read_word(&cpu->tmp_b), width, &f,
                                   mi->update_flags);
      reg32_write_word(&cpu->sigma, res);
      if (mi->update_flags) {
        reg32_write(&cpu->eflags, f);
      }
    } else if (mi->act == MACT386_MEM_WRITE_M) {
      uint32_t opr = reg32_read(&cpu->opr);
      if (cpu->mod == 3) {
        eu386_write_reg(cpu, cpu->rm_field, opr, cpu->op_bits);
      } else {
        mmu_write_sized(cpu, get_active_seg_386(cpu), reg32_read(&cpu->ind),
                        opr, cpu->op_bits);
      }
    } else if (mi->act == MACT386_MEM_PUSH) {
      mmu_write_sized(cpu, 2, reg32_read(&cpu->ind), reg32_read(&cpu->opr),
                      cpu->op_bits);
    } else if (mi->act == MACT386_MEM_POP) {
      uint32_t v =
          mmu_read_sized(cpu, 2, reg32_read(&cpu->ind), cpu->op_bits);
      reg32_write(&cpu->opr, v);
    } else if (mi->act == MACT386_MEM_READ) {
      uint32_t v = mmu_read_sized(cpu, get_active_seg_386(cpu),
                                  reg32_read(&cpu->ind), cpu->op_bits);
      reg32_write(&cpu->opr, v);
    }

    if (cpu->trace_mc) {
      printf("    [uPC 0x%02X] %-34s | bus=0x%08X SIGMA=0x%08X IND=0x%08X "
             "OPR=0x%08X\n",
             cpu->mc_pc, mi->comment ? mi->comment : "", bus_val,
             reg32_read(&cpu->sigma), reg32_read(&cpu->ind),
             reg32_read(&cpu->opr));
    }

    if (mi->rni || cpu->fault_active) {
      break;
    }
    cpu->mc_pc++;
  }
}

static void decode_modrm_and_sib_386(Intel80386 *cpu, bool load_mem_to_opr) {
  cpu->modrm = fetch8(cpu);
  cpu->mod = (uint8_t)((cpu->modrm >> 6) & 3u);
  cpu->reg_field = (uint8_t)((cpu->modrm >> 3) & 7u);
  cpu->rm_field = (uint8_t)(cpu->modrm & 7u);

  if (cpu->mod == 3) {
    return;
  }

  Wire carries[32];
  uint32_t ea = 0;

  if (cpu->addr_bits == 16) {
    uint16_t bx = reg32_read16(&cpu->regs[3]);
    uint16_t bp = reg32_read16(&cpu->regs[5]);
    uint16_t si = reg32_read16(&cpu->regs[6]);
    uint16_t di = reg32_read16(&cpu->regs[7]);

    cpu->default_seg = 3;
    if (cpu->rm_field == 2 || cpu->rm_field == 3 ||
        (cpu->rm_field == 6 && cpu->mod != 0)) {
      cpu->default_seg = 2;
    }

    if (cpu->mod == 0 && cpu->rm_field == 6) {
      ea = fetch16(cpu);
    } else {
      switch (cpu->rm_field) {
      case 0:
        ea = (uint16_t)(bx + si);
        break;
      case 1:
        ea = (uint16_t)(bx + di);
        break;
      case 2:
        ea = (uint16_t)(bp + si);
        break;
      case 3:
        ea = (uint16_t)(bp + di);
        break;
      case 4:
        ea = si;
        break;
      case 5:
        ea = di;
        break;
      case 6:
        ea = bp;
        break;
      case 7:
        ea = bx;
        break;
      }
      if (cpu->mod == 1) {
        int16_t d8 = (int8_t)fetch8(cpu);
        ea = (uint16_t)((int32_t)ea + d8);
      } else if (cpu->mod == 2) {
        ea = (uint16_t)(ea + fetch16(cpu));
      }
    }
  } else {
    cpu->default_seg = 3;
    if (cpu->rm_field == 4) {
      uint8_t sib = fetch8(cpu);
      uint8_t scale = (uint8_t)((sib >> 6) & 3u);
      uint8_t index = (uint8_t)((sib >> 3) & 7u);
      uint8_t base = (uint8_t)(sib & 7u);

      uint32_t base_val = 0;
      if (base == 5 && cpu->mod == 0) {
        base_val = fetch32(cpu);
      } else {
        base_val = reg32_read(&cpu->regs[base]);
        if (base == 4 || base == 5) {
          cpu->default_seg = 2;
        }
      }

      Word32 scaled_idx = word32_from_u32(0);
      if (index != 4) {
        scaled_idx =
            barrel_shifter_left_32bit(reg32_read_word(&cpu->regs[index]), scale);
      }
      ea = word32_to_u32(
          adder_32bit(word32_from_u32(base_val), scaled_idx, LOW, carries));
    } else if (cpu->mod == 0 && cpu->rm_field == 5) {
      ea = fetch32(cpu);
    } else {
      ea = reg32_read(&cpu->regs[cpu->rm_field]);
      if (cpu->rm_field == 5) {
        cpu->default_seg = 2;
      }
    }

    if (cpu->mod == 1 || cpu->mod == 2) {
      uint32_t disp =
          (cpu->mod == 1) ? (uint32_t)(int32_t)(int8_t)fetch8(cpu) : fetch32(cpu);
      ea = word32_to_u32(
          adder_32bit(word32_from_u32(ea), word32_from_u32(disp), LOW, carries));
    }
  }

  reg32_write(&cpu->ind, ea);
  cpu->micro_cycles += 2;

  if (load_mem_to_opr && !cpu->fault_active) {
    uint32_t val =
        mmu_read_sized(cpu, get_active_seg_386(cpu), ea, cpu->op_bits);
    reg32_write(&cpu->opr, val);
    cpu->micro_cycles++;
  }
}

static Alu386Op map_pla_alu386(uint8_t idx) {
  static const Alu386Op table[8] = {ALU386_ADD, ALU386_OR,  ALU386_ADC,
                                    ALU386_SBB, ALU386_AND, ALU386_SUB,
                                    ALU386_XOR, ALU386_CMP};
  return table[idx & 7u];
}

static bool eval_386_jcc(uint32_t f, uint8_t cc) {
  bool cf = (f & EFLAG_CF) != 0;
  bool pf = (f & EFLAG_PF) != 0;
  bool zf = (f & EFLAG_ZF) != 0;
  bool sf = (f & EFLAG_SF) != 0;
  bool of = (f & EFLAG_OF) != 0;
  bool cond = false;
  switch ((cc >> 1) & 7u) {
  case 0:
    cond = of;
    break;
  case 1:
    cond = cf;
    break;
  case 2:
    cond = zf;
    break;
  case 3:
    cond = (cf || zf);
    break;
  case 4:
    cond = sf;
    break;
  case 5:
    cond = pf;
    break;
  case 6:
    cond = (sf != of);
    break;
  case 7:
    cond = (zf || (sf != of));
    break;
  }
  return (cc & 1u) ? !cond : cond;
}

static uint32_t compute_even_parity_32(uint32_t v) {
  return (parity_even_low8(word32_from_u32(v)) == HIGH) ? EFLAG_PF : 0u;
}

static void cpu386_raise_int(Intel80386 *cpu, uint8_t vec) {
  uint32_t cr0 = reg32_read(&cpu->cr0);
  if ((cr0 & 1u) == 0) {
    /* Real Mode IVT */
    uint32_t f = sanitize_386_eflags(reg32_read(&cpu->eflags));
    int saved_bits = cpu->op_bits;
    cpu->op_bits = 16;
    eu386_push(cpu, f);
    f = set_eflag_bit(f, EFLAG_IF | EFLAG_TF, false);
    reg32_write(&cpu->eflags, sanitize_386_eflags(f));
    eu386_push(cpu, cpu->segs[1].selector);
    eu386_push(cpu, reg32_read16(&cpu->eip));
    cpu->op_bits = saved_bits;
    uint32_t ivt = cpu->idtr_base + ((uint32_t)vec * 4u);
    uint16_t new_ip = (uint16_t)(phys_read32(cpu, ivt) & 0xFFFFu);
    uint16_t new_cs = (uint16_t)((phys_read32(cpu, ivt) >> 16) & 0xFFFFu);
    load_segment_386(cpu, 1, new_cs);
    reg32_write(&cpu->eip, new_ip);
  } else {
    /* Protected Mode 32-bit IDT Gate */
    uint32_t off = (uint32_t)vec * 8u;
    if (off + 7u > cpu->idtr_limit) {
      cpu386_record_fault(cpu, 13u, (uint32_t)vec * 8u + 2u);
      return;
    }
    uint32_t lo = phys_read32(cpu, cpu->idtr_base + off);
    uint32_t hi = phys_read32(cpu, cpu->idtr_base + off + 4u);
    if ((hi & (1u << 15)) == 0) {
      cpu386_record_fault(cpu, 11u, (uint32_t)vec * 8u + 2u);
      return;
    }
    uint32_t target_eip = (lo & 0xFFFFu) | (hi & 0xFFFF0000u);
    uint16_t target_cs = (uint16_t)((lo >> 16) & 0xFFFFu);
    uint32_t f = sanitize_386_eflags(reg32_read(&cpu->eflags));
    int saved_bits = cpu->op_bits;
    cpu->op_bits = 32;
    eu386_push(cpu, f);
    if (((hi >> 8) & 0xFu) == 0xEu) {
      f = set_eflag_bit(f, EFLAG_IF, false);
    }
    f = set_eflag_bit(f, EFLAG_TF | EFLAG_NT | EFLAG_RF, false);
    reg32_write(&cpu->eflags, sanitize_386_eflags(f));
    eu386_push(cpu, cpu->segs[1].selector);
    eu386_push(cpu, reg32_read(&cpu->eip));
    cpu->op_bits = saved_bits;
    load_segment_386(cpu, 1, target_cs);
    reg32_write(&cpu->eip, target_eip);
  }
  cpu->micro_cycles += 12;
}

/** Initialize Intel 80386 to Power-On Reset State. */
static void cpu386_init(Intel80386 *cpu) {
  uint64_t sw_before = silicon_switches_get();
  memset(cpu, 0, sizeof(*cpu));
  for (int i = 0; i < 8; i++) {
    reg32_init(&cpu->regs[i]);
  }
  reg32_init(&cpu->eip);
  reg32_init(&cpu->eflags);
  reg32_init(&cpu->cr0);
  reg32_init(&cpu->cr2);
  reg32_init(&cpu->cr3);
  reg32_init(&cpu->tmp_a);
  reg32_init(&cpu->tmp_b);
  reg32_init(&cpu->tmp_c);
  reg32_init(&cpu->sigma);
  reg32_init(&cpu->ind);
  reg32_init(&cpu->opr);

  build_386_microcode_rom(cpu);
  tlb_flush(cpu);

  reg32_write(&cpu->eflags, 0x00000002u);
  cpu->idtr_limit = 0x03FFu;
  for (int i = 0; i < 6; i++) {
    load_segment_386(cpu, i, 0x0000u);
  }
  load_segment_386(cpu, 1, 0xFFFFu);
  reg32_write(&cpu->eip, 0x00000000u);
  cpu->transistor_switches += (silicon_switches_get() - sw_before);
}

/** Execute one Intel 80386 macro-instruction. */
static void cpu386_step(Intel80386 *cpu) {
  if (cpu->halted || cpu->fault_active) {
    return;
  }

  uint64_t sw_before = silicon_switches_get();
  bool d_bit = cpu->segs[1].d_bit;
  bool op_size = d_bit;
  bool addr_size = d_bit;
  cpu->seg_override = -1;
  cpu->default_seg = 3;
  cpu->s_bit = false;
  cpu->rep_prefix = 0;

  uint8_t op;
  while (true) {
    op = fetch8(cpu);
    if (cpu->fault_active) {
      goto step_done;
    }
    if (op == 0x66) {
      op_size = !d_bit;
    } else if (op == 0x67) {
      addr_size = !d_bit;
    } else if (op == 0xF2 || op == 0xF3) {
      cpu->rep_prefix = op;
    } else if (op == 0xF0) {
      /* LOCK */
    } else if (op == 0x26) {
      cpu->seg_override = 0;
    } else if (op == 0x2E) {
      cpu->seg_override = 1;
    } else if (op == 0x36) {
      cpu->seg_override = 2;
    } else if (op == 0x3E) {
      cpu->seg_override = 3;
    } else if (op == 0x64) {
      cpu->seg_override = 4;
    } else if (op == 0x65) {
      cpu->seg_override = 5;
    } else {
      break;
    }
  }

  cpu->op_bits = op_size ? 32 : 16;
  cpu->addr_bits = addr_size ? 32 : 16;
  cpu->macro_instructions++;

  /* 0x0F Two-Byte Extended Opcodes */
  if (op == 0x0F) {
    uint8_t op2 = fetch8(cpu);
    if (cpu->fault_active) {
      goto step_done;
    }

    if (op2 == 0x01) {
      decode_modrm_and_sib_386(cpu, false);
      uint32_t addr = reg32_read(&cpu->ind);
      int seg = get_active_seg_386(cpu);
      if (cpu->reg_field == 0) {
        mmu_write16(cpu, seg, addr, cpu->gdtr_limit);
        mmu_write32(cpu, seg, addr + 2u, cpu->gdtr_base);
      } else if (cpu->reg_field == 1) {
        mmu_write16(cpu, seg, addr, cpu->idtr_limit);
        mmu_write32(cpu, seg, addr + 2u, cpu->idtr_base);
      } else if (cpu->reg_field == 2) {
        cpu->gdtr_limit = mmu_read16(cpu, seg, addr);
        cpu->gdtr_base = mmu_read32(cpu, seg, addr + 2u);
      } else if (cpu->reg_field == 3) {
        cpu->idtr_limit = mmu_read16(cpu, seg, addr);
        cpu->idtr_base = mmu_read32(cpu, seg, addr + 2u);
      } else if (cpu->reg_field == 4) {
        uint16_t msw = (uint16_t)reg32_read(&cpu->cr0);
        if (cpu->mod == 3) {
          eu386_write_reg(cpu, cpu->rm_field, msw, 16);
        } else {
          mmu_write16(cpu, seg, addr, msw);
        }
      } else if (cpu->reg_field == 6) {
        uint16_t msw = (cpu->mod == 3)
                           ? (uint16_t)eu386_read_reg(cpu, cpu->rm_field, 16)
                           : mmu_read16(cpu, seg, addr);
        reg32_write(&cpu->cr0, (reg32_read(&cpu->cr0) & ~0x0Fu) | (msw & 0x0Fu));
      } else if (cpu->reg_field == 7) {
        uint32_t lin = cpu->segs[seg].base + addr;
        tlb_invalidate_page(cpu, lin);
      }
      cpu->micro_cycles += 4;
      goto step_done;
    }

    if (op2 == 0x06) {
      reg32_write(&cpu->cr0, reg32_read(&cpu->cr0) & ~(1u << 3));
      cpu->micro_cycles += 2;
      goto step_done;
    }

    if (op2 == 0x20 || op2 == 0x22) {
      uint8_t m = fetch8(cpu);
      int cr_num = (m >> 3) & 7;
      int gpr_num = m & 7;
      if (op2 == 0x20) {
        uint32_t v = (cr_num == 0)   ? reg32_read(&cpu->cr0)
                     : (cr_num == 2) ? reg32_read(&cpu->cr2)
                                     : reg32_read(&cpu->cr3);
        reg32_write(&cpu->regs[gpr_num], v);
      } else {
        uint32_t v = reg32_read(&cpu->regs[gpr_num]);
        if (cr_num == 0) {
          reg32_write(&cpu->cr0, v);
        } else if (cr_num == 2) {
          reg32_write(&cpu->cr2, v);
        } else if (cr_num == 3) {
          reg32_write(&cpu->cr3, v);
          tlb_flush(cpu);
        }
      }
      cpu->micro_cycles += 3;
      goto step_done;
    }

    if (op2 == 0xA0) {
      eu386_push(cpu, cpu->segs[4].selector);
      goto step_done;
    }
    if (op2 == 0xA1) {
      load_segment_386(cpu, 4, (uint16_t)eu386_pop(cpu));
      goto step_done;
    }
    if (op2 == 0xA8) {
      eu386_push(cpu, cpu->segs[5].selector);
      goto step_done;
    }
    if (op2 == 0xA9) {
      load_segment_386(cpu, 5, (uint16_t)eu386_pop(cpu));
      goto step_done;
    }

    if ((op2 & 0xF0u) == 0x80u) {
      int32_t rel =
          (cpu->op_bits == 32) ? (int32_t)fetch32(cpu) : (int16_t)fetch16(cpu);
      if (eval_386_jcc(reg32_read(&cpu->eflags), (uint8_t)(op2 & 0xFu))) {
        reg32_write(&cpu->eip,
                    (uint32_t)((int32_t)reg32_read(&cpu->eip) + rel));
      }
      goto step_done;
    }

    if ((op2 & 0xF0u) == 0x90u) {
      decode_modrm_and_sib_386(cpu, false);
      uint8_t val =
          eval_386_jcc(reg32_read(&cpu->eflags), (uint8_t)(op2 & 0x0Fu)) ? 1u
                                                                         : 0u;
      if (cpu->mod == 3) {
        eu386_write_reg(cpu, cpu->rm_field, val, 8);
      } else {
        mmu_write8(cpu, get_active_seg_386(cpu), reg32_read(&cpu->ind), val);
      }
      cpu->micro_cycles += 3;
      goto step_done;
    }

    if (op2 == 0xA3 || op2 == 0xAB || op2 == 0xB3 || op2 == 0xBB) {
      decode_modrm_and_sib_386(cpu, true);
      uint32_t mask = (uint32_t)(cpu->op_bits - 1);
      uint32_t bit_idx = eu386_read_reg(cpu, cpu->reg_field, cpu->op_bits) & mask;
      uint32_t val = mc386_read_bus(cpu, MB386_M);
      uint32_t f = set_eflag_bit(reg32_read(&cpu->eflags), EFLAG_CF,
                                 ((val >> bit_idx) & 1u) != 0);
      reg32_write(&cpu->eflags, sanitize_386_eflags(f));

      if (op2 == 0xAB) {
        val |= (1u << bit_idx);
      } else if (op2 == 0xB3) {
        val &= ~(1u << bit_idx);
      } else if (op2 == 0xBB) {
        val ^= (1u << bit_idx);
      }
      if (op2 != 0xA3) {
        if (cpu->mod == 3) {
          eu386_write_reg(cpu, cpu->rm_field, val, cpu->op_bits);
        } else {
          mmu_write_sized(cpu, get_active_seg_386(cpu), reg32_read(&cpu->ind),
                          val, cpu->op_bits);
        }
      }
      cpu->micro_cycles += 4;
      goto step_done;
    }

    if (op2 == 0xBA) {
      decode_modrm_and_sib_386(cpu, true);
      uint8_t bit_idx = (uint8_t)(fetch8(cpu) & (uint8_t)(cpu->op_bits - 1));
      uint32_t val = mc386_read_bus(cpu, MB386_M);
      uint32_t f = set_eflag_bit(reg32_read(&cpu->eflags), EFLAG_CF,
                                 ((val >> bit_idx) & 1u) != 0);
      reg32_write(&cpu->eflags, sanitize_386_eflags(f));

      if (cpu->reg_field == 5) {
        val |= (1u << bit_idx);
      } else if (cpu->reg_field == 6) {
        val &= ~(1u << bit_idx);
      } else if (cpu->reg_field == 7) {
        val ^= (1u << bit_idx);
      }
      if (cpu->reg_field != 4) {
        if (cpu->mod == 3) {
          eu386_write_reg(cpu, cpu->rm_field, val, cpu->op_bits);
        } else {
          mmu_write_sized(cpu, get_active_seg_386(cpu), reg32_read(&cpu->ind),
                          val, cpu->op_bits);
        }
      }
      cpu->micro_cycles += 4;
      goto step_done;
    }

    if (op2 == 0xA4 || op2 == 0xA5 || op2 == 0xAC || op2 == 0xAD) {
      decode_modrm_and_sib_386(cpu, true);
      uint8_t cnt = (op2 == 0xA4 || op2 == 0xAC)
                        ? (uint8_t)(fetch8(cpu) & 0x1Fu)
                        : (uint8_t)(reg32_read_lo8(&cpu->regs[1]) & 0x1Fu);
      if (cnt > 0 && cnt <= (uint8_t)cpu->op_bits) {
        uint32_t dst = mc386_read_bus(cpu, MB386_M);
        uint32_t src = eu386_read_reg(cpu, cpu->reg_field, cpu->op_bits);
        uint32_t width_mask = (cpu->op_bits == 32) ? 0xFFFFFFFFu : 0xFFFFu;
        uint64_t res64 = 0;
        bool cf_out = false;
        if (op2 == 0xA4 || op2 == 0xA5) { /* SHLD */
          cf_out = ((dst >> (cpu->op_bits - cnt)) & 1u) != 0;
          res64 = ((uint64_t)(dst & width_mask) << cnt) |
                  ((uint64_t)(src & width_mask) >> (cpu->op_bits - cnt));
        } else { /* SHRD */
          cf_out = ((dst >> (cnt - 1u)) & 1u) != 0;
          res64 = ((uint64_t)(src & width_mask) << (cpu->op_bits - cnt)) |
                  ((uint64_t)(dst & width_mask) >> cnt);
        }
        uint32_t res = (uint32_t)res64 & width_mask;
        uint32_t f = reg32_read(&cpu->eflags);
        f = set_eflag_bit(f, EFLAG_CF, cf_out);
        f = set_eflag_bit(f, EFLAG_ZF, res == 0);
        f = set_eflag_bit(f, EFLAG_SF, ((res >> (cpu->op_bits - 1)) & 1u) != 0);
        f = set_eflag_bit(f, EFLAG_PF, compute_even_parity_32(res) != 0);
        if (cnt == 1) {
          bool msb_res = ((res >> (cpu->op_bits - 1)) & 1u) != 0;
          bool msb_old = ((dst >> (cpu->op_bits - 1)) & 1u) != 0;
          f = set_eflag_bit(f, EFLAG_OF, msb_res != msb_old);
        }
        reg32_write(&cpu->eflags, sanitize_386_eflags(f));
        if (cpu->mod == 3) {
          eu386_write_reg(cpu, cpu->rm_field, res, cpu->op_bits);
        } else {
          mmu_write_sized(cpu, get_active_seg_386(cpu), reg32_read(&cpu->ind),
                          res, cpu->op_bits);
        }
      }
      cpu->micro_cycles += 5;
      goto step_done;
    }

    if (op2 == 0xB2 || op2 == 0xB4 || op2 == 0xB5) {
      decode_modrm_and_sib_386(cpu, false);
      uint32_t addr = reg32_read(&cpu->ind);
      int seg = get_active_seg_386(cpu);
      uint32_t off = mmu_read_sized(cpu, seg, addr, cpu->op_bits);
      uint16_t sel = mmu_read16(cpu, seg, addr + (uint32_t)(cpu->op_bits / 8));
      eu386_write_reg(cpu, cpu->reg_field, off, cpu->op_bits);
      int target_seg = (op2 == 0xB2) ? 2 : ((op2 == 0xB4) ? 4 : 5);
      load_segment_386(cpu, target_seg, sel);
      cpu->micro_cycles += 6;
      goto step_done;
    }

    if (op2 == 0xB6 || op2 == 0xB7) {
      int dst_bits = cpu->op_bits;
      cpu->op_bits = (op2 == 0xB6) ? 8 : 16;
      decode_modrm_and_sib_386(cpu, true);
      uint32_t src_val = mc386_read_bus(cpu, MB386_M);
      eu386_write_reg(cpu, cpu->reg_field, src_val, dst_bits);
      cpu->micro_cycles += 2;
      goto step_done;
    }

    if (op2 == 0xBE || op2 == 0xBF) {
      int dst_bits = cpu->op_bits;
      cpu->op_bits = (op2 == 0xBE) ? 8 : 16;
      decode_modrm_and_sib_386(cpu, true);
      uint32_t src_val = mc386_read_bus(cpu, MB386_M);
      int32_t sxt =
          (op2 == 0xBE) ? (int32_t)(int8_t)src_val : (int32_t)(int16_t)src_val;
      eu386_write_reg(cpu, cpu->reg_field, (uint32_t)sxt, dst_bits);
      cpu->micro_cycles += 2;
      goto step_done;
    }

    if (op2 == 0xAF) {
      decode_modrm_and_sib_386(cpu, true);
      int64_t a = (cpu->op_bits == 32)
                      ? (int32_t)eu386_read_reg(cpu, cpu->reg_field, 32)
                      : (int16_t)eu386_read_reg(cpu, cpu->reg_field, 16);
      int64_t b = (cpu->op_bits == 32) ? (int32_t)mc386_read_bus(cpu, MB386_M)
                                       : (int16_t)mc386_read_bus(cpu, MB386_M);
      int64_t prod = a * b;
      bool ov = (cpu->op_bits == 32)
                    ? (prod != (int64_t)(int32_t)(uint32_t)prod)
                    : (prod != (int64_t)(int16_t)(uint16_t)prod);
      uint32_t f = set_eflag_bit(reg32_read(&cpu->eflags), EFLAG_CF | EFLAG_OF,
                                 ov);
      reg32_write(&cpu->eflags, sanitize_386_eflags(f));
      eu386_write_reg(cpu, cpu->reg_field, (uint32_t)prod, cpu->op_bits);
      cpu->micro_cycles += 9;
      goto step_done;
    }

    if (op2 == 0xBC || op2 == 0xBD) {
      decode_modrm_and_sib_386(cpu, true);
      uint32_t src = mc386_read_bus(cpu, MB386_M);
      uint32_t f = reg32_read(&cpu->eflags);
      if (src == 0) {
        reg32_write(&cpu->eflags, sanitize_386_eflags(f | EFLAG_ZF));
      } else {
        reg32_write(&cpu->eflags, sanitize_386_eflags(f & ~EFLAG_ZF));
        uint32_t idx = 0;
        if (op2 == 0xBC) {
          while (((src >> idx) & 1u) == 0) {
            idx++;
          }
        } else {
          idx = (uint32_t)(cpu->op_bits - 1);
          while (((src >> idx) & 1u) == 0 && idx > 0) {
            idx--;
          }
        }
        eu386_write_reg(cpu, cpu->reg_field, idx, cpu->op_bits);
      }
      cpu->micro_cycles += 6;
      goto step_done;
    }

    cpu386_record_fault(cpu, 6u, 0u); /* #UD */
    goto step_done;
  }

  /* Standard ALU Group (0x00..0x3D) */
  if ((op & 0xC0u) == 0x00u && (op & 6u) != 6u) {
    uint8_t alu_idx = (uint8_t)((op >> 3) & 7u);
    cpu->xi_alu_op = map_pla_alu386(alu_idx);
    if ((op & 1u) == 0) {
      cpu->op_bits = 8;
    }
    bool dir_reg = (op & 2u) != 0;
    bool is_cmp = (alu_idx == 7);

    if ((op & 4u) == 0) {
      decode_modrm_and_sib_386(cpu, true);
      execute_386_microcode(cpu, dir_reg ? (is_cmp ? MC386_CMP_R_RM : MC386_ALU_R_RM)
                                         : (is_cmp ? MC386_CMP_RM_R : MC386_ALU_RM_R));
    } else {
      execute_386_microcode(cpu, is_cmp ? MC386_CMP_ACC_IMM
                                        : MC386_ALU_ACC_IMM);
    }
    goto step_done;
  }

  /* Segment Register PUSH / POP (0x06, 0x07, 0x0E, 0x16, 0x17, 0x1E, 0x1F) */
  if (op == 0x06 || op == 0x0E || op == 0x16 || op == 0x1E) {
    int seg = (op == 0x06) ? 0 : ((op == 0x0E) ? 1 : ((op == 0x16) ? 2 : 3));
    eu386_push(cpu, cpu->segs[seg].selector);
    goto step_done;
  }
  if (op == 0x07 || op == 0x17 || op == 0x1F) {
    int seg = (op == 0x07) ? 0 : ((op == 0x17) ? 2 : 3);
    load_segment_386(cpu, seg, (uint16_t)eu386_pop(cpu));
    goto step_done;
  }

  /* INC/DEC reg16/32 (0x40..0x4F) */
  if ((op & 0xF8u) == 0x40u) {
    cpu->reg_field = (uint8_t)(op & 7u);
    execute_386_microcode(cpu, MC386_INC_R);
    goto step_done;
  }
  if ((op & 0xF8u) == 0x48u) {
    cpu->reg_field = (uint8_t)(op & 7u);
    execute_386_microcode(cpu, MC386_DEC_R);
    goto step_done;
  }

  /* PUSH/POP reg16/32 (0x50..0x5F) */
  if ((op & 0xF8u) == 0x50u) {
    cpu->reg_field = (uint8_t)(op & 7u);
    execute_386_microcode(cpu, MC386_PUSH_R);
    goto step_done;
  }
  if ((op & 0xF8u) == 0x58u) {
    cpu->reg_field = (uint8_t)(op & 7u);
    execute_386_microcode(cpu, MC386_POP_R);
    goto step_done;
  }

  /* PUSHAD / PUSHA (0x60) & POPAD / POPA (0x61) */
  if (op == 0x60) {
    uint32_t orig_esp = reg32_read(&cpu->regs[4]);
    for (int i = 0; i < 8; i++) {
      eu386_push(cpu, (i == 4) ? orig_esp : eu386_read_reg(cpu, i, cpu->op_bits));
    }
    goto step_done;
  }
  if (op == 0x61) {
    for (int i = 7; i >= 0; i--) {
      uint32_t val = eu386_pop(cpu);
      if (i != 4) {
        eu386_write_reg(cpu, i, val, cpu->op_bits);
      }
    }
    goto step_done;
  }

  /* PUSH imm (0x68, 0x6A) */
  if (op == 0x68) {
    eu386_push(cpu, fetch_imm_sized(cpu, cpu->op_bits));
    goto step_done;
  }
  if (op == 0x6A) {
    int32_t imm = (int8_t)fetch8(cpu);
    eu386_push(cpu, (uint32_t)imm);
    goto step_done;
  }

  /* IMUL r, r/m, imm (0x69, 0x6B) */
  if (op == 0x69 || op == 0x6B) {
    decode_modrm_and_sib_386(cpu, true);
    int64_t src = (cpu->op_bits == 32)
                      ? (int32_t)mc386_read_bus(cpu, MB386_M)
                      : (int16_t)mc386_read_bus(cpu, MB386_M);
    int64_t imm = (op == 0x6B)
                      ? (int8_t)fetch8(cpu)
                      : ((cpu->op_bits == 32) ? (int32_t)fetch32(cpu)
                                              : (int16_t)fetch16(cpu));
    int64_t prod = src * imm;
    bool ov = (cpu->op_bits == 32)
                  ? (prod != (int64_t)(int32_t)(uint32_t)prod)
                  : (prod != (int64_t)(int16_t)(uint16_t)prod);
    uint32_t f = set_eflag_bit(reg32_read(&cpu->eflags), EFLAG_CF | EFLAG_OF, ov);
    reg32_write(&cpu->eflags, sanitize_386_eflags(f));
    eu386_write_reg(cpu, cpu->reg_field, (uint32_t)prod, cpu->op_bits);
    cpu->micro_cycles += 9;
    goto step_done;
  }

  /* Jcc rel8 (0x70..0x7F) */
  if ((op & 0xF0u) == 0x70u) {
    int8_t rel = (int8_t)fetch8(cpu);
    if (eval_386_jcc(reg32_read(&cpu->eflags), (uint8_t)(op & 0xFu))) {
      reg32_write(&cpu->eip,
                  (uint32_t)((int32_t)reg32_read(&cpu->eip) + rel));
    }
    goto step_done;
  }

  /* Group 1 Immediate ALU (0x80..0x83) */
  if ((op & 0xFCu) == 0x80u) {
    if ((op & 1u) == 0) {
      cpu->op_bits = 8;
    }
    cpu->s_bit = (op == 0x83);
    decode_modrm_and_sib_386(cpu, true);
    cpu->xi_alu_op = map_pla_alu386(cpu->reg_field);
    execute_386_microcode(cpu, (cpu->reg_field == 7) ? MC386_GRP1_CMP_IMM
                                                     : MC386_GRP1_RM_IMM);
    goto step_done;
  }

  /* TEST r/m, r (0x84..0x85) */
  if ((op & 0xFEu) == 0x84u) {
    if ((op & 1u) == 0) {
      cpu->op_bits = 8;
    }
    decode_modrm_and_sib_386(cpu, true);
    execute_386_microcode(cpu, MC386_TEST_RM_R);
    goto step_done;
  }

  /* XCHG r/m, r (0x86..0x87) */
  if ((op & 0xFEu) == 0x86u) {
    if ((op & 1u) == 0) {
      cpu->op_bits = 8;
    }
    decode_modrm_and_sib_386(cpu, true);
    execute_386_microcode(cpu, MC386_XCHG_R_RM);
    goto step_done;
  }

  /* MOV r/m, r (0x88..0x89) & MOV r, r/m (0x8A..0x8B) */
  if ((op & 0xFCu) == 0x88u) {
    if ((op & 1u) == 0) {
      cpu->op_bits = 8;
    }
    bool dir_reg = (op & 2u) != 0;
    decode_modrm_and_sib_386(cpu, dir_reg);
    execute_386_microcode(cpu, dir_reg ? MC386_MOV_R_RM : MC386_MOV_RM_R);
    goto step_done;
  }

  /* MOV r/m16, Sreg (0x8C) */
  if (op == 0x8C) {
    cpu->op_bits = 16;
    decode_modrm_and_sib_386(cpu, false);
    uint16_t sel = cpu->segs[cpu->reg_field % 6].selector;
    if (cpu->mod == 3) {
      eu386_write_reg(cpu, cpu->rm_field, sel, 16);
    } else {
      mmu_write16(cpu, get_active_seg_386(cpu), reg32_read(&cpu->ind), sel);
    }
    goto step_done;
  }

  /* LEA r16/32, m (0x8D) */
  if (op == 0x8D) {
    decode_modrm_and_sib_386(cpu, false);
    execute_386_microcode(cpu, MC386_LEA_R_M);
    goto step_done;
  }

  /* MOV Sreg, r/m16 (0x8E) */
  if (op == 0x8E) {
    cpu->op_bits = 16;
    decode_modrm_and_sib_386(cpu, true);
    load_segment_386(cpu, cpu->reg_field % 6, (uint16_t)mc386_read_bus(cpu, MB386_M));
    goto step_done;
  }

  /* POP r/m (0x8F) */
  if (op == 0x8F) {
    decode_modrm_and_sib_386(cpu, false);
    if (cpu->reg_field == 0) {
      uint32_t val = eu386_pop(cpu);
      if (cpu->mod == 3) {
        eu386_write_reg(cpu, cpu->rm_field, val, cpu->op_bits);
      } else {
        mmu_write_sized(cpu, get_active_seg_386(cpu), reg32_read(&cpu->ind),
                        val, cpu->op_bits);
      }
    }
    goto step_done;
  }

  /* NOP (0x90) & XCHG EAX/AX, reg (0x91..0x97) */
  if ((op & 0xF8u) == 0x90u) {
    if (op != 0x90) {
      cpu->reg_field = (uint8_t)(op & 7u);
      execute_386_microcode(cpu, MC386_XCHG_EAX_R);
    }
    goto step_done;
  }

  /* CWDE / CBW (0x98) & CDQ / CWD (0x99) */
  if (op == 0x98) {
    if (cpu->op_bits == 32) {
      int32_t v = (int16_t)reg32_read16(&cpu->regs[0]);
      reg32_write(&cpu->regs[0], (uint32_t)v);
    } else {
      int16_t v = (int8_t)reg32_read_lo8(&cpu->regs[0]);
      reg32_write16(&cpu->regs[0], (uint16_t)v);
    }
    goto step_done;
  }
  if (op == 0x99) {
    if (cpu->op_bits == 32) {
      int32_t v = (int32_t)reg32_read(&cpu->regs[0]);
      reg32_write(&cpu->regs[2], (v < 0) ? 0xFFFFFFFFu : 0u);
    } else {
      int16_t v = (int16_t)reg32_read16(&cpu->regs[0]);
      reg32_write16(&cpu->regs[2], (v < 0) ? 0xFFFFu : 0u);
    }
    goto step_done;
  }

  /* PUSHFD/F (0x9C), POPFD/F (0x9D), SAHF (0x9E), LAHF (0x9F) */
  if (op == 0x9C) {
    eu386_push(cpu, sanitize_386_eflags(reg32_read(&cpu->eflags)));
    goto step_done;
  }
  if (op == 0x9D) {
    uint32_t popped = eu386_pop(cpu);
    if (cpu->op_bits == 16) {
      uint32_t cur = reg32_read(&cpu->eflags);
      popped = (cur & 0xFFFF0000u) | (popped & 0xFFFFu);
    }
    reg32_write(&cpu->eflags, sanitize_386_eflags(popped));
    goto step_done;
  }
  if (op == 0x9E) {
    uint8_t ah = reg32_read_hi8(&cpu->regs[0]);
    reg32_write(&cpu->eflags,
                sanitize_386_eflags((reg32_read(&cpu->eflags) & ~0xFFu) | ah));
    goto step_done;
  }
  if (op == 0x9F) {
    reg32_write_hi8(&cpu->regs[0],
                    (uint8_t)(sanitize_386_eflags(reg32_read(&cpu->eflags)) &
                              0xFFu));
    goto step_done;
  }

  /* MOV AL/AX/EAX, [moffs] (0xA0..0xA3) */
  if ((op & 0xFCu) == 0xA0u) {
    if ((op & 1u) == 0) {
      cpu->op_bits = 8;
    }
    uint32_t moffs = (cpu->addr_bits == 32) ? fetch32(cpu) : fetch16(cpu);
    reg32_write(&cpu->ind, moffs);
    execute_386_microcode(cpu, (op & 2u) ? MC386_MOV_MEM_ACC
                                         : MC386_MOV_ACC_MEM);
    goto step_done;
  }

  /* String Group: MOVS, CMPS, STOS, LODS, SCAS (0xA4..0xAF) */
  if (op == 0xA4 || op == 0xA5 || op == 0xA6 || op == 0xA7 || op == 0xAA ||
      op == 0xAB || op == 0xAC || op == 0xAD || op == 0xAE || op == 0xAF) {
    if ((op & 1u) == 0) {
      cpu->op_bits = 8;
    }
    int32_t step = ((reg32_read(&cpu->eflags) & EFLAG_DF) ? -1 : 1) *
                   (int32_t)(cpu->op_bits / 8);
    int seg = get_active_seg_386(cpu);
    while (true) {
      uint32_t count = (cpu->addr_bits == 32) ? reg32_read(&cpu->regs[1])
                                              : reg32_read16(&cpu->regs[1]);
      if (cpu->rep_prefix && count == 0) {
        break;
      }

      uint32_t si = (cpu->addr_bits == 32) ? reg32_read(&cpu->regs[6])
                                           : reg32_read16(&cpu->regs[6]);
      uint32_t di = (cpu->addr_bits == 32) ? reg32_read(&cpu->regs[7])
                                           : reg32_read16(&cpu->regs[7]);

      if (op == 0xA4 || op == 0xA5) {
        uint32_t val = mmu_read_sized(cpu, seg, si, cpu->op_bits);
        mmu_write_sized(cpu, 0, di, val, cpu->op_bits);
        si = (uint32_t)((int32_t)si + step);
        di = (uint32_t)((int32_t)di + step);
      } else if (op == 0xA6 || op == 0xA7) {
        uint32_t v1 = mmu_read_sized(cpu, seg, si, cpu->op_bits);
        uint32_t v2 = mmu_read_sized(cpu, 0, di, cpu->op_bits);
        uint32_t f = reg32_read(&cpu->eflags);
        alu_386_execute(ALU386_CMP, word32_from_u32(v1), word32_from_u32(v2),
                        cpu->op_bits, &f, true);
        reg32_write(&cpu->eflags, f);
        si = (uint32_t)((int32_t)si + step);
        di = (uint32_t)((int32_t)di + step);
      } else if (op == 0xAA || op == 0xAB) {
        uint32_t val = eu386_read_reg(cpu, 0, cpu->op_bits);
        mmu_write_sized(cpu, 0, di, val, cpu->op_bits);
        di = (uint32_t)((int32_t)di + step);
      } else if (op == 0xAC || op == 0xAD) {
        uint32_t val = mmu_read_sized(cpu, seg, si, cpu->op_bits);
        eu386_write_reg(cpu, 0, val, cpu->op_bits);
        si = (uint32_t)((int32_t)si + step);
      } else {
        uint32_t v1 = eu386_read_reg(cpu, 0, cpu->op_bits);
        uint32_t v2 = mmu_read_sized(cpu, 0, di, cpu->op_bits);
        uint32_t f = reg32_read(&cpu->eflags);
        alu_386_execute(ALU386_CMP, word32_from_u32(v1), word32_from_u32(v2),
                        cpu->op_bits, &f, true);
        reg32_write(&cpu->eflags, f);
        di = (uint32_t)((int32_t)di + step);
      }

      if (cpu->addr_bits == 32) {
        reg32_write(&cpu->regs[6], si);
        reg32_write(&cpu->regs[7], di);
      } else {
        reg32_write16(&cpu->regs[6], (uint16_t)si);
        reg32_write16(&cpu->regs[7], (uint16_t)di);
      }
      cpu->micro_cycles += 4;

      if (cpu->rep_prefix) {
        count--;
        if (cpu->addr_bits == 32) {
          reg32_write(&cpu->regs[1], count);
        } else {
          reg32_write16(&cpu->regs[1], (uint16_t)count);
        }
        bool zf = (reg32_read(&cpu->eflags) & EFLAG_ZF) != 0;
        if (cpu->rep_prefix == 0xF3 &&
            (op == 0xA6 || op == 0xA7 || op == 0xAE || op == 0xAF) && !zf) {
          break;
        }
        if (cpu->rep_prefix == 0xF2 &&
            (op == 0xA6 || op == 0xA7 || op == 0xAE || op == 0xAF) && zf) {
          break;
        }
        if (count == 0) {
          break;
        }
      } else {
        break;
      }
    }
    goto step_done;
  }

  /* TEST AL/AX/EAX, imm (0xA8..0xA9) */
  if ((op & 0xFEu) == 0xA8u) {
    if ((op & 1u) == 0) {
      cpu->op_bits = 8;
    }
    execute_386_microcode(cpu, MC386_TEST_ACC_IMM);
    goto step_done;
  }

  /* MOV reg, imm (0xB0..0xBF) */
  if ((op & 0xF0u) == 0xB0u) {
    if ((op & 8u) == 0) {
      cpu->op_bits = 8;
    }
    cpu->reg_field = (uint8_t)(op & 7u);
    execute_386_microcode(cpu, MC386_MOV_R_IMM);
    goto step_done;
  }

  /* Shift / Rotate Group 2 (0xC0..0xC1, 0xD0..0xD3) */
  if ((op & 0xFEu) == 0xC0u || (op & 0xFCu) == 0xD0u) {
    if ((op & 1u) == 0) {
      cpu->op_bits = 8;
    }
    decode_modrm_and_sib_386(cpu, true);
    static const Alu386Op sh_ops[8] = {
        ALU386_ROL, ALU386_ROR, ALU386_RCL, ALU386_RCR,
        ALU386_SHL, ALU386_SHR, ALU386_SHL, ALU386_SAR};
    static const uint16_t sh_mc[8] = {
        MC386_ROL_RM, MC386_ROR_RM, MC386_RCL_RM, MC386_RCR_RM,
        MC386_SHL_RM, MC386_SHR_RM, MC386_SHL_RM, MC386_SAR_RM};
    uint8_t idx = (uint8_t)(cpu->reg_field & 7u);
    cpu->xi_alu_op = sh_ops[idx];
    uint8_t count = 1;
    if ((op & 0xFEu) == 0xC0u) {
      count = (uint8_t)(fetch8(cpu) & 0x1Fu);
    } else if (op & 2u) {
      count = (uint8_t)(reg32_read_lo8(&cpu->regs[1]) & 0x1Fu);
    }
    reg32_write(&cpu->tmp_c, count);
    execute_386_microcode(cpu, sh_mc[idx]);
    goto step_done;
  }

  /* RET near (0xC2, 0xC3) & RET far (0xCB) */
  if (op == 0xC2 || op == 0xC3) {
    uint32_t new_eip = eu386_pop(cpu);
    reg32_write(&cpu->eip, new_eip);
    if (op == 0xC2) {
      uint16_t pop_bytes = fetch16(cpu);
      reg32_write(&cpu->regs[4], reg32_read(&cpu->regs[4]) + pop_bytes);
    }
    goto step_done;
  }
  if (op == 0xCB) {
    uint32_t new_eip = eu386_pop(cpu);
    uint16_t new_cs = (uint16_t)eu386_pop(cpu);
    load_segment_386(cpu, 1, new_cs);
    reg32_write(&cpu->eip, new_eip);
    goto step_done;
  }

  /* LES (0xC4) & LDS (0xC5) */
  if (op == 0xC4 || op == 0xC5) {
    decode_modrm_and_sib_386(cpu, false);
    uint32_t addr = reg32_read(&cpu->ind);
    int seg = get_active_seg_386(cpu);
    uint32_t off = mmu_read_sized(cpu, seg, addr, cpu->op_bits);
    uint16_t sel = mmu_read16(cpu, seg, addr + (uint32_t)(cpu->op_bits / 8));
    eu386_write_reg(cpu, cpu->reg_field, off, cpu->op_bits);
    load_segment_386(cpu, (op == 0xC4) ? 0 : 3, sel);
    cpu->micro_cycles += 5;
    goto step_done;
  }

  /* MOV r/m, imm (0xC6..0xC7) */
  if (op == 0xC6 || op == 0xC7) {
    if (op == 0xC6) {
      cpu->op_bits = 8;
    }
    decode_modrm_and_sib_386(cpu, false);
    execute_386_microcode(cpu, MC386_MOV_RM_IMM);
    goto step_done;
  }

  /* ENTER (0xC8) & LEAVE (0xC9) */
  if (op == 0xC8) {
    uint16_t alloc_bytes = fetch16(cpu);
    uint8_t level = (uint8_t)(fetch8(cpu) & 0x1Fu);
    eu386_push(cpu, reg32_read(&cpu->regs[5]));
    uint32_t frame_ptr = reg32_read(&cpu->regs[4]);
    if (level > 0) {
      uint32_t ebp_ptr = reg32_read(&cpu->regs[5]);
      uint32_t step_sz = (cpu->op_bits == 32) ? 4u : 2u;
      for (uint8_t i = 1; i < level; i++) {
        ebp_ptr -= step_sz;
        eu386_push(cpu, mmu_read_sized(cpu, 2, ebp_ptr, cpu->op_bits));
      }
      eu386_push(cpu, frame_ptr);
    }
    reg32_write(&cpu->regs[5], frame_ptr);
    reg32_write(&cpu->regs[4], reg32_read(&cpu->regs[4]) - alloc_bytes);
    goto step_done;
  }
  if (op == 0xC9) {
    reg32_write(&cpu->regs[4], reg32_read(&cpu->regs[5]));
    reg32_write(&cpu->regs[5], eu386_pop(cpu));
    goto step_done;
  }

  /* INT 3 (0xCC), INT imm8 (0xCD), IRETD/IRET (0xCF) */
  if (op == 0xCC) {
    cpu386_raise_int(cpu, 3);
    goto step_done;
  }
  if (op == 0xCD) {
    cpu386_raise_int(cpu, fetch8(cpu));
    goto step_done;
  }
  if (op == 0xCF) {
    uint32_t new_eip = eu386_pop(cpu);
    uint16_t new_cs = (uint16_t)eu386_pop(cpu);
    uint32_t new_flags = eu386_pop(cpu);
    if (cpu->op_bits == 16) {
      new_flags = (reg32_read(&cpu->eflags) & 0xFFFF0000u) | (new_flags & 0xFFFFu);
    }
    reg32_write(&cpu->eflags, sanitize_386_eflags(new_flags));
    load_segment_386(cpu, 1, new_cs);
    reg32_write(&cpu->eip, new_eip);
    goto step_done;
  }

  /* LOOPNE / LOOPE / LOOP / JCXZ (0xE0..0xE3) */
  if (op >= 0xE0 && op <= 0xE3) {
    int8_t rel = (int8_t)fetch8(cpu);
    uint32_t cx = (cpu->addr_bits == 32) ? reg32_read(&cpu->regs[1])
                                          : reg32_read16(&cpu->regs[1]);
    bool jump = false;
    if (op == 0xE3) {
      jump = (cx == 0);
    } else {
      cx--;
      if (cpu->addr_bits == 32) {
        reg32_write(&cpu->regs[1], cx);
      } else {
        reg32_write16(&cpu->regs[1], (uint16_t)cx);
      }
      bool zf = (reg32_read(&cpu->eflags) & EFLAG_ZF) != 0;
      if (op == 0xE2) {
        jump = (cx != 0);
      } else if (op == 0xE1) {
        jump = (cx != 0 && zf);
      } else {
        jump = (cx != 0 && !zf);
      }
    }
    if (jump) {
      reg32_write(&cpu->eip,
                  (uint32_t)((int32_t)reg32_read(&cpu->eip) + rel));
    }
    goto step_done;
  }

  /* CALL rel (0xE8), JMP rel (0xE9), JMP FAR (0xEA), JMP rel8 (0xEB), HLT (0xF4) */
  if (op == 0xE8) {
    int32_t rel =
        (cpu->op_bits == 32) ? (int32_t)fetch32(cpu) : (int16_t)fetch16(cpu);
    uint32_t return_eip = reg32_read(&cpu->eip);
    eu386_push(cpu, return_eip);
    reg32_write(&cpu->eip, (uint32_t)((int32_t)return_eip + rel));
    goto step_done;
  }
  if (op == 0xE9) {
    int32_t rel =
        (cpu->op_bits == 32) ? (int32_t)fetch32(cpu) : (int16_t)fetch16(cpu);
    reg32_write(&cpu->eip, (uint32_t)((int32_t)reg32_read(&cpu->eip) + rel));
    goto step_done;
  }
  if (op == 0xEA) {
    uint32_t new_eip = (cpu->op_bits == 32) ? fetch32(cpu) : fetch16(cpu);
    uint16_t new_cs = fetch16(cpu);
    load_segment_386(cpu, 1, new_cs);
    reg32_write(&cpu->eip, new_eip);
    cpu->micro_cycles += 5;
    goto step_done;
  }
  if (op == 0xEB) {
    int8_t rel = (int8_t)fetch8(cpu);
    reg32_write(&cpu->eip, (uint32_t)((int32_t)reg32_read(&cpu->eip) + rel));
    goto step_done;
  }
  if (op == 0xF4) {
    cpu->halted = true;
    goto step_done;
  }

  /* Flag Ops: CMC, CLC, STC, CLI, STI, CLD, STD */
  if (op == 0xF5) {
    reg32_write(&cpu->eflags,
                sanitize_386_eflags(reg32_read(&cpu->eflags) ^ EFLAG_CF));
    goto step_done;
  }
  if (op == 0xF8) {
    reg32_write(&cpu->eflags,
                sanitize_386_eflags(reg32_read(&cpu->eflags) & ~EFLAG_CF));
    goto step_done;
  }
  if (op == 0xF9) {
    reg32_write(&cpu->eflags,
                sanitize_386_eflags(reg32_read(&cpu->eflags) | EFLAG_CF));
    goto step_done;
  }
  if (op == 0xFA) {
    reg32_write(&cpu->eflags,
                sanitize_386_eflags(reg32_read(&cpu->eflags) & ~EFLAG_IF));
    goto step_done;
  }
  if (op == 0xFB) {
    reg32_write(&cpu->eflags,
                sanitize_386_eflags(reg32_read(&cpu->eflags) | EFLAG_IF));
    goto step_done;
  }
  if (op == 0xFC) {
    reg32_write(&cpu->eflags,
                sanitize_386_eflags(reg32_read(&cpu->eflags) & ~EFLAG_DF));
    goto step_done;
  }
  if (op == 0xFD) {
    reg32_write(&cpu->eflags,
                sanitize_386_eflags(reg32_read(&cpu->eflags) | EFLAG_DF));
    goto step_done;
  }

  /* Group 3 Unary / MUL / IMUL / DIV / IDIV (0xF6..0xF7) */
  if (op == 0xF6 || op == 0xF7) {
    if ((op & 1u) == 0) {
      cpu->op_bits = 8;
    }
    decode_modrm_and_sib_386(cpu, true);
    if (cpu->reg_field == 0 || cpu->reg_field == 1) {
      uint32_t imm = fetch_imm_sized(cpu, cpu->op_bits);
      uint32_t val = mc386_read_bus(cpu, MB386_M);
      uint32_t f = reg32_read(&cpu->eflags);
      alu_386_execute(ALU386_TEST, word32_from_u32(val), word32_from_u32(imm),
                      cpu->op_bits, &f, true);
      reg32_write(&cpu->eflags, f);
    } else if (cpu->reg_field == 2) {
      execute_386_microcode(cpu, MC386_NOT_RM);
    } else if (cpu->reg_field == 3) {
      execute_386_microcode(cpu, MC386_NEG_RM);
    } else if (cpu->reg_field == 4) { /* MUL */
      uint64_t a = eu386_read_reg(cpu, 0, cpu->op_bits);
      uint64_t b = mc386_read_bus(cpu, MB386_M);
      uint64_t prod = a * b;
      bool upper_nz = false;
      if (cpu->op_bits == 32) {
        reg32_write(&cpu->regs[0], (uint32_t)prod);
        reg32_write(&cpu->regs[2], (uint32_t)(prod >> 32));
        upper_nz = (prod >> 32) != 0;
      } else if (cpu->op_bits == 16) {
        reg32_write16(&cpu->regs[0], (uint16_t)prod);
        reg32_write16(&cpu->regs[2], (uint16_t)(prod >> 16));
        upper_nz = ((prod >> 16) & 0xFFFFu) != 0;
      } else {
        reg32_write16(&cpu->regs[0], (uint16_t)prod);
        upper_nz = ((prod >> 8) & 0xFFu) != 0;
      }
      reg32_write(&cpu->eflags,
                  sanitize_386_eflags(set_eflag_bit(
                      reg32_read(&cpu->eflags), EFLAG_CF | EFLAG_OF, upper_nz)));
      cpu->micro_cycles += 9;
    } else if (cpu->reg_field == 5) { /* IMUL */
      int64_t a = (cpu->op_bits == 32)
                      ? (int32_t)eu386_read_reg(cpu, 0, 32)
                      : ((cpu->op_bits == 16)
                             ? (int16_t)eu386_read_reg(cpu, 0, 16)
                             : (int8_t)eu386_read_reg(cpu, 0, 8));
      int64_t b = (cpu->op_bits == 32)
                      ? (int32_t)mc386_read_bus(cpu, MB386_M)
                      : ((cpu->op_bits == 16)
                             ? (int16_t)mc386_read_bus(cpu, MB386_M)
                             : (int8_t)mc386_read_bus(cpu, MB386_M));
      int64_t prod = a * b;
      bool ov = false;
      if (cpu->op_bits == 32) {
        reg32_write(&cpu->regs[0], (uint32_t)prod);
        reg32_write(&cpu->regs[2], (uint32_t)((uint64_t)prod >> 32));
        ov = (prod != (int64_t)(int32_t)(uint32_t)prod);
      } else if (cpu->op_bits == 16) {
        reg32_write16(&cpu->regs[0], (uint16_t)prod);
        reg32_write16(&cpu->regs[2], (uint16_t)((uint64_t)prod >> 16));
        ov = (prod != (int64_t)(int16_t)(uint16_t)prod);
      } else {
        reg32_write16(&cpu->regs[0], (uint16_t)prod);
        ov = (prod != (int64_t)(int8_t)(uint8_t)prod);
      }
      reg32_write(&cpu->eflags,
                  sanitize_386_eflags(set_eflag_bit(
                      reg32_read(&cpu->eflags), EFLAG_CF | EFLAG_OF, ov)));
      cpu->micro_cycles += 9;
    } else if (cpu->reg_field == 6) { /* DIV */
      uint32_t divisor = mc386_read_bus(cpu, MB386_M);
      if (divisor == 0) {
        cpu386_record_fault(cpu, 0u, 0u);
        goto step_done;
      }
      if (cpu->op_bits == 32) {
        uint64_t dividend = ((uint64_t)reg32_read(&cpu->regs[2]) << 32) |
                            reg32_read(&cpu->regs[0]);
        uint64_t q = dividend / divisor;
        uint64_t r = dividend % divisor;
        if (q > 0xFFFFFFFFULL) {
          cpu386_record_fault(cpu, 0u, 0u);
          goto step_done;
        }
        reg32_write(&cpu->regs[0], (uint32_t)q);
        reg32_write(&cpu->regs[2], (uint32_t)r);
      } else if (cpu->op_bits == 16) {
        uint32_t dividend = ((uint32_t)reg32_read16(&cpu->regs[2]) << 16) |
                            reg32_read16(&cpu->regs[0]);
        uint32_t q = dividend / divisor;
        uint32_t r = dividend % divisor;
        if (q > 0xFFFFu) {
          cpu386_record_fault(cpu, 0u, 0u);
          goto step_done;
        }
        reg32_write16(&cpu->regs[0], (uint16_t)q);
        reg32_write16(&cpu->regs[2], (uint16_t)r);
      } else {
        uint16_t dividend = reg32_read16(&cpu->regs[0]);
        uint16_t q = (uint16_t)(dividend / divisor);
        uint16_t r = (uint16_t)(dividend % divisor);
        if (q > 0xFFu) {
          cpu386_record_fault(cpu, 0u, 0u);
          goto step_done;
        }
        reg32_write_lo8(&cpu->regs[0], (uint8_t)q);
        reg32_write_hi8(&cpu->regs[0], (uint8_t)r);
      }
      cpu->micro_cycles += 14;
    } else if (cpu->reg_field == 7) { /* IDIV */
      if (cpu->op_bits == 32) {
        int32_t divisor = (int32_t)mc386_read_bus(cpu, MB386_M);
        if (divisor == 0) {
          cpu386_record_fault(cpu, 0u, 0u);
          goto step_done;
        }
        int64_t dividend = (int64_t)(((uint64_t)reg32_read(&cpu->regs[2]) << 32) |
                                     reg32_read(&cpu->regs[0]));
        if (dividend == INT64_MIN && divisor == -1) {
          cpu386_record_fault(cpu, 0u, 0u);
          goto step_done;
        }
        int64_t q = dividend / divisor;
        int64_t r = dividend % divisor;
        if (q < INT32_MIN || q > INT32_MAX) {
          cpu386_record_fault(cpu, 0u, 0u);
          goto step_done;
        }
        reg32_write(&cpu->regs[0], (uint32_t)(int32_t)q);
        reg32_write(&cpu->regs[2], (uint32_t)(int32_t)r);
      } else if (cpu->op_bits == 16) {
        int16_t divisor = (int16_t)mc386_read_bus(cpu, MB386_M);
        if (divisor == 0) {
          cpu386_record_fault(cpu, 0u, 0u);
          goto step_done;
        }
        int32_t dividend =
            (int32_t)(((uint32_t)reg32_read16(&cpu->regs[2]) << 16) |
                      reg32_read16(&cpu->regs[0]));
        if (dividend == INT32_MIN && divisor == -1) {
          cpu386_record_fault(cpu, 0u, 0u);
          goto step_done;
        }
        int32_t q = dividend / divisor;
        int32_t r = dividend % divisor;
        if (q < -32768 || q > 32767) {
          cpu386_record_fault(cpu, 0u, 0u);
          goto step_done;
        }
        reg32_write16(&cpu->regs[0], (uint16_t)(int16_t)q);
        reg32_write16(&cpu->regs[2], (uint16_t)(int16_t)r);
      } else {
        int8_t divisor = (int8_t)mc386_read_bus(cpu, MB386_M);
        if (divisor == 0) {
          cpu386_record_fault(cpu, 0u, 0u);
          goto step_done;
        }
        int16_t dividend = (int16_t)reg32_read16(&cpu->regs[0]);
        int32_t q = dividend / divisor;
        int32_t r = dividend % divisor;
        if (q < -128 || q > 127) {
          cpu386_record_fault(cpu, 0u, 0u);
          goto step_done;
        }
        reg32_write_lo8(&cpu->regs[0], (uint8_t)(int8_t)q);
        reg32_write_hi8(&cpu->regs[0], (uint8_t)(int8_t)r);
      }
      cpu->micro_cycles += 16;
    }
    goto step_done;
  }

  /* Group 4 (0xFE) & Group 5 (0xFF) */
  if (op == 0xFE || op == 0xFF) {
    if (op == 0xFE) {
      cpu->op_bits = 8;
    }
    decode_modrm_and_sib_386(cpu, true);
    if (cpu->reg_field == 0 || cpu->reg_field == 1) {
      uint32_t val = mc386_read_bus(cpu, MB386_M);
      uint32_t f = reg32_read(&cpu->eflags);
      Word32 res = alu_386_execute(
          (cpu->reg_field == 0) ? ALU386_INC : ALU386_DEC,
          word32_from_u32(val), word32_from_u32(1u), cpu->op_bits, &f, true);
      reg32_write(&cpu->eflags, f);
      uint32_t out = word32_to_u32(res);
      if (cpu->mod == 3) {
        eu386_write_reg(cpu, cpu->rm_field, out, cpu->op_bits);
      } else {
        mmu_write_sized(cpu, get_active_seg_386(cpu), reg32_read(&cpu->ind),
                        out, cpu->op_bits);
      }
    } else if (cpu->reg_field == 2 && op == 0xFF) {
      uint32_t target = mc386_read_bus(cpu, MB386_M);
      eu386_push(cpu, reg32_read(&cpu->eip));
      reg32_write(&cpu->eip, target);
    } else if (cpu->reg_field == 4 && op == 0xFF) {
      reg32_write(&cpu->eip, mc386_read_bus(cpu, MB386_M));
    } else if (cpu->reg_field == 6 && op == 0xFF) {
      eu386_push(cpu, mc386_read_bus(cpu, MB386_M));
    }
    goto step_done;
  }

  cpu386_record_fault(cpu, 6u, 0u); /* #UD */

step_done:
  cpu->transistor_switches += (silicon_switches_get() - sw_before);
}

#ifndef CPU_NO_MAIN

/* ============================================================================
 * 80386 PROTECTED MODE + PAGING + SIB + 32-BIT MICROCODE VERIFICATION
 * ============================================================================
 */

static void write_gdt_entry(uint8_t *ram, uint32_t addr, uint32_t base,
                            uint32_t limit, uint8_t access, uint8_t gran) {
  uint32_t lo = (limit & 0xFFFFu) | ((base & 0xFFFFu) << 16);
  uint32_t hi = ((base >> 16) & 0xFFu) | ((uint32_t)access << 8) |
                (limit & 0x000F0000u) | ((uint32_t)(gran & 0x0Fu) << 20) |
                (base & 0xFF000000u);
  ram[addr + 0] = (uint8_t)(lo & 0xFFu);
  ram[addr + 1] = (uint8_t)((lo >> 8) & 0xFFu);
  ram[addr + 2] = (uint8_t)((lo >> 16) & 0xFFu);
  ram[addr + 3] = (uint8_t)((lo >> 24) & 0xFFu);
  ram[addr + 4] = (uint8_t)(hi & 0xFFu);
  ram[addr + 5] = (uint8_t)((hi >> 8) & 0xFFu);
  ram[addr + 6] = (uint8_t)((hi >> 16) & 0xFFu);
  ram[addr + 7] = (uint8_t)((hi >> 24) & 0xFFu);
}

int main(int argc, char **argv) {
  bool trace = false;
  bool quiet = false;
  for (int i = 1; i < argc; i++) {
    if (strcmp(argv[i], "--trace") == 0) {
      trace = true;
    } else if (strcmp(argv[i], "--quiet") == 0) {
      quiet = true;
    } else if (strcmp(argv[i], "--help") == 0 || strcmp(argv[i], "-h") == 0) {
      printf("Usage: %s [--trace] [--quiet] [--help]\n", argv[0]);
      return EXIT_SUCCESS;
    }
  }

  bool silicon_ok = silicon_verify_primitives();

  if (!quiet) {
    printf("==================================================================="
           "==========\n");
    printf(" SPEC-EXACT 32-BIT INTEL 80386 CPU (TRANSISTORS -> MMU/PAGING -> "
           "MICROCODE)\n");
    printf("==================================================================="
           "==========\n\n");
  }

  static Intel80386 cpu;
  cpu386_init(&cpu);

  write_gdt_entry(cpu.ram, 0x00800, 0x00000000u, 0x00000u, 0x00, 0x00);
  write_gdt_entry(cpu.ram, 0x00808, 0x00000000u, 0xFFFFFu, 0x9A, 0x0C);
  write_gdt_entry(cpu.ram, 0x00810, 0x00000000u, 0xFFFFFu, 0x92, 0x0C);

  cpu.ram[0x00600] = 23;
  cpu.ram[0x00601] = 0;
  phys_write32(&cpu, 0x00602, 0x00000800u);

  phys_write32(&cpu, 0x02000, 0x00003003u);
  for (uint32_t page = 0; page < 16; page++) {
    phys_write32(&cpu, 0x03000u + page * 4u, (page << 12) | 0x03u);
  }
  phys_write32(&cpu, 0x03000u + (0x300u * 4u), 0x00015003u);

  cpu.ram[0xFFFF0] = 0xEA;
  cpu.ram[0xFFFF1] = 0x00;
  cpu.ram[0xFFFF2] = 0x05;
  cpu.ram[0xFFFF3] = 0x00;
  cpu.ram[0xFFFF4] = 0x00;

  static const uint8_t boot16[] = {
      0x31, 0xC0,
      0x8E, 0xD8,
      0x0F, 0x01, 0x16, 0x00, 0x06,
      0x66, 0xB8, 0x00, 0x20, 0x00, 0x00,
      0x0F, 0x22, 0xD8,
      0x66, 0xB8, 0x01, 0x00, 0x00, 0x80,
      0x0F, 0x22, 0xC0,
      0x66, 0xEA, 0x00, 0x10, 0x00, 0x00, 0x08, 0x00};
  memcpy(&cpu.ram[0x00500], boot16, sizeof(boot16));

  static const uint8_t kernel32[] = {
      0x66, 0xB8, 0x10, 0x00,
      0x8E, 0xD8,
      0x8E, 0xD0,
      0x8E, 0xC0,
      0x8E, 0xE0,
      0x8E, 0xE8,
      0xBC, 0x00, 0x90, 0x00, 0x00,

      0x54,
      0x5A,

      0xBB, 0x00, 0x00, 0x30, 0x00,
      0x31, 0xF6,
      0xB8, 0x11, 0x22, 0x33, 0x44,
      0x89, 0x44, 0xB3, 0x20,
      0x05, 0x11, 0x11, 0x11, 0x11,
      0x46,
      0x83, 0xFE, 0x04,
      0x75, 0xF1,

      0xB1, 0x80,
      0x0F, 0xB6, 0xC1,
      0xB9, 0x00, 0x03, 0x00, 0x00,
      0x0F, 0xAF, 0xC1,
      0x0F, 0xBC, 0xF8,
      0x0F, 0xBD, 0xE8,
      0x83, 0xF8, 0x00,
      0x0F, 0x95, 0xC3,

      0xE8, 0x02, 0x00, 0x00, 0x00,
      0xEB, 0x06,
      0x05, 0x00, 0x01, 0x00, 0x00,
      0xC3,

      0x60,
      0xB8, 0x00, 0x00, 0x00, 0x00,
      0x61,

      0x0F, 0xBA, 0xEE, 0x00,

      0x56,
      0x57,
      0x51,
      0xBE, 0x20, 0x00, 0x30, 0x00,
      0xBF, 0x40, 0x00, 0x30, 0x00,
      0xB9, 0x04, 0x00, 0x00, 0x00,
      0xF3, 0xA5,
      0x59,
      0x5F,
      0x5E,

      /* Test 8: Spec-exact 8-bit SAR AL, 1 on 0x80 -> 0xC0 into CH! */
      0xB5, 0x80,       /* MOV CH, 0x80 */
      0xD0, 0xFD,       /* SAR CH, 1    (CH = 0xC0!) */

      0xF4
  };
  memcpy(&cpu.ram[0x01000], kernel32, sizeof(kernel32));

  if (!quiet) {
    printf("1. Executing 16-Bit Real Mode -> 32-Bit Protected Mode + Paging "
           "Boot Sequence:\n");
  }
  int step = 0;
  while (!cpu.halted && step < 300) {
    cpu.trace_mc = !quiet && (trace || step == 15 || step == 16 || step == 20);
    if (cpu.trace_mc) {
      printf("  [Step %2d | CS:%04X EIP:%08X | Mode: %s | Paging: %s]\n", step,
             cpu.segs[1].selector, reg32_read(&cpu.eip),
             cpu.segs[1].d_bit ? "32-Bit USE32" : "16-Bit",
             (reg32_read(&cpu.cr0) & 0x80000000u) ? "ON" : "OFF");
    }
    cpu386_step(&cpu);
    step++;
  }

  uint32_t pde0 = phys_read32(&cpu, 0x02000u);
  uint32_t pte300 = phys_read32(&cpu, 0x03000u + 0x300u * 4u);

  bool sib_pass = true;
  for (uint32_t i = 0; i < 4; i++) {
    uint32_t val = phys_read32(&cpu, 0x00015020u + i * 4u);
    uint32_t exp = 0x44332211u + i * 0x11111111u;
    if (val != exp) {
      sib_pass = false;
    }
  }
  bool movsd_pass = true;
  for (uint32_t i = 0; i < 4; i++) {
    uint32_t val = phys_read32(&cpu, 0x00015040u + i * 4u);
    uint32_t exp = 0x44332211u + i * 0x11111111u;
    if (val != exp) {
      movsd_pass = false;
    }
  }

  uint32_t r_eax = reg32_read(&cpu.regs[0]);
  uint32_t r_edx = reg32_read(&cpu.regs[2]);
  uint8_t r_bl = reg32_read_lo8(&cpu.regs[3]);
  uint8_t r_ch = reg32_read_hi8(&cpu.regs[1]);
  uint32_t r_esp = reg32_read(&cpu.regs[4]);
  uint32_t r_ebp = reg32_read(&cpu.regs[5]);
  uint32_t r_esi = reg32_read(&cpu.regs[6]);
  uint32_t r_edi = reg32_read(&cpu.regs[7]);

  bool push_esp_pass = (r_edx == 0x00009000u);
  bool mul_pass = (r_eax == 0x00018100u);
  bool bitscan_pass = (r_edi == 15u && r_ebp == 16u);
  bool setcc_pass = (r_bl == 1u);
  bool pushad_pass = (r_esp == 0x00009000u);
  bool bts_pass = (r_esi == 5u);
  bool sar8_pass = (r_ch == 0xC0u);
  bool pmu_pass = ((pde0 & 0x20u) != 0) && ((pte300 & 0x60u) == 0x60u);
  bool all_ok = silicon_ok && cpu.halted && !cpu.fault_active && sib_pass &&
                movsd_pass && push_esp_pass && mul_pass && bitscan_pass &&
                setcc_pass && pushad_pass && bts_pass && sar8_pass && pmu_pass;

  if (!quiet) {
    printf("\n2. 80386 Protected Mode & Hardware Paging MMU Verification:\n");
    printf("   - Control Registers : CR0=0x%08X (PE=%u, PG=%u)  CR3=0x%08X\n",
           reg32_read(&cpu.cr0), (reg32_read(&cpu.cr0) & 1u),
           (reg32_read(&cpu.cr0) >> 31) & 1u, reg32_read(&cpu.cr3));
    printf("   - CS Descriptor     : Selector=0x%04X Base=0x%08X Limit=0x%08X "
           "D=%d G=%d\n",
           cpu.segs[1].selector, cpu.segs[1].base, cpu.segs[1].limit,
           cpu.segs[1].d_bit ? 1 : 0, cpu.segs[1].g_bit ? 1 : 0);
    printf("   - Page Table Walk   : PDE[0]=0x%08X (A=%u) -> PTE[0x300]=0x%08X "
           "(A=%u, D=%u)\n",
           pde0, (pde0 >> 5) & 1u, pte300, (pte300 >> 5) & 1u,
           (pte300 >> 6) & 1u);

    printf("\n3. Spec-Exact 80386 ISA & Microcode Verification:\n");
    printf("   - Silicon Primitives    : %s\n", silicon_ok ? "PASS" : "FAIL");
    printf("   - 80386 `PUSH ESP` Fix  : Popped EDX=0x%08X %s\n", r_edx,
           push_esp_pass ? "(PASS)" : "(FAIL)");
    printf("   - `MOVZX`+`IMUL`+`CALL` : EAX=0x%08X %s\n", r_eax,
           mul_pass ? "(PASS)" : "(FAIL)");
    printf("   - `BSF` & `BSR`         : BSF=%u, BSR=%u %s\n", r_edi, r_ebp,
           bitscan_pass ? "(PASS)" : "(FAIL)");
    printf("   - `SETNE BL`            : BL=%u %s\n", r_bl,
           setcc_pass ? "(PASS)" : "(FAIL)");
    printf("   - `PUSHAD` / `POPAD`    : ESP=0x%08X %s\n", r_esp,
           pushad_pass ? "(PASS)" : "(FAIL)");
    printf("   - `BTS ESI, 0`          : ESI=%u %s\n", r_esi,
           bts_pass ? "(PASS)" : "(FAIL)");
    printf("   - 8-bit `SAR CH, 1`     : 0x80 >> 1 = 0x%02X %s\n", r_ch,
           sar8_pass ? "(PASS)" : "(FAIL)");
    printf("   - 32-Bit SIB Paged Store: %s\n", sib_pass ? "PASS" : "FAIL");
    printf("   - `REP MOVSD` Paged Copy: %s\n\n", movsd_pass ? "PASS" : "FAIL");

    printf("4. Final 32-Bit Register File:\n");
    printf("   EAX=%08X  EBX=%08X  ECX=%08X  EDX=%08X\n",
           reg32_read(&cpu.regs[0]), reg32_read(&cpu.regs[3]),
           reg32_read(&cpu.regs[1]), reg32_read(&cpu.regs[2]));
    printf("   ESP=%08X  EBP=%08X  ESI=%08X  EDI=%08X\n",
           reg32_read(&cpu.regs[4]), reg32_read(&cpu.regs[5]),
           reg32_read(&cpu.regs[6]), reg32_read(&cpu.regs[7]));
    printf("   EIP=%08X  EFLAGS=%08X  FS=%04X  GS=%04X\n\n",
           reg32_read(&cpu.eip), reg32_read(&cpu.eflags),
           cpu.segs[4].selector, cpu.segs[5].selector);

    printf("5. Hardware Simulation Totals:\n");
    printf("   - 80386 Macro-Instructions : %llu\n",
           (unsigned long long)cpu.macro_instructions);
    printf("   - 80386 Microcode Cycles   : %llu\n",
           (unsigned long long)cpu.micro_cycles);
    printf("   - MMU Page Walks / TLB Hits: %llu walks / %llu TLB hits\n",
           (unsigned long long)cpu.page_walks, (unsigned long long)cpu.tlb_hits);
    printf("   - Total MOSFET Switches    : %llu transistor evaluations\n",
           (unsigned long long)cpu.transistor_switches);
    printf("   - Verification Status      : %s\n",
           all_ok ? "ALL PASS" : "FAILED");
    printf("==================================================================="
           "==========\n");
  }

  return all_ok ? EXIT_SUCCESS : EXIT_FAILURE;
}

#endif /* CPU_NO_MAIN */
