/**
 * @file x86_64.c
 * @brief Transistor-to-Long-Mode x86-64 / AMD64 64-Bit Microprocessor Simulator.
 *
 * Implements a complete bottom-up hardware simulation:
 *   - Layer 1 & 2: Switch-level PMOS/NMOS MOSFETs and CMOS gates (via include/silicon.h)
 *   - Layer 3: 64-bit ripple-carry adder, width-aware 64-bit barrel shifters,
 *              and spec-exact 8/16/32/64-bit ALU with CMOS parity & RFLAGS
 *   - Layer 4: Master-slave D-Flip-Flops -> 16x 64-bit GPRs (RAX..R15) with
 *              architectural 32-bit implicit zero-extension and REX 8-bit SPL..DIL
 *   - Layer 5: 64-bit MMU: 4-level paging (PML4 -> PDPT -> PD -> PT + 2MB/1GB
 *              large pages), 48-bit canonical checks, 64-entry TLB, #PF/#GP/#DE
 *   - Layer 6: 64-bit Microcode Engine, REX prefixes, RIP-relative, SIB scale x8,
 *              CPUID, CMOVcc, BSWAP, 128-bit MUL/DIV, and SYSCALL/SYSRET
 */

#include "include/silicon.h"

#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/* ============================================================================
 * LAYER 3: 64-BIT COMBINATIONAL LOGIC, BARREL SHIFTERS & 64-BIT ALU
 * ============================================================================
 */

typedef struct {
  Wire b[64];
} Word64;

static inline Word64 word64_from_u64(uint64_t val) {
  Word64 w;
  for (int i = 0; i < 64; i++) {
    w.b[i] = ((val >> i) & 1ULL) ? HIGH : LOW;
  }
  return w;
}

static inline uint64_t word64_to_u64(Word64 w) {
  uint64_t val = 0;
  for (int i = 0; i < 64; i++) {
    if (w.b[i] == HIGH) {
      val |= (1ULL << i);
    }
  }
  return val;
}

static inline Word64 adder_64bit(Word64 a, Word64 b, Wire cin,
                                 Wire carries[64]) {
  Word64 sum;
  Wire c = cin;
  for (int i = 0; i < 64; i++) {
    full_adder(a.b[i], b.b[i], c, &sum.b[i], &c);
    carries[i] = c;
  }
  return sum;
}

/** 64-bit Logarithmic Multiplexer Left Shifter (0..63 bits). */
static inline Word64 barrel_shifter_left_64bit(Word64 in, uint8_t shift_cnt) {
  shift_cnt &= 63u;
  Word64 cur = in;
  Word64 next;
  for (int stage = 0; stage < 6; stage++) {
    int shift_step = 1 << stage;
    Wire sel = (((unsigned)shift_cnt >> stage) & 1u) ? HIGH : LOW;
    for (int bit = 0; bit < 64; bit++) {
      Wire shifted_in = (bit >= shift_step) ? cur.b[bit - shift_step] : LOW;
      next.b[bit] = gate_mux2(cur.b[bit], shifted_in, sel);
    }
    cur = next;
  }
  return cur;
}

/**
 * @brief Width-aware 64-bit Logarithmic Multiplexer Right Shifter.
 * Properly replicates fill_bit above width_bits so 8/16/32-bit SAR/SHR
 * never shift in zero bits from inactive upper lanes.
 */
static inline Word64 barrel_shifter_right_64bit(Word64 in, uint8_t shift_cnt,
                                                Wire fill_bit, int width_bits) {
  shift_cnt &= 63u;
  Word64 cur = in;
  for (int bit = width_bits; bit < 64; bit++) {
    cur.b[bit] = fill_bit;
  }
  Word64 next;
  for (int stage = 0; stage < 6; stage++) {
    int shift_step = 1 << stage;
    Wire sel = (((unsigned)shift_cnt >> stage) & 1u) ? HIGH : LOW;
    for (int bit = 0; bit < width_bits; bit++) {
      Wire shifted_in =
          (bit + shift_step < width_bits) ? cur.b[bit + shift_step] : fill_bit;
      next.b[bit] = gate_mux2(cur.b[bit], shifted_in, sel);
    }
    for (int bit = width_bits; bit < 64; bit++) {
      next.b[bit] = LOW;
    }
    cur = next;
  }
  return cur;
}

/** Width-aware 64-bit Logarithmic Multiplexer Rotate Shifter (8/16/32/64 bits). */
static inline Word64 barrel_shifter_rot_64bit(Word64 in, uint8_t rot_cnt,
                                              bool rot_right, int width_bits) {
  if (width_bits <= 0) {
    width_bits = 64;
  }
  uint8_t amt = (uint8_t)(rot_cnt & (uint8_t)(width_bits - 1));
  Word64 cur = in;
  Word64 next;
  for (int stage = 0; stage < 6; stage++) {
    int shift_step = 1 << stage;
    Wire sel = (((unsigned)amt >> stage) & 1u) ? HIGH : LOW;
    for (int bit = 0; bit < width_bits; bit++) {
      int src_idx = rot_right ? ((bit + shift_step) % width_bits)
                              : ((bit - shift_step + width_bits) % width_bits);
      next.b[bit] = gate_mux2(cur.b[bit], cur.b[src_idx], sel);
    }
    for (int bit = width_bits; bit < 64; bit++) {
      next.b[bit] = LOW;
    }
    cur = next;
  }
  return cur;
}

/* RFLAGS Bit Definitions */
#define RFLAG_CF (1ULL << 0)
#define RFLAG_PF (1ULL << 2)
#define RFLAG_AF (1ULL << 4)
#define RFLAG_ZF (1ULL << 6)
#define RFLAG_SF (1ULL << 7)
#define RFLAG_TF (1ULL << 8)
#define RFLAG_IF (1ULL << 9)
#define RFLAG_DF (1ULL << 10)
#define RFLAG_OF (1ULL << 11)

static inline uint64_t sanitize_rflags(uint64_t f) {
  return (f & 0x00000000003C7FD5ULL) | (1ULL << 1);
}

static inline uint64_t set_rflag_bit(uint64_t f, uint64_t mask, bool cond) {
  return cond ? (f | mask) : (f & ~mask);
}

/** 8-input CMOS XNOR tree for Even Parity Flag on low byte. */
static inline Wire parity_even_low8_64(Word64 w) {
  Wire x01 = gate_xor(w.b[0], w.b[1]);
  Wire x23 = gate_xor(w.b[2], w.b[3]);
  Wire x45 = gate_xor(w.b[4], w.b[5]);
  Wire x67 = gate_xor(w.b[6], w.b[7]);
  return gate_xnor(gate_xor(x01, x23), gate_xor(x45, x67));
}

static inline Wire zero_detect_64(Word64 w, int width_bits) {
  Wire acc = LOW;
  for (int i = 0; i < width_bits; i++) {
    acc = gate_or(acc, w.b[i]);
  }
  return gate_not(acc);
}

typedef enum {
  ALU64_ADD,
  ALU64_OR,
  ALU64_ADC,
  ALU64_SBB,
  ALU64_AND,
  ALU64_SUB,
  ALU64_XOR,
  ALU64_CMP,
  ALU64_INC,
  ALU64_DEC,
  ALU64_TEST,
  ALU64_NOT,
  ALU64_NEG,
  ALU64_SHL,
  ALU64_SHR,
  ALU64_SAR,
  ALU64_ROL,
  ALU64_ROR,
  ALU64_RCL,
  ALU64_RCR
} Alu64Op;

static Word64 alu_64_execute(Alu64Op op, Word64 a, Word64 b, int bits,
                             uint64_t *rflags, bool update_flags) {
  Word64 out = word64_from_u64(0ULL);
  Wire carries[64] = {LOW};
  int msb = bits - 1;
  uint64_t mask =
      (bits == 64) ? 0xFFFFFFFFFFFFFFFFULL : ((1ULL << bits) - 1ULL);

  /* Mask inputs cleanly into transistor buses */
  for (int i = bits; i < 64; i++) {
    a.b[i] = LOW;
    b.b[i] = LOW;
  }

  Wire cf_in = ((*rflags) & RFLAG_CF) ? HIGH : LOW;
  Wire new_cf = cf_in;
  Wire new_af = ((*rflags) & RFLAG_AF) ? HIGH : LOW;
  Wire new_of = ((*rflags) & RFLAG_OF) ? HIGH : LOW;
  bool preserve_cf = false;
  bool is_logical = false;
  bool is_rotate = false;
  bool is_shift = false;

  switch (op) {
  case ALU64_ADD:
    out = adder_64bit(a, b, LOW, carries);
    new_cf = carries[msb];
    new_af = carries[3];
    new_of = gate_xor(carries[msb - 1], carries[msb]);
    break;

  case ALU64_ADC:
    out = adder_64bit(a, b, cf_in, carries);
    new_cf = carries[msb];
    new_af = carries[3];
    new_of = gate_xor(carries[msb - 1], carries[msb]);
    break;

  case ALU64_SUB:
  case ALU64_CMP: {
    Word64 inv_b;
    for (int i = 0; i < 64; i++) {
      inv_b.b[i] = gate_not(b.b[i]);
    }
    out = adder_64bit(a, inv_b, HIGH, carries);
    new_cf = gate_not(carries[msb]);
    new_af = gate_not(carries[3]);
    new_of = gate_xor(carries[msb - 1], carries[msb]);
    break;
  }

  case ALU64_SBB: {
    Word64 inv_b;
    for (int i = 0; i < 64; i++) {
      inv_b.b[i] = gate_not(b.b[i]);
    }
    out = adder_64bit(a, inv_b, gate_not(cf_in), carries);
    new_cf = gate_not(carries[msb]);
    new_af = gate_not(carries[3]);
    new_of = gate_xor(carries[msb - 1], carries[msb]);
    break;
  }

  case ALU64_INC:
    out = adder_64bit(a, word64_from_u64(1ULL), LOW, carries);
    new_af = carries[3];
    new_of = gate_xor(carries[msb - 1], carries[msb]);
    preserve_cf = true;
    break;

  case ALU64_DEC:
    out = adder_64bit(a, word64_from_u64(0xFFFFFFFFFFFFFFFFULL), LOW, carries);
    new_af = gate_not(carries[3]);
    new_of = gate_xor(carries[msb - 1], carries[msb]);
    preserve_cf = true;
    break;

  case ALU64_NEG: {
    Word64 inv_a;
    for (int i = 0; i < 64; i++) {
      inv_a.b[i] = gate_not(a.b[i]);
    }
    out = adder_64bit(word64_from_u64(0ULL), inv_a, HIGH, carries);
    new_cf = gate_not(zero_detect_64(a, bits));
    new_af = gate_not(carries[3]);
    new_of = gate_xor(carries[msb - 1], carries[msb]);
    break;
  }

  case ALU64_NOT:
    for (int i = 0; i < 64; i++) {
      out.b[i] = gate_not(a.b[i]);
    }
    update_flags = false;
    break;

  case ALU64_AND:
  case ALU64_TEST:
    for (int i = 0; i < 64; i++) {
      out.b[i] = gate_and(a.b[i], b.b[i]);
    }
    is_logical = true;
    break;

  case ALU64_OR:
    for (int i = 0; i < 64; i++) {
      out.b[i] = gate_or(a.b[i], b.b[i]);
    }
    is_logical = true;
    break;

  case ALU64_XOR:
    for (int i = 0; i < 64; i++) {
      out.b[i] = gate_xor(a.b[i], b.b[i]);
    }
    is_logical = true;
    break;

  case ALU64_SHL: {
    uint8_t cnt = (uint8_t)(word64_to_u64(b) & ((bits == 64) ? 63ULL : 31ULL));
    if (cnt == 0) {
      out = a;
      update_flags = false;
    } else {
      out = barrel_shifter_left_64bit(a, cnt);
      new_cf = (cnt <= (uint8_t)bits) ? a.b[bits - (int)cnt] : LOW;
      new_of = gate_xor(out.b[msb], new_cf);
      is_shift = true;
    }
    break;
  }

  case ALU64_SHR: {
    uint8_t cnt = (uint8_t)(word64_to_u64(b) & ((bits == 64) ? 63ULL : 31ULL));
    if (cnt == 0) {
      out = a;
      update_flags = false;
    } else {
      out = barrel_shifter_right_64bit(a, cnt, LOW, bits);
      new_cf = (cnt <= (uint8_t)bits) ? a.b[(int)cnt - 1] : LOW;
      new_of = a.b[msb];
      is_shift = true;
    }
    break;
  }

  case ALU64_SAR: {
    uint8_t cnt = (uint8_t)(word64_to_u64(b) & ((bits == 64) ? 63ULL : 31ULL));
    if (cnt == 0) {
      out = a;
      update_flags = false;
    } else {
      Wire sign_in = a.b[msb];
      out = barrel_shifter_right_64bit(a, cnt, sign_in, bits);
      new_cf = (cnt <= (uint8_t)bits) ? a.b[(int)cnt - 1] : sign_in;
      new_of = LOW;
      is_shift = true;
    }
    break;
  }

  case ALU64_ROL: {
    uint8_t raw_cnt =
        (uint8_t)(word64_to_u64(b) & ((bits == 64) ? 63ULL : 31ULL));
    if (raw_cnt == 0) {
      out = a;
      update_flags = false;
    } else {
      out = barrel_shifter_rot_64bit(a, raw_cnt, false, bits);
      new_cf = out.b[0];
      new_of = gate_xor(out.b[msb], new_cf);
      is_rotate = true;
    }
    break;
  }

  case ALU64_ROR: {
    uint8_t raw_cnt =
        (uint8_t)(word64_to_u64(b) & ((bits == 64) ? 63ULL : 31ULL));
    if (raw_cnt == 0) {
      out = a;
      update_flags = false;
    } else {
      out = barrel_shifter_rot_64bit(a, raw_cnt, true, bits);
      new_cf = out.b[msb];
      new_of = gate_xor(out.b[msb], out.b[msb - 1]);
      is_rotate = true;
    }
    break;
  }

  case ALU64_RCL: {
    uint8_t raw_cnt =
        (uint8_t)(word64_to_u64(b) & ((bits == 64) ? 63ULL : 31ULL));
    if (raw_cnt == 0) {
      out = a;
      update_flags = false;
    } else {
      uint8_t steps = (uint8_t)(raw_cnt % (uint8_t)(bits + 1));
      Word64 cur = a;
      Wire c = cf_in;
      for (uint8_t k = 0; k < steps; k++) {
        Wire top = cur.b[msb];
        for (int i = msb; i >= 1; i--) {
          cur.b[i] = cur.b[i - 1];
        }
        cur.b[0] = c;
        c = top;
      }
      out = cur;
      new_cf = c;
      new_of = gate_xor(out.b[msb], new_cf);
      is_rotate = true;
    }
    break;
  }

  case ALU64_RCR: {
    uint8_t raw_cnt =
        (uint8_t)(word64_to_u64(b) & ((bits == 64) ? 63ULL : 31ULL));
    if (raw_cnt == 0) {
      out = a;
      update_flags = false;
    } else {
      uint8_t steps = (uint8_t)(raw_cnt % (uint8_t)(bits + 1));
      Word64 cur = a;
      Wire c = cf_in;
      for (uint8_t k = 0; k < steps; k++) {
        Wire bot = cur.b[0];
        for (int i = 0; i < msb; i++) {
          cur.b[i] = cur.b[i + 1];
        }
        cur.b[msb] = c;
        c = bot;
      }
      out = cur;
      new_cf = c;
      new_of = gate_xor(out.b[msb], out.b[msb - 1]);
      is_rotate = true;
    }
    break;
  }
  }

  (void)mask;
  for (int i = bits; i < 64; i++) {
    out.b[i] = LOW;
  }

  if (update_flags) {
    uint64_t f = *rflags;
    if (is_rotate) {
      f = set_rflag_bit(f, RFLAG_CF, new_cf == HIGH);
      f = set_rflag_bit(f, RFLAG_OF, new_of == HIGH);
    } else {
      if (is_logical) {
        new_cf = LOW;
        new_of = LOW;
        new_af = LOW;
      }
      Wire zf = zero_detect_64(out, bits);
      Wire sf = out.b[msb];
      Wire pf = parity_even_low8_64(out);

      if (!preserve_cf) {
        f = set_rflag_bit(f, RFLAG_CF, new_cf == HIGH);
      }
      f = set_rflag_bit(f, RFLAG_PF, pf == HIGH);
      if (!is_shift) {
        f = set_rflag_bit(f, RFLAG_AF, new_af == HIGH);
      }
      f = set_rflag_bit(f, RFLAG_ZF, zf == HIGH);
      f = set_rflag_bit(f, RFLAG_SF, sf == HIGH);
      f = set_rflag_bit(f, RFLAG_OF, new_of == HIGH);
    }
    *rflags = sanitize_rflags(f);
  }

  return out;
}

/* ============================================================================
 * PURE ISO C11 128-BIT MULTIPLICATION & DIVISION HELPERS (NO __int128)
 * ============================================================================
 */

static void mul_u64_u64(uint64_t a, uint64_t b, uint64_t *hi_out,
                        uint64_t *lo_out) {
  uint64_t a_lo = (uint32_t)a;
  uint64_t a_hi = a >> 32;
  uint64_t b_lo = (uint32_t)b;
  uint64_t b_hi = b >> 32;

  uint64_t p0 = a_lo * b_lo;
  uint64_t p1 = a_lo * b_hi;
  uint64_t p2 = a_hi * b_lo;
  uint64_t p3 = a_hi * b_hi;

  uint64_t mid = (p0 >> 32) + (uint32_t)p1 + (uint32_t)p2;
  *lo_out = (p0 & 0xFFFFFFFFULL) | (mid << 32);
  *hi_out = p3 + (p1 >> 32) + (p2 >> 32) + (mid >> 32);
}

static bool div_u128_u64(uint64_t hi, uint64_t lo, uint64_t d, uint64_t *q_out,
                         uint64_t *r_out) {
  if (d == 0 || hi >= d) {
    return false;
  }
  uint64_t q = 0;
  uint64_t r = hi;
  for (int i = 63; i >= 0; i--) {
    bool r_msb = (r >> 63) != 0;
    r = (r << 1) | ((lo >> i) & 1ULL);
    if (r_msb || r >= d) {
      r -= d;
      q |= (1ULL << i);
    }
  }
  *q_out = q;
  *r_out = r;
  return true;
}

/* ============================================================================
 * LAYER 4: 64-BIT TRANSISTOR-BACKED REGISTER FILE (32-BIT ZERO EXTENSION)
 * ============================================================================
 */

typedef struct {
  DFF bit[64];
} Reg64;

static inline void reg64_init(Reg64 *r) {
  for (int i = 0; i < 64; i++) {
    dff_init(&r->bit[i]);
  }
}

static inline void reg64_write(Reg64 *r, uint64_t val) {
  for (int i = 0; i < 64; i++) {
    dff_write(&r->bit[i], ((val >> i) & 1ULL) ? HIGH : LOW);
  }
}

static inline uint64_t reg64_read(const Reg64 *r) {
  uint64_t val = 0;
  for (int i = 0; i < 64; i++) {
    if (dff_read(&r->bit[i]) == HIGH) {
      val |= (1ULL << i);
    }
  }
  return val;
}

static inline void reg64_write32(Reg64 *r, uint32_t val) {
  reg64_write(r, (uint64_t)val); /* 32-bit write implicitly zero-extends */
}

static inline uint32_t reg64_read32(const Reg64 *r) {
  return (uint32_t)reg64_read(r);
}

static inline void reg64_write16(Reg64 *r, uint16_t val) {
  for (int i = 0; i < 16; i++) {
    dff_write(&r->bit[i], (((unsigned)val >> i) & 1u) ? HIGH : LOW);
  }
}

static inline uint16_t reg64_read16(const Reg64 *r) {
  uint16_t val = 0;
  for (int i = 0; i < 16; i++) {
    if (dff_read(&r->bit[i]) == HIGH) {
      val = (uint16_t)(val | (uint16_t)(1u << i));
    }
  }
  return val;
}

static inline void reg64_write_lo8(Reg64 *r, uint8_t val) {
  for (int i = 0; i < 8; i++) {
    dff_write(&r->bit[i], (((unsigned)val >> i) & 1u) ? HIGH : LOW);
  }
}

static inline uint8_t reg64_read_lo8(const Reg64 *r) {
  uint8_t val = 0;
  for (int i = 0; i < 8; i++) {
    if (dff_read(&r->bit[i]) == HIGH) {
      val = (uint8_t)(val | (uint8_t)(1u << i));
    }
  }
  return val;
}

static inline void reg64_write_hi8(Reg64 *r, uint8_t val) {
  for (int i = 0; i < 8; i++) {
    dff_write(&r->bit[i + 8], (((unsigned)val >> i) & 1u) ? HIGH : LOW);
  }
}

static inline uint8_t reg64_read_hi8(const Reg64 *r) {
  uint8_t val = 0;
  for (int i = 0; i < 8; i++) {
    if (dff_read(&r->bit[i + 8]) == HIGH) {
      val = (uint8_t)(val | (uint8_t)(1u << i));
    }
  }
  return val;
}

/* ============================================================================
 * LAYER 5 & 6: 64-BIT MMU (4-LEVEL PAGING), TLB & MICROCODE ENGINE
 * ============================================================================
 */

#define PHYS_RAM_SIZE_64 (2u * 1024u * 1024u)

typedef struct {
  uint64_t vpn;
  uint64_t ppn;
  uint64_t pte_phys;
  bool valid;
  bool writable;
  bool large_page;
} TLBEntry64;

typedef struct {
  uint16_t selector;
  uint64_t base;
  uint32_t limit;
  bool present;
  bool l_bit;
  bool d_bit;
  bool g_bit;
} SegDescCache64;

struct X86_64CPU;
typedef struct X86_64CPU X86_64CPU;

static inline bool is_canonical_address(uint64_t addr) {
  uint64_t high = addr >> 47;
  return (high == 0 || high == 0x1FFFFULL);
}

typedef enum {
  MB64_NONE = 0,
  MB64_RAX,
  MB64_RCX,
  MB64_RDX,
  MB64_RBX,
  MB64_RSP,
  MB64_RBP,
  MB64_RSI,
  MB64_RDI,
  MB64_R8,
  MB64_R9,
  MB64_R10,
  MB64_R11,
  MB64_R12,
  MB64_R13,
  MB64_R14,
  MB64_R15,
  MB64_RIP,
  MB64_RFLAGS,
  MB64_R,
  MB64_M,
  MB64_TMPa,
  MB64_TMPb,
  MB64_TMPc,
  MB64_SIGMA,
  MB64_IND,
  MB64_OPR,
  MB64_IMM,
  MB64_IMM_SXT,
  MB64_STEP_SZ
} MicroBus64;

typedef enum {
  MACT64_NONE = 0,
  MACT64_ALU,
  MACT64_MEM_WRITE_M,
  MACT64_MEM_PUSH,
  MACT64_MEM_POP,
  MACT64_MEM_READ
} MicroAct64;

typedef struct {
  MicroBus64 src;
  MicroBus64 dst;
  MicroAct64 act;
  Alu64Op alu_op;
  bool use_xi;
  bool update_flags;
  bool rni;
  const char *comment;
} MicroInstr64;

enum {
  MC64_ALU_RM_R = 0x00,
  MC64_ALU_R_RM = 0x04,
  MC64_CMP_RM_R = 0x08,
  MC64_CMP_R_RM = 0x0C,
  MC64_ALU_ACC_IMM = 0x10,
  MC64_CMP_ACC_IMM = 0x14,
  MC64_GRP1_RM_IMM = 0x18,
  MC64_GRP1_CMP_IMM = 0x1C,
  MC64_MOV_RM_R = 0x20,
  MC64_MOV_R_RM = 0x24,
  MC64_MOV_R_IMM = 0x28,
  MC64_MOV_RM_IMM = 0x2C,
  MC64_INC_R = 0x30,
  MC64_DEC_R = 0x34,
  MC64_PUSH_R = 0x38,
  MC64_POP_R = 0x40,
  MC64_LEA_R_M = 0x48,
  MC64_CALL_REL = 0x50,
  MC64_RET_NEAR = 0x58,
  MC64_JMP_REL = 0x60,
  MC64_XCHG_R_RM = 0x68,
  MC64_XCHG_RAX_R = 0x70,
  MC64_TEST_RM_R = 0x78,
  MC64_TEST_ACC_IMM = 0x80,
  MC64_NOT_RM = 0x88,
  MC64_NEG_RM = 0x90,
  MC64_SHL_RM = 0x98,
  MC64_SHR_RM = 0xA0,
  MC64_SAR_RM = 0xA8,
  MC64_ROL_RM = 0xB0,
  MC64_ROR_RM = 0xB8,
  MC64_RCL_RM = 0xC0,
  MC64_RCR_RM = 0xC8
};

struct X86_64CPU {
  Reg64 regs[16];
  Reg64 rip;
  Reg64 rflags;
  SegDescCache64 segs[6];

  Reg64 cr0;
  Reg64 cr2;
  Reg64 cr3;
  Reg64 cr4;

  uint64_t msr_efer;
  uint64_t msr_star;
  uint64_t msr_lstar;
  uint64_t msr_sfmask;
  uint64_t msr_fs_base;
  uint64_t msr_gs_base;
  uint64_t msr_kernel_gs_base;

  uint64_t gdtr_base;
  uint16_t gdtr_limit;
  uint64_t idtr_base;
  uint16_t idtr_limit;

  Reg64 tmp_a;
  Reg64 tmp_b;
  Reg64 tmp_c;
  Reg64 sigma;
  Reg64 ind;
  Reg64 opr;

  TLBEntry64 tlb[64];
  uint64_t tlb_hits;
  uint64_t page_walks;
  uint64_t last_linear_addr;
  uint64_t last_phys_addr;

  MicroInstr64 mc_rom[256];
  uint16_t mc_pc;
  int op_bits;
  int addr_bits;
  int seg_override;
  int default_seg;
  uint8_t rep_prefix;
  uint8_t modrm, mod, reg_field, rm_field;
  bool s_bit;
  bool rex_w, rex_r, rex_x, rex_b, has_rex;
  Alu64Op xi_alu_op;

  bool halted;
  bool fault_active;
  uint8_t fault_vector;
  uint64_t fault_error_code;
  bool trace_mc;
  uint64_t macro_instructions;
  uint64_t micro_cycles;
  uint64_t transistor_switches;
  uint8_t ram[PHYS_RAM_SIZE_64];
};

static uint8_t phys_read8(const X86_64CPU *cpu, uint64_t paddr) {
  return cpu->ram[paddr & (PHYS_RAM_SIZE_64 - 1u)];
}

static void phys_write8(X86_64CPU *cpu, uint64_t paddr, uint8_t val) {
  cpu->ram[paddr & (PHYS_RAM_SIZE_64 - 1u)] = val;
}

static uint16_t phys_read16(const X86_64CPU *cpu, uint64_t paddr) {
  uint16_t lo = phys_read8(cpu, paddr);
  uint16_t hi = phys_read8(cpu, paddr + 1u);
  return (uint16_t)(lo | (hi << 8));
}

static void phys_write16(X86_64CPU *cpu, uint64_t paddr, uint16_t val) {
  phys_write8(cpu, paddr, (uint8_t)val);
  phys_write8(cpu, paddr + 1u, (uint8_t)(val >> 8));
}

static uint32_t phys_read32(const X86_64CPU *cpu, uint64_t paddr) {
  uint32_t lo = phys_read16(cpu, paddr);
  uint32_t hi = phys_read16(cpu, paddr + 2u);
  return lo | (hi << 16);
}

static void phys_write32(X86_64CPU *cpu, uint64_t paddr, uint32_t val) {
  phys_write16(cpu, paddr, (uint16_t)val);
  phys_write16(cpu, paddr + 2u, (uint16_t)(val >> 16));
}

static uint64_t phys_read64(const X86_64CPU *cpu, uint64_t paddr) {
  uint64_t lo = phys_read32(cpu, paddr);
  uint64_t hi = phys_read32(cpu, paddr + 4u);
  return lo | (hi << 32);
}

static void phys_write64(X86_64CPU *cpu, uint64_t paddr, uint64_t val) {
  phys_write32(cpu, paddr, (uint32_t)val);
  phys_write32(cpu, paddr + 4u, (uint32_t)(val >> 32));
}

static void tlb_flush(X86_64CPU *cpu) {
  memset(cpu->tlb, 0, sizeof(cpu->tlb));
}

static void tlb_invalidate_page(X86_64CPU *cpu, uint64_t vaddr) {
  uint64_t vpn = vaddr >> 12;
  uint32_t idx = (uint32_t)(vpn & 63ULL);
  if (cpu->tlb[idx].valid && cpu->tlb[idx].vpn == vpn) {
    cpu->tlb[idx].valid = false;
  }
}

static void cpu64_record_fault(X86_64CPU *cpu, uint8_t vec, uint64_t err) {
  cpu->fault_active = true;
  cpu->fault_vector = vec;
  cpu->fault_error_code = err;
  cpu->halted = true;
}

static uint64_t mmu_seg_base(const X86_64CPU *cpu, int seg_idx) {
  if (cpu->segs[1].l_bit) {
    if (seg_idx == 4) {
      return cpu->msr_fs_base;
    }
    if (seg_idx == 5) {
      return cpu->msr_gs_base;
    }
    return 0;
  }
  if (seg_idx == 4) {
    return cpu->msr_fs_base;
  }
  if (seg_idx == 5) {
    return cpu->msr_gs_base;
  }
  return cpu->segs[seg_idx].base;
}

static bool mmu_translate_64(X86_64CPU *cpu, int seg_idx, uint64_t offset,
                             bool is_write, bool is_exec, uint64_t *phys_out) {
  uint64_t base = mmu_seg_base(cpu, seg_idx);
  Wire carries[64];
  uint64_t linear = word64_to_u64(
      adder_64bit(word64_from_u64(base), word64_from_u64(offset), LOW, carries));
  cpu->last_linear_addr = linear;

  if (!is_canonical_address(linear)) {
    cpu64_record_fault(cpu, 13u, 0ULL); /* #GP(0) */
    return false;
  }

  uint64_t cr0 = reg64_read(&cpu->cr0);
  if ((cr0 & 0x80000000ULL) == 0 || (cpu->msr_efer & (1ULL << 10)) == 0) {
    cpu->last_phys_addr = linear & (PHYS_RAM_SIZE_64 - 1u);
    *phys_out = cpu->last_phys_addr;
    return true;
  }

  uint64_t vpn = linear >> 12;
  uint64_t page_off = linear & 0xFFFULL;
  uint32_t tlb_idx = (uint32_t)(vpn & 63ULL);

  if (cpu->tlb[tlb_idx].valid && cpu->tlb[tlb_idx].vpn == vpn) {
    if (is_write && !cpu->tlb[tlb_idx].writable && (cr0 & (1ULL << 16))) {
      reg64_write(&cpu->cr2, linear);
      cpu64_record_fault(cpu, 14u, 3ULL);
      return false;
    }
    cpu->tlb_hits++;
    if (is_write) {
      uint64_t pte = phys_read64(cpu, cpu->tlb[tlb_idx].pte_phys);
      phys_write64(cpu, cpu->tlb[tlb_idx].pte_phys, pte | 0x40ULL);
    }
    uint64_t phys = (cpu->tlb[tlb_idx].ppn << 12) | page_off;
    cpu->last_phys_addr = phys;
    *phys_out = phys;
    return true;
  }

  cpu->page_walks++;
  uint64_t pml4_base = reg64_read(&cpu->cr3) & 0x000FFFFFFFFFF000ULL;
  uint64_t pml4_idx = (linear >> 39) & 0x1FFULL;
  uint64_t pdpt_idx = (linear >> 30) & 0x1FFULL;
  uint64_t pd_idx = (linear >> 21) & 0x1FFULL;
  uint64_t pt_idx = (linear >> 12) & 0x1FFULL;

  uint64_t pml4e_phys = pml4_base + (pml4_idx * 8ULL);
  uint64_t pml4e = phys_read64(cpu, pml4e_phys);
  if ((pml4e & 1ULL) == 0) {
    reg64_write(&cpu->cr2, linear);
    cpu64_record_fault(cpu, 14u,
                       (is_write ? 2ULL : 0ULL) | (is_exec ? 16ULL : 0ULL));
    return false;
  }
  phys_write64(cpu, pml4e_phys, pml4e | 0x20ULL);

  uint64_t pdpt_base = pml4e & 0x000FFFFFFFFFF000ULL;
  uint64_t pdpte_phys = pdpt_base + (pdpt_idx * 8ULL);
  uint64_t pdpte = phys_read64(cpu, pdpte_phys);
  if ((pdpte & 1ULL) == 0) {
    reg64_write(&cpu->cr2, linear);
    cpu64_record_fault(cpu, 14u,
                       (is_write ? 2ULL : 0ULL) | (is_exec ? 16ULL : 0ULL));
    return false;
  }
  phys_write64(cpu, pdpte_phys, pdpte | 0x20ULL);

  /* 1 GB Huge Page (PS == 1 in PDPTE) */
  if (pdpte & (1ULL << 7)) {
    bool writable = ((pml4e & 2ULL) != 0) && ((pdpte & 2ULL) != 0);
    if (is_write && !writable && (cr0 & (1ULL << 16))) {
      reg64_write(&cpu->cr2, linear);
      cpu64_record_fault(cpu, 14u, 3ULL);
      return false;
    }
    if (is_exec && (cpu->msr_efer & (1ULL << 11)) && (pdpte & (1ULL << 63))) {
      reg64_write(&cpu->cr2, linear);
      cpu64_record_fault(cpu, 14u, 17ULL);
      return false;
    }
    if (is_write) {
      phys_write64(cpu, pdpte_phys, pdpte | 0x60ULL);
    }
    uint64_t phys = (pdpte & 0x000FFFFFC0000000ULL) | (linear & 0x3FFFFFFFULL);
    cpu->tlb[tlb_idx] = (TLBEntry64){vpn, phys >> 12, pdpte_phys, true,
                                     writable, true};
    cpu->last_phys_addr = phys;
    *phys_out = phys;
    return true;
  }

  uint64_t pd_base = pdpte & 0x000FFFFFFFFFF000ULL;
  uint64_t pde_phys = pd_base + (pd_idx * 8ULL);
  uint64_t pde = phys_read64(cpu, pde_phys);
  if ((pde & 1ULL) == 0) {
    reg64_write(&cpu->cr2, linear);
    cpu64_record_fault(cpu, 14u,
                       (is_write ? 2ULL : 0ULL) | (is_exec ? 16ULL : 0ULL));
    return false;
  }
  phys_write64(cpu, pde_phys, pde | 0x20ULL);

  /* 2 MB Large Page (PS == 1 in PDE) */
  if (pde & (1ULL << 7)) {
    bool writable =
        ((pml4e & 2ULL) != 0) && ((pdpte & 2ULL) != 0) && ((pde & 2ULL) != 0);
    if (is_write && !writable && (cr0 & (1ULL << 16))) {
      reg64_write(&cpu->cr2, linear);
      cpu64_record_fault(cpu, 14u, 3ULL);
      return false;
    }
    if (is_exec && (cpu->msr_efer & (1ULL << 11)) && (pde & (1ULL << 63))) {
      reg64_write(&cpu->cr2, linear);
      cpu64_record_fault(cpu, 14u, 17ULL);
      return false;
    }
    if (is_write) {
      phys_write64(cpu, pde_phys, pde | 0x60ULL);
    }
    uint64_t phys = (pde & 0x000FFFFFFFE00000ULL) | (linear & 0x1FFFFFULL);
    cpu->tlb[tlb_idx] = (TLBEntry64){vpn, phys >> 12, pde_phys, true,
                                     writable, true};
    cpu->last_phys_addr = phys;
    *phys_out = phys;
    return true;
  }

  uint64_t pt_base = pde & 0x000FFFFFFFFFF000ULL;
  uint64_t pte_phys = pt_base + (pt_idx * 8ULL);
  uint64_t pte = phys_read64(cpu, pte_phys);
  if ((pte & 1ULL) == 0) {
    reg64_write(&cpu->cr2, linear);
    cpu64_record_fault(cpu, 14u,
                       (is_write ? 2ULL : 0ULL) | (is_exec ? 16ULL : 0ULL));
    return false;
  }

  bool writable = ((pml4e & 2ULL) != 0) && ((pdpte & 2ULL) != 0) &&
                  ((pde & 2ULL) != 0) && ((pte & 2ULL) != 0);
  if (is_write && !writable && (cr0 & (1ULL << 16))) {
    reg64_write(&cpu->cr2, linear);
    cpu64_record_fault(cpu, 14u, 3ULL);
    return false;
  }
  if (is_exec && (cpu->msr_efer & (1ULL << 11)) && (pte & (1ULL << 63))) {
    reg64_write(&cpu->cr2, linear);
    cpu64_record_fault(cpu, 14u, 17ULL);
    return false;
  }

  pte |= 0x20ULL;
  if (is_write) {
    pte |= 0x40ULL;
  }
  phys_write64(cpu, pte_phys, pte);

  uint64_t ppn = (pte & 0x000FFFFFFFFFF000ULL) >> 12;
  cpu->tlb[tlb_idx] =
      (TLBEntry64){vpn, ppn, pte_phys, true, writable, false};

  uint64_t phys = (ppn << 12) | page_off;
  cpu->last_phys_addr = phys;
  *phys_out = phys;
  return true;
}

static uint8_t mmu_read8(X86_64CPU *cpu, int seg, uint64_t off) {
  uint64_t phys = 0;
  if (!mmu_translate_64(cpu, seg, off, false, seg == 1, &phys)) {
    return 0;
  }
  return phys_read8(cpu, phys);
}

static void mmu_write8(X86_64CPU *cpu, int seg, uint64_t off, uint8_t val) {
  uint64_t phys = 0;
  if (!mmu_translate_64(cpu, seg, off, true, false, &phys)) {
    return;
  }
  phys_write8(cpu, phys, val);
}

static uint16_t mmu_read16(X86_64CPU *cpu, int seg, uint64_t off) {
  uint16_t lo = mmu_read8(cpu, seg, off);
  uint16_t hi = mmu_read8(cpu, seg, off + 1ULL);
  return (uint16_t)(lo | (hi << 8));
}

static void mmu_write16(X86_64CPU *cpu, int seg, uint64_t off, uint16_t val) {
  mmu_write8(cpu, seg, off, (uint8_t)val);
  mmu_write8(cpu, seg, off + 1ULL, (uint8_t)(val >> 8));
}

static uint32_t mmu_read32(X86_64CPU *cpu, int seg, uint64_t off) {
  uint32_t lo = mmu_read16(cpu, seg, off);
  uint32_t hi = mmu_read16(cpu, seg, off + 2ULL);
  return lo | (hi << 16);
}

static void mmu_write32(X86_64CPU *cpu, int seg, uint64_t off, uint32_t val) {
  mmu_write16(cpu, seg, off, (uint16_t)val);
  mmu_write16(cpu, seg, off + 2ULL, (uint16_t)(val >> 16));
}

static uint64_t mmu_read64(X86_64CPU *cpu, int seg, uint64_t off) {
  uint64_t lo = mmu_read32(cpu, seg, off);
  uint64_t hi = mmu_read32(cpu, seg, off + 4ULL);
  return lo | (hi << 32);
}

static void mmu_write64(X86_64CPU *cpu, int seg, uint64_t off, uint64_t val) {
  mmu_write32(cpu, seg, off, (uint32_t)val);
  mmu_write32(cpu, seg, off + 4ULL, (uint32_t)(val >> 32));
}

static uint64_t mmu_read_sized(X86_64CPU *cpu, int seg, uint64_t off,
                               int bits) {
  if (bits == 8) {
    return mmu_read8(cpu, seg, off);
  }
  if (bits == 16) {
    return mmu_read16(cpu, seg, off);
  }
  if (bits == 32) {
    return mmu_read32(cpu, seg, off);
  }
  return mmu_read64(cpu, seg, off);
}

static void mmu_write_sized(X86_64CPU *cpu, int seg, uint64_t off, uint64_t val,
                            int bits) {
  if (bits == 8) {
    mmu_write8(cpu, seg, off, (uint8_t)val);
  } else if (bits == 16) {
    mmu_write16(cpu, seg, off, (uint16_t)val);
  } else if (bits == 32) {
    mmu_write32(cpu, seg, off, (uint32_t)val);
  } else {
    mmu_write64(cpu, seg, off, val);
  }
}

static uint8_t fetch8(X86_64CPU *cpu) {
  uint64_t rip = reg64_read(&cpu->rip);
  uint8_t val = mmu_read8(cpu, 1, rip);
  if (!cpu->fault_active) {
    reg64_write(&cpu->rip, rip + 1ULL);
  }
  return val;
}

static uint16_t fetch16(X86_64CPU *cpu) {
  uint16_t lo = fetch8(cpu);
  uint16_t hi = fetch8(cpu);
  return (uint16_t)(lo | (hi << 8));
}

static uint32_t fetch32(X86_64CPU *cpu) {
  uint32_t lo = fetch16(cpu);
  uint32_t hi = fetch16(cpu);
  return lo | (hi << 16);
}

static uint64_t fetch64(X86_64CPU *cpu) {
  uint64_t lo = fetch32(cpu);
  uint64_t hi = fetch32(cpu);
  return lo | (hi << 32);
}

static uint64_t fetch_imm_sized(X86_64CPU *cpu, int bits) {
  if (bits == 8) {
    return fetch8(cpu);
  }
  if (bits == 16) {
    return fetch16(cpu);
  }
  if (bits == 32) {
    return fetch32(cpu);
  }
  return fetch64(cpu);
}

static uint64_t eu64_read_reg(const X86_64CPU *cpu, int idx, int bits,
                              bool has_rex) {
  idx &= 15;
  if (bits == 64) {
    return reg64_read(&cpu->regs[idx]);
  }
  if (bits == 32) {
    return reg64_read32(&cpu->regs[idx]);
  }
  if (bits == 16) {
    return reg64_read16(&cpu->regs[idx]);
  }
  if (has_rex || idx < 4) {
    return reg64_read_lo8(&cpu->regs[idx]);
  }
  return reg64_read_hi8(&cpu->regs[idx - 4]);
}

static void eu64_write_reg(X86_64CPU *cpu, int idx, uint64_t val, int bits,
                           bool has_rex) {
  idx &= 15;
  if (bits == 64) {
    reg64_write(&cpu->regs[idx], val);
  } else if (bits == 32) {
    reg64_write32(&cpu->regs[idx], (uint32_t)val);
  } else if (bits == 16) {
    reg64_write16(&cpu->regs[idx], (uint16_t)val);
  } else if (has_rex || idx < 4) {
    reg64_write_lo8(&cpu->regs[idx], (uint8_t)val);
  } else {
    reg64_write_hi8(&cpu->regs[idx - 4], (uint8_t)val);
  }
}

static void eu64_push(X86_64CPU *cpu, uint64_t val) {
  uint64_t rsp = reg64_read(&cpu->regs[4]);
  uint64_t step = cpu->segs[1].l_bit ? ((cpu->op_bits == 16) ? 2ULL : 8ULL)
                                     : ((cpu->op_bits == 32) ? 4ULL : 2ULL);
  rsp -= step;
  reg64_write(&cpu->regs[4], rsp);
  mmu_write_sized(cpu, 2, rsp, val, (int)(step * 8ULL));
  cpu->micro_cycles += 2;
}

static uint64_t eu64_pop(X86_64CPU *cpu) {
  uint64_t rsp = reg64_read(&cpu->regs[4]);
  uint64_t step = cpu->segs[1].l_bit ? ((cpu->op_bits == 16) ? 2ULL : 8ULL)
                                     : ((cpu->op_bits == 32) ? 4ULL : 2ULL);
  uint64_t val = mmu_read_sized(cpu, 2, rsp, (int)(step * 8ULL));
  reg64_write(&cpu->regs[4], rsp + step);
  cpu->micro_cycles += 2;
  return val;
}

static void load_segment_64(X86_64CPU *cpu, int seg_idx, uint16_t sel) {
  cpu->segs[seg_idx].selector = sel;
  if ((reg64_read(&cpu->cr0) & 1ULL) == 0) {
    cpu->segs[seg_idx].base = (uint64_t)sel << 4;
    cpu->segs[seg_idx].limit = 0xFFFFu;
    cpu->segs[seg_idx].l_bit = false;
    cpu->segs[seg_idx].d_bit = false;
    cpu->segs[seg_idx].present = true;
    return;
  }

  uint32_t idx = (uint32_t)(sel >> 3);
  if ((uint32_t)(idx * 8u + 7u) > cpu->gdtr_limit && (sel & 0xFFFCu) != 0) {
    cpu64_record_fault(cpu, 13u, sel & 0xFFFCu);
    return;
  }
  uint64_t desc_addr = cpu->gdtr_base + ((uint64_t)idx * 8ULL);
  uint32_t lo = phys_read32(cpu, desc_addr);
  uint32_t hi = phys_read32(cpu, desc_addr + 4ULL);

  uint64_t base = (lo >> 16) | ((uint64_t)(hi & 0xFFu) << 16) |
                  ((uint64_t)(hi & 0xFF000000u));
  uint32_t limit = (lo & 0xFFFFu) | (hi & 0x000F0000u);
  bool g_bit = (hi & (1u << 23)) != 0;
  bool d_bit = (hi & (1u << 22)) != 0;
  bool l_bit = (hi & (1u << 21)) != 0;

  if (g_bit) {
    limit = (limit << 12) | 0xFFFu;
  }

  cpu->segs[seg_idx].base = base;
  cpu->segs[seg_idx].limit = limit;
  cpu->segs[seg_idx].g_bit = g_bit;
  cpu->segs[seg_idx].d_bit = d_bit;
  cpu->segs[seg_idx].l_bit = l_bit;
  cpu->segs[seg_idx].present = (hi & (1u << 15)) != 0;
}

static void build_64_microcode_rom(X86_64CPU *cpu) {
  memset(cpu->mc_rom, 0, sizeof(cpu->mc_rom));
  MicroInstr64 *rom = cpu->mc_rom;

  rom[MC64_ALU_RM_R + 0] = (MicroInstr64){MB64_M, MB64_TMPa, MACT64_NONE, 0, 0, false, false, "M -> TMPa"};
  rom[MC64_ALU_RM_R + 1] = (MicroInstr64){MB64_R, MB64_TMPb, MACT64_ALU, 0, 1, true, false, "R -> TMPb | XI ALU (F)"};
  rom[MC64_ALU_RM_R + 2] = (MicroInstr64){MB64_SIGMA, MB64_OPR, MACT64_MEM_WRITE_M, 0, 0, false, true, "SIGMA -> M | WB | RNI"};

  rom[MC64_ALU_R_RM + 0] = (MicroInstr64){MB64_R, MB64_TMPa, MACT64_NONE, 0, 0, false, false, "R -> TMPa"};
  rom[MC64_ALU_R_RM + 1] = (MicroInstr64){MB64_M, MB64_TMPb, MACT64_ALU, 0, 1, true, false, "M -> TMPb | XI ALU (F)"};
  rom[MC64_ALU_R_RM + 2] = (MicroInstr64){MB64_SIGMA, MB64_R, MACT64_NONE, 0, 0, false, true, "SIGMA -> R | RNI"};

  rom[MC64_CMP_RM_R + 0] = (MicroInstr64){MB64_M, MB64_TMPa, MACT64_NONE, 0, 0, false, false, "M -> TMPa"};
  rom[MC64_CMP_RM_R + 1] = (MicroInstr64){MB64_R, MB64_TMPb, MACT64_ALU, ALU64_CMP, 0, true, true, "R -> TMPb | CMP (F) | RNI"};

  rom[MC64_CMP_R_RM + 0] = (MicroInstr64){MB64_R, MB64_TMPa, MACT64_NONE, 0, 0, false, false, "R -> TMPa"};
  rom[MC64_CMP_R_RM + 1] = (MicroInstr64){MB64_M, MB64_TMPb, MACT64_ALU, ALU64_CMP, 0, true, true, "M -> TMPb | CMP (F) | RNI"};

  rom[MC64_ALU_ACC_IMM + 0] = (MicroInstr64){MB64_RAX, MB64_TMPa, MACT64_NONE, 0, 0, false, false, "RAX -> TMPa"};
  rom[MC64_ALU_ACC_IMM + 1] = (MicroInstr64){MB64_IMM, MB64_TMPb, MACT64_ALU, 0, 1, true, false, "IMM -> TMPb | XI ALU (F)"};
  rom[MC64_ALU_ACC_IMM + 2] = (MicroInstr64){MB64_SIGMA, MB64_RAX, MACT64_NONE, 0, 0, false, true, "SIGMA -> RAX | RNI"};

  rom[MC64_CMP_ACC_IMM + 0] = (MicroInstr64){MB64_RAX, MB64_TMPa, MACT64_NONE, 0, 0, false, false, "RAX -> TMPa"};
  rom[MC64_CMP_ACC_IMM + 1] = (MicroInstr64){MB64_IMM, MB64_TMPb, MACT64_ALU, ALU64_CMP, 0, true, true, "IMM -> TMPb | CMP (F) | RNI"};

  rom[MC64_GRP1_RM_IMM + 0] = (MicroInstr64){MB64_M, MB64_TMPa, MACT64_NONE, 0, 0, false, false, "M -> TMPa"};
  rom[MC64_GRP1_RM_IMM + 1] = (MicroInstr64){MB64_IMM_SXT, MB64_TMPb, MACT64_ALU, 0, 1, true, false, "IMM -> TMPb | XI ALU (F)"};
  rom[MC64_GRP1_RM_IMM + 2] = (MicroInstr64){MB64_SIGMA, MB64_OPR, MACT64_MEM_WRITE_M, 0, 0, false, true, "SIGMA -> M | WB | RNI"};

  rom[MC64_GRP1_CMP_IMM + 0] = (MicroInstr64){MB64_M, MB64_TMPa, MACT64_NONE, 0, 0, false, false, "M -> TMPa"};
  rom[MC64_GRP1_CMP_IMM + 1] = (MicroInstr64){MB64_IMM_SXT, MB64_TMPb, MACT64_ALU, ALU64_CMP, 0, true, true, "IMM -> TMPb | CMP (F) | RNI"};

  rom[MC64_MOV_RM_R + 0] = (MicroInstr64){MB64_R, MB64_OPR, MACT64_MEM_WRITE_M, 0, 0, false, true, "R -> M | WB | RNI"};
  rom[MC64_MOV_R_RM + 0] = (MicroInstr64){MB64_M, MB64_R, MACT64_NONE, 0, 0, false, true, "M -> R | RNI"};
  rom[MC64_MOV_R_IMM + 0] = (MicroInstr64){MB64_IMM, MB64_R, MACT64_NONE, 0, 0, false, true, "IMM -> R | RNI"};
  rom[MC64_MOV_RM_IMM + 0] = (MicroInstr64){MB64_IMM, MB64_OPR, MACT64_MEM_WRITE_M, 0, 0, false, true, "IMM -> M | WB | RNI"};
  rom[MC64_LEA_R_M + 0] = (MicroInstr64){MB64_IND, MB64_R, MACT64_NONE, 0, 0, false, true, "IND -> R | RNI"};

  rom[MC64_INC_R + 0] = (MicroInstr64){MB64_R, MB64_TMPa, MACT64_ALU, ALU64_INC, 0, true, false, "R -> TMPa | INC (F)"};
  rom[MC64_INC_R + 1] = (MicroInstr64){MB64_SIGMA, MB64_R, MACT64_NONE, 0, 0, false, true, "SIGMA -> R | RNI"};

  rom[MC64_DEC_R + 0] = (MicroInstr64){MB64_R, MB64_TMPa, MACT64_ALU, ALU64_DEC, 0, true, false, "R -> TMPa | DEC (F)"};
  rom[MC64_DEC_R + 1] = (MicroInstr64){MB64_SIGMA, MB64_R, MACT64_NONE, 0, 0, false, true, "SIGMA -> R | RNI"};

  rom[MC64_PUSH_R + 0] = (MicroInstr64){MB64_R, MB64_OPR, MACT64_NONE, 0, 0, false, false, "R -> OPR (Latches original RSP!)"};
  rom[MC64_PUSH_R + 1] = (MicroInstr64){MB64_RSP, MB64_TMPa, MACT64_NONE, 0, 0, false, false, "RSP -> TMPa"};
  rom[MC64_PUSH_R + 2] = (MicroInstr64){MB64_STEP_SZ, MB64_TMPb, MACT64_ALU, ALU64_SUB, 0, false, false, "STEP -> TMPb | SUB"};
  rom[MC64_PUSH_R + 3] = (MicroInstr64){MB64_SIGMA, MB64_RSP, MACT64_NONE, 0, 0, false, false, "SIGMA -> RSP"};
  rom[MC64_PUSH_R + 4] = (MicroInstr64){MB64_SIGMA, MB64_IND, MACT64_MEM_PUSH, 0, 0, false, true, "SIGMA -> IND | PUSH [SS:IND] | RNI"};

  rom[MC64_POP_R + 0] = (MicroInstr64){MB64_RSP, MB64_IND, MACT64_MEM_POP, 0, 0, false, false, "RSP -> IND | POP [SS:IND]"};
  rom[MC64_POP_R + 1] = (MicroInstr64){MB64_RSP, MB64_TMPa, MACT64_NONE, 0, 0, false, false, "RSP -> TMPa"};
  rom[MC64_POP_R + 2] = (MicroInstr64){MB64_STEP_SZ, MB64_TMPb, MACT64_ALU, ALU64_ADD, 0, false, false, "STEP -> TMPb | ADD"};
  rom[MC64_POP_R + 3] = (MicroInstr64){MB64_SIGMA, MB64_RSP, MACT64_NONE, 0, 0, false, false, "SIGMA -> RSP"};
  rom[MC64_POP_R + 4] = (MicroInstr64){MB64_OPR, MB64_R, MACT64_NONE, 0, 0, false, true, "OPR -> R | RNI"};

  rom[MC64_TEST_RM_R + 0] = (MicroInstr64){MB64_M, MB64_TMPa, MACT64_NONE, 0, 0, false, false, "M -> TMPa"};
  rom[MC64_TEST_RM_R + 1] = (MicroInstr64){MB64_R, MB64_TMPb, MACT64_ALU, ALU64_AND, 0, true, true, "R -> TMPb | TEST (F) | RNI"};

  rom[MC64_TEST_ACC_IMM + 0] = (MicroInstr64){MB64_RAX, MB64_TMPa, MACT64_NONE, 0, 0, false, false, "RAX -> TMPa"};
  rom[MC64_TEST_ACC_IMM + 1] = (MicroInstr64){MB64_IMM, MB64_TMPb, MACT64_ALU, ALU64_AND, 0, true, true, "IMM -> TMPb | TEST (F) | RNI"};

  rom[MC64_XCHG_R_RM + 0] = (MicroInstr64){MB64_M, MB64_TMPa, MACT64_NONE, 0, 0, false, false, "M -> TMPa"};
  rom[MC64_XCHG_R_RM + 1] = (MicroInstr64){MB64_R, MB64_OPR, MACT64_MEM_WRITE_M, 0, 0, false, false, "R -> M | WB"};
  rom[MC64_XCHG_R_RM + 2] = (MicroInstr64){MB64_TMPa, MB64_R, MACT64_NONE, 0, 0, false, true, "TMPa -> R | RNI"};

  rom[MC64_XCHG_RAX_R + 0] = (MicroInstr64){MB64_RAX, MB64_TMPa, MACT64_NONE, 0, 0, false, false, "RAX -> TMPa"};
  rom[MC64_XCHG_RAX_R + 1] = (MicroInstr64){MB64_R, MB64_RAX, MACT64_NONE, 0, 0, false, false, "R -> RAX"};
  rom[MC64_XCHG_RAX_R + 2] = (MicroInstr64){MB64_TMPa, MB64_R, MACT64_NONE, 0, 0, false, true, "TMPa -> R | RNI"};

  rom[MC64_NOT_RM + 0] = (MicroInstr64){MB64_M, MB64_TMPa, MACT64_ALU, ALU64_NOT, 0, false, false, "M -> TMPa | NOT"};
  rom[MC64_NOT_RM + 1] = (MicroInstr64){MB64_SIGMA, MB64_OPR, MACT64_MEM_WRITE_M, 0, 0, false, true, "SIGMA -> M | WB | RNI"};

  rom[MC64_NEG_RM + 0] = (MicroInstr64){MB64_M, MB64_TMPa, MACT64_ALU, ALU64_NEG, 0, true, false, "M -> TMPa | NEG (F)"};
  rom[MC64_NEG_RM + 1] = (MicroInstr64){MB64_SIGMA, MB64_OPR, MACT64_MEM_WRITE_M, 0, 0, false, true, "SIGMA -> M | WB | RNI"};

  rom[MC64_SHL_RM + 0] = (MicroInstr64){MB64_M, MB64_TMPa, MACT64_NONE, 0, 0, false, false, "M -> TMPa"};
  rom[MC64_SHL_RM + 1] = (MicroInstr64){MB64_TMPc, MB64_TMPb, MACT64_ALU, ALU64_SHL, 0, true, false, "TMPc -> TMPb | SHL (F)"};
  rom[MC64_SHL_RM + 2] = (MicroInstr64){MB64_SIGMA, MB64_OPR, MACT64_MEM_WRITE_M, 0, 0, false, true, "SIGMA -> M | WB | RNI"};

  rom[MC64_SHR_RM + 0] = (MicroInstr64){MB64_M, MB64_TMPa, MACT64_NONE, 0, 0, false, false, "M -> TMPa"};
  rom[MC64_SHR_RM + 1] = (MicroInstr64){MB64_TMPc, MB64_TMPb, MACT64_ALU, ALU64_SHR, 0, true, false, "TMPc -> TMPb | SHR (F)"};
  rom[MC64_SHR_RM + 2] = (MicroInstr64){MB64_SIGMA, MB64_OPR, MACT64_MEM_WRITE_M, 0, 0, false, true, "SIGMA -> M | WB | RNI"};

  rom[MC64_SAR_RM + 0] = (MicroInstr64){MB64_M, MB64_TMPa, MACT64_NONE, 0, 0, false, false, "M -> TMPa"};
  rom[MC64_SAR_RM + 1] = (MicroInstr64){MB64_TMPc, MB64_TMPb, MACT64_ALU, ALU64_SAR, 0, true, false, "TMPc -> TMPb | SAR (F)"};
  rom[MC64_SAR_RM + 2] = (MicroInstr64){MB64_SIGMA, MB64_OPR, MACT64_MEM_WRITE_M, 0, 0, false, true, "SIGMA -> M | WB | RNI"};

  rom[MC64_ROL_RM + 0] = (MicroInstr64){MB64_M, MB64_TMPa, MACT64_NONE, 0, 0, false, false, "M -> TMPa"};
  rom[MC64_ROL_RM + 1] = (MicroInstr64){MB64_TMPc, MB64_TMPb, MACT64_ALU, ALU64_ROL, 0, true, false, "TMPc -> TMPb | ROL (F)"};
  rom[MC64_ROL_RM + 2] = (MicroInstr64){MB64_SIGMA, MB64_OPR, MACT64_MEM_WRITE_M, 0, 0, false, true, "SIGMA -> M | WB | RNI"};

  rom[MC64_ROR_RM + 0] = (MicroInstr64){MB64_M, MB64_TMPa, MACT64_NONE, 0, 0, false, false, "M -> TMPa"};
  rom[MC64_ROR_RM + 1] = (MicroInstr64){MB64_TMPc, MB64_TMPb, MACT64_ALU, ALU64_ROR, 0, true, false, "TMPc -> TMPb | ROR (F)"};
  rom[MC64_ROR_RM + 2] = (MicroInstr64){MB64_SIGMA, MB64_OPR, MACT64_MEM_WRITE_M, 0, 0, false, true, "SIGMA -> M | WB | RNI"};

  rom[MC64_RCL_RM + 0] = (MicroInstr64){MB64_M, MB64_TMPa, MACT64_NONE, 0, 0, false, false, "M -> TMPa"};
  rom[MC64_RCL_RM + 1] = (MicroInstr64){MB64_TMPc, MB64_TMPb, MACT64_ALU, ALU64_RCL, 0, true, false, "TMPc -> TMPb | RCL (F)"};
  rom[MC64_RCL_RM + 2] = (MicroInstr64){MB64_SIGMA, MB64_OPR, MACT64_MEM_WRITE_M, 0, 0, false, true, "SIGMA -> M | WB | RNI"};

  rom[MC64_RCR_RM + 0] = (MicroInstr64){MB64_M, MB64_TMPa, MACT64_NONE, 0, 0, false, false, "M -> TMPa"};
  rom[MC64_RCR_RM + 1] = (MicroInstr64){MB64_TMPc, MB64_TMPb, MACT64_ALU, ALU64_RCR, 0, true, false, "TMPc -> TMPb | RCR (F)"};
  rom[MC64_RCR_RM + 2] = (MicroInstr64){MB64_SIGMA, MB64_OPR, MACT64_MEM_WRITE_M, 0, 0, false, true, "SIGMA -> M | WB | RNI"};
}

static int get_active_seg_64(const X86_64CPU *cpu) {
  return (cpu->seg_override >= 0) ? cpu->seg_override : cpu->default_seg;
}

static uint64_t mc64_read_bus(X86_64CPU *cpu, MicroBus64 id) {
  if (id >= MB64_RAX && id <= MB64_R15) {
    int idx = (int)id - (int)MB64_RAX;
    return eu64_read_reg(cpu, idx, (id == MB64_RSP) ? 64 : cpu->op_bits,
                         cpu->has_rex);
  }
  switch (id) {
  case MB64_RIP:
    return reg64_read(&cpu->rip);
  case MB64_RFLAGS:
    return reg64_read(&cpu->rflags);
  case MB64_R:
    return eu64_read_reg(cpu, cpu->reg_field, cpu->op_bits, cpu->has_rex);
  case MB64_M:
    if (cpu->mod == 3) {
      return eu64_read_reg(cpu, cpu->rm_field, cpu->op_bits, cpu->has_rex);
    }
    return reg64_read(&cpu->opr);
  case MB64_TMPa:
    return reg64_read(&cpu->tmp_a);
  case MB64_TMPb:
    return reg64_read(&cpu->tmp_b);
  case MB64_TMPc:
    return reg64_read(&cpu->tmp_c);
  case MB64_SIGMA:
    return reg64_read(&cpu->sigma);
  case MB64_IND:
    return reg64_read(&cpu->ind);
  case MB64_OPR:
    return reg64_read(&cpu->opr);
  case MB64_IMM:
    if (cpu->op_bits == 64) {
      return (uint64_t)(int64_t)(int32_t)fetch32(cpu);
    }
    return fetch_imm_sized(cpu, cpu->op_bits);
  case MB64_IMM_SXT:
    if (cpu->s_bit) {
      return (uint64_t)(int64_t)(int8_t)fetch8(cpu);
    }
    if (cpu->op_bits == 64) {
      return (uint64_t)(int64_t)(int32_t)fetch32(cpu);
    }
    return fetch_imm_sized(cpu, cpu->op_bits);
  case MB64_STEP_SZ:
    if (cpu->segs[1].l_bit) {
      return (cpu->op_bits == 16) ? 2ULL : 8ULL;
    }
    return (cpu->op_bits == 32) ? 4ULL : 2ULL;
  default:
    return 0ULL;
  }
}

static void mc64_write_bus(X86_64CPU *cpu, MicroBus64 id, uint64_t val) {
  if (id >= MB64_RAX && id <= MB64_R15) {
    int idx = (int)id - (int)MB64_RAX;
    eu64_write_reg(cpu, idx, val, (id == MB64_RSP) ? 64 : cpu->op_bits,
                   cpu->has_rex);
    return;
  }
  switch (id) {
  case MB64_RIP:
    reg64_write(&cpu->rip, val);
    break;
  case MB64_RFLAGS:
    reg64_write(&cpu->rflags, sanitize_rflags(val));
    break;
  case MB64_R:
    eu64_write_reg(cpu, cpu->reg_field, val, cpu->op_bits, cpu->has_rex);
    break;
  case MB64_M:
    if (cpu->mod == 3) {
      eu64_write_reg(cpu, cpu->rm_field, val, cpu->op_bits, cpu->has_rex);
    } else {
      reg64_write(&cpu->opr, val);
    }
    break;
  case MB64_TMPa:
    reg64_write(&cpu->tmp_a, val);
    break;
  case MB64_TMPb:
    reg64_write(&cpu->tmp_b, val);
    break;
  case MB64_TMPc:
    reg64_write(&cpu->tmp_c, val);
    break;
  case MB64_SIGMA:
    reg64_write(&cpu->sigma, val);
    break;
  case MB64_IND:
    reg64_write(&cpu->ind, val);
    break;
  case MB64_OPR:
    reg64_write(&cpu->opr, val);
    break;
  default:
    break;
  }
}

static void execute_64_microcode(X86_64CPU *cpu, uint16_t start_upc) {
  cpu->mc_pc = start_upc;
  while (true) {
    const MicroInstr64 *mi = &cpu->mc_rom[cpu->mc_pc];
    cpu->micro_cycles++;

    uint64_t bus_val = 0;
    if (mi->src != MB64_NONE) {
      bus_val = mc64_read_bus(cpu, mi->src);
      mc64_write_bus(cpu, mi->dst, bus_val);
    }

    if (mi->act == MACT64_ALU) {
      Alu64Op op = mi->use_xi ? cpu->xi_alu_op : mi->alu_op;
      uint64_t f = reg64_read(&cpu->rflags);
      int width = (mi->src == MB64_STEP_SZ) ? 64 : cpu->op_bits;
      Word64 res = alu_64_execute(op, word64_from_u64(reg64_read(&cpu->tmp_a)),
                                  word64_from_u64(reg64_read(&cpu->tmp_b)),
                                  width, &f, mi->update_flags);
      reg64_write(&cpu->sigma, word64_to_u64(res));
      if (mi->update_flags) {
        reg64_write(&cpu->rflags, f);
      }
    } else if (mi->act == MACT64_MEM_WRITE_M) {
      uint64_t opr = reg64_read(&cpu->opr);
      if (cpu->mod == 3) {
        eu64_write_reg(cpu, cpu->rm_field, opr, cpu->op_bits, cpu->has_rex);
      } else {
        mmu_write_sized(cpu, get_active_seg_64(cpu), reg64_read(&cpu->ind), opr,
                        cpu->op_bits);
      }
    } else if (mi->act == MACT64_MEM_PUSH) {
      int push_bits = cpu->segs[1].l_bit ? ((cpu->op_bits == 16) ? 16 : 64)
                                         : cpu->op_bits;
      mmu_write_sized(cpu, 2, reg64_read(&cpu->ind), reg64_read(&cpu->opr),
                      push_bits);
    } else if (mi->act == MACT64_MEM_POP) {
      int pop_bits = cpu->segs[1].l_bit ? ((cpu->op_bits == 16) ? 16 : 64)
                                        : cpu->op_bits;
      uint64_t v = mmu_read_sized(cpu, 2, reg64_read(&cpu->ind), pop_bits);
      reg64_write(&cpu->opr, v);
    } else if (mi->act == MACT64_MEM_READ) {
      uint64_t v = mmu_read_sized(cpu, get_active_seg_64(cpu),
                                  reg64_read(&cpu->ind), cpu->op_bits);
      reg64_write(&cpu->opr, v);
    }

    if (cpu->trace_mc) {
      printf("    [uPC 0x%02X] %-34s | bus=0x%016llX SIGMA=0x%016llX "
             "IND=0x%016llX OPR=0x%016llX\n",
             cpu->mc_pc, mi->comment ? mi->comment : "",
             (unsigned long long)bus_val,
             (unsigned long long)reg64_read(&cpu->sigma),
             (unsigned long long)reg64_read(&cpu->ind),
             (unsigned long long)reg64_read(&cpu->opr));
    }

    if (mi->rni || cpu->fault_active) {
      break;
    }
    cpu->mc_pc++;
  }
}

static void decode_modrm_and_sib_64(X86_64CPU *cpu, bool load_mem_to_opr) {
  cpu->modrm = fetch8(cpu);
  cpu->mod = (uint8_t)((cpu->modrm >> 6) & 3u);
  cpu->reg_field =
      (uint8_t)(((cpu->rex_r ? 1u : 0u) << 3) | ((cpu->modrm >> 3) & 7u));
  cpu->rm_field = (uint8_t)(((cpu->rex_b ? 1u : 0u) << 3) | (cpu->modrm & 7u));

  if (cpu->mod == 3) {
    return;
  }

  uint64_t ea = 0;
  cpu->default_seg = 3; /* DS */

  if (cpu->addr_bits == 16) {
    uint16_t bx = reg64_read16(&cpu->regs[3]);
    uint16_t bp = reg64_read16(&cpu->regs[5]);
    uint16_t si = reg64_read16(&cpu->regs[6]);
    uint16_t di = reg64_read16(&cpu->regs[7]);
    uint8_t rm3 = (uint8_t)(cpu->rm_field & 7u);

    if (rm3 == 2 || rm3 == 3 || (rm3 == 6 && cpu->mod != 0)) {
      cpu->default_seg = 2;
    }

    if (cpu->mod == 0 && rm3 == 6) {
      ea = fetch16(cpu);
    } else {
      switch (rm3) {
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
    bool is_64bit_mode = cpu->segs[1].l_bit;
    if ((cpu->rm_field & 7u) == 4u) {
      uint8_t sib = fetch8(cpu);
      uint8_t scale_pow = (uint8_t)((sib >> 6) & 3u);
      int index_reg = ((cpu->rex_x ? 1 : 0) << 3) | ((sib >> 3) & 7);
      int base_reg = ((cpu->rex_b ? 1 : 0) << 3) | (sib & 7);

      uint64_t scaled_index = 0;
      if (index_reg != 4) {
        uint64_t idx_v = (cpu->addr_bits == 64)
                             ? reg64_read(&cpu->regs[index_reg])
                             : reg64_read32(&cpu->regs[index_reg]);
        scaled_index = word64_to_u64(
            barrel_shifter_left_64bit(word64_from_u64(idx_v), scale_pow));
      }

      uint64_t base = 0;
      if (cpu->mod == 0 && (base_reg & 7) == 5) {
        base = (uint64_t)(int64_t)(int32_t)fetch32(cpu);
      } else {
        base = (cpu->addr_bits == 64) ? reg64_read(&cpu->regs[base_reg])
                                      : reg64_read32(&cpu->regs[base_reg]);
        if ((base_reg & 7) == 4 || (base_reg & 7) == 5) {
          cpu->default_seg = 2;
        }
        if (cpu->mod == 1) {
          base = (uint64_t)((int64_t)base + (int64_t)(int8_t)fetch8(cpu));
        } else if (cpu->mod == 2) {
          base = (uint64_t)((int64_t)base + (int64_t)(int32_t)fetch32(cpu));
        }
      }

      Wire carries[64];
      ea = word64_to_u64(adder_64bit(
          word64_from_u64(base), word64_from_u64(scaled_index), LOW, carries));
    } else if (is_64bit_mode && cpu->mod == 0 && (cpu->rm_field & 7u) == 5u) {
      int32_t disp = (int32_t)fetch32(cpu);
      uint64_t cur_rip = reg64_read(&cpu->rip);
      ea = (uint64_t)((int64_t)cur_rip + (int64_t)disp);
    } else if (!is_64bit_mode && cpu->mod == 0 && (cpu->rm_field & 7u) == 5u) {
      ea = (uint64_t)(int64_t)(int32_t)fetch32(cpu);
    } else {
      ea = (cpu->addr_bits == 64) ? reg64_read(&cpu->regs[cpu->rm_field])
                                  : reg64_read32(&cpu->regs[cpu->rm_field]);
      if ((cpu->rm_field & 7u) == 5u) {
        cpu->default_seg = 2;
      }
      if (cpu->mod == 1) {
        ea = (uint64_t)((int64_t)ea + (int64_t)(int8_t)fetch8(cpu));
      } else if (cpu->mod == 2) {
        ea = (uint64_t)((int64_t)ea + (int64_t)(int32_t)fetch32(cpu));
      }
    }
    if (cpu->addr_bits == 32) {
      ea &= 0xFFFFFFFFULL;
    }
  }

  reg64_write(&cpu->ind, ea);
  if (load_mem_to_opr && !cpu->fault_active) {
    uint64_t val = mmu_read_sized(cpu, get_active_seg_64(cpu), ea, cpu->op_bits);
    reg64_write(&cpu->opr, val);
  }
}

static bool eval_64_jcc(uint64_t f, uint8_t cond_code) {
  bool cf = (f & RFLAG_CF) != 0;
  bool zf = (f & RFLAG_ZF) != 0;
  bool sf = (f & RFLAG_SF) != 0;
  bool of = (f & RFLAG_OF) != 0;
  bool pf = (f & RFLAG_PF) != 0;

  switch (cond_code & 0xFu) {
  case 0x0:
    return of;
  case 0x1:
    return !of;
  case 0x2:
    return cf;
  case 0x3:
    return !cf;
  case 0x4:
    return zf;
  case 0x5:
    return !zf;
  case 0x6:
    return cf || zf;
  case 0x7:
    return !cf && !zf;
  case 0x8:
    return sf;
  case 0x9:
    return !sf;
  case 0xA:
    return pf;
  case 0xB:
    return !pf;
  case 0xC:
    return sf != of;
  case 0xD:
    return sf == of;
  case 0xE:
    return zf || (sf != of);
  case 0xF:
    return !zf && (sf == of);
  default:
    return false;
  }
}

static Alu64Op map_pla_alu64(uint8_t op3) {
  static const Alu64Op table[8] = {ALU64_ADD, ALU64_OR,  ALU64_ADC, ALU64_SBB,
                                   ALU64_AND, ALU64_SUB, ALU64_XOR, ALU64_CMP};
  return table[op3 & 7u];
}

static uint64_t compute_even_parity_64(uint64_t v) {
  return (parity_even_low8_64(word64_from_u64(v)) == HIGH) ? RFLAG_PF : 0ULL;
}

static void cpu64_init(X86_64CPU *cpu) {
  uint64_t sw_before = silicon_switches_get();
  memset(cpu, 0, sizeof(*cpu));
  for (int i = 0; i < 16; i++) {
    reg64_init(&cpu->regs[i]);
  }
  reg64_init(&cpu->rip);
  reg64_init(&cpu->rflags);
  reg64_init(&cpu->cr0);
  reg64_init(&cpu->cr2);
  reg64_init(&cpu->cr3);
  reg64_init(&cpu->cr4);
  reg64_init(&cpu->tmp_a);
  reg64_init(&cpu->tmp_b);
  reg64_init(&cpu->tmp_c);
  reg64_init(&cpu->sigma);
  reg64_init(&cpu->ind);
  reg64_init(&cpu->opr);

  build_64_microcode_rom(cpu);
  tlb_flush(cpu);

  reg64_write(&cpu->rflags, 0x00000002ULL);
  cpu->idtr_limit = 0x03FFu;
  for (int i = 0; i < 6; i++) {
    load_segment_64(cpu, i, 0x0000u);
  }
  load_segment_64(cpu, 1, 0xFFFFu);
  reg64_write(&cpu->rip, 0x00000000ULL);
  cpu->transistor_switches += (silicon_switches_get() - sw_before);
}

static void cpu64_step(X86_64CPU *cpu) {
  if (cpu->halted || cpu->fault_active) {
    return;
  }

  uint64_t sw_before = silicon_switches_get();
  bool is_long_mode = cpu->segs[1].l_bit;
  bool d_bit = cpu->segs[1].d_bit || is_long_mode;
  bool op_size = d_bit;
  bool addr_size = d_bit;
  cpu->seg_override = -1;
  cpu->default_seg = 3;
  cpu->rep_prefix = 0;
  cpu->s_bit = false;
  cpu->has_rex = false;
  cpu->rex_w = false;
  cpu->rex_r = false;
  cpu->rex_x = false;
  cpu->rex_b = false;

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
    } else if (is_long_mode && (op & 0xF0u) == 0x40u) {
      cpu->has_rex = true;
      cpu->rex_w = (op & 8u) != 0;
      cpu->rex_r = (op & 4u) != 0;
      cpu->rex_x = (op & 2u) != 0;
      cpu->rex_b = (op & 1u) != 0;
    } else {
      break;
    }
  }

  if (is_long_mode) {
    cpu->op_bits = cpu->rex_w ? 64 : (op_size ? 32 : 16);
    cpu->addr_bits = addr_size ? 64 : 32;
  } else {
    cpu->op_bits = op_size ? 32 : 16;
    cpu->addr_bits = addr_size ? 32 : 16;
  }

  cpu->macro_instructions++;

  /* 0x0F Extended Opcodes */
  if (op == 0x0F) {
    uint8_t op2 = fetch8(cpu);
    if (cpu->fault_active) {
      goto step_done;
    }

    if (op2 == 0x01) {
      uint8_t next_b = mmu_read8(cpu, 1, reg64_read(&cpu->rip));
      if (next_b == 0xF8) { /* SWAPGS */
        fetch8(cpu);
        uint64_t tmp = cpu->msr_gs_base;
        cpu->msr_gs_base = cpu->msr_kernel_gs_base;
        cpu->msr_kernel_gs_base = tmp;
        cpu->micro_cycles += 3;
        goto step_done;
      }

      decode_modrm_and_sib_64(cpu, false);
      uint64_t addr = reg64_read(&cpu->ind);
      int seg = get_active_seg_64(cpu);
      if (cpu->reg_field == 0) {
        mmu_write16(cpu, seg, addr, cpu->gdtr_limit);
        if (is_long_mode) {
          mmu_write64(cpu, seg, addr + 2ULL, cpu->gdtr_base);
        } else {
          mmu_write32(cpu, seg, addr + 2ULL, (uint32_t)cpu->gdtr_base);
        }
      } else if (cpu->reg_field == 1) {
        mmu_write16(cpu, seg, addr, cpu->idtr_limit);
        if (is_long_mode) {
          mmu_write64(cpu, seg, addr + 2ULL, cpu->idtr_base);
        } else {
          mmu_write32(cpu, seg, addr + 2ULL, (uint32_t)cpu->idtr_base);
        }
      } else if (cpu->reg_field == 2) {
        cpu->gdtr_limit = mmu_read16(cpu, seg, addr);
        cpu->gdtr_base = is_long_mode ? mmu_read64(cpu, seg, addr + 2ULL)
                                      : mmu_read32(cpu, seg, addr + 2ULL);
      } else if (cpu->reg_field == 3) {
        cpu->idtr_limit = mmu_read16(cpu, seg, addr);
        cpu->idtr_base = is_long_mode ? mmu_read64(cpu, seg, addr + 2ULL)
                                      : mmu_read32(cpu, seg, addr + 2ULL);
      } else if (cpu->reg_field == 7) {
        uint64_t lin = mmu_seg_base(cpu, seg) + addr;
        tlb_invalidate_page(cpu, lin);
      }
      cpu->micro_cycles += 4;
      goto step_done;
    }

    if (op2 == 0x05) { /* SYSCALL */
      reg64_write(&cpu->regs[1], reg64_read(&cpu->rip));
      reg64_write(&cpu->regs[11], reg64_read(&cpu->rflags));
      reg64_write(&cpu->rflags,
                  sanitize_rflags(reg64_read(&cpu->rflags) & ~cpu->msr_sfmask));
      if (cpu->msr_star != 0) {
        uint16_t kcs = (uint16_t)((cpu->msr_star >> 32) & 0xFFFCULL);
        uint16_t kss = (uint16_t)(kcs + 8u);
        if (kcs != 0) {
          load_segment_64(cpu, 1, kcs);
          load_segment_64(cpu, 2, kss);
        }
      }
      reg64_write(&cpu->rip, cpu->msr_lstar);
      cpu->micro_cycles += 5;
      goto step_done;
    }

    if (op2 == 0x07) { /* SYSRET */
      if (cpu->msr_star != 0) {
        uint16_t base_sel = (uint16_t)((cpu->msr_star >> 48) & 0xFFFFULL);
        uint16_t ucs = cpu->rex_w ? (uint16_t)((base_sel + 16u) | 3u)
                                  : (uint16_t)(base_sel | 3u);
        uint16_t uss = (uint16_t)((base_sel + 8u) | 3u);
        if (base_sel != 0) {
          load_segment_64(cpu, 1, ucs);
          load_segment_64(cpu, 2, uss);
        }
      }
      uint64_t ret_rip =
          cpu->rex_w ? reg64_read(&cpu->regs[1]) : reg64_read32(&cpu->regs[1]);
      reg64_write(&cpu->rip, ret_rip);
      reg64_write(&cpu->rflags,
                  sanitize_rflags((reg64_read(&cpu->regs[11]) & 0x3C7FD7ULL) |
                                  2ULL));
      cpu->micro_cycles += 5;
      goto step_done;
    }

    if (op2 == 0x20 || op2 == 0x22) {
      uint8_t m = fetch8(cpu);
      int cr_num = (m >> 3) & 7;
      int gpr_num = ((cpu->rex_b ? 1 : 0) << 3) | (m & 7);
      if (op2 == 0x20) {
        uint64_t v = (cr_num == 0)   ? reg64_read(&cpu->cr0)
                     : (cr_num == 2) ? reg64_read(&cpu->cr2)
                     : (cr_num == 3) ? reg64_read(&cpu->cr3)
                                     : reg64_read(&cpu->cr4);
        reg64_write(&cpu->regs[gpr_num], v);
      } else {
        uint64_t v = reg64_read(&cpu->regs[gpr_num]);
        if (cr_num == 0) {
          reg64_write(&cpu->cr0, v);
          if ((v & 0x80000000ULL) && (cpu->msr_efer & (1ULL << 8))) {
            cpu->msr_efer |= (1ULL << 10);
          }
        } else if (cr_num == 2) {
          reg64_write(&cpu->cr2, v);
        } else if (cr_num == 3) {
          reg64_write(&cpu->cr3, v);
          tlb_flush(cpu);
        } else if (cr_num == 4) {
          reg64_write(&cpu->cr4, v);
        }
      }
      cpu->micro_cycles += 3;
      goto step_done;
    }

    if (op2 == 0x30 || op2 == 0x32) {
      uint32_t msr_id = reg64_read32(&cpu->regs[1]);
      if (op2 == 0x30) {
        uint64_t val = ((uint64_t)reg64_read32(&cpu->regs[2]) << 32) |
                       reg64_read32(&cpu->regs[0]);
        if (msr_id == 0xC0000080u) {
          cpu->msr_efer = val;
        } else if (msr_id == 0xC0000081u) {
          cpu->msr_star = val;
        } else if (msr_id == 0xC0000082u) {
          cpu->msr_lstar = val;
        } else if (msr_id == 0xC0000084u) {
          cpu->msr_sfmask = val;
        } else if (msr_id == 0xC0000100u) {
          cpu->msr_fs_base = val;
        } else if (msr_id == 0xC0000101u) {
          cpu->msr_gs_base = val;
        } else if (msr_id == 0xC0000102u) {
          cpu->msr_kernel_gs_base = val;
        }
      } else {
        uint64_t val = 0;
        if (msr_id == 0xC0000080u) {
          val = cpu->msr_efer;
        } else if (msr_id == 0xC0000081u) {
          val = cpu->msr_star;
        } else if (msr_id == 0xC0000082u) {
          val = cpu->msr_lstar;
        } else if (msr_id == 0xC0000084u) {
          val = cpu->msr_sfmask;
        } else if (msr_id == 0xC0000100u) {
          val = cpu->msr_fs_base;
        } else if (msr_id == 0xC0000101u) {
          val = cpu->msr_gs_base;
        } else if (msr_id == 0xC0000102u) {
          val = cpu->msr_kernel_gs_base;
        }
        reg64_write32(&cpu->regs[0], (uint32_t)val);
        reg64_write32(&cpu->regs[2], (uint32_t)(val >> 32));
      }
      cpu->micro_cycles += 8;
      goto step_done;
    }

    /* CMOVcc r, r/m (0x0F 0x40..0x4F) */
    if ((op2 & 0xF0u) == 0x40u) {
      decode_modrm_and_sib_64(cpu, true);
      if (eval_64_jcc(reg64_read(&cpu->rflags), (uint8_t)(op2 & 0x0Fu))) {
        uint64_t src = mc64_read_bus(cpu, MB64_M);
        eu64_write_reg(cpu, cpu->reg_field, src, cpu->op_bits, cpu->has_rex);
      } else if (cpu->op_bits == 32) {
        /* 32-bit CMOVcc clears upper 32 bits even when condition is false! */
        uint32_t cur32 = (uint32_t)eu64_read_reg(cpu, cpu->reg_field, 32,
                                                 cpu->has_rex);
        eu64_write_reg(cpu, cpu->reg_field, cur32, 32, cpu->has_rex);
      }
      cpu->micro_cycles += 2;
      goto step_done;
    }

    if ((op2 & 0xF0u) == 0x80u) {
      int32_t rel = (int32_t)fetch32(cpu);
      if (eval_64_jcc(reg64_read(&cpu->rflags), (uint8_t)(op2 & 0xFu))) {
        reg64_write(&cpu->rip,
                    (uint64_t)((int64_t)reg64_read(&cpu->rip) + (int64_t)rel));
      }
      goto step_done;
    }

    if ((op2 & 0xF0u) == 0x90u) {
      decode_modrm_and_sib_64(cpu, false);
      uint8_t val =
          eval_64_jcc(reg64_read(&cpu->rflags), (uint8_t)(op2 & 0x0Fu)) ? 1u
                                                                         : 0u;
      if (cpu->mod == 3) {
        eu64_write_reg(cpu, cpu->rm_field, val, 8, cpu->has_rex);
      } else {
        mmu_write8(cpu, get_active_seg_64(cpu), reg64_read(&cpu->ind), val);
      }
      cpu->micro_cycles += 3;
      goto step_done;
    }

    /* PUSH/POP FS, GS */
    if (op2 == 0xA0) {
      eu64_push(cpu, cpu->segs[4].selector);
      goto step_done;
    }
    if (op2 == 0xA1) {
      load_segment_64(cpu, 4, (uint16_t)eu64_pop(cpu));
      goto step_done;
    }
    if (op2 == 0xA8) {
      eu64_push(cpu, cpu->segs[5].selector);
      goto step_done;
    }
    if (op2 == 0xA9) {
      load_segment_64(cpu, 5, (uint16_t)eu64_pop(cpu));
      goto step_done;
    }

    /* CPUID (0x0F 0xA2) */
    if (op2 == 0xA2) {
      uint32_t leaf = reg64_read32(&cpu->regs[0]);
      if (leaf == 0) {
        reg64_write32(&cpu->regs[0], 1u);
        reg64_write32(&cpu->regs[3], 0x6E617254u); /* "Tran" */
        reg64_write32(&cpu->regs[2], 0x3436726Fu); /* "or64" */
        reg64_write32(&cpu->regs[1], 0x74736973u); /* "sist" */
      } else if (leaf == 1) {
        reg64_write32(&cpu->regs[0], 0x00000F01u);
        reg64_write32(&cpu->regs[3], 0x00000000u);
        reg64_write32(&cpu->regs[1], 0x00000001u);
        reg64_write32(&cpu->regs[2], (1u << 3) | (1u << 6) | (1u << 15));
      } else if (leaf == 0x80000000u) {
        reg64_write32(&cpu->regs[0], 0x80000001u);
        reg64_write32(&cpu->regs[3], 0u);
        reg64_write32(&cpu->regs[1], 0u);
        reg64_write32(&cpu->regs[2], 0u);
      } else if (leaf == 0x80000001u) {
        reg64_write32(&cpu->regs[0], 0u);
        reg64_write32(&cpu->regs[3], 0u);
        reg64_write32(&cpu->regs[1], 0u);
        reg64_write32(&cpu->regs[2], (1u << 11) | (1u << 20) | (1u << 29));
      } else {
        reg64_write32(&cpu->regs[0], 0u);
        reg64_write32(&cpu->regs[3], 0u);
        reg64_write32(&cpu->regs[1], 0u);
        reg64_write32(&cpu->regs[2], 0u);
      }
      cpu->micro_cycles += 6;
      goto step_done;
    }

    if (op2 == 0xA3 || op2 == 0xAB || op2 == 0xB3 || op2 == 0xBB) {
      decode_modrm_and_sib_64(cpu, true);
      uint64_t mask = (uint64_t)(cpu->op_bits - 1);
      uint64_t bit_idx =
          eu64_read_reg(cpu, cpu->reg_field, cpu->op_bits, cpu->has_rex) & mask;
      uint64_t val = mc64_read_bus(cpu, MB64_M);
      uint64_t f = set_rflag_bit(reg64_read(&cpu->rflags), RFLAG_CF,
                                 ((val >> bit_idx) & 1ULL) != 0);
      reg64_write(&cpu->rflags, sanitize_rflags(f));

      if (op2 == 0xAB) {
        val |= (1ULL << bit_idx);
      } else if (op2 == 0xB3) {
        val &= ~(1ULL << bit_idx);
      } else if (op2 == 0xBB) {
        val ^= (1ULL << bit_idx);
      }
      if (op2 != 0xA3) {
        if (cpu->mod == 3) {
          eu64_write_reg(cpu, cpu->rm_field, val, cpu->op_bits, cpu->has_rex);
        } else {
          mmu_write_sized(cpu, get_active_seg_64(cpu), reg64_read(&cpu->ind),
                          val, cpu->op_bits);
        }
      }
      cpu->micro_cycles += 4;
      goto step_done;
    }

    if (op2 == 0xBA) {
      decode_modrm_and_sib_64(cpu, true);
      uint8_t bit_idx = (uint8_t)(fetch8(cpu) & (uint8_t)(cpu->op_bits - 1));
      uint64_t val = mc64_read_bus(cpu, MB64_M);
      uint64_t f = set_rflag_bit(reg64_read(&cpu->rflags), RFLAG_CF,
                                 ((val >> bit_idx) & 1ULL) != 0);
      reg64_write(&cpu->rflags, sanitize_rflags(f));

      if ((cpu->reg_field & 7u) == 5u) {
        val |= (1ULL << bit_idx);
      } else if ((cpu->reg_field & 7u) == 6u) {
        val &= ~(1ULL << bit_idx);
      } else if ((cpu->reg_field & 7u) == 7u) {
        val ^= (1ULL << bit_idx);
      }
      if ((cpu->reg_field & 7u) != 4u) {
        if (cpu->mod == 3) {
          eu64_write_reg(cpu, cpu->rm_field, val, cpu->op_bits, cpu->has_rex);
        } else {
          mmu_write_sized(cpu, get_active_seg_64(cpu), reg64_read(&cpu->ind),
                          val, cpu->op_bits);
        }
      }
      cpu->micro_cycles += 4;
      goto step_done;
    }

    if (op2 == 0xA4 || op2 == 0xA5 || op2 == 0xAC || op2 == 0xAD) {
      decode_modrm_and_sib_64(cpu, true);
      uint8_t mask = (cpu->op_bits == 64) ? 0x3Fu : 0x1Fu;
      uint8_t cnt = (op2 == 0xA4 || op2 == 0xAC)
                        ? (uint8_t)(fetch8(cpu) & mask)
                        : (uint8_t)(reg64_read_lo8(&cpu->regs[1]) & mask);
      if (cnt > 0 && cnt <= (uint8_t)cpu->op_bits) {
        uint64_t dst = mc64_read_bus(cpu, MB64_M);
        uint64_t src =
            eu64_read_reg(cpu, cpu->reg_field, cpu->op_bits, cpu->has_rex);
        uint64_t wmask = (cpu->op_bits == 64) ? 0xFFFFFFFFFFFFFFFFULL
                                              : ((1ULL << cpu->op_bits) - 1ULL);
        uint64_t res = 0;
        bool cf_out = false;
        if (op2 == 0xA4 || op2 == 0xA5) {
          cf_out = ((dst >> (cpu->op_bits - cnt)) & 1ULL) != 0;
          res = ((dst & wmask) << cnt) |
                ((src & wmask) >> (cpu->op_bits - cnt));
        } else {
          cf_out = ((dst >> (cnt - 1u)) & 1ULL) != 0;
          res = ((src & wmask) << (cpu->op_bits - cnt)) |
                ((dst & wmask) >> cnt);
        }
        res &= wmask;
        uint64_t f = reg64_read(&cpu->rflags);
        f = set_rflag_bit(f, RFLAG_CF, cf_out);
        f = set_rflag_bit(f, RFLAG_ZF, res == 0);
        f = set_rflag_bit(f, RFLAG_SF,
                          ((res >> (cpu->op_bits - 1)) & 1ULL) != 0);
        f = set_rflag_bit(f, RFLAG_PF, compute_even_parity_64(res) != 0);
        if (cnt == 1) {
          bool msb_res = ((res >> (cpu->op_bits - 1)) & 1ULL) != 0;
          bool msb_old = ((dst >> (cpu->op_bits - 1)) & 1ULL) != 0;
          f = set_rflag_bit(f, RFLAG_OF, msb_res != msb_old);
        }
        reg64_write(&cpu->rflags, sanitize_rflags(f));
        if (cpu->mod == 3) {
          eu64_write_reg(cpu, cpu->rm_field, res, cpu->op_bits, cpu->has_rex);
        } else {
          mmu_write_sized(cpu, get_active_seg_64(cpu), reg64_read(&cpu->ind),
                          res, cpu->op_bits);
        }
      }
      cpu->micro_cycles += 5;
      goto step_done;
    }

    if (op2 == 0xAF) {
      decode_modrm_and_sib_64(cpu, true);
      int64_t a = (cpu->op_bits == 64)
                      ? (int64_t)eu64_read_reg(cpu, cpu->reg_field, 64,
                                               cpu->has_rex)
                      : ((cpu->op_bits == 32)
                             ? (int64_t)(int32_t)eu64_read_reg(
                                   cpu, cpu->reg_field, 32, cpu->has_rex)
                             : (int64_t)(int16_t)eu64_read_reg(
                                   cpu, cpu->reg_field, 16, cpu->has_rex));
      int64_t b = (cpu->op_bits == 64)
                      ? (int64_t)mc64_read_bus(cpu, MB64_M)
                      : ((cpu->op_bits == 32)
                             ? (int64_t)(int32_t)mc64_read_bus(cpu, MB64_M)
                             : (int64_t)(int16_t)mc64_read_bus(cpu, MB64_M));
      uint64_t ua = (uint64_t)((a < 0) ? -a : a);
      uint64_t ub = (uint64_t)((b < 0) ? -b : b);
      uint64_t hi = 0, lo = 0;
      mul_u64_u64(ua, ub, &hi, &lo);
      bool neg_res = (a < 0) ^ (b < 0);
      if (neg_res) {
        lo = ~lo + 1ULL;
        hi = ~hi + (lo == 0 ? 1ULL : 0ULL);
      }
      bool ov = false;
      if (cpu->op_bits == 64) {
        uint64_t sign_ext = ((lo >> 63) != 0) ? 0xFFFFFFFFFFFFFFFFULL : 0ULL;
        ov = (hi != sign_ext);
      } else if (cpu->op_bits == 32) {
        int64_t s = a * b;
        ov = (s != (int64_t)(int32_t)(uint32_t)s);
      } else {
        int64_t s = a * b;
        ov = (s != (int64_t)(int16_t)(uint16_t)s);
      }
      reg64_write(&cpu->rflags,
                  sanitize_rflags(set_rflag_bit(
                      reg64_read(&cpu->rflags), RFLAG_CF | RFLAG_OF, ov)));
      eu64_write_reg(cpu, cpu->reg_field, lo, cpu->op_bits, cpu->has_rex);
      cpu->micro_cycles += 5;
      goto step_done;
    }

    if (op2 == 0xBC || op2 == 0xBD) {
      decode_modrm_and_sib_64(cpu, true);
      uint64_t src = mc64_read_bus(cpu, MB64_M);
      uint64_t f = reg64_read(&cpu->rflags);
      if (src == 0) {
        reg64_write(&cpu->rflags, sanitize_rflags(f | RFLAG_ZF));
      } else {
        reg64_write(&cpu->rflags, sanitize_rflags(f & ~RFLAG_ZF));
        uint64_t idx = 0;
        if (op2 == 0xBC) {
          while (((src >> idx) & 1ULL) == 0) {
            idx++;
          }
        } else {
          idx = (uint64_t)(cpu->op_bits - 1);
          while (((src >> idx) & 1ULL) == 0 && idx > 0) {
            idx--;
          }
        }
        eu64_write_reg(cpu, cpu->reg_field, idx, cpu->op_bits, cpu->has_rex);
      }
      cpu->micro_cycles += 5;
      goto step_done;
    }

    if (op2 == 0xB6 || op2 == 0xB7) {
      int dst_bits = cpu->op_bits;
      cpu->op_bits = (op2 == 0xB6) ? 8 : 16;
      decode_modrm_and_sib_64(cpu, true);
      uint64_t src = mc64_read_bus(cpu, MB64_M);
      eu64_write_reg(cpu, cpu->reg_field, src, dst_bits, cpu->has_rex);
      cpu->micro_cycles += 2;
      goto step_done;
    }

    if (op2 == 0xBE || op2 == 0xBF) {
      int dst_bits = cpu->op_bits;
      cpu->op_bits = (op2 == 0xBE) ? 8 : 16;
      decode_modrm_and_sib_64(cpu, true);
      uint64_t src = mc64_read_bus(cpu, MB64_M);
      int64_t sxt =
          (op2 == 0xBE) ? (int64_t)(int8_t)src : (int64_t)(int16_t)src;
      eu64_write_reg(cpu, cpu->reg_field, (uint64_t)sxt, dst_bits,
                     cpu->has_rex);
      cpu->micro_cycles += 2;
      goto step_done;
    }

    /* BSWAP r32/64 (0x0F 0xC8..0xCF) */
    if ((op2 & 0xF8u) == 0xC8u) {
      int reg = ((cpu->rex_b ? 1 : 0) << 3) | (op2 & 7);
      if (cpu->op_bits == 64) {
        uint64_t v = reg64_read(&cpu->regs[reg]);
        uint64_t sw = ((v & 0x00000000000000FFULL) << 56) |
                      ((v & 0x000000000000FF00ULL) << 40) |
                      ((v & 0x0000000000FF0000ULL) << 24) |
                      ((v & 0x00000000FF000000ULL) << 8) |
                      ((v & 0x000000FF00000000ULL) >> 8) |
                      ((v & 0x0000FF0000000000ULL) >> 24) |
                      ((v & 0x00FF000000000000ULL) >> 40) |
                      ((v & 0xFF00000000000000ULL) >> 56);
        reg64_write(&cpu->regs[reg], sw);
      } else {
        uint32_t v = reg64_read32(&cpu->regs[reg]);
        uint32_t sw = ((v & 0x000000FFu) << 24) | ((v & 0x0000FF00u) << 8) |
                      ((v & 0x00FF0000u) >> 8) | ((v & 0xFF000000u) >> 24);
        reg64_write32(&cpu->regs[reg], sw);
      }
      cpu->micro_cycles += 2;
      goto step_done;
    }

    cpu64_record_fault(cpu, 6u, 0ULL);
    goto step_done;
  }

  /* MOVSXD (0x63 in 64-bit mode) */
  if (is_long_mode && op == 0x63) {
    int dst_bits = cpu->op_bits;
    cpu->op_bits = 32;
    decode_modrm_and_sib_64(cpu, true);
    int32_t val32 = (int32_t)mc64_read_bus(cpu, MB64_M);
    eu64_write_reg(cpu, cpu->reg_field, (uint64_t)(int64_t)val32, dst_bits,
                   cpu->has_rex);
    cpu->micro_cycles += 2;
    goto step_done;
  }

  /* Legacy INC/DEC reg in Real/Compatibility Mode (0x40..0x4F) */
  if (!is_long_mode && (op & 0xF0u) == 0x40u) {
    cpu->reg_field = (uint8_t)(op & 7u);
    execute_64_microcode(cpu, (op & 8u) ? MC64_DEC_R : MC64_INC_R);
    goto step_done;
  }

  /* Standard ALU Operations (0x00..0x3D) */
  if ((op & 0xC0u) == 0x00u && (op & 6u) != 6u) {
    uint8_t alu_idx = (uint8_t)((op >> 3) & 7u);
    cpu->xi_alu_op = map_pla_alu64(alu_idx);
    if ((op & 1u) == 0) {
      cpu->op_bits = 8;
    }
    bool dir_reg = (op & 2u) != 0;
    bool is_cmp = (alu_idx == 7);

    if ((op & 4u) == 0) {
      decode_modrm_and_sib_64(cpu, true);
      execute_64_microcode(cpu, dir_reg ? (is_cmp ? MC64_CMP_R_RM : MC64_ALU_R_RM)
                                        : (is_cmp ? MC64_CMP_RM_R : MC64_ALU_RM_R));
    } else {
      execute_64_microcode(cpu, is_cmp ? MC64_CMP_ACC_IMM : MC64_ALU_ACC_IMM);
    }
    goto step_done;
  }

  /* PUSH/POP reg (0x50..0x5F) */
  if ((op & 0xF8u) == 0x50u) {
    cpu->reg_field = (uint8_t)(((cpu->rex_b ? 1u : 0u) << 3) | (op & 7u));
    if (is_long_mode && cpu->op_bits == 32) {
      cpu->op_bits = 64;
    }
    execute_64_microcode(cpu, MC64_PUSH_R);
    goto step_done;
  }
  if ((op & 0xF8u) == 0x58u) {
    cpu->reg_field = (uint8_t)(((cpu->rex_b ? 1u : 0u) << 3) | (op & 7u));
    if (is_long_mode && cpu->op_bits == 32) {
      cpu->op_bits = 64;
    }
    execute_64_microcode(cpu, MC64_POP_R);
    goto step_done;
  }

  /* PUSH imm (0x68, 0x6A) */
  if (op == 0x68) {
    uint64_t val =
        (cpu->op_bits == 16) ? fetch16(cpu) : (uint64_t)(int64_t)(int32_t)fetch32(cpu);
    eu64_push(cpu, val);
    goto step_done;
  }
  if (op == 0x6A) {
    eu64_push(cpu, (uint64_t)(int64_t)(int8_t)fetch8(cpu));
    goto step_done;
  }

  /* IMUL r, r/m, imm (0x69, 0x6B) */
  if (op == 0x69 || op == 0x6B) {
    decode_modrm_and_sib_64(cpu, true);
    int64_t a = (cpu->op_bits == 64)
                    ? (int64_t)mc64_read_bus(cpu, MB64_M)
                    : ((cpu->op_bits == 32)
                           ? (int64_t)(int32_t)mc64_read_bus(cpu, MB64_M)
                           : (int64_t)(int16_t)mc64_read_bus(cpu, MB64_M));
    int64_t imm = (op == 0x6B)
                      ? (int8_t)fetch8(cpu)
                      : ((cpu->op_bits == 16) ? (int16_t)fetch16(cpu)
                                              : (int32_t)fetch32(cpu));
    uint64_t ua = (uint64_t)((a < 0) ? -a : a);
    uint64_t ub = (uint64_t)((imm < 0) ? -imm : imm);
    uint64_t hi = 0, lo = 0;
    mul_u64_u64(ua, ub, &hi, &lo);
    if ((a < 0) ^ (imm < 0)) {
      lo = ~lo + 1ULL;
      hi = ~hi + (lo == 0 ? 1ULL : 0ULL);
    }
    bool ov = false;
    if (cpu->op_bits == 64) {
      ov = (hi != (((lo >> 63) != 0) ? 0xFFFFFFFFFFFFFFFFULL : 0ULL));
    } else if (cpu->op_bits == 32) {
      int64_t s = a * imm;
      ov = (s != (int64_t)(int32_t)(uint32_t)s);
    } else {
      int64_t s = a * imm;
      ov = (s != (int64_t)(int16_t)(uint16_t)s);
    }
    reg64_write(&cpu->rflags,
                sanitize_rflags(set_rflag_bit(reg64_read(&cpu->rflags),
                                              RFLAG_CF | RFLAG_OF, ov)));
    eu64_write_reg(cpu, cpu->reg_field, lo, cpu->op_bits, cpu->has_rex);
    cpu->micro_cycles += 5;
    goto step_done;
  }

  /* Jcc rel8 (0x70..0x7F) */
  if ((op & 0xF0u) == 0x70u) {
    int8_t rel = (int8_t)fetch8(cpu);
    if (eval_64_jcc(reg64_read(&cpu->rflags), (uint8_t)(op & 0xFu))) {
      reg64_write(&cpu->rip,
                  (uint64_t)((int64_t)reg64_read(&cpu->rip) + (int64_t)rel));
    }
    goto step_done;
  }

  /* Group 1 Immediate ALU (0x80..0x83) */
  if ((op & 0xFCu) == 0x80u) {
    if ((op & 1u) == 0) {
      cpu->op_bits = 8;
    }
    cpu->s_bit = (op == 0x83);
    decode_modrm_and_sib_64(cpu, true);
    cpu->xi_alu_op = map_pla_alu64(cpu->reg_field);
    execute_64_microcode(cpu, ((cpu->reg_field & 7u) == 7u)
                                  ? MC64_GRP1_CMP_IMM
                                  : MC64_GRP1_RM_IMM);
    goto step_done;
  }

  /* TEST r/m, r (0x84..0x85) */
  if ((op & 0xFEu) == 0x84u) {
    if ((op & 1u) == 0) {
      cpu->op_bits = 8;
    }
    decode_modrm_and_sib_64(cpu, true);
    execute_64_microcode(cpu, MC64_TEST_RM_R);
    goto step_done;
  }

  /* XCHG r/m, r (0x86..0x87) */
  if ((op & 0xFEu) == 0x86u) {
    if ((op & 1u) == 0) {
      cpu->op_bits = 8;
    }
    decode_modrm_and_sib_64(cpu, true);
    execute_64_microcode(cpu, MC64_XCHG_R_RM);
    goto step_done;
  }

  /* MOV r/m, r (0x88..0x89) & MOV r, r/m (0x8A..0x8B) */
  if ((op & 0xFCu) == 0x88u) {
    if ((op & 1u) == 0) {
      cpu->op_bits = 8;
    }
    bool dir_reg = (op & 2u) != 0;
    decode_modrm_and_sib_64(cpu, dir_reg);
    execute_64_microcode(cpu, dir_reg ? MC64_MOV_R_RM : MC64_MOV_RM_R);
    goto step_done;
  }

  /* MOV r/m16, Sreg (0x8C) & MOV Sreg, r/m16 (0x8E) */
  if (op == 0x8C) {
    cpu->op_bits = 16;
    decode_modrm_and_sib_64(cpu, false);
    uint16_t sel = cpu->segs[cpu->reg_field % 6].selector;
    if (cpu->mod == 3) {
      eu64_write_reg(cpu, cpu->rm_field, sel, 16, cpu->has_rex);
    } else {
      mmu_write16(cpu, get_active_seg_64(cpu), reg64_read(&cpu->ind), sel);
    }
    goto step_done;
  }
  if (op == 0x8E) {
    cpu->op_bits = 16;
    decode_modrm_and_sib_64(cpu, true);
    load_segment_64(cpu, cpu->reg_field % 6,
                    (uint16_t)mc64_read_bus(cpu, MB64_M));
    goto step_done;
  }

  /* LEA r, m (0x8D) */
  if (op == 0x8D) {
    decode_modrm_and_sib_64(cpu, false);
    execute_64_microcode(cpu, MC64_LEA_R_M);
    goto step_done;
  }

  /* POP r/m (0x8F) */
  if (op == 0x8F) {
    if (is_long_mode && cpu->op_bits == 32) {
      cpu->op_bits = 64;
    }
    decode_modrm_and_sib_64(cpu, false);
    if ((cpu->reg_field & 7u) == 0) {
      uint64_t val = eu64_pop(cpu);
      if (cpu->mod == 3) {
        eu64_write_reg(cpu, cpu->rm_field, val, cpu->op_bits, cpu->has_rex);
      } else {
        mmu_write_sized(cpu, get_active_seg_64(cpu), reg64_read(&cpu->ind), val,
                        cpu->op_bits);
      }
    }
    goto step_done;
  }

  /* NOP (0x90) & XCHG RAX, reg (0x91..0x97) */
  if ((op & 0xF8u) == 0x90u) {
    if (!(op == 0x90 && !cpu->rex_b)) {
      cpu->reg_field = (uint8_t)(((cpu->rex_b ? 1u : 0u) << 3) | (op & 7u));
      execute_64_microcode(cpu, MC64_XCHG_RAX_R);
    }
    goto step_done;
  }

  /* CBW / CWDE / CDQE (0x98) & CWD / CDQ / CQO (0x99) */
  if (op == 0x98) {
    if (cpu->op_bits == 64) {
      reg64_write(&cpu->regs[0],
                  (uint64_t)(int64_t)(int32_t)reg64_read32(&cpu->regs[0]));
    } else if (cpu->op_bits == 32) {
      reg64_write32(&cpu->regs[0],
                    (uint32_t)(int32_t)(int16_t)reg64_read16(&cpu->regs[0]));
    } else {
      reg64_write16(&cpu->regs[0],
                    (uint16_t)(int16_t)(int8_t)reg64_read_lo8(&cpu->regs[0]));
    }
    goto step_done;
  }
  if (op == 0x99) {
    if (cpu->op_bits == 64) {
      int64_t v = (int64_t)reg64_read(&cpu->regs[0]);
      reg64_write(&cpu->regs[2], (v < 0) ? 0xFFFFFFFFFFFFFFFFULL : 0ULL);
    } else if (cpu->op_bits == 32) {
      int32_t v = (int32_t)reg64_read32(&cpu->regs[0]);
      reg64_write32(&cpu->regs[2], (v < 0) ? 0xFFFFFFFFu : 0u);
    } else {
      int16_t v = (int16_t)reg64_read16(&cpu->regs[0]);
      reg64_write16(&cpu->regs[2], (v < 0) ? 0xFFFFu : 0u);
    }
    goto step_done;
  }

  /* PUSHFQ (0x9C) & POPFQ (0x9D) */
  if (op == 0x9C) {
    if (is_long_mode && cpu->op_bits == 32) {
      cpu->op_bits = 64;
    }
    eu64_push(cpu, sanitize_rflags(reg64_read(&cpu->rflags)));
    goto step_done;
  }
  if (op == 0x9D) {
    if (is_long_mode && cpu->op_bits == 32) {
      cpu->op_bits = 64;
    }
    reg64_write(&cpu->rflags, sanitize_rflags(eu64_pop(cpu)));
    goto step_done;
  }

  /* MOV RAX/EAX/AX/AL, [moffs] (0xA0..0xA3) */
  if ((op & 0xFCu) == 0xA0u) {
    if ((op & 1u) == 0) {
      cpu->op_bits = 8;
    }
    uint64_t moffs = (cpu->addr_bits == 64)
                         ? fetch64(cpu)
                         : ((cpu->addr_bits == 32) ? fetch32(cpu) : fetch16(cpu));
    int seg = (cpu->seg_override >= 0) ? cpu->seg_override : 3;
    if ((op & 2u) == 0) {
      eu64_write_reg(cpu, 0, mmu_read_sized(cpu, seg, moffs, cpu->op_bits),
                     cpu->op_bits, false);
    } else {
      mmu_write_sized(cpu, seg, moffs,
                      eu64_read_reg(cpu, 0, cpu->op_bits, false), cpu->op_bits);
    }
    cpu->micro_cycles += 2;
    goto step_done;
  }

  /* String Group: MOVS, CMPS, STOS, LODS, SCAS (0xA4..0xAF) */
  if (op == 0xA4 || op == 0xA5 || op == 0xA6 || op == 0xA7 || op == 0xAA ||
      op == 0xAB || op == 0xAC || op == 0xAD || op == 0xAE || op == 0xAF) {
    if ((op & 1u) == 0) {
      cpu->op_bits = 8;
    }
    int64_t step = ((reg64_read(&cpu->rflags) & RFLAG_DF) ? -1 : 1) *
                   (int64_t)(cpu->op_bits / 8);
    int seg = (cpu->seg_override >= 0) ? cpu->seg_override : 3;

    while (true) {
      uint64_t count = (cpu->addr_bits == 64) ? reg64_read(&cpu->regs[1])
                                              : reg64_read32(&cpu->regs[1]);
      if (cpu->rep_prefix && count == 0) {
        break;
      }

      uint64_t si = (cpu->addr_bits == 64) ? reg64_read(&cpu->regs[6])
                                           : reg64_read32(&cpu->regs[6]);
      uint64_t di = (cpu->addr_bits == 64) ? reg64_read(&cpu->regs[7])
                                           : reg64_read32(&cpu->regs[7]);

      if (op == 0xA4 || op == 0xA5) {
        uint64_t val = mmu_read_sized(cpu, seg, si, cpu->op_bits);
        mmu_write_sized(cpu, 0, di, val, cpu->op_bits);
        si = (uint64_t)((int64_t)si + step);
        di = (uint64_t)((int64_t)di + step);
      } else if (op == 0xAA || op == 0xAB) {
        uint64_t val = eu64_read_reg(cpu, 0, cpu->op_bits, cpu->has_rex);
        mmu_write_sized(cpu, 0, di, val, cpu->op_bits);
        di = (uint64_t)((int64_t)di + step);
      } else if (op == 0xAC || op == 0xAD) {
        uint64_t val = mmu_read_sized(cpu, seg, si, cpu->op_bits);
        eu64_write_reg(cpu, 0, val, cpu->op_bits, cpu->has_rex);
        si = (uint64_t)((int64_t)si + step);
      } else if (op == 0xA6 || op == 0xA7) {
        uint64_t v1 = mmu_read_sized(cpu, seg, si, cpu->op_bits);
        uint64_t v2 = mmu_read_sized(cpu, 0, di, cpu->op_bits);
        uint64_t f = reg64_read(&cpu->rflags);
        alu_64_execute(ALU64_CMP, word64_from_u64(v1), word64_from_u64(v2),
                       cpu->op_bits, &f, true);
        reg64_write(&cpu->rflags, f);
        si = (uint64_t)((int64_t)si + step);
        di = (uint64_t)((int64_t)di + step);
      } else {
        uint64_t v1 = eu64_read_reg(cpu, 0, cpu->op_bits, cpu->has_rex);
        uint64_t v2 = mmu_read_sized(cpu, 0, di, cpu->op_bits);
        uint64_t f = reg64_read(&cpu->rflags);
        alu_64_execute(ALU64_CMP, word64_from_u64(v1), word64_from_u64(v2),
                       cpu->op_bits, &f, true);
        reg64_write(&cpu->rflags, f);
        di = (uint64_t)((int64_t)di + step);
      }

      if (cpu->addr_bits == 64) {
        reg64_write(&cpu->regs[6], si);
        reg64_write(&cpu->regs[7], di);
      } else {
        reg64_write32(&cpu->regs[6], (uint32_t)si);
        reg64_write32(&cpu->regs[7], (uint32_t)di);
      }
      cpu->micro_cycles += 4;

      if (cpu->rep_prefix) {
        count--;
        if (cpu->addr_bits == 64) {
          reg64_write(&cpu->regs[1], count);
        } else {
          reg64_write32(&cpu->regs[1], (uint32_t)count);
        }
        bool zf = (reg64_read(&cpu->rflags) & RFLAG_ZF) != 0;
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

  /* TEST AL/AX/EAX/RAX, imm (0xA8..0xA9) */
  if ((op & 0xFEu) == 0xA8u) {
    if ((op & 1u) == 0) {
      cpu->op_bits = 8;
    }
    execute_64_microcode(cpu, MC64_TEST_ACC_IMM);
    goto step_done;
  }

  /* MOV reg, imm (0xB0..0xBF) */
  if ((op & 0xF0u) == 0xB0u) {
    if ((op & 8u) == 0) {
      cpu->op_bits = 8;
    }
    cpu->reg_field = (uint8_t)(((cpu->rex_b ? 1u : 0u) << 3) | (op & 7u));
    if (cpu->op_bits == 64) {
      uint64_t imm64 = fetch64(cpu);
      eu64_write_reg(cpu, cpu->reg_field, imm64, 64, cpu->has_rex);
      goto step_done;
    }
    execute_64_microcode(cpu, MC64_MOV_R_IMM);
    goto step_done;
  }

  /* Shift / Rotate Group 2 (0xC0..0xC1, 0xD0..0xD3) */
  if ((op & 0xFEu) == 0xC0u || (op & 0xFCu) == 0xD0u) {
    if ((op & 1u) == 0) {
      cpu->op_bits = 8;
    }
    decode_modrm_and_sib_64(cpu, true);
    static const Alu64Op sh_ops[8] = {
        ALU64_ROL, ALU64_ROR, ALU64_RCL, ALU64_RCR,
        ALU64_SHL, ALU64_SHR, ALU64_SHL, ALU64_SAR};
    static const uint16_t sh_mc[8] = {
        MC64_ROL_RM, MC64_ROR_RM, MC64_RCL_RM, MC64_RCR_RM,
        MC64_SHL_RM, MC64_SHR_RM, MC64_SHL_RM, MC64_SAR_RM};
    uint8_t idx = (uint8_t)(cpu->reg_field & 7u);
    cpu->xi_alu_op = sh_ops[idx];
    uint8_t mask = (cpu->op_bits == 64) ? 0x3Fu : 0x1Fu;
    uint8_t count = 1u;
    if ((op & 0xFEu) == 0xC0u) {
      count = (uint8_t)(fetch8(cpu) & mask);
    } else if (op & 2u) {
      count = (uint8_t)(reg64_read_lo8(&cpu->regs[1]) & mask);
    }
    reg64_write(&cpu->tmp_c, count);
    execute_64_microcode(cpu, sh_mc[idx]);
    goto step_done;
  }

  /* RET near (0xC2, 0xC3) */
  if (op == 0xC2 || op == 0xC3) {
    if (is_long_mode && cpu->op_bits == 32) {
      cpu->op_bits = 64;
    }
    uint64_t new_rip = eu64_pop(cpu);
    reg64_write(&cpu->rip, new_rip);
    if (op == 0xC2) {
      uint16_t pop_bytes = fetch16(cpu);
      reg64_write(&cpu->regs[4], reg64_read(&cpu->regs[4]) + pop_bytes);
    }
    goto step_done;
  }

  /* MOV r/m, imm (0xC6..0xC7) */
  if (op == 0xC6 || op == 0xC7) {
    if (op == 0xC6) {
      cpu->op_bits = 8;
    }
    decode_modrm_and_sib_64(cpu, false);
    uint64_t imm = (cpu->op_bits == 64)
                       ? (uint64_t)(int64_t)(int32_t)fetch32(cpu)
                       : fetch_imm_sized(cpu, cpu->op_bits);
    if (cpu->mod == 3) {
      eu64_write_reg(cpu, cpu->rm_field, imm, cpu->op_bits, cpu->has_rex);
    } else {
      mmu_write_sized(cpu, get_active_seg_64(cpu), reg64_read(&cpu->ind), imm,
                      cpu->op_bits);
    }
    cpu->micro_cycles += 2;
    goto step_done;
  }

  /* ENTER (0xC8) & LEAVE (0xC9) */
  if (op == 0xC8) {
    if (is_long_mode && cpu->op_bits == 32) {
      cpu->op_bits = 64;
    }
    uint16_t alloc_bytes = fetch16(cpu);
    uint8_t level = (uint8_t)(fetch8(cpu) & 0x1Fu);
    eu64_push(cpu, reg64_read(&cpu->regs[5]));
    uint64_t frame_ptr = reg64_read(&cpu->regs[4]);
    if (level > 0) {
      uint64_t rbp_ptr = reg64_read(&cpu->regs[5]);
      uint64_t step_sz = (cpu->op_bits == 64) ? 8ULL : 2ULL;
      for (uint8_t i = 1; i < level; i++) {
        rbp_ptr -= step_sz;
        eu64_push(cpu, mmu_read_sized(cpu, 2, rbp_ptr, cpu->op_bits));
      }
      eu64_push(cpu, frame_ptr);
    }
    reg64_write(&cpu->regs[5], frame_ptr);
    reg64_write(&cpu->regs[4], reg64_read(&cpu->regs[4]) - alloc_bytes);
    goto step_done;
  }
  if (op == 0xC9) {
    if (is_long_mode && cpu->op_bits == 32) {
      cpu->op_bits = 64;
    }
    reg64_write(&cpu->regs[4], reg64_read(&cpu->regs[5]));
    reg64_write(&cpu->regs[5], eu64_pop(cpu));
    goto step_done;
  }

  /* LOOPNE / LOOPE / LOOP / JECXZ / JRCXZ (0xE0..0xE3) */
  if (op >= 0xE0 && op <= 0xE3) {
    int8_t rel = (int8_t)fetch8(cpu);
    uint64_t cx = (cpu->addr_bits == 64) ? reg64_read(&cpu->regs[1])
                                          : reg64_read32(&cpu->regs[1]);
    bool jump = false;
    if (op == 0xE3) {
      jump = (cx == 0);
    } else {
      cx--;
      if (cpu->addr_bits == 64) {
        reg64_write(&cpu->regs[1], cx);
      } else {
        reg64_write32(&cpu->regs[1], (uint32_t)cx);
      }
      bool zf = (reg64_read(&cpu->rflags) & RFLAG_ZF) != 0;
      if (op == 0xE2) {
        jump = (cx != 0);
      } else if (op == 0xE1) {
        jump = (cx != 0 && zf);
      } else {
        jump = (cx != 0 && !zf);
      }
    }
    if (jump) {
      reg64_write(&cpu->rip,
                  (uint64_t)((int64_t)reg64_read(&cpu->rip) + (int64_t)rel));
    }
    goto step_done;
  }

  /* CALL rel32 (0xE8), JMP rel32 (0xE9), JMP FAR (0xEA), JMP rel8 (0xEB), HLT (0xF4) */
  if (op == 0xE8) {
    int32_t rel = (cpu->op_bits == 16) ? (int16_t)fetch16(cpu) : (int32_t)fetch32(cpu);
    if (is_long_mode) {
      cpu->op_bits = 64;
    }
    uint64_t return_rip = reg64_read(&cpu->rip);
    eu64_push(cpu, return_rip);
    reg64_write(&cpu->rip, (uint64_t)((int64_t)return_rip + (int64_t)rel));
    goto step_done;
  }
  if (op == 0xE9) {
    int32_t rel = (cpu->op_bits == 16) ? (int16_t)fetch16(cpu) : (int32_t)fetch32(cpu);
    reg64_write(&cpu->rip,
                (uint64_t)((int64_t)reg64_read(&cpu->rip) + (int64_t)rel));
    goto step_done;
  }
  if (op == 0xEA) {
    uint64_t new_rip = (cpu->op_bits == 32) ? fetch32(cpu) : fetch16(cpu);
    uint16_t new_cs = fetch16(cpu);
    load_segment_64(cpu, 1, new_cs);
    reg64_write(&cpu->rip, new_rip);
    cpu->micro_cycles += 5;
    goto step_done;
  }
  if (op == 0xEB) {
    int8_t rel = (int8_t)fetch8(cpu);
    reg64_write(&cpu->rip,
                (uint64_t)((int64_t)reg64_read(&cpu->rip) + (int64_t)rel));
    goto step_done;
  }
  if (op == 0xF4) {
    cpu->halted = true;
    goto step_done;
  }

  /* Flag Operations */
  if (op == 0xF5) {
    reg64_write(&cpu->rflags,
                sanitize_rflags(reg64_read(&cpu->rflags) ^ RFLAG_CF));
    goto step_done;
  }
  if (op == 0xF8) {
    reg64_write(&cpu->rflags,
                sanitize_rflags(reg64_read(&cpu->rflags) & ~RFLAG_CF));
    goto step_done;
  }
  if (op == 0xF9) {
    reg64_write(&cpu->rflags,
                sanitize_rflags(reg64_read(&cpu->rflags) | RFLAG_CF));
    goto step_done;
  }
  if (op == 0xFA) {
    reg64_write(&cpu->rflags,
                sanitize_rflags(reg64_read(&cpu->rflags) & ~RFLAG_IF));
    goto step_done;
  }
  if (op == 0xFB) {
    reg64_write(&cpu->rflags,
                sanitize_rflags(reg64_read(&cpu->rflags) | RFLAG_IF));
    goto step_done;
  }
  if (op == 0xFC) {
    reg64_write(&cpu->rflags,
                sanitize_rflags(reg64_read(&cpu->rflags) & ~RFLAG_DF));
    goto step_done;
  }
  if (op == 0xFD) {
    reg64_write(&cpu->rflags,
                sanitize_rflags(reg64_read(&cpu->rflags) | RFLAG_DF));
    goto step_done;
  }

  /* Group 3 (0xF6..0xF7): TEST, NOT, NEG, MUL, IMUL, DIV, IDIV */
  if (op == 0xF6 || op == 0xF7) {
    if ((op & 1u) == 0) {
      cpu->op_bits = 8;
    }
    decode_modrm_and_sib_64(cpu, true);
    uint8_t subop = (uint8_t)(cpu->reg_field & 7u);
    if (subop == 0 || subop == 1) {
      uint64_t imm = (cpu->op_bits == 64)
                         ? (uint64_t)(int64_t)(int32_t)fetch32(cpu)
                         : fetch_imm_sized(cpu, cpu->op_bits);
      uint64_t val = mc64_read_bus(cpu, MB64_M);
      uint64_t f = reg64_read(&cpu->rflags);
      alu_64_execute(ALU64_TEST, word64_from_u64(val), word64_from_u64(imm),
                     cpu->op_bits, &f, true);
      reg64_write(&cpu->rflags, f);
    } else if (subop == 2) {
      execute_64_microcode(cpu, MC64_NOT_RM);
    } else if (subop == 3) {
      execute_64_microcode(cpu, MC64_NEG_RM);
    } else if (subop == 4) { /* MUL */
      uint64_t a = eu64_read_reg(cpu, 0, cpu->op_bits, cpu->has_rex);
      uint64_t b = mc64_read_bus(cpu, MB64_M);
      bool upper_nz = false;
      if (cpu->op_bits == 64) {
        uint64_t hi = 0, lo = 0;
        mul_u64_u64(a, b, &hi, &lo);
        reg64_write(&cpu->regs[0], lo);
        reg64_write(&cpu->regs[2], hi);
        upper_nz = (hi != 0);
      } else if (cpu->op_bits == 32) {
        uint64_t prod = a * b;
        reg64_write32(&cpu->regs[0], (uint32_t)prod);
        reg64_write32(&cpu->regs[2], (uint32_t)(prod >> 32));
        upper_nz = (prod >> 32) != 0;
      } else if (cpu->op_bits == 16) {
        uint32_t prod = (uint32_t)a * (uint32_t)b;
        reg64_write16(&cpu->regs[0], (uint16_t)prod);
        reg64_write16(&cpu->regs[2], (uint16_t)(prod >> 16));
        upper_nz = ((prod >> 16) & 0xFFFFu) != 0;
      } else {
        uint16_t prod = (uint16_t)(a * b);
        reg64_write16(&cpu->regs[0], prod);
        upper_nz = ((prod >> 8) & 0xFFu) != 0;
      }
      reg64_write(&cpu->rflags,
                  sanitize_rflags(set_rflag_bit(reg64_read(&cpu->rflags),
                                                RFLAG_CF | RFLAG_OF, upper_nz)));
      cpu->micro_cycles += 6;
    } else if (subop == 5) { /* IMUL */
      bool ov = false;
      if (cpu->op_bits == 64) {
        int64_t a = (int64_t)reg64_read(&cpu->regs[0]);
        int64_t b = (int64_t)mc64_read_bus(cpu, MB64_M);
        uint64_t ua = (uint64_t)((a < 0) ? -a : a);
        uint64_t ub = (uint64_t)((b < 0) ? -b : b);
        uint64_t hi = 0, lo = 0;
        mul_u64_u64(ua, ub, &hi, &lo);
        if ((a < 0) ^ (b < 0)) {
          lo = ~lo + 1ULL;
          hi = ~hi + (lo == 0 ? 1ULL : 0ULL);
        }
        reg64_write(&cpu->regs[0], lo);
        reg64_write(&cpu->regs[2], hi);
        ov = (hi != (((lo >> 63) != 0) ? 0xFFFFFFFFFFFFFFFFULL : 0ULL));
      } else if (cpu->op_bits == 32) {
        int64_t prod = (int64_t)(int32_t)reg64_read32(&cpu->regs[0]) *
                       (int64_t)(int32_t)mc64_read_bus(cpu, MB64_M);
        reg64_write32(&cpu->regs[0], (uint32_t)prod);
        reg64_write32(&cpu->regs[2], (uint32_t)((uint64_t)prod >> 32));
        ov = (prod != (int64_t)(int32_t)(uint32_t)prod);
      } else if (cpu->op_bits == 16) {
        int32_t prod = (int32_t)(int16_t)reg64_read16(&cpu->regs[0]) *
                       (int32_t)(int16_t)mc64_read_bus(cpu, MB64_M);
        reg64_write16(&cpu->regs[0], (uint16_t)prod);
        reg64_write16(&cpu->regs[2], (uint16_t)((uint32_t)prod >> 16));
        ov = (prod != (int32_t)(int16_t)(uint16_t)prod);
      } else {
        int16_t prod = (int16_t)(int8_t)reg64_read_lo8(&cpu->regs[0]) *
                       (int16_t)(int8_t)mc64_read_bus(cpu, MB64_M);
        reg64_write16(&cpu->regs[0], (uint16_t)prod);
        ov = (prod != (int16_t)(int8_t)(uint8_t)prod);
      }
      reg64_write(&cpu->rflags,
                  sanitize_rflags(set_rflag_bit(reg64_read(&cpu->rflags),
                                                RFLAG_CF | RFLAG_OF, ov)));
      cpu->micro_cycles += 6;
    } else if (subop == 6) { /* DIV */
      uint64_t d = mc64_read_bus(cpu, MB64_M);
      if (d == 0) {
        cpu64_record_fault(cpu, 0u, 0ULL);
        goto step_done;
      }
      if (cpu->op_bits == 64) {
        uint64_t q = 0, r = 0;
        if (!div_u128_u64(reg64_read(&cpu->regs[2]), reg64_read(&cpu->regs[0]),
                          d, &q, &r)) {
          cpu64_record_fault(cpu, 0u, 0ULL);
          goto step_done;
        }
        reg64_write(&cpu->regs[0], q);
        reg64_write(&cpu->regs[2], r);
      } else if (cpu->op_bits == 32) {
        uint64_t num = ((uint64_t)reg64_read32(&cpu->regs[2]) << 32) |
                       reg64_read32(&cpu->regs[0]);
        uint64_t q = num / d;
        uint64_t r = num % d;
        if (q > 0xFFFFFFFFULL) {
          cpu64_record_fault(cpu, 0u, 0ULL);
          goto step_done;
        }
        reg64_write32(&cpu->regs[0], (uint32_t)q);
        reg64_write32(&cpu->regs[2], (uint32_t)r);
      } else if (cpu->op_bits == 16) {
        uint32_t num = ((uint32_t)reg64_read16(&cpu->regs[2]) << 16) |
                       reg64_read16(&cpu->regs[0]);
        uint32_t q = num / (uint32_t)d;
        uint32_t r = num % (uint32_t)d;
        if (q > 0xFFFFu) {
          cpu64_record_fault(cpu, 0u, 0ULL);
          goto step_done;
        }
        reg64_write16(&cpu->regs[0], (uint16_t)q);
        reg64_write16(&cpu->regs[2], (uint16_t)r);
      } else {
        uint16_t num = reg64_read16(&cpu->regs[0]);
        uint16_t q = (uint16_t)(num / (uint16_t)d);
        uint16_t r = (uint16_t)(num % (uint16_t)d);
        if (q > 0xFFu) {
          cpu64_record_fault(cpu, 0u, 0ULL);
          goto step_done;
        }
        reg64_write_lo8(&cpu->regs[0], (uint8_t)q);
        reg64_write_hi8(&cpu->regs[0], (uint8_t)r);
      }
      cpu->micro_cycles += 12;
    } else if (subop == 7) { /* IDIV */
      if (cpu->op_bits == 64) {
        int64_t d = (int64_t)mc64_read_bus(cpu, MB64_M);
        if (d == 0) {
          cpu64_record_fault(cpu, 0u, 0ULL);
          goto step_done;
        }
        uint64_t hi = reg64_read(&cpu->regs[2]);
        uint64_t lo = reg64_read(&cpu->regs[0]);
        bool neg_num = (hi >> 63) != 0;
        if (neg_num) {
          lo = ~lo + 1ULL;
          hi = ~hi + (lo == 0 ? 1ULL : 0ULL);
        }
        uint64_t ud = (uint64_t)((d < 0) ? -d : d);
        uint64_t uq = 0, ur = 0;
        if (!div_u128_u64(hi, lo, ud, &uq, &ur)) {
          cpu64_record_fault(cpu, 0u, 0ULL);
          goto step_done;
        }
        bool neg_q = neg_num ^ (d < 0);
        if (neg_q ? (uq > 0x8000000000000000ULL)
                  : (uq > 0x7FFFFFFFFFFFFFFFULL)) {
          cpu64_record_fault(cpu, 0u, 0ULL);
          goto step_done;
        }
        reg64_write(&cpu->regs[0], neg_q ? (~uq + 1ULL) : uq);
        reg64_write(&cpu->regs[2], neg_num ? (~ur + 1ULL) : ur);
      } else if (cpu->op_bits == 32) {
        int32_t d = (int32_t)mc64_read_bus(cpu, MB64_M);
        if (d == 0) {
          cpu64_record_fault(cpu, 0u, 0ULL);
          goto step_done;
        }
        int64_t num = (int64_t)(((uint64_t)reg64_read32(&cpu->regs[2]) << 32) |
                                reg64_read32(&cpu->regs[0]));
        if (num == INT64_MIN && d == -1) {
          cpu64_record_fault(cpu, 0u, 0ULL);
          goto step_done;
        }
        int64_t q = num / d;
        int64_t r = num % d;
        if (q < INT32_MIN || q > INT32_MAX) {
          cpu64_record_fault(cpu, 0u, 0ULL);
          goto step_done;
        }
        reg64_write32(&cpu->regs[0], (uint32_t)(int32_t)q);
        reg64_write32(&cpu->regs[2], (uint32_t)(int32_t)r);
      } else if (cpu->op_bits == 16) {
        int16_t d = (int16_t)mc64_read_bus(cpu, MB64_M);
        if (d == 0) {
          cpu64_record_fault(cpu, 0u, 0ULL);
          goto step_done;
        }
        int32_t num =
            (int32_t)(((uint32_t)reg64_read16(&cpu->regs[2]) << 16) |
                      reg64_read16(&cpu->regs[0]));
        if (num == INT32_MIN && d == -1) {
          cpu64_record_fault(cpu, 0u, 0ULL);
          goto step_done;
        }
        int32_t q = num / d;
        int32_t r = num % d;
        if (q < -32768 || q > 32767) {
          cpu64_record_fault(cpu, 0u, 0ULL);
          goto step_done;
        }
        reg64_write16(&cpu->regs[0], (uint16_t)(int16_t)q);
        reg64_write16(&cpu->regs[2], (uint16_t)(int16_t)r);
      } else {
        int8_t d = (int8_t)mc64_read_bus(cpu, MB64_M);
        if (d == 0) {
          cpu64_record_fault(cpu, 0u, 0ULL);
          goto step_done;
        }
        int16_t num = (int16_t)reg64_read16(&cpu->regs[0]);
        int32_t q = num / d;
        int32_t r = num % d;
        if (q < -128 || q > 127) {
          cpu64_record_fault(cpu, 0u, 0ULL);
          goto step_done;
        }
        reg64_write_lo8(&cpu->regs[0], (uint8_t)(int8_t)q);
        reg64_write_hi8(&cpu->regs[0], (uint8_t)(int8_t)r);
      }
      cpu->micro_cycles += 14;
    }
    goto step_done;
  }

  /* Group 4 (0xFE) & Group 5 (0xFF) */
  if (op == 0xFE || op == 0xFF) {
    if (op == 0xFE) {
      cpu->op_bits = 8;
    }
    decode_modrm_and_sib_64(cpu, true);
    uint8_t subop = (uint8_t)(cpu->reg_field & 7u);
    if (subop == 0 || subop == 1) {
      uint64_t val = mc64_read_bus(cpu, MB64_M);
      uint64_t f = reg64_read(&cpu->rflags);
      Word64 res = alu_64_execute(
          (subop == 0) ? ALU64_INC : ALU64_DEC, word64_from_u64(val),
          word64_from_u64(1ULL), cpu->op_bits, &f, true);
      reg64_write(&cpu->rflags, f);
      uint64_t out = word64_to_u64(res);
      if (cpu->mod == 3) {
        eu64_write_reg(cpu, cpu->rm_field, out, cpu->op_bits, cpu->has_rex);
      } else {
        mmu_write_sized(cpu, get_active_seg_64(cpu), reg64_read(&cpu->ind), out,
                        cpu->op_bits);
      }
    } else if (op == 0xFF && subop == 2) {
      if (is_long_mode) {
        cpu->op_bits = 64;
      }
      uint64_t target = mc64_read_bus(cpu, MB64_M);
      eu64_push(cpu, reg64_read(&cpu->rip));
      reg64_write(&cpu->rip, target);
    } else if (op == 0xFF && subop == 4) {
      if (is_long_mode) {
        cpu->op_bits = 64;
      }
      reg64_write(&cpu->rip, mc64_read_bus(cpu, MB64_M));
    } else if (op == 0xFF && subop == 6) {
      if (is_long_mode && cpu->op_bits == 32) {
        cpu->op_bits = 64;
      }
      eu64_push(cpu, mc64_read_bus(cpu, MB64_M));
    }
    goto step_done;
  }

  cpu64_record_fault(cpu, 6u, 0ULL);

step_done:
  cpu->transistor_switches += (silicon_switches_get() - sw_before);
}

#ifndef CPU_NO_MAIN

/* ============================================================================
 * 64-BIT HARDWARE VERIFICATION & DEMONSTRATION SUITE
 * ============================================================================
 */

static void write_gdt_entry_64(uint8_t *ram, uint64_t addr, uint64_t base,
                               uint32_t limit, uint8_t access, uint8_t gran) {
  uint32_t lo = (limit & 0xFFFFu) | ((uint32_t)(base & 0xFFFFu) << 16);
  uint32_t hi = (uint32_t)(((base >> 16) & 0xFFu) | ((uint32_t)access << 8) |
                           (limit & 0x000F0000u) |
                           ((uint32_t)(gran & 0x0Fu) << 20) |
                           (base & 0xFF000000u));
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
    printf(" SPEC-EXACT 64-BIT x86-64 / AMD64 CPU (TRANSISTORS -> 4-LEVEL MMU "
           "-> LONG MODE)\n");
    printf("==================================================================="
           "==========\n\n");
  }

  static X86_64CPU cpu;
  cpu64_init(&cpu);

  write_gdt_entry_64(cpu.ram, 0x00800, 0, 0, 0x00, 0x00);
  write_gdt_entry_64(cpu.ram, 0x00808, 0, 0xFFFFu, 0x9A, 0x00);
  write_gdt_entry_64(cpu.ram, 0x00810, 0, 0xFFFFFu, 0x9A, 0x0A);
  write_gdt_entry_64(cpu.ram, 0x00818, 0, 0xFFFFFu, 0x92, 0x0C);

  cpu.ram[0x00600] = 31;
  cpu.ram[0x00601] = 0;
  phys_write32(&cpu, 0x00602, 0x00000800u);

  phys_write64(&cpu, 0x02000, 0x00003003ULL);
  phys_write64(&cpu, 0x03000, 0x00004003ULL);
  phys_write64(&cpu, 0x04000, 0x00005003ULL);
  for (uint64_t page = 0; page < 512; page++) {
    phys_write64(&cpu, 0x05000ULL + page * 8ULL, (page << 12) | 0x03ULL);
  }

  phys_write64(&cpu, 0x02000ULL + 256ULL * 8ULL, 0x00006003ULL);
  phys_write64(&cpu, 0x06000, 0x00007003ULL);
  phys_write64(&cpu, 0x07000, 0x00008003ULL);
  phys_write64(&cpu, 0x08000, 0x00020003ULL);

  static const uint8_t boot16[] = {
      0x31, 0xC0,
      0x8E, 0xD8,
      0x0F, 0x01, 0x16, 0x00, 0x06,
      0x0F, 0x20, 0xE0,
      0x0C, 0x20,
      0x0F, 0x22, 0xE0,
      0x66, 0xB8, 0x00, 0x20, 0x00, 0x00,
      0x0F, 0x22, 0xD8,
      0x66, 0xB9, 0x80, 0x00, 0x00, 0xC0,
      0x0F, 0x32,
      0x66, 0x0D, 0x01, 0x01, 0x00, 0x00,
      0x0F, 0x30,
      0x66, 0xB8, 0x01, 0x00, 0x00, 0x80,
      0x0F, 0x22, 0xC0,
      0x66, 0xEA, 0x00, 0x10, 0x00, 0x00, 0x10, 0x00};
  memcpy(&cpu.ram[0x00500], boot16, sizeof(boot16));

  cpu.ram[0xFFFF0] = 0xEA;
  cpu.ram[0xFFFF1] = 0x00;
  cpu.ram[0xFFFF2] = 0x05;
  cpu.ram[0xFFFF3] = 0x00;
  cpu.ram[0xFFFF4] = 0x00;

  static const uint8_t kernel64[] = {
      0x48, 0xBC, 0x00, 0x90, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,

      0xB9, 0x82, 0x00, 0x00, 0xC0,
      0xB8, 0xC0, 0x10, 0x00, 0x00,
      0x31, 0xD2,
      0x0F, 0x30,

      0x48, 0xB8, 0xEF, 0xCD, 0xAB, 0x89, 0x67, 0x45, 0x23, 0x01,
      0x49, 0xBC, 0x00, 0x40, 0x00, 0x30, 0x00, 0x20, 0x00, 0x10,
      0x49, 0x01, 0xC4,

      0x48, 0x8B, 0x15, 0x82, 0x00, 0x00, 0x00,

      0x48, 0xBB, 0x00, 0x00, 0x00, 0x00, 0x00, 0x80, 0xFF, 0xFF,
      0x4D, 0x31, 0xED,
      0x48, 0xB8, 0x88, 0x77, 0x66, 0x55, 0x44, 0x33, 0x22, 0x11,
      0x4A, 0x89, 0x44, 0xEB, 0x20,
      0x48, 0x05, 0x11, 0x11, 0x11, 0x11,
      0x49, 0xFF, 0xC5,
      0x49, 0x83, 0xFD, 0x04,
      0x75, 0xEC,

      0x49, 0xC7, 0xC6, 0x00, 0x00, 0x00, 0x00,
      0x49, 0x0F, 0xBA, 0xEE, 0x03,

      0x48, 0xBE, 0x20, 0x00, 0x00, 0x00, 0x00, 0x80, 0xFF, 0xFF,
      0x48, 0xBF, 0x50, 0x00, 0x00, 0x00, 0x00, 0x80, 0xFF, 0xFF,
      0x48, 0xC7, 0xC1, 0x04, 0x00, 0x00, 0x00,
      0xF3, 0x48, 0xA5,

      0x48, 0xB8, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x01,
      0x48, 0xC1, 0xE8, 0x20,
      0x48, 0x0F, 0xBC, 0xF8,
      0x48, 0x0F, 0xBD, 0xE8,

      0xE8, 0x02, 0x00, 0x00, 0x00,
      0xEB, 0x05,
      0x48, 0x83, 0xC0, 0x42,
      0xC3,

      0x0F, 0x05,
      0xF4,

      0x90, 0x90, 0x90, 0x90, 0x90, 0x90, 0x90, 0x90,

      0xEF, 0xBE, 0xAD, 0xDE, 0x00, 0x00, 0x00, 0x00,

      0x49, 0xC7, 0xC7, 0x77, 0x00, 0x00, 0x00,
      0x48, 0x0F, 0x07};
  memcpy(&cpu.ram[0x01000], kernel64, sizeof(kernel64));

  if (!quiet) {
    printf("1. Executing 16-Bit Real Mode -> 64-Bit Long Mode (IA-32e) Boot "
           "Sequence:\n");
  }
  int step = 0;
  while (!cpu.halted && step < 300) {
    cpu.trace_mc = !quiet && (trace || step == 18 || step == 19 || step == 24);
    if (cpu.trace_mc) {
      printf("  [Step %2d | CS:%04X RIP:%016llX | LongMode: %s | Paging: %s]\n",
             step, cpu.segs[1].selector,
             (unsigned long long)reg64_read(&cpu.rip),
             cpu.segs[1].l_bit ? "Active (L=1)" : "Inactive",
             (reg64_read(&cpu.cr0) & 0x80000000ULL) ? "4-Level ON" : "OFF");
    }
    cpu64_step(&cpu);
    step++;
  }

  uint64_t pml4_256 = phys_read64(&cpu, 0x02000ULL + 256ULL * 8ULL);
  uint64_t pte_high = phys_read64(&cpu, 0x08000ULL);

  bool sib_pass = true;
  for (uint64_t i = 0; i < 4; i++) {
    uint64_t val = phys_read64(&cpu, 0x00020020ULL + i * 8ULL);
    uint64_t exp = 0x1122334455667788ULL + i * 0x11111111ULL;
    if (val != exp) {
      sib_pass = false;
    }
  }
  bool movsq_pass = true;
  for (uint64_t i = 0; i < 4; i++) {
    uint64_t val = phys_read64(&cpu, 0x00020050ULL + i * 8ULL);
    uint64_t exp = 0x1122334455667788ULL + i * 0x11111111ULL;
    if (val != exp) {
      movsq_pass = false;
    }
  }

  uint64_t r_rax = reg64_read(&cpu.regs[0]);
  uint64_t r_rdx = reg64_read(&cpu.regs[2]);
  uint64_t r_rsp = reg64_read(&cpu.regs[4]);
  uint64_t r_rbp = reg64_read(&cpu.regs[5]);
  uint64_t r_rdi = reg64_read(&cpu.regs[7]);
  uint64_t r_r12 = reg64_read(&cpu.regs[12]);
  uint64_t r_r14 = reg64_read(&cpu.regs[14]);
  uint64_t r_r15 = reg64_read(&cpu.regs[15]);

  bool rex_pass = (r_r12 == 0x11236567B9AC0DEFULL);
  bool zext_pass = (r_rax == 0x0000000001000042ULL);
  bool riprel_pass = (r_rdx == 0x00000000DEADBEEFULL);
  bool shift_pass = (r_rdi == 24ULL && r_rbp == 24ULL);
  bool call_pass = (r_rsp == 0x0000000000009000ULL);
  bool bts_pass = (r_r14 == 8ULL);
  bool sys_pass = (r_r15 == 0x77ULL);
  bool mmu_pass = ((pml4_256 & 0x20ULL) != 0) && ((pte_high & 0x60ULL) == 0x60ULL);
  bool all_ok = silicon_ok && cpu.halted && !cpu.fault_active && sib_pass &&
                movsq_pass && rex_pass && zext_pass && riprel_pass &&
                shift_pass && call_pass && bts_pass && sys_pass && mmu_pass;

  if (!quiet) {
    printf("\n2. 64-Bit Long Mode & 4-Level Hardware Paging MMU Verification:\n");
    printf("   - Control Registers : CR0=0x%016llX  CR3=0x%016llX  CR4=0x%016llX\n",
           (unsigned long long)reg64_read(&cpu.cr0),
           (unsigned long long)reg64_read(&cpu.cr3),
           (unsigned long long)reg64_read(&cpu.cr4));
    printf("   - Extended MSRs     : EFER=0x%016llX (LME=%d, LMA=%d, SCE=%d) "
           "LSTAR=0x%016llX\n",
           (unsigned long long)cpu.msr_efer, (int)((cpu.msr_efer >> 8) & 1u),
           (int)((cpu.msr_efer >> 10) & 1u), (int)(cpu.msr_efer & 1u),
           (unsigned long long)cpu.msr_lstar);
    printf("   - 64-Bit CS Reg     : Selector=0x%04X L=%d D=%d\n",
           cpu.segs[1].selector, cpu.segs[1].l_bit ? 1 : 0,
           cpu.segs[1].d_bit ? 1 : 0);
    printf("   - 4-Level Page Walk : PML4[256]=0x%016llX (A=%d) -> "
           "PTE=0x%016llX (A=%d, D=%d)\n",
           (unsigned long long)pml4_256, (int)((pml4_256 >> 5) & 1u),
           (unsigned long long)pte_high, (int)((pte_high >> 5) & 1u),
           (int)((pte_high >> 6) & 1u));

    printf("\n3. Spec-Exact x86-64 Architecture & Microcode Verification:\n");
    printf("   - Silicon Primitives    : %s\n", silicon_ok ? "PASS" : "FAIL");
    printf("   - 64-Bit REX R12 Test   : R12=0x%016llX %s\n",
           (unsigned long long)r_r12, rex_pass ? "(PASS)" : "(FAIL)");
    printf("   - 32-Bit Zero-Extension : RAX=0x%016llX %s\n",
           (unsigned long long)r_rax, zext_pass ? "(PASS)" : "(FAIL)");
    printf("   - RIP-Relative Load     : RDX=0x%016llX %s\n",
           (unsigned long long)r_rdx, riprel_pass ? "(PASS)" : "(FAIL)");
    printf("   - 64-Bit SIB Store      : %s\n", sib_pass ? "PASS" : "FAIL");
    printf("   - 64-Bit Barrel+BSF/BSR : RDI=%llu, RBP=%llu %s\n",
           (unsigned long long)r_rdi, (unsigned long long)r_rbp,
           shift_pass ? "(PASS)" : "(FAIL)");
    printf("   - 64-Bit CALL & RET     : RSP=0x%016llX %s\n",
           (unsigned long long)r_rsp, call_pass ? "(PASS)" : "(FAIL)");
    printf("   - 64-Bit `BTS R14, 3`   : R14=%llu %s\n",
           (unsigned long long)r_r14, bts_pass ? "(PASS)" : "(FAIL)");
    printf("   - `REP MOVSQ` 4 Qwords  : %s\n", movsq_pass ? "PASS" : "FAIL");
    printf("   - `SYSCALL` / `SYSRET`  : R15=0x%02llX %s\n\n",
           (unsigned long long)r_r15, sys_pass ? "(PASS)" : "(FAIL)");

    printf("4. Final 64-Bit Register File:\n");
    printf("   RAX=%016llX  RBX=%016llX  RCX=%016llX  RDX=%016llX\n",
           (unsigned long long)reg64_read(&cpu.regs[0]),
           (unsigned long long)reg64_read(&cpu.regs[3]),
           (unsigned long long)reg64_read(&cpu.regs[1]),
           (unsigned long long)reg64_read(&cpu.regs[2]));
    printf("   RSP=%016llX  RBP=%016llX  RSI=%016llX  RDI=%016llX\n",
           (unsigned long long)reg64_read(&cpu.regs[4]),
           (unsigned long long)reg64_read(&cpu.regs[5]),
           (unsigned long long)reg64_read(&cpu.regs[6]),
           (unsigned long long)reg64_read(&cpu.regs[7]));
    printf("   R8 =%016llX  R9 =%016llX  R10=%016llX  R11=%016llX\n",
           (unsigned long long)reg64_read(&cpu.regs[8]),
           (unsigned long long)reg64_read(&cpu.regs[9]),
           (unsigned long long)reg64_read(&cpu.regs[10]),
           (unsigned long long)reg64_read(&cpu.regs[11]));
    printf("   R12=%016llX  R13=%016llX  R14=%016llX  R15=%016llX\n",
           (unsigned long long)reg64_read(&cpu.regs[12]),
           (unsigned long long)reg64_read(&cpu.regs[13]),
           (unsigned long long)reg64_read(&cpu.regs[14]),
           (unsigned long long)reg64_read(&cpu.regs[15]));
    printf("   RIP=%016llX  RFLAGS=%016llX\n\n",
           (unsigned long long)reg64_read(&cpu.rip),
           (unsigned long long)reg64_read(&cpu.rflags));

    printf("5. Hardware Simulation Totals:\n");
    printf("   - x86-64 Macro-Instructions : %llu\n",
           (unsigned long long)cpu.macro_instructions);
    printf("   - x86-64 Microcode Cycles   : %llu\n",
           (unsigned long long)cpu.micro_cycles);
    printf("   - MMU Page Walks / TLB Hits : %llu walks / %llu TLB hits\n",
           (unsigned long long)cpu.page_walks,
           (unsigned long long)cpu.tlb_hits);
    printf("   - Total MOSFET Switches     : %llu transistor evaluations\n",
           (unsigned long long)cpu.transistor_switches);
    printf("   - Verification Status       : %s\n",
           all_ok ? "ALL PASS" : "FAILED");
    printf("==================================================================="
           "==========\n");
  }

  return all_ok ? EXIT_SUCCESS : EXIT_FAILURE;
}

#endif /* CPU_NO_MAIN */
