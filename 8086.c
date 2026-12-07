/**
 * @file 8086.c
 * @brief Transistor-to-Microcode Intel 8086 16-Bit Microprocessor Simulator.
 *
 * Implements a complete bottom-up hardware simulation:
 *   - Layer 1 & 2: Switch-level PMOS/NMOS MOSFETs and CMOS gates (via include/silicon.h)
 *   - Layer 3: 16/20-bit transistor ripple-carry adders & spec-exact 8086 ALU
 *   - Layer 4: Master-slave D-Flip-Flops -> split-byte 16-bit register file
 *   - Layer 5: Bus Interface Unit (BIU) with 20-bit physical address adder & 6-byte
 *              instruction prefetch queue + 64 KB I/O space + 256-entry IVT
 *   - Layer 6: Execution Unit (EU), PLA decoder, and 21-bit Microcode Engine
 */

#include "include/silicon.h"

#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/* ============================================================================
 * LAYER 3: 16/20-BIT COMBINATIONAL ADDERS & SPEC-EXACT 8086 ALU
 * ============================================================================
 */

typedef struct {
  Wire b[16];
} Word16;

typedef struct {
  Wire b[20];
} Word20;

static inline Word16 word16_from_u16(uint16_t val) {
  Word16 w;
  for (int i = 0; i < 16; i++) {
    w.b[i] = (((unsigned)val >> i) & 1u) ? HIGH : LOW;
  }
  return w;
}

static inline uint16_t word16_to_u16(Word16 w) {
  uint16_t val = 0;
  for (int i = 0; i < 16; i++) {
    if (w.b[i] == HIGH) {
      val = (uint16_t)(val | (uint16_t)(1u << i));
    }
  }
  return val;
}

/** 16-bit Ripple-Carry Adder exposing all 16 intermediate carry taps. */
static inline Word16 adder_16bit(Word16 a, Word16 b, Wire cin,
                                 Wire carries[16]) {
  Word16 sum;
  Wire c = cin;
  for (int i = 0; i < 16; i++) {
    full_adder(a.b[i], b.b[i], c, &sum.b[i], &c);
    carries[i] = c;
  }
  return sum;
}

/** 20-bit BIU Physical Address Adder: Phys = ((Segment << 4) + Offset) & 0xFFFFF. */
static inline uint32_t biu_adder_20bit(uint16_t segment, uint16_t offset) {
  Word20 seg20, off20, out20;
  for (int i = 0; i < 20; i++) {
    seg20.b[i] = (i >= 4 && (((unsigned)segment >> (i - 4)) & 1u)) ? HIGH : LOW;
    off20.b[i] = (i < 16 && (((unsigned)offset >> i) & 1u)) ? HIGH : LOW;
  }
  Wire c = LOW;
  for (int i = 0; i < 20; i++) {
    full_adder(seg20.b[i], off20.b[i], c, &out20.b[i], &c);
  }
  uint32_t phys = 0;
  for (int i = 0; i < 20; i++) {
    if (out20.b[i] == HIGH) {
      phys |= (1u << i);
    }
  }
  return phys;
}

/* 8086 Architectural FLAGS Bit Positions */
#define FLAG_CF ((uint16_t)(1u << 0))  /**< Carry Flag              */
#define FLAG_PF ((uint16_t)(1u << 2))  /**< Parity Flag (low byte)  */
#define FLAG_AF ((uint16_t)(1u << 4))  /**< Auxiliary Carry Flag    */
#define FLAG_ZF ((uint16_t)(1u << 6))  /**< Zero Flag               */
#define FLAG_SF ((uint16_t)(1u << 7))  /**< Sign Flag               */
#define FLAG_TF ((uint16_t)(1u << 8))  /**< Trap Flag               */
#define FLAG_IF ((uint16_t)(1u << 9))  /**< Interrupt Enable Flag   */
#define FLAG_DF ((uint16_t)(1u << 10)) /**< Direction Flag          */
#define FLAG_OF ((uint16_t)(1u << 11)) /**< Overflow Flag           */

/** Spec-exact 8086 FLAGS mask: bits 15..12 = 1, bit 1 = 1, bits 3,5 = 0. */
static inline uint16_t sanitize_8086_flags(uint16_t f) {
  return (uint16_t)((f & 0x0FD5u) | 0xF002u);
}

static inline uint16_t set_flag_bit(uint16_t f, uint16_t mask, bool cond) {
  return cond ? (uint16_t)(f | mask) : (uint16_t)(f & (uint16_t)~mask);
}

/** 8-bit Even Parity Generator (CMOS XNOR tree on bits 0..7). */
static inline Wire parity_even_8bit(Word16 w) {
  Wire x01 = gate_xor(w.b[0], w.b[1]);
  Wire x23 = gate_xor(w.b[2], w.b[3]);
  Wire x45 = gate_xor(w.b[4], w.b[5]);
  Wire x67 = gate_xor(w.b[6], w.b[7]);
  return gate_xnor(gate_xor(x01, x23), gate_xor(x45, x67));
}

/** 8/16-bit Zero Detector (CMOS NOR tree). */
static inline Wire zero_detect(Word16 w, bool is_word) {
  int bits = is_word ? 16 : 8;
  Wire acc = LOW;
  for (int i = 0; i < bits; i++) {
    acc = gate_or(acc, w.b[i]);
  }
  return gate_not(acc);
}

/** 8086 EU ALU Operations. */
typedef enum {
  ALU86_NONE = 0,
  ALU86_ADD,
  ALU86_OR,
  ALU86_ADC,
  ALU86_SBB,
  ALU86_AND,
  ALU86_SUB,
  ALU86_XOR,
  ALU86_CMP,
  ALU86_INC,
  ALU86_DEC,
  ALU86_NOT,
  ALU86_NEG,
  ALU86_PASS_A,
  ALU86_SHL,
  ALU86_SHR,
  ALU86_SAR,
  ALU86_ROL,
  ALU86_ROR,
  ALU86_RCL,
  ALU86_RCR
} Alu86Op;

/**
 * @brief Spec-Exact Intel 8086 8/16-Bit Transistor ALU (Computes SIGMA & Flags).
 */
static Word16 alu_8086_execute(Alu86Op op, Word16 a, Word16 b, bool is_word,
                               uint16_t *flags, bool update_flags) {
  Word16 sigma = word16_from_u16(0);
  Wire carries[16] = {LOW};
  int msb = is_word ? 15 : 7;

  Wire cf_in = ((*flags) & FLAG_CF) ? HIGH : LOW;
  Wire new_cf = cf_in;
  Wire new_af = ((*flags) & FLAG_AF) ? HIGH : LOW;
  Wire new_of = ((*flags) & FLAG_OF) ? HIGH : LOW;
  bool preserve_cf = false;
  bool is_logical = false;
  bool is_rotate = false;
  bool is_shift = false;

  switch (op) {
  case ALU86_ADD:
    sigma = adder_16bit(a, b, LOW, carries);
    new_cf = carries[msb];
    new_af = carries[3];
    new_of = gate_xor(carries[msb - 1], carries[msb]);
    break;

  case ALU86_ADC:
    sigma = adder_16bit(a, b, cf_in, carries);
    new_cf = carries[msb];
    new_af = carries[3];
    new_of = gate_xor(carries[msb - 1], carries[msb]);
    break;

  case ALU86_SUB:
  case ALU86_CMP: {
    Word16 inv_b;
    for (int i = 0; i < 16; i++) {
      inv_b.b[i] = gate_not(b.b[i]);
    }
    sigma = adder_16bit(a, inv_b, HIGH, carries);
    new_cf = gate_not(carries[msb]);
    new_af = gate_not(carries[3]);
    new_of = gate_xor(carries[msb - 1], carries[msb]);
    break;
  }

  case ALU86_SBB: {
    Word16 inv_b;
    for (int i = 0; i < 16; i++) {
      inv_b.b[i] = gate_not(b.b[i]);
    }
    sigma = adder_16bit(a, inv_b, gate_not(cf_in), carries);
    new_cf = gate_not(carries[msb]);
    new_af = gate_not(carries[3]);
    new_of = gate_xor(carries[msb - 1], carries[msb]);
    break;
  }

  case ALU86_INC:
    sigma = adder_16bit(a, word16_from_u16(1), LOW, carries);
    new_af = carries[3];
    new_of = gate_xor(carries[msb - 1], carries[msb]);
    preserve_cf = true;
    break;

  case ALU86_DEC:
    sigma = adder_16bit(a, word16_from_u16(0xFFFFu), LOW, carries);
    new_af = gate_not(carries[3]);
    new_of = gate_xor(carries[msb - 1], carries[msb]);
    preserve_cf = true;
    break;

  case ALU86_NEG: {
    Word16 inv_a;
    for (int i = 0; i < 16; i++) {
      inv_a.b[i] = gate_not(a.b[i]);
    }
    sigma = adder_16bit(word16_from_u16(0), inv_a, HIGH, carries);
    new_cf = gate_not(zero_detect(a, is_word));
    new_af = gate_not(carries[3]);
    new_of = gate_xor(carries[msb - 1], carries[msb]);
    break;
  }

  case ALU86_NOT:
    for (int i = 0; i < 16; i++) {
      sigma.b[i] = gate_not(a.b[i]);
    }
    update_flags = false;
    break;

  case ALU86_AND:
    for (int i = 0; i < 16; i++) {
      sigma.b[i] = gate_and(a.b[i], b.b[i]);
    }
    is_logical = true;
    break;

  case ALU86_OR:
    for (int i = 0; i < 16; i++) {
      sigma.b[i] = gate_or(a.b[i], b.b[i]);
    }
    is_logical = true;
    break;

  case ALU86_XOR:
    for (int i = 0; i < 16; i++) {
      sigma.b[i] = gate_xor(a.b[i], b.b[i]);
    }
    is_logical = true;
    break;

  case ALU86_PASS_A:
    sigma = a;
    update_flags = false;
    break;

  case ALU86_SHL:
    new_cf = a.b[msb];
    sigma.b[0] = LOW;
    for (int i = 1; i <= msb; i++) {
      sigma.b[i] = a.b[i - 1];
    }
    new_of = gate_xor(sigma.b[msb], new_cf);
    is_shift = true;
    break;

  case ALU86_SHR:
    new_cf = a.b[0];
    for (int i = 0; i < msb; i++) {
      sigma.b[i] = a.b[i + 1];
    }
    sigma.b[msb] = LOW;
    new_of = a.b[msb];
    is_shift = true;
    break;

  case ALU86_SAR:
    new_cf = a.b[0];
    for (int i = 0; i < msb; i++) {
      sigma.b[i] = a.b[i + 1];
    }
    sigma.b[msb] = a.b[msb];
    new_of = LOW;
    is_shift = true;
    break;

  case ALU86_ROL:
    new_cf = a.b[msb];
    sigma.b[0] = new_cf;
    for (int i = 1; i <= msb; i++) {
      sigma.b[i] = a.b[i - 1];
    }
    new_of = gate_xor(sigma.b[msb], new_cf);
    is_rotate = true;
    break;

  case ALU86_ROR:
    new_cf = a.b[0];
    for (int i = 0; i < msb; i++) {
      sigma.b[i] = a.b[i + 1];
    }
    sigma.b[msb] = new_cf;
    new_of = gate_xor(sigma.b[msb], sigma.b[msb - 1]);
    is_rotate = true;
    break;

  case ALU86_RCL:
    new_cf = a.b[msb];
    sigma.b[0] = cf_in;
    for (int i = 1; i <= msb; i++) {
      sigma.b[i] = a.b[i - 1];
    }
    new_of = gate_xor(sigma.b[msb], new_cf);
    is_rotate = true;
    break;

  case ALU86_RCR:
    new_cf = a.b[0];
    for (int i = 0; i < msb; i++) {
      sigma.b[i] = a.b[i + 1];
    }
    sigma.b[msb] = cf_in;
    new_of = gate_xor(sigma.b[msb], sigma.b[msb - 1]);
    is_rotate = true;
    break;

  default:
    sigma = a;
    break;
  }

  if (!is_word) {
    for (int i = 8; i < 16; i++) {
      sigma.b[i] = LOW;
    }
  }

  if (update_flags) {
    uint16_t f = *flags;
    if (is_rotate) {
      /* Intel 8086 rotates ONLY modify CF and OF; SF/ZF/AF/PF are preserved. */
      f = set_flag_bit(f, FLAG_CF, new_cf == HIGH);
      f = set_flag_bit(f, FLAG_OF, new_of == HIGH);
    } else {
      if (is_logical) {
        new_cf = LOW;
        new_of = LOW;
        new_af = LOW;
      }
      Wire zf = zero_detect(sigma, is_word);
      Wire sf = sigma.b[msb];
      Wire pf = parity_even_8bit(sigma);

      if (!preserve_cf) {
        f = set_flag_bit(f, FLAG_CF, new_cf == HIGH);
      }
      f = set_flag_bit(f, FLAG_PF, pf == HIGH);
      if (!is_shift) {
        f = set_flag_bit(f, FLAG_AF, new_af == HIGH);
      }
      f = set_flag_bit(f, FLAG_ZF, zf == HIGH);
      f = set_flag_bit(f, FLAG_SF, sf == HIGH);
      f = set_flag_bit(f, FLAG_OF, new_of == HIGH);
    }
    *flags = sanitize_8086_flags(f);
  }

  return sigma;
}

/* ============================================================================
 * LAYER 4: 16-BIT TRANSISTOR-BACKED REGISTER FILE
 * ============================================================================
 */

typedef struct {
  DFF bit[16];
} Reg16;

static inline void reg16_init(Reg16 *r) {
  for (int i = 0; i < 16; i++) {
    dff_init(&r->bit[i]);
  }
}

static inline void reg16_write_word(Reg16 *r, Word16 w) {
  for (int i = 0; i < 16; i++) {
    dff_write(&r->bit[i], w.b[i]);
  }
}

static inline Word16 reg16_read_word(const Reg16 *r) {
  Word16 w;
  for (int i = 0; i < 16; i++) {
    w.b[i] = dff_read(&r->bit[i]);
  }
  return w;
}

static inline void reg16_write(Reg16 *r, uint16_t val) {
  reg16_write_word(r, word16_from_u16(val));
}

static inline uint16_t reg16_read(const Reg16 *r) {
  return word16_to_u16(reg16_read_word(r));
}

static inline void reg16_write_lo(Reg16 *r, uint8_t val) {
  for (int i = 0; i < 8; i++) {
    dff_write(&r->bit[i], (((unsigned)val >> i) & 1u) ? HIGH : LOW);
  }
}

static inline void reg16_write_hi(Reg16 *r, uint8_t val) {
  for (int i = 0; i < 8; i++) {
    dff_write(&r->bit[i + 8], (((unsigned)val >> i) & 1u) ? HIGH : LOW);
  }
}

static inline uint8_t reg16_read_lo(const Reg16 *r) {
  uint8_t v = 0;
  for (int i = 0; i < 8; i++) {
    if (dff_read(&r->bit[i]) == HIGH) {
      v = (uint8_t)(v | (uint8_t)(1u << i));
    }
  }
  return v;
}

static inline uint8_t reg16_read_hi(const Reg16 *r) {
  uint8_t v = 0;
  for (int i = 0; i < 8; i++) {
    if (dff_read(&r->bit[i + 8]) == HIGH) {
      v = (uint8_t)(v | (uint8_t)(1u << i));
    }
  }
  return v;
}

/* ============================================================================
 * LAYER 5 & 6: INTEL 8086 BIU, EU & 21-BIT MICROCODE ENGINE
 * ============================================================================
 */

typedef enum {
  MBUS_NONE = 0,
  MBUS_AX,
  MBUS_CX,
  MBUS_DX,
  MBUS_BX,
  MBUS_SP,
  MBUS_BP,
  MBUS_SI,
  MBUS_DI,
  MBUS_ES,
  MBUS_CS,
  MBUS_SS,
  MBUS_DS,
  MBUS_IP,
  MBUS_FLAGS,
  MBUS_R,
  MBUS_M,
  MBUS_TMPa,
  MBUS_TMPb,
  MBUS_TMPc,
  MBUS_SIGMA,
  MBUS_IND,
  MBUS_OPR,
  MBUS_Q,      /**< Pop 1 or 2 bytes according to w_bit               */
  MBUS_Q16,    /**< Always pop 16-bit word (e.g. moffs16)              */
  MBUS_Q_SXT,  /**< Group 1 imm: word if w && !s, else sign-ext byte   */
  MBUS_Q_REL8, /**< Always pop 1 byte and sign-extend to 16-bit        */
  MBUS_ZERO,
  MBUS_ONES,
  MBUS_CONST2
} MicroBusId;

typedef enum {
  MACT_NONE = 0,
  MACT_ALU,
  MACT_MEM,
  MACT_JUMP
} MicroActionType;

typedef enum {
  MMEM_NONE = 0,
  MMEM_READ,
  MMEM_WRITE,
  MMEM_WRITE_M,
  MMEM_PUSH,
  MMEM_POP,
  MMEM_FLUSH_QUEUE
} MicroMemOp;

typedef enum {
  MCOND_UNC = 0,
  MCOND_MOD_REG,
  MCOND_Z,
  MCOND_NZ
} MicroCond;

typedef struct {
  MicroBusId src;
  MicroBusId dst;
  MicroActionType act_type;
  Alu86Op alu_op;
  bool alu_use_xi;
  bool update_flags;
  MicroMemOp mem_op;
  MicroCond cond;
  uint16_t jump_target;
  bool rni;
  const char *comment;
} MicroInstr;

enum {
  MC_EA_BX_SI = 0x000,
  MC_EA_BX_DI = 0x008,
  MC_EA_BP_SI = 0x010,
  MC_EA_BP_DI = 0x018,
  MC_EA_SI = 0x020,
  MC_EA_DI = 0x028,
  MC_EA_BP = 0x030,
  MC_EA_BX = 0x038,
  MC_EA_DIRECT = 0x040,

  MC_ALU_RM_R = 0x050,
  MC_ALU_R_RM = 0x058,
  MC_CMP_RM_R = 0x060,
  MC_CMP_R_RM = 0x068,
  MC_ALU_ACC_IMM = 0x070,
  MC_CMP_ACC_IMM = 0x078,
  MC_GRP1_RM_IMM = 0x080,
  MC_GRP1_CMP_IMM = 0x088,

  MC_MOV_RM_R = 0x090,
  MC_MOV_R_RM = 0x098,
  MC_MOV_R_IMM = 0x0A0,
  MC_MOV_RM_IMM = 0x0A8,
  MC_MOV_ACC_MEM = 0x0B0,
  MC_MOV_MEM_ACC = 0x0B8,

  MC_INC_R16 = 0x0C0,
  MC_DEC_R16 = 0x0C8,
  MC_PUSH_R16 = 0x0D0,
  MC_POP_R16 = 0x0D8,
  MC_XCHG_AX_R16 = 0x0E0,

  MC_JMP_REL8 = 0x0E8,
  MC_JMP_REL16 = 0x0F0,
  MC_CALL_REL16 = 0x0F8,
  MC_RET_NEAR = 0x108,
  MC_LEA_R_M = 0x110,
  MC_SHL_RM_1 = 0x118,
  MC_NOT_RM = 0x120,
  MC_NEG_RM = 0x128,
  MC_TEST_RM_R = 0x130,
  MC_TEST_ACC_IMM = 0x138,
  MC_XCHG_R_RM = 0x140
};

#define RAM8086_SIZE (1024u * 1024u)

/** Complete Intel 8086 CPU + 1 MB RAM + 64 KB I/O Subsystem. */
typedef struct {
  Reg16 regs[8]; /**< 0:AX, 1:CX, 2:DX, 3:BX, 4:SP, 5:BP, 6:SI, 7:DI */
  Reg16 segs[4]; /**< 0:ES, 1:CS, 2:SS, 3:DS                         */
  Reg16 ip;
  Reg16 flags;

  Reg16 tmp_a;
  Reg16 tmp_b;
  Reg16 tmp_c;
  Reg16 sigma;
  Reg16 ind;
  Reg16 opr;

  uint8_t prefetch_queue[6];
  uint8_t queue_len;
  uint16_t biu_fetch_ip;
  int seg_override;   /**< -1=None, 0=ES, 1=CS, 2=SS, 3=DS */
  int default_seg;    /**< Default data segment (DS or SS) */
  uint8_t rep_prefix; /**< 0, 0xF2 (REPNE), 0xF3 (REP)     */

  MicroInstr mc_rom[512];
  uint16_t mc_pc;
  uint8_t cur_opcode;
  uint8_t modrm;
  uint8_t mod;
  uint8_t reg_field;
  uint8_t rm_field;
  bool w_bit;
  bool s_bit;
  Alu86Op xi_alu_op;

  bool halted;
  bool illegal_opcode;
  bool trace_microcode;
  uint8_t last_illegal_op;
  uint64_t macro_instructions;
  uint64_t micro_cycles;
  uint64_t transistor_switches;
  uint8_t ram[RAM8086_SIZE];
  uint8_t io_ports[65536];
} Intel8086;

/* ============================================================================
 * BIU 6-BYTE PREFETCH QUEUE & 20-BIT MEMORY BUS INTERFACE
 * ============================================================================
 */

static uint8_t biu_read_byte_phys(const Intel8086 *cpu, uint16_t seg,
                                  uint16_t off) {
  uint32_t phys = biu_adder_20bit(seg, off);
  return cpu->ram[phys & 0xFFFFFu];
}

static void biu_write_byte_phys(Intel8086 *cpu, uint16_t seg, uint16_t off,
                                uint8_t val) {
  uint32_t phys = biu_adder_20bit(seg, off);
  cpu->ram[phys & 0xFFFFFu] = val;
}

static uint16_t biu_read_word_phys(const Intel8086 *cpu, uint16_t seg,
                                   uint16_t off) {
  uint8_t lo = biu_read_byte_phys(cpu, seg, off);
  uint8_t hi = biu_read_byte_phys(cpu, seg, (uint16_t)(off + 1u));
  return (uint16_t)((uint16_t)lo | ((uint16_t)hi << 8));
}

static void biu_write_word_phys(Intel8086 *cpu, uint16_t seg, uint16_t off,
                                uint16_t val) {
  biu_write_byte_phys(cpu, seg, off, (uint8_t)(val & 0xFFu));
  biu_write_byte_phys(cpu, seg, (uint16_t)(off + 1u),
                      (uint8_t)((val >> 8) & 0xFFu));
}

static void biu_refill_prefetch_queue(Intel8086 *cpu) {
  uint16_t cs = reg16_read(&cpu->segs[1]);
  while (cpu->queue_len < 6) {
    cpu->prefetch_queue[cpu->queue_len++] =
        biu_read_byte_phys(cpu, cs, cpu->biu_fetch_ip++);
  }
}

static void biu_flush_prefetch_queue(Intel8086 *cpu) {
  cpu->queue_len = 0;
  cpu->biu_fetch_ip = reg16_read(&cpu->ip);
  biu_refill_prefetch_queue(cpu);
}

static uint8_t biu_queue_pop_byte(Intel8086 *cpu) {
  if (cpu->queue_len == 0) {
    biu_refill_prefetch_queue(cpu);
  }
  uint8_t b = cpu->prefetch_queue[0];
  memmove(&cpu->prefetch_queue[0], &cpu->prefetch_queue[1], 5);
  cpu->queue_len--;
  reg16_write(&cpu->ip, (uint16_t)(reg16_read(&cpu->ip) + 1u));
  biu_refill_prefetch_queue(cpu);
  return b;
}

static uint16_t biu_queue_pop_word(Intel8086 *cpu) {
  uint8_t lo = biu_queue_pop_byte(cpu);
  uint8_t hi = biu_queue_pop_byte(cpu);
  return (uint16_t)((uint16_t)lo | ((uint16_t)hi << 8));
}

/* ============================================================================
 * REGISTER FILE & MICROCODE ROM
 * ============================================================================
 */

static uint16_t eu_read_arch_reg(const Intel8086 *cpu, int idx, bool is_word) {
  idx &= 7;
  if (is_word) {
    return reg16_read(&cpu->regs[idx]);
  }
  if (idx < 4) {
    return reg16_read_lo(&cpu->regs[idx]);
  }
  return reg16_read_hi(&cpu->regs[idx - 4]);
}

static void eu_write_arch_reg(Intel8086 *cpu, int idx, uint16_t val,
                              bool is_word) {
  idx &= 7;
  if (is_word) {
    reg16_write(&cpu->regs[idx], val);
  } else if (idx < 4) {
    reg16_write_lo(&cpu->regs[idx], (uint8_t)(val & 0xFFu));
  } else {
    reg16_write_hi(&cpu->regs[idx - 4], (uint8_t)(val & 0xFFu));
  }
}

static void eu_push16(Intel8086 *cpu, uint16_t val) {
  uint16_t sp = (uint16_t)(reg16_read(&cpu->regs[4]) - 2u);
  reg16_write(&cpu->regs[4], sp);
  biu_write_word_phys(cpu, reg16_read(&cpu->segs[2]), sp, val);
  cpu->micro_cycles += 3;
}

static uint16_t eu_pop16(Intel8086 *cpu) {
  uint16_t sp = reg16_read(&cpu->regs[4]);
  uint16_t val = biu_read_word_phys(cpu, reg16_read(&cpu->segs[2]), sp);
  reg16_write(&cpu->regs[4], (uint16_t)(sp + 2u));
  cpu->micro_cycles += 3;
  return val;
}

static void cpu8086_raise_int(Intel8086 *cpu, uint8_t vec) {
  uint16_t f = sanitize_8086_flags(reg16_read(&cpu->flags));
  eu_push16(cpu, f);
  f = set_flag_bit(f, (uint16_t)(FLAG_IF | FLAG_TF), false);
  reg16_write(&cpu->flags, sanitize_8086_flags(f));
  eu_push16(cpu, reg16_read(&cpu->segs[1]));
  eu_push16(cpu, reg16_read(&cpu->ip));
  uint16_t ivt_off = (uint16_t)((uint16_t)vec * 4u);
  uint16_t new_ip = biu_read_word_phys(cpu, 0x0000u, ivt_off);
  uint16_t new_cs = biu_read_word_phys(cpu, 0x0000u, (uint16_t)(ivt_off + 2u));
  reg16_write(&cpu->ip, new_ip);
  reg16_write(&cpu->segs[1], new_cs);
  biu_flush_prefetch_queue(cpu);
  cpu->halted = false;
  cpu->micro_cycles += 12;
}

static void build_8086_microcode_rom(Intel8086 *cpu) {
  memset(cpu->mc_rom, 0, sizeof(cpu->mc_rom));
  MicroInstr *rom = cpu->mc_rom;

  /* Effective Address Subroutines */
  rom[MC_EA_BX_SI + 0] = (MicroInstr){MBUS_BX, MBUS_TMPa, MACT_NONE, 0, 0, 0, 0, 0, 0, false, "BX -> TMPa"};
  rom[MC_EA_BX_SI + 1] = (MicroInstr){MBUS_SI, MBUS_TMPb, MACT_ALU, ALU86_ADD, 0, 0, 0, 0, 0, false, "SI -> TMPb | ADD"};
  rom[MC_EA_BX_SI + 2] = (MicroInstr){MBUS_SIGMA, MBUS_IND, MACT_NONE, 0, 0, 0, 0, 0, 0, true, "SIGMA -> IND"};

  rom[MC_EA_BX_DI + 0] = (MicroInstr){MBUS_BX, MBUS_TMPa, MACT_NONE, 0, 0, 0, 0, 0, 0, false, "BX -> TMPa"};
  rom[MC_EA_BX_DI + 1] = (MicroInstr){MBUS_DI, MBUS_TMPb, MACT_ALU, ALU86_ADD, 0, 0, 0, 0, 0, false, "DI -> TMPb | ADD"};
  rom[MC_EA_BX_DI + 2] = (MicroInstr){MBUS_SIGMA, MBUS_IND, MACT_NONE, 0, 0, 0, 0, 0, 0, true, "SIGMA -> IND"};

  rom[MC_EA_BP_SI + 0] = (MicroInstr){MBUS_BP, MBUS_TMPa, MACT_NONE, 0, 0, 0, 0, 0, 0, false, "BP -> TMPa"};
  rom[MC_EA_BP_SI + 1] = (MicroInstr){MBUS_SI, MBUS_TMPb, MACT_ALU, ALU86_ADD, 0, 0, 0, 0, 0, false, "SI -> TMPb | ADD"};
  rom[MC_EA_BP_SI + 2] = (MicroInstr){MBUS_SIGMA, MBUS_IND, MACT_NONE, 0, 0, 0, 0, 0, 0, true, "SIGMA -> IND"};

  rom[MC_EA_BP_DI + 0] = (MicroInstr){MBUS_BP, MBUS_TMPa, MACT_NONE, 0, 0, 0, 0, 0, 0, false, "BP -> TMPa"};
  rom[MC_EA_BP_DI + 1] = (MicroInstr){MBUS_DI, MBUS_TMPb, MACT_ALU, ALU86_ADD, 0, 0, 0, 0, 0, false, "DI -> TMPb | ADD"};
  rom[MC_EA_BP_DI + 2] = (MicroInstr){MBUS_SIGMA, MBUS_IND, MACT_NONE, 0, 0, 0, 0, 0, 0, true, "SIGMA -> IND"};

  rom[MC_EA_SI] = (MicroInstr){MBUS_SI, MBUS_IND, MACT_NONE, 0, 0, 0, 0, 0, 0, true, "SI -> IND"};
  rom[MC_EA_DI] = (MicroInstr){MBUS_DI, MBUS_IND, MACT_NONE, 0, 0, 0, 0, 0, 0, true, "DI -> IND"};
  rom[MC_EA_BP] = (MicroInstr){MBUS_BP, MBUS_IND, MACT_NONE, 0, 0, 0, 0, 0, 0, true, "BP -> IND"};
  rom[MC_EA_BX] = (MicroInstr){MBUS_BX, MBUS_IND, MACT_NONE, 0, 0, 0, 0, 0, 0, true, "BX -> IND"};
  rom[MC_EA_DIRECT] = (MicroInstr){MBUS_Q16, MBUS_IND, MACT_NONE, 0, 0, 0, 0, 0, 0, true, "Q16 -> IND"};

  /* ALU Group */
  rom[MC_ALU_RM_R + 0] = (MicroInstr){MBUS_M, MBUS_TMPa, MACT_NONE, 0, 0, 0, 0, 0, 0, false, "M -> TMPa"};
  rom[MC_ALU_RM_R + 1] = (MicroInstr){MBUS_R, MBUS_TMPb, MACT_ALU, 0, true, true, 0, 0, 0, false, "R -> TMPb | XI (F)"};
  rom[MC_ALU_RM_R + 2] = (MicroInstr){MBUS_SIGMA, MBUS_OPR, MACT_MEM, 0, 0, 0, MMEM_WRITE_M, 0, 0, true, "SIGMA -> M | WB | RNI"};

  rom[MC_ALU_R_RM + 0] = (MicroInstr){MBUS_R, MBUS_TMPa, MACT_NONE, 0, 0, 0, 0, 0, 0, false, "R -> TMPa"};
  rom[MC_ALU_R_RM + 1] = (MicroInstr){MBUS_M, MBUS_TMPb, MACT_ALU, 0, true, true, 0, 0, 0, false, "M -> TMPb | XI (F)"};
  rom[MC_ALU_R_RM + 2] = (MicroInstr){MBUS_SIGMA, MBUS_R, MACT_NONE, 0, 0, 0, 0, 0, 0, true, "SIGMA -> R | RNI"};

  rom[MC_CMP_RM_R + 0] = (MicroInstr){MBUS_M, MBUS_TMPa, MACT_NONE, 0, 0, 0, 0, 0, 0, false, "M -> TMPa"};
  rom[MC_CMP_RM_R + 1] = (MicroInstr){MBUS_R, MBUS_TMPb, MACT_ALU, ALU86_CMP, 0, true, 0, 0, 0, true, "R -> TMPb | CMP (F) | RNI"};

  rom[MC_CMP_R_RM + 0] = (MicroInstr){MBUS_R, MBUS_TMPa, MACT_NONE, 0, 0, 0, 0, 0, 0, false, "R -> TMPa"};
  rom[MC_CMP_R_RM + 1] = (MicroInstr){MBUS_M, MBUS_TMPb, MACT_ALU, ALU86_CMP, 0, true, 0, 0, 0, true, "M -> TMPb | CMP (F) | RNI"};

  rom[MC_ALU_ACC_IMM + 0] = (MicroInstr){MBUS_AX, MBUS_TMPa, MACT_NONE, 0, 0, 0, 0, 0, 0, false, "ACC -> TMPa"};
  rom[MC_ALU_ACC_IMM + 1] = (MicroInstr){MBUS_Q, MBUS_TMPb, MACT_ALU, 0, true, true, 0, 0, 0, false, "Q -> TMPb | XI (F)"};
  rom[MC_ALU_ACC_IMM + 2] = (MicroInstr){MBUS_SIGMA, MBUS_AX, MACT_NONE, 0, 0, 0, 0, 0, 0, true, "SIGMA -> ACC | RNI"};

  rom[MC_CMP_ACC_IMM + 0] = (MicroInstr){MBUS_AX, MBUS_TMPa, MACT_NONE, 0, 0, 0, 0, 0, 0, false, "ACC -> TMPa"};
  rom[MC_CMP_ACC_IMM + 1] = (MicroInstr){MBUS_Q, MBUS_TMPb, MACT_ALU, ALU86_CMP, 0, true, 0, 0, 0, true, "Q -> TMPb | CMP (F) | RNI"};

  rom[MC_GRP1_RM_IMM + 0] = (MicroInstr){MBUS_M, MBUS_TMPa, MACT_NONE, 0, 0, 0, 0, 0, 0, false, "M -> TMPa"};
  rom[MC_GRP1_RM_IMM + 1] = (MicroInstr){MBUS_Q_SXT, MBUS_TMPb, MACT_ALU, 0, true, true, 0, 0, 0, false, "Q_SXT -> TMPb | XI (F)"};
  rom[MC_GRP1_RM_IMM + 2] = (MicroInstr){MBUS_SIGMA, MBUS_OPR, MACT_MEM, 0, 0, 0, MMEM_WRITE_M, 0, 0, true, "SIGMA -> M | WB | RNI"};

  rom[MC_GRP1_CMP_IMM + 0] = (MicroInstr){MBUS_M, MBUS_TMPa, MACT_NONE, 0, 0, 0, 0, 0, 0, false, "M -> TMPa"};
  rom[MC_GRP1_CMP_IMM + 1] = (MicroInstr){MBUS_Q_SXT, MBUS_TMPb, MACT_ALU, ALU86_CMP, 0, true, 0, 0, 0, true, "Q_SXT -> TMPb | CMP (F) | RNI"};

  /* Data Movement */
  rom[MC_MOV_RM_R + 0] = (MicroInstr){MBUS_R, MBUS_OPR, MACT_MEM, 0, 0, 0, MMEM_WRITE_M, 0, 0, true, "R -> M | WB | RNI"};
  rom[MC_MOV_R_RM + 0] = (MicroInstr){MBUS_M, MBUS_R, MACT_NONE, 0, 0, 0, 0, 0, 0, true, "M -> R | RNI"};
  rom[MC_MOV_R_IMM + 0] = (MicroInstr){MBUS_Q, MBUS_R, MACT_NONE, 0, 0, 0, 0, 0, 0, true, "Q -> R | RNI"};
  rom[MC_MOV_RM_IMM + 0] = (MicroInstr){MBUS_Q, MBUS_OPR, MACT_MEM, 0, 0, 0, MMEM_WRITE_M, 0, 0, true, "Q -> M | WB | RNI"};

  rom[MC_MOV_ACC_MEM + 0] = (MicroInstr){MBUS_Q16, MBUS_IND, MACT_MEM, 0, 0, 0, MMEM_READ, 0, 0, false, "Q16 -> IND | READ"};
  rom[MC_MOV_ACC_MEM + 1] = (MicroInstr){MBUS_OPR, MBUS_AX, MACT_NONE, 0, 0, 0, 0, 0, 0, true, "OPR -> ACC | RNI"};

  rom[MC_MOV_MEM_ACC + 0] = (MicroInstr){MBUS_Q16, MBUS_IND, MACT_NONE, 0, 0, 0, 0, 0, 0, false, "Q16 -> IND"};
  rom[MC_MOV_MEM_ACC + 1] = (MicroInstr){MBUS_AX, MBUS_OPR, MACT_MEM, 0, 0, 0, MMEM_WRITE, 0, 0, true, "ACC -> OPR | WRITE | RNI"};

  rom[MC_LEA_R_M + 0] = (MicroInstr){MBUS_IND, MBUS_R, MACT_NONE, 0, 0, 0, 0, 0, 0, true, "IND -> R | RNI"};

  rom[MC_INC_R16 + 0] = (MicroInstr){MBUS_R, MBUS_TMPa, MACT_ALU, ALU86_INC, 0, true, 0, 0, 0, false, "R -> TMPa | INC (F)"};
  rom[MC_INC_R16 + 1] = (MicroInstr){MBUS_SIGMA, MBUS_R, MACT_NONE, 0, 0, 0, 0, 0, 0, true, "SIGMA -> R | RNI"};

  rom[MC_DEC_R16 + 0] = (MicroInstr){MBUS_R, MBUS_TMPa, MACT_ALU, ALU86_DEC, 0, true, 0, 0, 0, false, "R -> TMPa | DEC (F)"};
  rom[MC_DEC_R16 + 1] = (MicroInstr){MBUS_SIGMA, MBUS_R, MACT_NONE, 0, 0, 0, 0, 0, 0, true, "SIGMA -> R | RNI"};

  /* Authentic 8086 PUSH reg16: decrements SP before reading R (PUSH SP quirk!) */
  rom[MC_PUSH_R16 + 0] = (MicroInstr){MBUS_SP, MBUS_TMPa, MACT_NONE, 0, 0, 0, 0, 0, 0, false, "SP -> TMPa"};
  rom[MC_PUSH_R16 + 1] = (MicroInstr){MBUS_CONST2, MBUS_TMPb, MACT_ALU, ALU86_SUB, 0, 0, 0, 0, 0, false, "2 -> TMPb | SUB"};
  rom[MC_PUSH_R16 + 2] = (MicroInstr){MBUS_SIGMA, MBUS_SP, MACT_NONE, 0, 0, 0, 0, 0, 0, false, "SIGMA -> SP"};
  rom[MC_PUSH_R16 + 3] = (MicroInstr){MBUS_SIGMA, MBUS_IND, MACT_NONE, 0, 0, 0, 0, 0, 0, false, "SIGMA -> IND"};
  rom[MC_PUSH_R16 + 4] = (MicroInstr){MBUS_R, MBUS_OPR, MACT_MEM, 0, 0, 0, MMEM_PUSH, 0, 0, true, "R -> OPR | PUSH | RNI"};

  rom[MC_POP_R16 + 0] = (MicroInstr){MBUS_SP, MBUS_IND, MACT_MEM, 0, 0, 0, MMEM_POP, 0, 0, false, "SP -> IND | POP"};
  rom[MC_POP_R16 + 1] = (MicroInstr){MBUS_SP, MBUS_TMPa, MACT_NONE, 0, 0, 0, 0, 0, 0, false, "SP -> TMPa"};
  rom[MC_POP_R16 + 2] = (MicroInstr){MBUS_CONST2, MBUS_TMPb, MACT_ALU, ALU86_ADD, 0, 0, 0, 0, 0, false, "2 -> TMPb | ADD"};
  rom[MC_POP_R16 + 3] = (MicroInstr){MBUS_SIGMA, MBUS_SP, MACT_NONE, 0, 0, 0, 0, 0, 0, false, "SIGMA -> SP"};
  rom[MC_POP_R16 + 4] = (MicroInstr){MBUS_OPR, MBUS_R, MACT_NONE, 0, 0, 0, 0, 0, 0, true, "OPR -> R | RNI"};

  rom[MC_XCHG_AX_R16 + 0] = (MicroInstr){MBUS_AX, MBUS_TMPa, MACT_NONE, 0, 0, 0, 0, 0, 0, false, "AX -> TMPa"};
  rom[MC_XCHG_AX_R16 + 1] = (MicroInstr){MBUS_R, MBUS_AX, MACT_NONE, 0, 0, 0, 0, 0, 0, false, "R -> AX"};
  rom[MC_XCHG_AX_R16 + 2] = (MicroInstr){MBUS_TMPa, MBUS_R, MACT_NONE, 0, 0, 0, 0, 0, 0, true, "TMPa -> R | RNI"};

  rom[MC_XCHG_R_RM + 0] = (MicroInstr){MBUS_M, MBUS_TMPa, MACT_NONE, 0, 0, 0, 0, 0, 0, false, "M -> TMPa"};
  rom[MC_XCHG_R_RM + 1] = (MicroInstr){MBUS_R, MBUS_OPR, MACT_MEM, 0, 0, 0, MMEM_WRITE_M, 0, 0, false, "R -> M | WB"};
  rom[MC_XCHG_R_RM + 2] = (MicroInstr){MBUS_TMPa, MBUS_R, MACT_NONE, 0, 0, 0, 0, 0, 0, true, "TMPa -> R | RNI"};

  /* Branches & Calls */
  rom[MC_JMP_REL8 + 0] = (MicroInstr){MBUS_Q_REL8, MBUS_TMPb, MACT_NONE, 0, 0, 0, 0, 0, 0, false, "Q_REL8 -> TMPb"};
  rom[MC_JMP_REL8 + 1] = (MicroInstr){MBUS_IP, MBUS_TMPa, MACT_ALU, ALU86_ADD, 0, 0, 0, 0, 0, false, "IP -> TMPa | ADD"};
  rom[MC_JMP_REL8 + 2] = (MicroInstr){MBUS_SIGMA, MBUS_IP, MACT_MEM, 0, 0, 0, MMEM_FLUSH_QUEUE, 0, 0, true, "SIGMA -> IP | FLUSH | RNI"};

  rom[MC_JMP_REL16 + 0] = (MicroInstr){MBUS_Q16, MBUS_TMPb, MACT_NONE, 0, 0, 0, 0, 0, 0, false, "Q16 -> TMPb"};
  rom[MC_JMP_REL16 + 1] = (MicroInstr){MBUS_IP, MBUS_TMPa, MACT_ALU, ALU86_ADD, 0, 0, 0, 0, 0, false, "IP -> TMPa | ADD"};
  rom[MC_JMP_REL16 + 2] = (MicroInstr){MBUS_SIGMA, MBUS_IP, MACT_MEM, 0, 0, 0, MMEM_FLUSH_QUEUE, 0, 0, true, "SIGMA -> IP | FLUSH | RNI"};

  rom[MC_CALL_REL16 + 0] = (MicroInstr){MBUS_Q16, MBUS_TMPc, MACT_NONE, 0, 0, 0, 0, 0, 0, false, "Q16 -> TMPc"};
  rom[MC_CALL_REL16 + 1] = (MicroInstr){MBUS_SP, MBUS_TMPa, MACT_NONE, 0, 0, 0, 0, 0, 0, false, "SP -> TMPa"};
  rom[MC_CALL_REL16 + 2] = (MicroInstr){MBUS_CONST2, MBUS_TMPb, MACT_ALU, ALU86_SUB, 0, 0, 0, 0, 0, false, "2 -> TMPb | SUB"};
  rom[MC_CALL_REL16 + 3] = (MicroInstr){MBUS_SIGMA, MBUS_SP, MACT_NONE, 0, 0, 0, 0, 0, 0, false, "SIGMA -> SP"};
  rom[MC_CALL_REL16 + 4] = (MicroInstr){MBUS_SIGMA, MBUS_IND, MACT_NONE, 0, 0, 0, 0, 0, 0, false, "SIGMA -> IND"};
  rom[MC_CALL_REL16 + 5] = (MicroInstr){MBUS_IP, MBUS_OPR, MACT_MEM, 0, 0, 0, MMEM_PUSH, 0, 0, false, "IP -> OPR | PUSH"};
  rom[MC_CALL_REL16 + 6] = (MicroInstr){MBUS_IP, MBUS_TMPa, MACT_NONE, 0, 0, 0, 0, 0, 0, false, "IP -> TMPa"};
  rom[MC_CALL_REL16 + 7] = (MicroInstr){MBUS_TMPc, MBUS_TMPb, MACT_ALU, ALU86_ADD, 0, 0, 0, 0, 0, false, "TMPc -> TMPb | ADD"};
  rom[MC_CALL_REL16 + 8] = (MicroInstr){MBUS_SIGMA, MBUS_IP, MACT_MEM, 0, 0, 0, MMEM_FLUSH_QUEUE, 0, 0, true, "SIGMA -> IP | FLUSH | RNI"};

  rom[MC_RET_NEAR + 0] = (MicroInstr){MBUS_SP, MBUS_IND, MACT_MEM, 0, 0, 0, MMEM_POP, 0, 0, false, "SP -> IND | POP"};
  rom[MC_RET_NEAR + 1] = (MicroInstr){MBUS_SP, MBUS_TMPa, MACT_NONE, 0, 0, 0, 0, 0, 0, false, "SP -> TMPa"};
  rom[MC_RET_NEAR + 2] = (MicroInstr){MBUS_CONST2, MBUS_TMPb, MACT_ALU, ALU86_ADD, 0, 0, 0, 0, 0, false, "2 -> TMPb | ADD"};
  rom[MC_RET_NEAR + 3] = (MicroInstr){MBUS_SIGMA, MBUS_SP, MACT_NONE, 0, 0, 0, 0, 0, 0, false, "SIGMA -> SP"};
  rom[MC_RET_NEAR + 4] = (MicroInstr){MBUS_OPR, MBUS_IP, MACT_MEM, 0, 0, 0, MMEM_FLUSH_QUEUE, 0, 0, true, "OPR -> IP | FLUSH | RNI"};

  /* Shifts, Unary & TEST */
  rom[MC_SHL_RM_1 + 0] = (MicroInstr){MBUS_M, MBUS_TMPa, MACT_ALU, 0, true, true, 0, 0, 0, false, "M -> TMPa | XI Shift (F)"};
  rom[MC_SHL_RM_1 + 1] = (MicroInstr){MBUS_SIGMA, MBUS_OPR, MACT_MEM, 0, 0, 0, MMEM_WRITE_M, 0, 0, true, "SIGMA -> M | WB | RNI"};

  rom[MC_NOT_RM + 0] = (MicroInstr){MBUS_M, MBUS_TMPa, MACT_ALU, ALU86_NOT, 0, false, 0, 0, 0, false, "M -> TMPa | NOT"};
  rom[MC_NOT_RM + 1] = (MicroInstr){MBUS_SIGMA, MBUS_OPR, MACT_MEM, 0, 0, 0, MMEM_WRITE_M, 0, 0, true, "SIGMA -> M | WB | RNI"};

  rom[MC_NEG_RM + 0] = (MicroInstr){MBUS_M, MBUS_TMPa, MACT_ALU, ALU86_NEG, 0, true, 0, 0, 0, false, "M -> TMPa | NEG (F)"};
  rom[MC_NEG_RM + 1] = (MicroInstr){MBUS_SIGMA, MBUS_OPR, MACT_MEM, 0, 0, 0, MMEM_WRITE_M, 0, 0, true, "SIGMA -> M | WB | RNI"};

  rom[MC_TEST_RM_R + 0] = (MicroInstr){MBUS_M, MBUS_TMPa, MACT_NONE, 0, 0, 0, 0, 0, 0, false, "M -> TMPa"};
  rom[MC_TEST_RM_R + 1] = (MicroInstr){MBUS_R, MBUS_TMPb, MACT_ALU, ALU86_AND, 0, true, 0, 0, 0, true, "R -> TMPb | TEST (F) | RNI"};

  rom[MC_TEST_ACC_IMM + 0] = (MicroInstr){MBUS_AX, MBUS_TMPa, MACT_NONE, 0, 0, 0, 0, 0, 0, false, "ACC -> TMPa"};
  rom[MC_TEST_ACC_IMM + 1] = (MicroInstr){MBUS_Q, MBUS_TMPb, MACT_ALU, ALU86_AND, 0, true, 0, 0, 0, true, "Q -> TMPb | TEST (F) | RNI"};
}

static int get_active_segment(const Intel8086 *cpu) {
  return (cpu->seg_override >= 0) ? cpu->seg_override : cpu->default_seg;
}

static uint16_t mc_read_bus(Intel8086 *cpu, MicroBusId id) {
  switch (id) {
  case MBUS_AX:
    return eu_read_arch_reg(cpu, 0, cpu->w_bit);
  case MBUS_CX:
  case MBUS_DX:
  case MBUS_BX:
  case MBUS_SP:
  case MBUS_BP:
  case MBUS_SI:
  case MBUS_DI:
    return reg16_read(&cpu->regs[(int)id - (int)MBUS_AX]);
  case MBUS_ES:
  case MBUS_CS:
  case MBUS_SS:
  case MBUS_DS:
    return reg16_read(&cpu->segs[(int)id - (int)MBUS_ES]);
  case MBUS_IP:
    return reg16_read(&cpu->ip);
  case MBUS_FLAGS:
    return sanitize_8086_flags(reg16_read(&cpu->flags));
  case MBUS_R:
    return eu_read_arch_reg(cpu, cpu->reg_field, cpu->w_bit);
  case MBUS_M:
    if (cpu->mod == 3) {
      return eu_read_arch_reg(cpu, cpu->rm_field, cpu->w_bit);
    }
    return reg16_read(&cpu->opr);
  case MBUS_TMPa:
    return reg16_read(&cpu->tmp_a);
  case MBUS_TMPb:
    return reg16_read(&cpu->tmp_b);
  case MBUS_TMPc:
    return reg16_read(&cpu->tmp_c);
  case MBUS_SIGMA:
    return reg16_read(&cpu->sigma);
  case MBUS_IND:
    return reg16_read(&cpu->ind);
  case MBUS_OPR:
    return reg16_read(&cpu->opr);
  case MBUS_Q:
    return cpu->w_bit ? biu_queue_pop_word(cpu) : biu_queue_pop_byte(cpu);
  case MBUS_Q16:
    return biu_queue_pop_word(cpu);
  case MBUS_Q_SXT:
    if (cpu->w_bit && !cpu->s_bit) {
      return biu_queue_pop_word(cpu);
    }
    return (uint16_t)(int16_t)(int8_t)biu_queue_pop_byte(cpu);
  case MBUS_Q_REL8:
    return (uint16_t)(int16_t)(int8_t)biu_queue_pop_byte(cpu);
  case MBUS_ZERO:
    return 0x0000u;
  case MBUS_ONES:
    return 0xFFFFu;
  case MBUS_CONST2:
    return cpu->w_bit ? 2u : 1u;
  default:
    return 0u;
  }
}

static void mc_write_bus(Intel8086 *cpu, MicroBusId id, uint16_t val) {
  switch (id) {
  case MBUS_AX:
    eu_write_arch_reg(cpu, 0, val, cpu->w_bit);
    break;
  case MBUS_CX:
  case MBUS_DX:
  case MBUS_BX:
  case MBUS_SP:
  case MBUS_BP:
  case MBUS_SI:
  case MBUS_DI:
    reg16_write(&cpu->regs[(int)id - (int)MBUS_AX], val);
    break;
  case MBUS_ES:
  case MBUS_CS:
  case MBUS_SS:
  case MBUS_DS:
    reg16_write(&cpu->segs[(int)id - (int)MBUS_ES], val);
    break;
  case MBUS_IP:
    reg16_write(&cpu->ip, val);
    break;
  case MBUS_FLAGS:
    reg16_write(&cpu->flags, sanitize_8086_flags(val));
    break;
  case MBUS_R:
    eu_write_arch_reg(cpu, cpu->reg_field, val, cpu->w_bit);
    break;
  case MBUS_M:
    if (cpu->mod == 3) {
      eu_write_arch_reg(cpu, cpu->rm_field, val, cpu->w_bit);
    } else {
      reg16_write(&cpu->opr, val);
    }
    break;
  case MBUS_TMPa:
    reg16_write(&cpu->tmp_a, val);
    break;
  case MBUS_TMPb:
    reg16_write(&cpu->tmp_b, val);
    break;
  case MBUS_TMPc:
    reg16_write(&cpu->tmp_c, val);
    break;
  case MBUS_SIGMA:
    reg16_write(&cpu->sigma, val);
    break;
  case MBUS_IND:
    reg16_write(&cpu->ind, val);
    break;
  case MBUS_OPR:
    reg16_write(&cpu->opr, val);
    break;
  default:
    break;
  }
}

static void execute_microcode_routine(Intel8086 *cpu, uint16_t start_upc) {
  cpu->mc_pc = start_upc;
  while (true) {
    const MicroInstr *mi = &cpu->mc_rom[cpu->mc_pc];
    cpu->micro_cycles++;

    uint16_t bus_val = 0;
    if (mi->src != MBUS_NONE) {
      bus_val = mc_read_bus(cpu, mi->src);
      mc_write_bus(cpu, mi->dst, bus_val);
    }

    if (mi->act_type == MACT_ALU) {
      Alu86Op op = mi->alu_use_xi ? cpu->xi_alu_op : mi->alu_op;
      uint16_t f = reg16_read(&cpu->flags);
      Word16 res = alu_8086_execute(op, reg16_read_word(&cpu->tmp_a),
                                    reg16_read_word(&cpu->tmp_b), cpu->w_bit,
                                    &f, mi->update_flags);
      reg16_write_word(&cpu->sigma, res);
      if (mi->update_flags) {
        reg16_write(&cpu->flags, f);
      }
    } else if (mi->act_type == MACT_MEM) {
      uint16_t seg_val = reg16_read(&cpu->segs[get_active_segment(cpu)]);
      uint16_t ss_val = reg16_read(&cpu->segs[2]);
      uint16_t ind_val = reg16_read(&cpu->ind);
      uint16_t opr_val = reg16_read(&cpu->opr);

      switch (mi->mem_op) {
      case MMEM_READ:
        reg16_write(&cpu->opr, cpu->w_bit
                                   ? biu_read_word_phys(cpu, seg_val, ind_val)
                                   : biu_read_byte_phys(cpu, seg_val, ind_val));
        break;
      case MMEM_WRITE:
        if (cpu->w_bit) {
          biu_write_word_phys(cpu, seg_val, ind_val, opr_val);
        } else {
          biu_write_byte_phys(cpu, seg_val, ind_val, (uint8_t)opr_val);
        }
        break;
      case MMEM_WRITE_M:
        if (cpu->mod == 3) {
          eu_write_arch_reg(cpu, cpu->rm_field, opr_val, cpu->w_bit);
        } else if (cpu->w_bit) {
          biu_write_word_phys(cpu, seg_val, ind_val, opr_val);
        } else {
          biu_write_byte_phys(cpu, seg_val, ind_val, (uint8_t)opr_val);
        }
        break;
      case MMEM_PUSH:
        biu_write_word_phys(cpu, ss_val, ind_val, opr_val);
        break;
      case MMEM_POP:
        reg16_write(&cpu->opr, biu_read_word_phys(cpu, ss_val, ind_val));
        break;
      case MMEM_FLUSH_QUEUE:
        biu_flush_prefetch_queue(cpu);
        break;
      default:
        break;
      }
    }

    if (cpu->trace_microcode) {
      printf("    [uPC 0x%03X] %-28s | bus=0x%04X SIGMA=0x%04X IND=0x%04X "
             "OPR=0x%04X\n",
             cpu->mc_pc, mi->comment ? mi->comment : "", bus_val,
             reg16_read(&cpu->sigma), reg16_read(&cpu->ind),
             reg16_read(&cpu->opr));
    }

    if (mi->rni) {
      break;
    }
    cpu->mc_pc++;
  }
}

static void decode_modrm_and_calc_ea(Intel8086 *cpu, bool load_memory_to_opr) {
  cpu->modrm = biu_queue_pop_byte(cpu);
  cpu->mod = (uint8_t)((cpu->modrm >> 6) & 3u);
  cpu->reg_field = (uint8_t)((cpu->modrm >> 3) & 7u);
  cpu->rm_field = (uint8_t)(cpu->modrm & 7u);

  if (cpu->mod == 3) {
    return;
  }

  bool saved_w = cpu->w_bit;
  cpu->w_bit = true;

  cpu->default_seg = 3; /* DS */
  if (cpu->rm_field == 2 || cpu->rm_field == 3 ||
      (cpu->rm_field == 6 && cpu->mod != 0)) {
    cpu->default_seg = 2; /* SS */
  }

  if (cpu->mod == 0 && cpu->rm_field == 6) {
    execute_microcode_routine(cpu, MC_EA_DIRECT);
  } else {
    static const uint16_t ea_table[8] = {MC_EA_BX_SI, MC_EA_BX_DI, MC_EA_BP_SI,
                                         MC_EA_BP_DI, MC_EA_SI,    MC_EA_DI,
                                         MC_EA_BP,    MC_EA_BX};
    execute_microcode_routine(cpu, ea_table[cpu->rm_field]);

    if (cpu->mod == 1 || cpu->mod == 2) {
      uint16_t disp = (cpu->mod == 1)
                          ? (uint16_t)(int16_t)(int8_t)biu_queue_pop_byte(cpu)
                          : biu_queue_pop_word(cpu);
      reg16_write(&cpu->tmp_a, reg16_read(&cpu->ind));
      reg16_write(&cpu->tmp_b, disp);
      uint16_t dummy_f = reg16_read(&cpu->flags);
      Word16 ea =
          alu_8086_execute(ALU86_ADD, reg16_read_word(&cpu->tmp_a),
                           reg16_read_word(&cpu->tmp_b), true, &dummy_f, false);
      reg16_write_word(&cpu->sigma, ea);
      reg16_write_word(&cpu->ind, ea);
      cpu->micro_cycles += 2;
    }
  }

  cpu->w_bit = saved_w;

  if (load_memory_to_opr) {
    uint16_t seg_val = reg16_read(&cpu->segs[get_active_segment(cpu)]);
    uint16_t ind_val = reg16_read(&cpu->ind);
    reg16_write(&cpu->opr, cpu->w_bit
                               ? biu_read_word_phys(cpu, seg_val, ind_val)
                               : biu_read_byte_phys(cpu, seg_val, ind_val));
    cpu->micro_cycles++;
  }
}

static Alu86Op map_pla_alu_op(uint8_t idx) {
  static const Alu86Op table[8] = {ALU86_ADD, ALU86_OR,  ALU86_ADC, ALU86_SBB,
                                   ALU86_AND, ALU86_SUB, ALU86_XOR, ALU86_CMP};
  return table[idx & 7u];
}

static bool eval_8086_jcc(uint16_t f, uint8_t cc) {
  bool cf = (f & FLAG_CF) != 0;
  bool pf = (f & FLAG_PF) != 0;
  bool zf = (f & FLAG_ZF) != 0;
  bool sf = (f & FLAG_SF) != 0;
  bool of = (f & FLAG_OF) != 0;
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

static uint16_t compute_even_parity_u8(uint8_t v) {
  Word16 w = word16_from_u16(v);
  return (parity_even_8bit(w) == HIGH) ? FLAG_PF : 0u;
}

/** Initialize Intel 8086 to Spec-Exact Power-On Reset State (FFFF:0000). */
static void cpu8086_init(Intel8086 *cpu) {
  uint64_t sw_before = silicon_switches_get();
  memset(cpu, 0, sizeof(*cpu));
  for (int i = 0; i < 8; i++) {
    reg16_init(&cpu->regs[i]);
  }
  for (int i = 0; i < 4; i++) {
    reg16_init(&cpu->segs[i]);
  }
  reg16_init(&cpu->ip);
  reg16_init(&cpu->flags);
  reg16_init(&cpu->tmp_a);
  reg16_init(&cpu->tmp_b);
  reg16_init(&cpu->tmp_c);
  reg16_init(&cpu->sigma);
  reg16_init(&cpu->ind);
  reg16_init(&cpu->opr);

  build_8086_microcode_rom(cpu);

  reg16_write(&cpu->segs[1], 0xFFFFu); /* CS    */
  reg16_write(&cpu->ip, 0x0000u);      /* IP    */
  reg16_write(&cpu->flags, 0xF002u);   /* FLAGS */
  cpu->seg_override = -1;
  cpu->default_seg = 3; /* DS */
  biu_flush_prefetch_queue(cpu);
  cpu->transistor_switches += (silicon_switches_get() - sw_before);
}

/** Execute one complete Intel 8086 macro-instruction. */
static void cpu8086_step(Intel8086 *cpu) {
  if (cpu->halted) {
    return;
  }

  uint64_t sw_before = silicon_switches_get();
  cpu->seg_override = -1;
  cpu->default_seg = 3; /* DS */
  cpu->rep_prefix = 0;
  cpu->s_bit = false;

  uint8_t op;
  while (true) {
    op = biu_queue_pop_byte(cpu);
    if (op == 0x26) {
      cpu->seg_override = 0; /* ES: */
    } else if (op == 0x2E) {
      cpu->seg_override = 1; /* CS: */
    } else if (op == 0x36) {
      cpu->seg_override = 2; /* SS: */
    } else if (op == 0x3E) {
      cpu->seg_override = 3; /* DS: */
    } else if (op == 0xF2 || op == 0xF3) {
      cpu->rep_prefix = op;
    } else if (op == 0xF0) {
      /* LOCK prefix */
    } else {
      break;
    }
  }

  cpu->cur_opcode = op;
  cpu->macro_instructions++;

  /* Standard ALU Group (0x00..0x3D excluding segment/BCD opcodes &6==6) */
  if ((op & 0xC0u) == 0x00u && (op & 6u) != 6u) {
    uint8_t alu_idx = (uint8_t)((op >> 3) & 7u);
    cpu->xi_alu_op = map_pla_alu_op(alu_idx);
    cpu->w_bit = (op & 1u) != 0;
    bool dir_reg = (op & 2u) != 0;
    bool is_cmp = (alu_idx == 7);

    if ((op & 4u) == 0) {
      decode_modrm_and_calc_ea(cpu, true);
      if (dir_reg) {
        execute_microcode_routine(cpu, is_cmp ? MC_CMP_R_RM : MC_ALU_R_RM);
      } else {
        execute_microcode_routine(cpu, is_cmp ? MC_CMP_RM_R : MC_ALU_RM_R);
      }
    } else {
      execute_microcode_routine(cpu,
                                is_cmp ? MC_CMP_ACC_IMM : MC_ALU_ACC_IMM);
    }
    goto step_done;
  }

  /* Segment Register PUSH / POP (0x06, 0x07, 0x0E, 0x0F, 0x16, 0x17, 0x1E, 0x1F) */
  if (op == 0x06 || op == 0x0E || op == 0x16 || op == 0x1E) {
    int seg = (op == 0x06) ? 0 : ((op == 0x0E) ? 1 : ((op == 0x16) ? 2 : 3));
    eu_push16(cpu, reg16_read(&cpu->segs[seg]));
    goto step_done;
  }
  if (op == 0x07 || op == 0x0F || op == 0x17 || op == 0x1F) {
    int seg = (op == 0x07) ? 0 : ((op == 0x0F) ? 1 : ((op == 0x17) ? 2 : 3));
    reg16_write(&cpu->segs[seg], eu_pop16(cpu));
    if (seg == 1) {
      biu_flush_prefetch_queue(cpu);
    }
    goto step_done;
  }

  /* BCD & ASCII Adjust: DAA (0x27), DAS (0x2F), AAA (0x37), AAS (0x3F) */
  if (op == 0x27 || op == 0x2F) {
    uint8_t old_al = reg16_read_lo(&cpu->regs[0]);
    uint16_t f = reg16_read(&cpu->flags);
    bool old_cf = (f & FLAG_CF) != 0;
    bool old_af = (f & FLAG_AF) != 0;
    uint8_t al = old_al;
    bool new_cf = false;
    bool new_af = false;

    if ((al & 0x0Fu) > 9u || old_af) {
      uint16_t tmp = (op == 0x27) ? (uint16_t)(al + 6u) : (uint16_t)(al - 6u);
      al = (uint8_t)(tmp & 0xFFu);
      new_cf = old_cf || (tmp > 0xFFu);
      new_af = true;
    }
    if (old_al > 0x99u || old_cf) {
      al = (op == 0x27) ? (uint8_t)(al + 0x60u) : (uint8_t)(al - 0x60u);
      new_cf = true;
    }
    reg16_write_lo(&cpu->regs[0], al);
    f = set_flag_bit(f, FLAG_CF, new_cf);
    f = set_flag_bit(f, FLAG_AF, new_af);
    f = set_flag_bit(f, FLAG_ZF, al == 0);
    f = set_flag_bit(f, FLAG_SF, (al & 0x80u) != 0);
    f = set_flag_bit(f, FLAG_PF, compute_even_parity_u8(al) != 0);
    reg16_write(&cpu->flags, sanitize_8086_flags(f));
    cpu->micro_cycles += 4;
    goto step_done;
  }
  if (op == 0x37 || op == 0x3F) {
    uint8_t al = reg16_read_lo(&cpu->regs[0]);
    uint8_t ah = reg16_read_hi(&cpu->regs[0]);
    uint16_t f = reg16_read(&cpu->flags);
    if ((al & 0x0Fu) > 9u || (f & FLAG_AF) != 0) {
      if (op == 0x37) {
        uint16_t ax = (uint16_t)(reg16_read(&cpu->regs[0]) + 0x0106u);
        al = (uint8_t)(ax & 0x0Fu);
        ah = (uint8_t)((ax >> 8) & 0xFFu);
      } else {
        uint16_t ax = (uint16_t)(reg16_read(&cpu->regs[0]) - 6u);
        al = (uint8_t)(ax & 0x0Fu);
        ah = (uint8_t)(ah - 1u);
      }
      f = set_flag_bit(f, (uint16_t)(FLAG_AF | FLAG_CF), true);
    } else {
      al &= 0x0Fu;
      f = set_flag_bit(f, (uint16_t)(FLAG_AF | FLAG_CF), false);
    }
    reg16_write_lo(&cpu->regs[0], al);
    reg16_write_hi(&cpu->regs[0], ah);
    reg16_write(&cpu->flags, sanitize_8086_flags(f));
    cpu->micro_cycles += 4;
    goto step_done;
  }

  /* INC reg16 (0x40..0x47) & DEC reg16 (0x48..0x4F) */
  if ((op & 0xF8u) == 0x40u) {
    cpu->w_bit = true;
    cpu->reg_field = (uint8_t)(op & 7u);
    execute_microcode_routine(cpu, MC_INC_R16);
    goto step_done;
  }
  if ((op & 0xF8u) == 0x48u) {
    cpu->w_bit = true;
    cpu->reg_field = (uint8_t)(op & 7u);
    execute_microcode_routine(cpu, MC_DEC_R16);
    goto step_done;
  }

  /* PUSH reg16 (0x50..0x57) & POP reg16 (0x58..0x5F) */
  if ((op & 0xF8u) == 0x50u) {
    cpu->w_bit = true;
    cpu->reg_field = (uint8_t)(op & 7u);
    execute_microcode_routine(cpu, MC_PUSH_R16);
    goto step_done;
  }
  if ((op & 0xF8u) == 0x58u) {
    cpu->w_bit = true;
    cpu->reg_field = (uint8_t)(op & 7u);
    execute_microcode_routine(cpu, MC_POP_R16);
    goto step_done;
  }

  /* Jcc rel8 (0x70..0x7F) */
  if ((op & 0xF0u) == 0x70u) {
    cpu->w_bit = true;
    if (eval_8086_jcc(reg16_read(&cpu->flags), (uint8_t)(op & 0xFu))) {
      execute_microcode_routine(cpu, MC_JMP_REL8);
    } else {
      (void)biu_queue_pop_byte(cpu);
    }
    goto step_done;
  }

  /* Group 1 Immediate ALU (0x80..0x83) */
  if ((op & 0xFCu) == 0x80u) {
    cpu->w_bit = (op & 1u) != 0;
    cpu->s_bit = (op == 0x83);
    decode_modrm_and_calc_ea(cpu, true);
    cpu->xi_alu_op = map_pla_alu_op(cpu->reg_field);
    execute_microcode_routine(cpu, (cpu->reg_field == 7) ? MC_GRP1_CMP_IMM
                                                         : MC_GRP1_RM_IMM);
    goto step_done;
  }

  /* TEST r/m, r (0x84..0x85) */
  if ((op & 0xFEu) == 0x84u) {
    cpu->w_bit = (op & 1u) != 0;
    decode_modrm_and_calc_ea(cpu, true);
    execute_microcode_routine(cpu, MC_TEST_RM_R);
    goto step_done;
  }

  /* XCHG r/m, r (0x86..0x87) */
  if ((op & 0xFEu) == 0x86u) {
    cpu->w_bit = (op & 1u) != 0;
    decode_modrm_and_calc_ea(cpu, true);
    execute_microcode_routine(cpu, MC_XCHG_R_RM);
    goto step_done;
  }

  /* MOV r/m, r (0x88..0x89) & MOV r, r/m (0x8A..0x8B) */
  if ((op & 0xFCu) == 0x88u) {
    cpu->w_bit = (op & 1u) != 0;
    bool dir_reg = (op & 2u) != 0;
    decode_modrm_and_calc_ea(cpu, dir_reg);
    execute_microcode_routine(cpu, dir_reg ? MC_MOV_R_RM : MC_MOV_RM_R);
    goto step_done;
  }

  /* MOV Sreg, r/m16 (0x8E) & MOV r/m16, Sreg (0x8C) */
  if (op == 0x8E || op == 0x8C) {
    cpu->w_bit = true;
    decode_modrm_and_calc_ea(cpu, op == 0x8E);
    if (op == 0x8E) {
      uint16_t v = (cpu->mod == 3) ? eu_read_arch_reg(cpu, cpu->rm_field, true)
                                   : reg16_read(&cpu->opr);
      reg16_write(&cpu->segs[cpu->reg_field & 3u], v);
    } else {
      uint16_t v = reg16_read(&cpu->segs[cpu->reg_field & 3u]);
      if (cpu->mod == 3) {
        eu_write_arch_reg(cpu, cpu->rm_field, v, true);
      } else {
        biu_write_word_phys(cpu,
                            reg16_read(&cpu->segs[get_active_segment(cpu)]),
                            reg16_read(&cpu->ind), v);
      }
    }
    goto step_done;
  }

  /* LEA r16, m (0x8D) */
  if (op == 0x8D) {
    cpu->w_bit = true;
    decode_modrm_and_calc_ea(cpu, false);
    execute_microcode_routine(cpu, MC_LEA_R_M);
    goto step_done;
  }

  /* POP r/m16 (0x8F /0) */
  if (op == 0x8F) {
    cpu->w_bit = true;
    decode_modrm_and_calc_ea(cpu, false);
    if (cpu->reg_field == 0) {
      uint16_t v = eu_pop16(cpu);
      if (cpu->mod == 3) {
        eu_write_arch_reg(cpu, cpu->rm_field, v, true);
      } else {
        biu_write_word_phys(cpu,
                            reg16_read(&cpu->segs[get_active_segment(cpu)]),
                            reg16_read(&cpu->ind), v);
      }
    }
    goto step_done;
  }

  /* NOP (0x90) & XCHG AX, reg16 (0x91..0x97) */
  if ((op & 0xF8u) == 0x90u) {
    if (op != 0x90) {
      cpu->w_bit = true;
      cpu->reg_field = (uint8_t)(op & 7u);
      execute_microcode_routine(cpu, MC_XCHG_AX_R16);
    }
    goto step_done;
  }

  /* CBW (0x98) & CWD (0x99) */
  if (op == 0x98) {
    int16_t v = (int8_t)reg16_read_lo(&cpu->regs[0]);
    reg16_write(&cpu->regs[0], (uint16_t)v);
    goto step_done;
  }
  if (op == 0x99) {
    int16_t ax = (int16_t)reg16_read(&cpu->regs[0]);
    reg16_write(&cpu->regs[2], (ax < 0) ? 0xFFFFu : 0x0000u);
    goto step_done;
  }

  /* CALL ptr16:16 (0x9A) */
  if (op == 0x9A) {
    uint16_t new_ip = biu_queue_pop_word(cpu);
    uint16_t new_cs = biu_queue_pop_word(cpu);
    eu_push16(cpu, reg16_read(&cpu->segs[1]));
    eu_push16(cpu, reg16_read(&cpu->ip));
    reg16_write(&cpu->segs[1], new_cs);
    reg16_write(&cpu->ip, new_ip);
    biu_flush_prefetch_queue(cpu);
    cpu->micro_cycles += 8;
    goto step_done;
  }

  /* WAIT (0x9B), PUSHF (0x9C), POPF (0x9D), SAHF (0x9E), LAHF (0x9F) */
  if (op == 0x9B) {
    goto step_done;
  }
  if (op == 0x9C) {
    eu_push16(cpu, sanitize_8086_flags(reg16_read(&cpu->flags)));
    goto step_done;
  }
  if (op == 0x9D) {
    reg16_write(&cpu->flags, sanitize_8086_flags(eu_pop16(cpu)));
    goto step_done;
  }
  if (op == 0x9E) {
    uint16_t f = reg16_read(&cpu->flags);
    uint8_t ah = reg16_read_hi(&cpu->regs[0]);
    f = (uint16_t)((f & 0xFF00u) | ah);
    reg16_write(&cpu->flags, sanitize_8086_flags(f));
    goto step_done;
  }
  if (op == 0x9F) {
    reg16_write_hi(&cpu->regs[0],
                   (uint8_t)(sanitize_8086_flags(reg16_read(&cpu->flags)) &
                             0xFFu));
    goto step_done;
  }

  /* MOV AL/AX, [moffs16] (0xA0..0xA1) & MOV [moffs16], AL/AX (0xA2..0xA3) */
  if ((op & 0xFCu) == 0xA0u) {
    cpu->w_bit = (op & 1u) != 0;
    execute_microcode_routine(cpu, (op & 2u) ? MC_MOV_MEM_ACC
                                             : MC_MOV_ACC_MEM);
    goto step_done;
  }

  /* String Group: MOVS, CMPS, STOS, LODS, SCAS (0xA4..0xAF) */
  if (op == 0xA4 || op == 0xA5 || op == 0xA6 || op == 0xA7 || op == 0xAA ||
      op == 0xAB || op == 0xAC || op == 0xAD || op == 0xAE || op == 0xAF) {
    cpu->w_bit = (op & 1u) != 0;
    int step =
        ((reg16_read(&cpu->flags) & FLAG_DF) ? -1 : 1) * (cpu->w_bit ? 2 : 1);
    int seg = get_active_segment(cpu);
    while (true) {
      if (cpu->rep_prefix && reg16_read(&cpu->regs[1]) == 0) {
        break;
      }
      uint16_t ds_val = reg16_read(&cpu->segs[seg]);
      uint16_t es_val = reg16_read(&cpu->segs[0]);
      uint16_t si = reg16_read(&cpu->regs[6]);
      uint16_t di = reg16_read(&cpu->regs[7]);

      if (op == 0xA4 || op == 0xA5) {
        uint16_t v = cpu->w_bit ? biu_read_word_phys(cpu, ds_val, si)
                                : biu_read_byte_phys(cpu, ds_val, si);
        if (cpu->w_bit) {
          biu_write_word_phys(cpu, es_val, di, v);
        } else {
          biu_write_byte_phys(cpu, es_val, di, (uint8_t)v);
        }
        si = (uint16_t)((int)si + step);
        di = (uint16_t)((int)di + step);
      } else if (op == 0xA6 || op == 0xA7) {
        uint16_t v1 = cpu->w_bit ? biu_read_word_phys(cpu, ds_val, si)
                                 : biu_read_byte_phys(cpu, ds_val, si);
        uint16_t v2 = cpu->w_bit ? biu_read_word_phys(cpu, es_val, di)
                                 : biu_read_byte_phys(cpu, es_val, di);
        uint16_t f = reg16_read(&cpu->flags);
        alu_8086_execute(ALU86_CMP, word16_from_u16(v1), word16_from_u16(v2),
                         cpu->w_bit, &f, true);
        reg16_write(&cpu->flags, f);
        si = (uint16_t)((int)si + step);
        di = (uint16_t)((int)di + step);
      } else if (op == 0xAA || op == 0xAB) {
        uint16_t v = eu_read_arch_reg(cpu, 0, cpu->w_bit);
        if (cpu->w_bit) {
          biu_write_word_phys(cpu, es_val, di, v);
        } else {
          biu_write_byte_phys(cpu, es_val, di, (uint8_t)v);
        }
        di = (uint16_t)((int)di + step);
      } else if (op == 0xAC || op == 0xAD) {
        uint16_t v = cpu->w_bit ? biu_read_word_phys(cpu, ds_val, si)
                                : biu_read_byte_phys(cpu, ds_val, si);
        eu_write_arch_reg(cpu, 0, v, cpu->w_bit);
        si = (uint16_t)((int)si + step);
      } else {
        uint16_t v1 = eu_read_arch_reg(cpu, 0, cpu->w_bit);
        uint16_t v2 = cpu->w_bit ? biu_read_word_phys(cpu, es_val, di)
                                 : biu_read_byte_phys(cpu, es_val, di);
        uint16_t f = reg16_read(&cpu->flags);
        alu_8086_execute(ALU86_CMP, word16_from_u16(v1), word16_from_u16(v2),
                         cpu->w_bit, &f, true);
        reg16_write(&cpu->flags, f);
        di = (uint16_t)((int)di + step);
      }

      reg16_write(&cpu->regs[6], si);
      reg16_write(&cpu->regs[7], di);
      cpu->micro_cycles += 4;

      if (cpu->rep_prefix) {
        uint16_t cx = (uint16_t)(reg16_read(&cpu->regs[1]) - 1u);
        reg16_write(&cpu->regs[1], cx);
        bool zf = (reg16_read(&cpu->flags) & FLAG_ZF) != 0;
        if (cpu->rep_prefix == 0xF3 &&
            (op == 0xA6 || op == 0xA7 || op == 0xAE || op == 0xAF) && !zf) {
          break;
        }
        if (cpu->rep_prefix == 0xF2 &&
            (op == 0xA6 || op == 0xA7 || op == 0xAE || op == 0xAF) && zf) {
          break;
        }
        if (cx == 0) {
          break;
        }
      } else {
        break;
      }
    }
    goto step_done;
  }

  /* TEST AL/AX, imm (0xA8..0xA9) */
  if ((op & 0xFEu) == 0xA8u) {
    cpu->w_bit = (op & 1u) != 0;
    execute_microcode_routine(cpu, MC_TEST_ACC_IMM);
    goto step_done;
  }

  /* MOV reg8/16, imm (0xB0..0xBF) */
  if ((op & 0xF0u) == 0xB0u) {
    cpu->w_bit = (op & 8u) != 0;
    cpu->reg_field = (uint8_t)(op & 7u);
    execute_microcode_routine(cpu, MC_MOV_R_IMM);
    goto step_done;
  }

  /* RET imm16 (0xC2) & RET near (0xC3) & RETF imm16 (0xCA) & RETF (0xCB) */
  if (op == 0xC2 || op == 0xC3) {
    uint16_t pop_bytes = (op == 0xC2) ? biu_queue_pop_word(cpu) : 0u;
    execute_microcode_routine(cpu, MC_RET_NEAR);
    if (pop_bytes != 0) {
      reg16_write(&cpu->regs[4],
                  (uint16_t)(reg16_read(&cpu->regs[4]) + pop_bytes));
    }
    goto step_done;
  }
  if (op == 0xCA || op == 0xCB) {
    uint16_t pop_bytes = (op == 0xCA) ? biu_queue_pop_word(cpu) : 0u;
    uint16_t new_ip = eu_pop16(cpu);
    uint16_t new_cs = eu_pop16(cpu);
    if (pop_bytes != 0) {
      reg16_write(&cpu->regs[4],
                  (uint16_t)(reg16_read(&cpu->regs[4]) + pop_bytes));
    }
    reg16_write(&cpu->segs[1], new_cs);
    reg16_write(&cpu->ip, new_ip);
    biu_flush_prefetch_queue(cpu);
    goto step_done;
  }

  /* LES (0xC4) & LDS (0xC5) */
  if (op == 0xC4 || op == 0xC5) {
    cpu->w_bit = true;
    decode_modrm_and_calc_ea(cpu, false);
    uint16_t seg_val = reg16_read(&cpu->segs[get_active_segment(cpu)]);
    uint16_t off = reg16_read(&cpu->ind);
    eu_write_arch_reg(cpu, cpu->reg_field,
                      biu_read_word_phys(cpu, seg_val, off), true);
    reg16_write(&cpu->segs[(op == 0xC4) ? 0 : 3],
                biu_read_word_phys(cpu, seg_val, (uint16_t)(off + 2u)));
    cpu->micro_cycles += 6;
    goto step_done;
  }

  /* MOV r/m, imm (0xC6..0xC7) */
  if (op == 0xC6 || op == 0xC7) {
    cpu->w_bit = (op & 1u) != 0;
    decode_modrm_and_calc_ea(cpu, false);
    execute_microcode_routine(cpu, MC_MOV_RM_IMM);
    goto step_done;
  }

  /* INT 3 (0xCC), INT imm8 (0xCD), INTO (0xCE), IRET (0xCF) */
  if (op == 0xCC) {
    cpu8086_raise_int(cpu, 3);
    goto step_done;
  }
  if (op == 0xCD) {
    uint8_t vec = biu_queue_pop_byte(cpu);
    cpu8086_raise_int(cpu, vec);
    goto step_done;
  }
  if (op == 0xCE) {
    if (reg16_read(&cpu->flags) & FLAG_OF) {
      cpu8086_raise_int(cpu, 4);
    }
    goto step_done;
  }
  if (op == 0xCF) {
    uint16_t new_ip = eu_pop16(cpu);
    uint16_t new_cs = eu_pop16(cpu);
    uint16_t new_flags = sanitize_8086_flags(eu_pop16(cpu));
    reg16_write(&cpu->flags, new_flags);
    reg16_write(&cpu->segs[1], new_cs);
    reg16_write(&cpu->ip, new_ip);
    biu_flush_prefetch_queue(cpu);
    cpu->micro_cycles += 8;
    goto step_done;
  }

  /* Shift / Rotate Group 2 (0xD0..0xD3) */
  if ((op & 0xFCu) == 0xD0u) {
    cpu->w_bit = (op & 1u) != 0;
    decode_modrm_and_calc_ea(cpu, true);
    static const Alu86Op sh_ops[8] = {ALU86_ROL, ALU86_ROR, ALU86_RCL,
                                      ALU86_RCR, ALU86_SHL, ALU86_SHR,
                                      ALU86_SHL, ALU86_SAR};
    cpu->xi_alu_op = sh_ops[cpu->reg_field & 7u];
    uint8_t count = (op & 2u) ? reg16_read_lo(&cpu->regs[1]) : 1u;
    for (uint8_t c = 0; c < count; c++) {
      execute_microcode_routine(cpu, MC_SHL_RM_1);
    }
    goto step_done;
  }

  /* AAM (0xD4), AAD (0xD5), XLAT (0xD7) */
  if (op == 0xD4) {
    uint8_t base = biu_queue_pop_byte(cpu);
    if (base == 0) {
      cpu8086_raise_int(cpu, 0);
      goto step_done;
    }
    uint8_t al = reg16_read_lo(&cpu->regs[0]);
    uint8_t ah = (uint8_t)(al / base);
    uint8_t rem = (uint8_t)(al % base);
    reg16_write_hi(&cpu->regs[0], ah);
    reg16_write_lo(&cpu->regs[0], rem);
    uint16_t f = reg16_read(&cpu->flags);
    f = set_flag_bit(f, FLAG_ZF, rem == 0);
    f = set_flag_bit(f, FLAG_SF, (rem & 0x80u) != 0);
    f = set_flag_bit(f, FLAG_PF, compute_even_parity_u8(rem) != 0);
    reg16_write(&cpu->flags, sanitize_8086_flags(f));
    cpu->micro_cycles += 12;
    goto step_done;
  }
  if (op == 0xD5) {
    uint8_t base = biu_queue_pop_byte(cpu);
    uint8_t al = reg16_read_lo(&cpu->regs[0]);
    uint8_t ah = reg16_read_hi(&cpu->regs[0]);
    uint8_t res = (uint8_t)(((unsigned)al + (unsigned)ah * (unsigned)base) & 0xFFu);
    reg16_write_lo(&cpu->regs[0], res);
    reg16_write_hi(&cpu->regs[0], 0);
    uint16_t f = reg16_read(&cpu->flags);
    f = set_flag_bit(f, FLAG_ZF, res == 0);
    f = set_flag_bit(f, FLAG_SF, (res & 0x80u) != 0);
    f = set_flag_bit(f, FLAG_PF, compute_even_parity_u8(res) != 0);
    reg16_write(&cpu->flags, sanitize_8086_flags(f));
    cpu->micro_cycles += 10;
    goto step_done;
  }
  if (op == 0xD7) {
    uint16_t bx = reg16_read(&cpu->regs[3]);
    uint8_t al = reg16_read_lo(&cpu->regs[0]);
    uint16_t seg_val = reg16_read(&cpu->segs[get_active_segment(cpu)]);
    reg16_write_lo(&cpu->regs[0],
                   biu_read_byte_phys(cpu, seg_val, (uint16_t)(bx + al)));
    cpu->micro_cycles += 4;
    goto step_done;
  }

  /* LOOPNE (0xE0), LOOPE (0xE1), LOOP (0xE2), JCXZ (0xE3) */
  if (op >= 0xE0 && op <= 0xE3) {
    cpu->w_bit = true;
    bool take = false;
    if (op == 0xE3) {
      take = (reg16_read(&cpu->regs[1]) == 0);
    } else {
      uint16_t cx = (uint16_t)(reg16_read(&cpu->regs[1]) - 1u);
      reg16_write(&cpu->regs[1], cx);
      bool zf = (reg16_read(&cpu->flags) & FLAG_ZF) != 0;
      if (op == 0xE2) {
        take = (cx != 0);
      } else if (op == 0xE1) {
        take = (cx != 0 && zf);
      } else {
        take = (cx != 0 && !zf);
      }
    }
    if (take) {
      execute_microcode_routine(cpu, MC_JMP_REL8);
    } else {
      (void)biu_queue_pop_byte(cpu);
    }
    goto step_done;
  }

  /* Port I/O: IN / OUT (0xE4..0xE7, 0xEC..0xEF) */
  if (op == 0xE4 || op == 0xE5 || op == 0xEC || op == 0xED) {
    bool is_word = (op & 1u) != 0;
    uint16_t port = (op & 8u) ? reg16_read(&cpu->regs[2])
                              : (uint16_t)biu_queue_pop_byte(cpu);
    if (is_word) {
      uint16_t v = (uint16_t)((uint16_t)cpu->io_ports[port] |
                              ((uint16_t)cpu->io_ports[(uint16_t)(port + 1u)]
                               << 8));
      reg16_write(&cpu->regs[0], v);
    } else {
      reg16_write_lo(&cpu->regs[0], cpu->io_ports[port]);
    }
    cpu->micro_cycles += 5;
    goto step_done;
  }
  if (op == 0xE6 || op == 0xE7 || op == 0xEE || op == 0xEF) {
    bool is_word = (op & 1u) != 0;
    uint16_t port = (op & 8u) ? reg16_read(&cpu->regs[2])
                              : (uint16_t)biu_queue_pop_byte(cpu);
    if (is_word) {
      uint16_t v = reg16_read(&cpu->regs[0]);
      cpu->io_ports[port] = (uint8_t)(v & 0xFFu);
      cpu->io_ports[(uint16_t)(port + 1u)] = (uint8_t)((v >> 8) & 0xFFu);
    } else {
      cpu->io_ports[port] = reg16_read_lo(&cpu->regs[0]);
    }
    cpu->micro_cycles += 5;
    goto step_done;
  }

  /* CALL rel16 (0xE8), JMP rel16 (0xE9), JMP far (0xEA), JMP rel8 (0xEB) */
  if (op == 0xE8) {
    cpu->w_bit = true;
    execute_microcode_routine(cpu, MC_CALL_REL16);
    goto step_done;
  }
  if (op == 0xE9) {
    cpu->w_bit = true;
    execute_microcode_routine(cpu, MC_JMP_REL16);
    goto step_done;
  }
  if (op == 0xEB) {
    cpu->w_bit = true;
    execute_microcode_routine(cpu, MC_JMP_REL8);
    goto step_done;
  }
  if (op == 0xEA) {
    uint16_t new_ip = biu_queue_pop_word(cpu);
    uint16_t new_cs = biu_queue_pop_word(cpu);
    reg16_write(&cpu->ip, new_ip);
    reg16_write(&cpu->segs[1], new_cs);
    biu_flush_prefetch_queue(cpu);
    cpu->micro_cycles += 4;
    goto step_done;
  }

  /* Flag Control & HLT */
  if (op == 0xF4) {
    cpu->halted = true;
    goto step_done;
  }
  if (op == 0xF5) {
    reg16_write(&cpu->flags,
                sanitize_8086_flags(reg16_read(&cpu->flags) ^ FLAG_CF));
    goto step_done;
  }
  if (op == 0xF8) {
    reg16_write(&cpu->flags,
                sanitize_8086_flags(
                    set_flag_bit(reg16_read(&cpu->flags), FLAG_CF, false)));
    goto step_done;
  }
  if (op == 0xF9) {
    reg16_write(&cpu->flags,
                sanitize_8086_flags(
                    set_flag_bit(reg16_read(&cpu->flags), FLAG_CF, true)));
    goto step_done;
  }
  if (op == 0xFA) {
    reg16_write(&cpu->flags,
                sanitize_8086_flags(
                    set_flag_bit(reg16_read(&cpu->flags), FLAG_IF, false)));
    goto step_done;
  }
  if (op == 0xFB) {
    reg16_write(&cpu->flags,
                sanitize_8086_flags(
                    set_flag_bit(reg16_read(&cpu->flags), FLAG_IF, true)));
    goto step_done;
  }
  if (op == 0xFC) {
    reg16_write(&cpu->flags,
                sanitize_8086_flags(
                    set_flag_bit(reg16_read(&cpu->flags), FLAG_DF, false)));
    goto step_done;
  }
  if (op == 0xFD) {
    reg16_write(&cpu->flags,
                sanitize_8086_flags(
                    set_flag_bit(reg16_read(&cpu->flags), FLAG_DF, true)));
    goto step_done;
  }

  /* Group 3 (0xF6..0xF7): TEST, NOT, NEG, MUL, IMUL, DIV, IDIV */
  if (op == 0xF6 || op == 0xF7) {
    cpu->w_bit = (op & 1u) != 0;
    decode_modrm_and_calc_ea(cpu, true);
    if (cpu->reg_field == 0 || cpu->reg_field == 1) {
      uint16_t imm = cpu->w_bit ? biu_queue_pop_word(cpu)
                                : (uint16_t)biu_queue_pop_byte(cpu);
      uint16_t val = mc_read_bus(cpu, MBUS_M);
      uint16_t f = reg16_read(&cpu->flags);
      alu_8086_execute(ALU86_AND, word16_from_u16(val), word16_from_u16(imm),
                       cpu->w_bit, &f, true);
      reg16_write(&cpu->flags, f);
    } else if (cpu->reg_field == 2) {
      execute_microcode_routine(cpu, MC_NOT_RM);
    } else if (cpu->reg_field == 3) {
      execute_microcode_routine(cpu, MC_NEG_RM);
    } else if (cpu->reg_field == 4) { /* MUL */
      uint16_t a = eu_read_arch_reg(cpu, 0, cpu->w_bit);
      uint16_t b = mc_read_bus(cpu, MBUS_M);
      uint32_t prod = 0;
      int bits = cpu->w_bit ? 16 : 8;
      for (int i = 0; i < bits; i++) {
        if (((unsigned)b >> i) & 1u) {
          prod += ((uint32_t)a << i);
        }
        cpu->micro_cycles += 3;
      }
      reg16_write(&cpu->regs[0], (uint16_t)(prod & 0xFFFFu));
      bool upper_nz;
      if (cpu->w_bit) {
        uint16_t dx_v = (uint16_t)((prod >> 16) & 0xFFFFu);
        reg16_write(&cpu->regs[2], dx_v);
        upper_nz = (dx_v != 0);
      } else {
        upper_nz = (reg16_read_hi(&cpu->regs[0]) != 0);
      }
      uint16_t f = set_flag_bit(reg16_read(&cpu->flags),
                                (uint16_t)(FLAG_CF | FLAG_OF), upper_nz);
      reg16_write(&cpu->flags, sanitize_8086_flags(f));
    } else if (cpu->reg_field == 5) { /* IMUL */
      int32_t a = cpu->w_bit ? (int16_t)reg16_read(&cpu->regs[0])
                             : (int8_t)reg16_read_lo(&cpu->regs[0]);
      int32_t b = cpu->w_bit ? (int16_t)mc_read_bus(cpu, MBUS_M)
                             : (int8_t)mc_read_bus(cpu, MBUS_M);
      int32_t prod = a * b;
      bool overflow;
      reg16_write(&cpu->regs[0], (uint16_t)(prod & 0xFFFF));
      if (cpu->w_bit) {
        reg16_write(&cpu->regs[2], (uint16_t)(((uint32_t)prod >> 16) & 0xFFFFu));
        overflow = (prod != (int32_t)(int16_t)(uint16_t)prod);
      } else {
        overflow = (prod != (int32_t)(int8_t)(uint8_t)prod);
      }
      uint16_t f = set_flag_bit(reg16_read(&cpu->flags),
                                (uint16_t)(FLAG_CF | FLAG_OF), overflow);
      reg16_write(&cpu->flags, sanitize_8086_flags(f));
      cpu->micro_cycles += 24;
    } else if (cpu->reg_field == 6) { /* DIV */
      uint16_t divisor = mc_read_bus(cpu, MBUS_M);
      if (divisor == 0) {
        cpu8086_raise_int(cpu, 0);
        goto step_done;
      }
      if (cpu->w_bit) {
        uint32_t dividend = ((uint32_t)reg16_read(&cpu->regs[2]) << 16) |
                            reg16_read(&cpu->regs[0]);
        uint32_t q = dividend / divisor;
        uint32_t r = dividend % divisor;
        if (q > 0xFFFFu) {
          cpu8086_raise_int(cpu, 0);
          goto step_done;
        }
        reg16_write(&cpu->regs[0], (uint16_t)q);
        reg16_write(&cpu->regs[2], (uint16_t)r);
      } else {
        uint16_t dividend = reg16_read(&cpu->regs[0]);
        uint16_t q = (uint16_t)(dividend / divisor);
        uint16_t r = (uint16_t)(dividend % divisor);
        if (q > 0xFFu) {
          cpu8086_raise_int(cpu, 0);
          goto step_done;
        }
        reg16_write_lo(&cpu->regs[0], (uint8_t)q);
        reg16_write_hi(&cpu->regs[0], (uint8_t)r);
      }
      cpu->micro_cycles += 28;
    } else if (cpu->reg_field == 7) { /* IDIV */
      if (cpu->w_bit) {
        int16_t divisor = (int16_t)mc_read_bus(cpu, MBUS_M);
        if (divisor == 0) {
          cpu8086_raise_int(cpu, 0);
          goto step_done;
        }
        int32_t dividend =
            (int32_t)(((uint32_t)reg16_read(&cpu->regs[2]) << 16) |
                      reg16_read(&cpu->regs[0]));
        if (dividend == INT32_MIN && divisor == -1) {
          cpu8086_raise_int(cpu, 0);
          goto step_done;
        }
        int32_t q = dividend / divisor;
        int32_t r = dividend % divisor;
        if (q < -32768 || q > 32767) {
          cpu8086_raise_int(cpu, 0);
          goto step_done;
        }
        reg16_write(&cpu->regs[0], (uint16_t)q);
        reg16_write(&cpu->regs[2], (uint16_t)r);
      } else {
        int8_t divisor = (int8_t)mc_read_bus(cpu, MBUS_M);
        if (divisor == 0) {
          cpu8086_raise_int(cpu, 0);
          goto step_done;
        }
        int16_t dividend = (int16_t)reg16_read(&cpu->regs[0]);
        int32_t q = dividend / divisor;
        int32_t r = dividend % divisor;
        if (q < -128 || q > 127) {
          cpu8086_raise_int(cpu, 0);
          goto step_done;
        }
        reg16_write_lo(&cpu->regs[0], (uint8_t)q);
        reg16_write_hi(&cpu->regs[0], (uint8_t)r);
      }
      cpu->micro_cycles += 32;
    }
    goto step_done;
  }

  /* Group 4 (0xFE) & Group 5 (0xFF) */
  if (op == 0xFE || op == 0xFF) {
    cpu->w_bit = (op == 0xFF);
    decode_modrm_and_calc_ea(cpu, true);
    uint16_t seg_val = reg16_read(&cpu->segs[get_active_segment(cpu)]);
    uint16_t ind_val = reg16_read(&cpu->ind);
    if (cpu->reg_field == 0 || cpu->reg_field == 1) {
      uint16_t v = mc_read_bus(cpu, MBUS_M);
      uint16_t f = reg16_read(&cpu->flags);
      Word16 res = alu_8086_execute(
          (cpu->reg_field == 0) ? ALU86_INC : ALU86_DEC, word16_from_u16(v),
          word16_from_u16(1), cpu->w_bit, &f, true);
      reg16_write(&cpu->flags, f);
      uint16_t out = word16_to_u16(res);
      if (cpu->mod == 3) {
        eu_write_arch_reg(cpu, cpu->rm_field, out, cpu->w_bit);
      } else if (cpu->w_bit) {
        biu_write_word_phys(cpu, seg_val, ind_val, out);
      } else {
        biu_write_byte_phys(cpu, seg_val, ind_val, (uint8_t)out);
      }
    } else if (op == 0xFF && cpu->reg_field == 2) {
      uint16_t target = mc_read_bus(cpu, MBUS_M);
      eu_push16(cpu, reg16_read(&cpu->ip));
      reg16_write(&cpu->ip, target);
      biu_flush_prefetch_queue(cpu);
    } else if (op == 0xFF && cpu->reg_field == 3 && cpu->mod != 3) {
      uint16_t new_ip = biu_read_word_phys(cpu, seg_val, ind_val);
      uint16_t new_cs =
          biu_read_word_phys(cpu, seg_val, (uint16_t)(ind_val + 2u));
      eu_push16(cpu, reg16_read(&cpu->segs[1]));
      eu_push16(cpu, reg16_read(&cpu->ip));
      reg16_write(&cpu->segs[1], new_cs);
      reg16_write(&cpu->ip, new_ip);
      biu_flush_prefetch_queue(cpu);
    } else if (op == 0xFF && cpu->reg_field == 4) {
      uint16_t target = mc_read_bus(cpu, MBUS_M);
      reg16_write(&cpu->ip, target);
      biu_flush_prefetch_queue(cpu);
    } else if (op == 0xFF && cpu->reg_field == 5 && cpu->mod != 3) {
      uint16_t new_ip = biu_read_word_phys(cpu, seg_val, ind_val);
      uint16_t new_cs =
          biu_read_word_phys(cpu, seg_val, (uint16_t)(ind_val + 2u));
      reg16_write(&cpu->segs[1], new_cs);
      reg16_write(&cpu->ip, new_ip);
      biu_flush_prefetch_queue(cpu);
    } else if (op == 0xFF && cpu->reg_field == 6) {
      eu_push16(cpu, mc_read_bus(cpu, MBUS_M));
    }
    goto step_done;
  }

  cpu->illegal_opcode = true;
  cpu->last_illegal_op = op;
  cpu->halted = true;

step_done:
  cpu->transistor_switches += (silicon_switches_get() - sw_before);
}

#ifndef CPU_NO_MAIN

/* ============================================================================
 * VERIFICATION & DEMONSTRATION SUITE
 * ============================================================================
 */

static void print_8086_flags(uint16_t f) {
  printf("[FLAGS=0x%04X: %s %s %s %s %s %s %s %s %s]", f,
         (f & FLAG_OF) ? "OF" : "--", (f & FLAG_DF) ? "DF" : "--",
         (f & FLAG_IF) ? "IF" : "--", (f & FLAG_TF) ? "TF" : "--",
         (f & FLAG_SF) ? "SF" : "--", (f & FLAG_ZF) ? "ZF" : "--",
         (f & FLAG_AF) ? "AF" : "--", (f & FLAG_PF) ? "PF" : "--",
         (f & FLAG_CF) ? "CF" : "--");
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
           "=======\n");
    printf(" SPEC-EXACT INTEL 8086 CPU SIMULATOR (TRANSISTORS -> GATES -> "
           "MICROCODE)\n");
    printf("==================================================================="
           "=======\n\n");
  }

  static Intel8086 cpu;
  cpu8086_init(&cpu);

  if (!quiet) {
    printf("1. Power-On Reset Verification:\n");
    printf("   CS:IP = %04X:%04X (Physical Reset Vector = 0x%05X)\n   ",
           reg16_read(&cpu.segs[1]), reg16_read(&cpu.ip),
           biu_adder_20bit(reg16_read(&cpu.segs[1]), reg16_read(&cpu.ip)));
    print_8086_flags(reg16_read(&cpu.flags));
    printf("\n\n");
  }

  /* Reset vector FFFF:0000 -> JMP FAR 0000:0100 */
  cpu.ram[0xFFFF0] = 0xEA;
  cpu.ram[0xFFFF1] = 0x00;
  cpu.ram[0xFFFF2] = 0x01;
  cpu.ram[0xFFFF3] = 0x00;
  cpu.ram[0xFFFF4] = 0x00;

  /* Install IVT Vector 0x20 -> 0000:0200 (ISR sets DS:[0x0130] = 0xCAFE) */
  cpu.ram[0x00080] = 0x00;
  cpu.ram[0x00081] = 0x02;
  cpu.ram[0x00082] = 0x00;
  cpu.ram[0x00083] = 0x00;
  static const uint8_t isr20[] = {
      0xC7, 0x06, 0x30, 0x01, 0xFE, 0xCA, /* MOV WORD PTR [0x0130], 0xCAFE */
      0xCF                                /* IRET                          */
  };
  memcpy(&cpu.ram[0x00200], isr20, sizeof(isr20));
  biu_flush_prefetch_queue(&cpu);

  static const uint8_t firmware[] = {
      0xB8, 0x00, 0x20, /* 0100: MOV AX, 0x2000                  */
      0x8E, 0xD8,       /* 0103: MOV DS, AX                      */
      0x8E, 0xC0,       /* 0105: MOV ES, AX                      */
      0xB8, 0x00, 0x10, /* 0107: MOV AX, 0x1000                  */
      0x8E, 0xD0,       /* 010A: MOV SS, AX                      */
      0xBC, 0x00, 0x08, /* 010C: MOV SP, 0x0800                  */
      0x54,             /* 010F: PUSH SP (8086 pushes 0x07FE!)   */
      0x5A,             /* 0110: POP DX (DX = 0x07FE)            */
      0xB0, 0x0F,       /* 0111: MOV AL, 0x0F                    */
      0x04, 0x01,       /* 0113: ADD AL, 0x01 (AL=0x10, AF=1!)   */
      0xB3, 0x7F,       /* 0115: MOV BL, 0x7F                    */
      0x80, 0xC3, 0x01, /* 0117: ADD BL, 0x01 (BL=0x80, OF=SF=1) */
      0xE8, 0x12, 0x00, /* 011A: CALL 0x012F (IP=011D + 0x12 = 012F) */
      0xCD, 0x20,       /* 011D: INT 0x20 (IVT test!)            */
      0xB8, 0x57, 0x00, /* 011F: MOV AX, 0x0057                  */
      0x31, 0xD2,       /* 0122: XOR DX, DX (clear high word!)   */
      0xBB, 0x0A, 0x00, /* 0124: MOV BX, 10                      */
      0xF7, 0xF3,       /* 0127: DIV BX (AX=5, DX=7)             */
      0xF4,             /* 0129: HLT                             */
      0x90, 0x90, 0x90, 0x90, 0x90, /* 012A..012E padding        */
      /* 012F: Fibonacci subroutine */
      0xBB, 0x00, 0x01, /* 012F: MOV BX, 0x0100                  */
      0x31, 0xF6,       /* 0132: XOR SI, SI                      */
      0xB8, 0x01, 0x00, /* 0134: MOV AX, 1                       */
      0xB9, 0x01, 0x00, /* 0137: MOV CX, 1                       */
      /* Loop at 013A: */
      0x89, 0x40, 0x10, /* 013A: MOV [BX+SI+0x10], AX            */
      0x01, 0xC8,       /* 013D: ADD AX, CX                      */
      0x91,             /* 013F: XCHG AX, CX                     */
      0x83, 0xC6, 0x02, /* 0140: ADD SI, 2                       */
      0x83, 0xFE, 0x10, /* 0143: CMP SI, 16                      */
      0x75, 0xF2,       /* 0146: JNE -14 (to 013A)               */
      0xC3              /* 0148: RET                             */
  };
  memcpy(&cpu.ram[0x00100], firmware, sizeof(firmware));

  if (!quiet) {
    printf("2. Live Microcode Execution Trace (Key Architectural Milestones):\n");
  }
  uint8_t al_after_add = 0, bl_after_add = 0;
  uint16_t dx_after_pop_sp = 0;
  uint16_t flags_after_af = 0, flags_after_of = 0;

  int step_count = 0;
  while (!cpu.halted && step_count < 300) {
    cpu.trace_microcode =
        !quiet && (trace || (step_count >= 6 && step_count <= 11));
    if (cpu.trace_microcode) {
      printf("  Macro-Instruction #%d at CS:IP = %04X:%04X:\n", step_count + 1,
             reg16_read(&cpu.segs[1]), reg16_read(&cpu.ip));
    }

    cpu8086_step(&cpu);

    if (step_count == 8) {
      dx_after_pop_sp = reg16_read(&cpu.regs[2]);
    }
    if (step_count == 10) {
      al_after_add = reg16_read_lo(&cpu.regs[0]);
      flags_after_af = reg16_read(&cpu.flags);
      if (!quiet) {
        printf("   -> After `ADD AL, 1` (0x0F + 0x01): AL=0x%02X ", al_after_add);
        print_8086_flags(flags_after_af);
        printf("\n");
      }
    }
    if (step_count == 12) {
      bl_after_add = reg16_read_lo(&cpu.regs[3]);
      flags_after_of = reg16_read(&cpu.flags);
      if (!quiet) {
        printf("   -> After `ADD BL, 1` (0x7F + 0x01): BL=0x%02X ", bl_after_add);
        print_8086_flags(flags_after_of);
        printf("\n");
      }
    }
    step_count++;
  }

  static const uint16_t exp_fib[8] = {1, 1, 2, 3, 5, 8, 13, 21};
  bool fib_pass = true;
  for (uint16_t i = 0; i < 8; i++) {
    if (biu_read_word_phys(&cpu, 0x2000u, (uint16_t)(0x0110u + i * 2u)) !=
        exp_fib[i]) {
      fib_pass = false;
    }
  }
  bool push_sp_pass = (dx_after_pop_sp == 0x07FEu);
  bool af_pass = (al_after_add == 0x10u) && ((flags_after_af & FLAG_AF) != 0);
  bool of_pass = (bl_after_add == 0x80u) &&
                 ((flags_after_of & (FLAG_OF | FLAG_SF | FLAG_AF)) ==
                  (FLAG_OF | FLAG_SF | FLAG_AF));
  bool int_pass = (biu_read_word_phys(&cpu, 0x2000u, 0x0130u) == 0xCAFEu);
  bool div_pass =
      (reg16_read(&cpu.regs[0]) == 8u && reg16_read(&cpu.regs[2]) == 7u);
  bool all_ok = silicon_ok && cpu.halted && !cpu.illegal_opcode && fib_pass &&
                push_sp_pass && af_pass && of_pass && int_pass && div_pass;

  if (!quiet) {
    printf("\n3. Spec-Exact 8086 Architectural Verification Results:\n");
    printf("   - Silicon Primitives            : %s\n",
           silicon_ok ? "PASS" : "FAIL");
    printf("   - Authentic 8086 `PUSH SP`      : Popped DX=0x%04X %s\n",
           dx_after_pop_sp, push_sp_pass ? "(PASS)" : "(FAIL)");
    printf("   - Transistor ALU `AF` Flag      : AL=0x%02X AF=%d %s\n",
           al_after_add, (flags_after_af & FLAG_AF) ? 1 : 0,
           af_pass ? "(PASS)" : "(FAIL)");
    printf("   - Transistor ALU `OF/SF/AF`     : BL=0x%02X OF=%d SF=%d %s\n",
           bl_after_add, (flags_after_of & FLAG_OF) ? 1 : 0,
           (flags_after_of & FLAG_SF) ? 1 : 0, of_pass ? "(PASS)" : "(FAIL)");
    printf("   - Segmented EA [BX+SI+0x10] RAM : ");
    for (uint16_t i = 0; i < 8; i++) {
      printf("%u ",
             biu_read_word_phys(&cpu, 0x2000u, (uint16_t)(0x0110u + i * 2u)));
    }
    printf("%s\n", fib_pass ? "(PASS)" : "(FAIL)");
    printf("   - IVT Hardware `INT 0x20`/IRET  : DS:[0130]=0x%04X %s\n",
           biu_read_word_phys(&cpu, 0x2000u, 0x0130u),
           int_pass ? "(PASS)" : "(FAIL)");
    printf("   - 16-bit `DIV BX` (87 / 10)     : AX=%u DX=%u %s\n\n",
           reg16_read(&cpu.regs[0]), reg16_read(&cpu.regs[2]),
           div_pass ? "(PASS)" : "(FAIL)");

    printf("4. Final 8086 Register File State (Transistor D-Flip-Flop Storage):\n");
    printf("   AX=%04X  BX=%04X  CX=%04X  DX=%04X\n", reg16_read(&cpu.regs[0]),
           reg16_read(&cpu.regs[3]), reg16_read(&cpu.regs[1]),
           reg16_read(&cpu.regs[2]));
    printf("   SP=%04X  BP=%04X  SI=%04X  DI=%04X\n", reg16_read(&cpu.regs[4]),
           reg16_read(&cpu.regs[5]), reg16_read(&cpu.regs[6]),
           reg16_read(&cpu.regs[7]));
    printf("   CS=%04X  DS=%04X  SS=%04X  ES=%04X  IP=%04X\n   ",
           reg16_read(&cpu.segs[1]), reg16_read(&cpu.segs[3]),
           reg16_read(&cpu.segs[2]), reg16_read(&cpu.segs[0]),
           reg16_read(&cpu.ip));
    print_8086_flags(reg16_read(&cpu.flags));
    printf("\n\n");

    printf("5. Hardware Simulation Totals:\n");
    printf("   - 8086 Macro-Instructions Executed : %llu\n",
           (unsigned long long)cpu.macro_instructions);
    printf("   - 8086 Microcode ROM Cycles (uPC)  : %llu\n",
           (unsigned long long)cpu.micro_cycles);
    printf("   - Individual MOSFET Switches       : %llu transistor evaluations\n",
           (unsigned long long)cpu.transistor_switches);
    printf("   - Verification Status              : %s\n",
           all_ok ? "ALL PASS" : "FAILED");
    printf("==================================================================="
           "=======\n");
  }

  return all_ok ? EXIT_SUCCESS : EXIT_FAILURE;
}

#endif /* CPU_NO_MAIN */
