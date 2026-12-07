/**
 * @file 4040.c
 * @brief Transistor-to-Architecture Intel 4040 (MCS-40) 4-Bit Microprocessor Simulator.
 *
 * Implements a complete bottom-up hardware simulation:
 *   - Layer 1 & 2: Switch-level PMOS/NMOS MOSFETs and CMOS gates (via include/silicon.h)
 *   - Layer 3: 4-bit combinational logic (MUX2, ripple-carry adder, 4-bit ALU)
 *   - Layer 4: Master-slave D-Flip-Flops -> 4-bit & 12-bit hardware registers
 *   - Layer 5: Spec-exact Intel 4040 CPU (all 60 instructions, 24 banked registers,
 *              8x12-bit hardware call stack, 8 KB banked ROM with 3rd-cycle DB0/DB1
 *              switching latency, 4002 Data/Status RAM, 4289 WPM/RPM program RAM,
 *              hardware INT/BBS interrupt controller, and HLT).
 */

#include "include/silicon.h"

#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/* ============================================================================
 * LAYER 3: 4-BIT COMBINATIONAL LOGIC (MUX, RIPPLE ADDER, 4-BIT ALU)
 * ============================================================================
 */

/** 4-bit silicon bus (nibble). */
typedef struct {
  Wire b[4]; /**< b[0] = LSB, b[3] = MSB */
} Word4;

static inline Word4 word4_from_u8(uint8_t val) {
  Word4 w;
  for (int i = 0; i < 4; i++) {
    w.b[i] = (((unsigned)val >> i) & 1u) ? HIGH : LOW;
  }
  return w;
}

static inline uint8_t word4_to_u8(Word4 w) {
  uint8_t val = 0;
  for (int i = 0; i < 4; i++) {
    if (w.b[i] == HIGH) {
      val = (uint8_t)(val | (uint8_t)(1u << i));
    }
  }
  return val;
}

/** 4-bit 2-to-1 Multiplexer: sel == LOW -> a, sel == HIGH -> b. */
static inline Word4 mux2_4bit(Word4 a, Word4 b, Wire sel) {
  Word4 out;
  for (int i = 0; i < 4; i++) {
    out.b[i] = gate_mux2(a.b[i], b.b[i], sel);
  }
  return out;
}

/** 4-bit Ripple-Carry Adder built from 4 Full Adders. */
static inline Word4 adder_4bit(Word4 a, Word4 b, Wire cin, Wire *cout) {
  Word4 sum;
  Wire c = cin;
  for (int i = 0; i < 4; i++) {
    full_adder(a.b[i], b.b[i], c, &sum.b[i], &c);
  }
  *cout = c;
  return sum;
}

/** 4-bit Bitwise Inverter. */
static inline Word4 not_4bit(Word4 a) {
  Word4 out;
  for (int i = 0; i < 4; i++) {
    out.b[i] = gate_not(a.b[i]);
  }
  return out;
}

/** 4-bit Bitwise AND (used by 4040 AN6, AN7). */
static inline Word4 and_4bit(Word4 a, Word4 b) {
  Word4 out;
  for (int i = 0; i < 4; i++) {
    out.b[i] = gate_and(a.b[i], b.b[i]);
  }
  return out;
}

/** 4-bit Bitwise OR (used by 4040 OR4, OR5). */
static inline Word4 or_4bit(Word4 a, Word4 b) {
  Word4 out;
  for (int i = 0; i < 4; i++) {
    out.b[i] = gate_or(a.b[i], b.b[i]);
  }
  return out;
}

/** 4-bit Zero Detector (NOR tree: HIGH iff w == 0000). */
static inline Wire is_zero_4bit(Word4 w) {
  Wire or01 = gate_or(w.b[0], w.b[1]);
  Wire or23 = gate_or(w.b[2], w.b[3]);
  return gate_nor(or01, or23);
}

/** Intel 4040 4-bit ALU micro-operations. */
typedef enum {
  ALU_ADD, /**< ACC + operand + CY -> ACC, CY             */
  ALU_SUB, /**< ACC + ~operand + ~CY -> ACC, CY (MCS-40)  */
  ALU_INC, /**< operand + 1 -> result (CY preserved)      */
  ALU_IAC, /**< ACC + 1 -> ACC, CY                        */
  ALU_DAC, /**< ACC + 0xF -> ACC, CY (0=borrow, 1=no brw) */
  ALU_AND, /**< ACC & operand -> ACC (CY preserved)       */
  ALU_OR,  /**< ACC | operand -> ACC (CY preserved)       */
  ALU_CMA, /**< ~ACC -> ACC (CY preserved)                */
  ALU_RAL, /**< Rotate left 5-bit {CY, ACC}               */
  ALU_RAR  /**< Rotate right 5-bit {CY, ACC}              */
} AluOp;

static Word4 alu_4040_execute(AluOp op, Word4 acc, Word4 operand, Wire cy_in,
                              Wire *cy_out) {
  Word4 res = word4_from_u8(0);
  *cy_out = cy_in;

  switch (op) {
  case ALU_ADD:
    res = adder_4bit(acc, operand, cy_in, cy_out);
    break;

  case ALU_SUB: {
    /*
     * Intel 4004/4040 subtraction adds ~operand + ~CY_in:
     *   Input  CY=0 -> no borrow (~CY=1 completes two's complement)
     *   Input  CY=1 -> borrow    (~CY=0 subtracts 1)
     *   Output CY=1 -> no borrow, CY=0 -> borrow occurred (require CMC to chain).
     */
    Word4 inv_op = not_4bit(operand);
    Wire inv_cy = gate_not(cy_in);
    res = adder_4bit(acc, inv_op, inv_cy, cy_out);
    break;
  }

  case ALU_INC: {
    Wire dummy_cy = LOW;
    res = adder_4bit(operand, word4_from_u8(1), LOW, &dummy_cy);
    break;
  }

  case ALU_IAC:
    res = adder_4bit(acc, word4_from_u8(1), LOW, cy_out);
    break;

  case ALU_DAC:
    res = adder_4bit(acc, word4_from_u8(0xF), LOW, cy_out);
    break;

  case ALU_AND:
    res = and_4bit(acc, operand);
    break;

  case ALU_OR:
    res = or_4bit(acc, operand);
    break;

  case ALU_CMA:
    res = not_4bit(acc);
    break;

  case ALU_RAL:
    res.b[0] = cy_in;
    res.b[1] = acc.b[0];
    res.b[2] = acc.b[1];
    res.b[3] = acc.b[2];
    *cy_out = acc.b[3];
    break;

  case ALU_RAR:
    res.b[3] = cy_in;
    res.b[2] = acc.b[3];
    res.b[1] = acc.b[2];
    res.b[0] = acc.b[1];
    *cy_out = acc.b[0];
    break;
  }

  return res;
}

/* ============================================================================
 * LAYER 4: 4-BIT & 12-BIT HARDWARE REGISTERS (TRANSISTOR D-FLIP-FLOP BACKED)
 * ============================================================================
 */

/** 4-bit hardware register built from 4 Master-Slave D-Flip-Flops. */
typedef struct {
  DFF bit[4];
} Reg4;

static inline void reg4_init(Reg4 *r) {
  for (int i = 0; i < 4; i++) {
    dff_init(&r->bit[i]);
  }
}

static inline void reg4_write_word(Reg4 *r, Word4 w) {
  for (int i = 0; i < 4; i++) {
    dff_write(&r->bit[i], w.b[i]);
  }
}

static inline Word4 reg4_read_word(const Reg4 *r) {
  Word4 w;
  for (int i = 0; i < 4; i++) {
    w.b[i] = dff_read(&r->bit[i]);
  }
  return w;
}

static inline void reg4_write(Reg4 *r, uint8_t val) {
  reg4_write_word(r, word4_from_u8(val));
}

static inline uint8_t reg4_read(const Reg4 *r) {
  return word4_to_u8(reg4_read_word(r));
}

/** 12-bit address register (3x 4-bit registers for PC and 7-level stack). */
typedef struct {
  Reg4 nibble[3]; /**< nibble[0]=low, nibble[1]=mid, nibble[2]=high */
} Reg12;

static inline void reg12_init(Reg12 *r) {
  for (int i = 0; i < 3; i++) {
    reg4_init(&r->nibble[i]);
  }
}

static inline void reg12_write(Reg12 *r, uint16_t val) {
  reg4_write(&r->nibble[0], (uint8_t)(((unsigned)val >> 0) & 0xFu));
  reg4_write(&r->nibble[1], (uint8_t)(((unsigned)val >> 4) & 0xFu));
  reg4_write(&r->nibble[2], (uint8_t)(((unsigned)val >> 8) & 0xFu));
}

static inline uint16_t reg12_read(const Reg12 *r) {
  return (uint16_t)((uint16_t)reg4_read(&r->nibble[0]) |
                    ((uint16_t)reg4_read(&r->nibble[1]) << 4) |
                    ((uint16_t)reg4_read(&r->nibble[2]) << 8));
}

/* ============================================================================
 * LAYER 5: INTEL 4040 MICROARCHITECTURE & MCS-40 SYSTEM
 * ============================================================================
 */

/** Complete Intel 4040 CPU + MCS-40 memory/I/O state. */
typedef struct {
  /* Core transistor-backed registers */
  Reg4 acc;            /**< 4-bit Accumulator                             */
  DFF cy;              /**< 1-bit Carry Flip-Flop                         */
  Reg4 index_regs[24]; /**< 24x 4-bit Index Registers (Bank0/1 + shared)  */
  Reg12 stack[8];      /**< 12-bit PC + 7-level subroutine/INT stack      */
  uint8_t sp;          /**< 3-bit stack pointer (0..7)                    */

  /* Bus & control registers */
  Reg4 src_hi;      /**< Send Register Control high nibble             */
  Reg4 src_lo;      /**< Send Register Control low nibble              */
  Reg4 src_save_hi; /**< Saved SRC high nibble during interrupt (BBS)  */
  Reg4 src_save_lo; /**< Saved SRC low nibble during interrupt (BBS)   */

  /* 4040 control flip-flops */
  DFF reg_bank;         /**< 0=Index Bank 0 (0..7), 1=Bank 1 (16..23)      */
  DFF rom_bank;         /**< Active ROM bank (CM-ROM0 vs CM-ROM1)          */
  DFF pending_rom_bank; /**< Target ROM bank latched by DB0/DB1            */
  uint8_t rom_bank_delay; /**< Cycles remaining before DB0/DB1 takes effect */
  DFF rom_bank_save;    /**< Pre-interrupt ROM bank latch                  */
  DFF int_enabled;      /**< Interrupt enable flip-flop (EIN / DIN)        */
  DFF in_interrupt;     /**< Interrupt acknowledge state (INTA)            */
  DFF halted;           /**< Halt latch (HLT instruction)                  */
  DFF test_pin;         /**< External TEST pin state (active-LOW in JCN)   */
  DFF int_pin;          /**< External INT request pin                      */
  Reg4 dcl_reg;         /**< 3-bit DCL RAM bank latch (CM-RAM 0..7)        */

  /* 4289 / 4008+4009 Program Memory R/W interface (WPM / RPM) */
  uint8_t wpm_half_latch;    /**< F/L half-byte toggle (0=first, 1=second) */
  uint8_t prog_ram[256];     /**< 256-byte R/W program RAM addressed by SRC */
  bool prog_ram_written[256];

  /* MCS-40 Memory & I/O Subsystem */
  uint8_t rom[2][4096];            /**< 2x 4 KB ROM banks (4001/4308)        */
  uint8_t rom_ports[2][16];        /**< 16x 4-bit I/O ports per ROM bank     */
  uint8_t rom_port_inputs[2][16];  /**< External input latch for RDR         */
  uint8_t ram_main[8][4][4][16];   /**< 4002 Data RAM main characters        */
  uint8_t ram_status[8][4][4][4];  /**< 4002 Data RAM status characters      */
  uint8_t ram_ports[8][4];         /**< 4002 Output ports                    */

  /* Telemetry & Execution Controls */
  bool trace;
  uint64_t cycles;              /**< Instruction cycles (1 cycle = 8 clks) */
  uint64_t clock_periods;       /**< Total 2-phase clock periods           */
  uint64_t instructions_executed;
  uint64_t transistor_switches; /**< MOSFET evaluations for this CPU       */
} Intel4040;

static int map_reg_index(const Intel4040 *cpu, int r) {
  r &= 0xF;
  if (r < 8 && dff_read(&cpu->reg_bank) == HIGH) {
    return r + 16;
  }
  return r;
}

static uint8_t cpu_read_reg(const Intel4040 *cpu, int r) {
  return reg4_read(&cpu->index_regs[map_reg_index(cpu, r)]);
}

static void cpu_write_reg(Intel4040 *cpu, int r, uint8_t val) {
  reg4_write(&cpu->index_regs[map_reg_index(cpu, r)], (uint8_t)(val & 0xFu));
}

static uint16_t cpu_get_pc(const Intel4040 *cpu) {
  return reg12_read(&cpu->stack[cpu->sp]);
}

static void cpu_set_pc(Intel4040 *cpu, uint16_t addr) {
  reg12_write(&cpu->stack[cpu->sp], (uint16_t)(addr & 0xFFFu));
}

/** Advance instruction cycle counter and apply 3rd-cycle DB0/DB1 switch. */
static void cpu_consume_cycle(Intel4040 *cpu) {
  cpu->cycles += 1;
  cpu->clock_periods += 8;
  if (cpu->rom_bank_delay > 0) {
    cpu->rom_bank_delay--;
    if (cpu->rom_bank_delay == 0) {
      dff_write(&cpu->rom_bank, dff_read(&cpu->pending_rom_bank));
    }
  }
}

static uint8_t cpu_fetch_byte(Intel4040 *cpu) {
  uint8_t bank = (dff_read(&cpu->rom_bank) == HIGH) ? 1u : 0u;
  uint16_t pc = cpu_get_pc(cpu);
  uint8_t byte = cpu->rom[bank][pc & 0xFFFu];
  cpu_set_pc(cpu, (uint16_t)((pc + 1u) & 0xFFFu));
  cpu_consume_cycle(cpu);
  return byte;
}

/** Initialize or hardware-reset an Intel 4040 CPU instance. */
static void cpu_init(Intel4040 *cpu) {
  uint64_t sw_before = silicon_switches_get();
  memset(cpu, 0, sizeof(*cpu));
  reg4_init(&cpu->acc);
  dff_init(&cpu->cy);
  for (int i = 0; i < 24; i++) {
    reg4_init(&cpu->index_regs[i]);
  }
  for (int i = 0; i < 8; i++) {
    reg12_init(&cpu->stack[i]);
  }

  reg4_init(&cpu->src_hi);
  reg4_init(&cpu->src_lo);
  reg4_init(&cpu->src_save_hi);
  reg4_init(&cpu->src_save_lo);

  dff_init(&cpu->reg_bank);
  dff_init(&cpu->rom_bank);
  dff_init(&cpu->pending_rom_bank);
  dff_init(&cpu->rom_bank_save);
  dff_init(&cpu->int_enabled);
  dff_init(&cpu->in_interrupt);
  dff_init(&cpu->halted);
  dff_init(&cpu->test_pin);
  dff_init(&cpu->int_pin);
  reg4_init(&cpu->dcl_reg);
  cpu->transistor_switches += (silicon_switches_get() - sw_before);
}

/** Assert the external Intel 4040 INT pin. */
static void cpu_trigger_interrupt(Intel4040 *cpu) {
  uint64_t sw_before = silicon_switches_get();
  dff_write(&cpu->int_pin, HIGH);
  cpu->transistor_switches += (silicon_switches_get() - sw_before);
}

/** Drive the external TEST pin (HIGH or LOW). */
static inline void cpu_set_test_pin(Intel4040 *cpu, Wire level) {
  uint64_t sw_before = silicon_switches_get();
  dff_write(&cpu->test_pin, (level == HIGH) ? HIGH : LOW);
  cpu->transistor_switches += (silicon_switches_get() - sw_before);
}

/** Disassemble one Intel 4040 instruction at (bank, addr) into buf. */
static int intel4040_disasm(const Intel4040 *cpu, uint8_t bank, uint16_t addr,
                            char *buf, size_t buf_sz) {
  uint8_t op = cpu->rom[bank & 1u][addr & 0xFFFu];
  uint8_t op2 = cpu->rom[bank & 1u][(addr + 1u) & 0xFFFu];
  uint8_t opr = (uint8_t)((op >> 4) & 0xFu);
  uint8_t opa = (uint8_t)(op & 0xFu);

  static const char *const grp0[16] = {
      "NOP", "HLT", "BBS", "LCR", "OR4", "OR5", "AN6", "AN7",
      "DB0", "DB1", "SB0", "SB1", "EIN", "DIN", "RPM", "ILL0F"};
  static const char *const grpf[16] = {
      "CLB", "CLC", "IAC", "CMC", "CMA", "RAL", "RAR", "TCC",
      "DAC", "TCS", "STC", "DAA", "KBP", "DCL", "ILLFE", "ILLFF"};
  static const char *const grpe[16] = {
      "WRM", "WMP", "WRR", "WPM", "WR0", "WR1", "WR2", "WR3",
      "SBM", "RDM", "RDR", "ADM", "RD0", "RD1", "RD2", "RD3"};

  switch (opr) {
  case 0x0:
    snprintf(buf, buf_sz, "%s", grp0[opa]);
    return 1;
  case 0x1:
    snprintf(buf, buf_sz, "JCN 0x%X, 0x%02X", opa, op2);
    return 2;
  case 0x2:
    if ((opa & 1u) == 0) {
      snprintf(buf, buf_sz, "FIM P%u, 0x%02X", (unsigned)(opa >> 1), op2);
      return 2;
    }
    snprintf(buf, buf_sz, "SRC P%u", (unsigned)(opa >> 1));
    return 1;
  case 0x3:
    snprintf(buf, buf_sz, "%s P%u", (opa & 1u) ? "JIN" : "FIN",
             (unsigned)(opa >> 1));
    return 1;
  case 0x4:
    snprintf(buf, buf_sz, "JUN 0x%03X", ((unsigned)opa << 8) | op2);
    return 2;
  case 0x5:
    snprintf(buf, buf_sz, "JMS 0x%03X", ((unsigned)opa << 8) | op2);
    return 2;
  case 0x6:
    snprintf(buf, buf_sz, "INC R%u", opa);
    return 1;
  case 0x7:
    snprintf(buf, buf_sz, "ISZ R%u, 0x%02X", opa, op2);
    return 2;
  case 0x8:
    snprintf(buf, buf_sz, "ADD R%u", opa);
    return 1;
  case 0x9:
    snprintf(buf, buf_sz, "SUB R%u", opa);
    return 1;
  case 0xA:
    snprintf(buf, buf_sz, "LD R%u", opa);
    return 1;
  case 0xB:
    snprintf(buf, buf_sz, "XCH R%u", opa);
    return 1;
  case 0xC:
    snprintf(buf, buf_sz, "BBL 0x%X", opa);
    return 1;
  case 0xD:
    snprintf(buf, buf_sz, "LDM 0x%X", opa);
    return 1;
  case 0xE:
    snprintf(buf, buf_sz, "%s", grpe[opa]);
    return 1;
  default:
    snprintf(buf, buf_sz, "%s", grpf[opa]);
    return 1;
  }
}

/** Execute one Intel 4040 instruction or interrupt acknowledge cycle. */
static void cpu_step(Intel4040 *cpu) {
  uint64_t sw_before = silicon_switches_get();

  /* 1. Check for Pending Hardware Interrupt (masked during ISR or DIN) */
  if (dff_read(&cpu->int_pin) == HIGH && dff_read(&cpu->int_enabled) == HIGH &&
      dff_read(&cpu->in_interrupt) == LOW) {
    dff_write(&cpu->halted, LOW);
    dff_write(&cpu->in_interrupt, HIGH);
    dff_write(&cpu->int_pin, LOW);

    /* Save SRC and active ROM bank context; vector into ROM Bank 0 at 0x003 */
    reg4_write_word(&cpu->src_save_hi, reg4_read_word(&cpu->src_hi));
    reg4_write_word(&cpu->src_save_lo, reg4_read_word(&cpu->src_lo));
    dff_write(&cpu->rom_bank_save, dff_read(&cpu->rom_bank));
    cpu->rom_bank_delay = 0;

    cpu->sp = (uint8_t)((cpu->sp + 1u) & 0x7u);
    dff_write(&cpu->rom_bank, LOW);
    dff_write(&cpu->pending_rom_bank, LOW);
    cpu_set_pc(cpu, 0x003u);
    cpu_consume_cycle(cpu);
    cpu->transistor_switches += (silicon_switches_get() - sw_before);
    return;
  }

  /* 2. Halted state: wait for INT or reset */
  if (dff_read(&cpu->halted) == HIGH) {
    cpu_consume_cycle(cpu);
    cpu->transistor_switches += (silicon_switches_get() - sw_before);
    return;
  }

  if (cpu->trace) {
    char dis[48];
    uint8_t b = (dff_read(&cpu->rom_bank) == HIGH) ? 1u : 0u;
    uint16_t pc = cpu_get_pc(cpu);
    intel4040_disasm(cpu, b, pc, dis, sizeof(dis));
    printf("  [4040 B%u:%03X] %-18s ACC=%X CY=%d Bank=%d\n", b, pc, dis,
           reg4_read(&cpu->acc), (dff_read(&cpu->cy) == HIGH) ? 1 : 0,
           (dff_read(&cpu->reg_bank) == HIGH) ? 1 : 0);
  }

  /* 3. Fetch Opcode Byte */
  uint8_t opcode = cpu_fetch_byte(cpu);
  uint8_t opr = (uint8_t)((opcode >> 4) & 0xFu);
  uint8_t opa = (uint8_t)(opcode & 0xFu);

  cpu->instructions_executed++;

  /* 4. Decode and Execute all 60 Intel 4040 Instructions */
  switch (opr) {
  case 0x0:
    switch (opa) {
    case 0x0: /* NOP */
      break;

    case 0x1: /* HLT */
      dff_write(&cpu->halted, HIGH);
      break;

    case 0x2: /* BBS: Branch Back from Interrupt and Restore SRC */
      reg4_write_word(&cpu->src_hi, reg4_read_word(&cpu->src_save_hi));
      reg4_write_word(&cpu->src_lo, reg4_read_word(&cpu->src_save_lo));
      cpu->sp = (uint8_t)((cpu->sp - 1u) & 0x7u);
      dff_write(&cpu->rom_bank, dff_read(&cpu->rom_bank_save));
      dff_write(&cpu->pending_rom_bank, dff_read(&cpu->rom_bank_save));
      cpu->rom_bank_delay = 0;
      dff_write(&cpu->in_interrupt, LOW);
      dff_write(&cpu->int_enabled, HIGH);
      break;

    case 0x3: { /* LCR: Load Command Register -> ACC (CR3=ROM bank, CR2..0=DCL) */
      uint8_t cr = (uint8_t)((reg4_read(&cpu->dcl_reg) & 0x7u) |
                             ((dff_read(&cpu->rom_bank) == HIGH) ? 0x8u : 0x0u));
      reg4_write(&cpu->acc, cr);
      break;
    }

    case 0x4:   /* OR4 */
    case 0x5: { /* OR5 */
      int reg_num = (opa == 0x4) ? 4 : 5;
      Word4 r_val = word4_from_u8(cpu_read_reg(cpu, reg_num));
      Wire cy_out = LOW;
      Word4 res = alu_4040_execute(ALU_OR, reg4_read_word(&cpu->acc), r_val,
                                   dff_read(&cpu->cy), &cy_out);
      reg4_write_word(&cpu->acc, res);
      break;
    }

    case 0x6:   /* AN6 */
    case 0x7: { /* AN7 */
      int reg_num = (opa == 0x6) ? 6 : 7;
      Word4 r_val = word4_from_u8(cpu_read_reg(cpu, reg_num));
      Wire cy_out = LOW;
      Word4 res = alu_4040_execute(ALU_AND, reg4_read_word(&cpu->acc), r_val,
                                   dff_read(&cpu->cy), &cy_out);
      reg4_write_word(&cpu->acc, res);
      break;
    }

    case 0x8: /* DB0: Takes effect on 3rd instruction cycle after DB0 */
      dff_write(&cpu->pending_rom_bank, LOW);
      cpu->rom_bank_delay = 2;
      break;

    case 0x9: /* DB1: Takes effect on 3rd instruction cycle after DB1 */
      dff_write(&cpu->pending_rom_bank, HIGH);
      cpu->rom_bank_delay = 2;
      break;

    case 0xA: /* SB0 */
      dff_write(&cpu->reg_bank, LOW);
      break;

    case 0xB: /* SB1 */
      dff_write(&cpu->reg_bank, HIGH);
      break;

    case 0xC: /* EIN */
      dff_write(&cpu->int_enabled, HIGH);
      break;

    case 0xD: /* DIN */
      dff_write(&cpu->int_enabled, LOW);
      break;

    case 0xE: { /* RPM: Read Program Memory half-byte selected by SRC & F/L */
      uint8_t addr8 = (uint8_t)((reg4_read(&cpu->src_hi) << 4) |
                                reg4_read(&cpu->src_lo));
      uint8_t r_bank = (dff_read(&cpu->rom_bank) == HIGH) ? 1u : 0u;
      uint8_t word = cpu->prog_ram_written[addr8]
                         ? cpu->prog_ram[addr8]
                         : cpu->rom[r_bank][((cpu_get_pc(cpu) & 0xF00u) | addr8)];
      uint8_t nibble = cpu->wpm_half_latch ? (uint8_t)(word & 0xFu)
                                           : (uint8_t)((word >> 4) & 0xFu);
      reg4_write(&cpu->acc, nibble);
      cpu->wpm_half_latch ^= 1u;
      break;
    }

    default:
      break;
    }
    break;

  case 0x1: { /* JCN cond, addr8 */
    uint8_t target_lo = cpu_fetch_byte(cpu);
    Wire acc_zero = is_zero_4bit(reg4_read_word(&cpu->acc));
    Wire cy_set = dff_read(&cpu->cy);
    Wire test_low = gate_not(dff_read(&cpu->test_pin));

    Wire cond = LOW;
    if (opa & 0x4u) {
      cond = gate_or(cond, acc_zero);
    }
    if (opa & 0x2u) {
      cond = gate_or(cond, cy_set);
    }
    if (opa & 0x1u) {
      cond = gate_or(cond, test_low);
    }
    if (opa & 0x8u) {
      cond = gate_not(cond);
    }

    if (cond == HIGH) {
      uint16_t pc = (uint16_t)((cpu_get_pc(cpu) & 0xF00u) | target_lo);
      cpu_set_pc(cpu, pc);
    }
    break;
  }

  case 0x2: { /* FIM (even OPA) / SRC (odd OPA) */
    int pair = (opa >> 1) & 0x7;
    if ((opa & 1u) == 0) {
      uint8_t data = cpu_fetch_byte(cpu);
      cpu_write_reg(cpu, pair * 2, (uint8_t)((data >> 4) & 0xFu));
      cpu_write_reg(cpu, pair * 2 + 1, (uint8_t)(data & 0xFu));
    } else {
      reg4_write(&cpu->src_hi, cpu_read_reg(cpu, pair * 2));
      reg4_write(&cpu->src_lo, cpu_read_reg(cpu, pair * 2 + 1));
    }
    break;
  }

  case 0x3: { /* FIN (even OPA) / JIN (odd OPA) */
    int pair = (opa >> 1) & 0x7;
    if ((opa & 1u) == 0) {
      uint16_t addr = (uint16_t)((cpu_get_pc(cpu) & 0xF00u) |
                                 ((unsigned)cpu_read_reg(cpu, 0) << 4) |
                                 (unsigned)cpu_read_reg(cpu, 1));
      uint8_t bank = (dff_read(&cpu->rom_bank) == HIGH) ? 1u : 0u;
      uint8_t data = cpu->rom[bank][addr & 0xFFFu];
      cpu_write_reg(cpu, pair * 2, (uint8_t)(((unsigned)data >> 4) & 0xFu));
      cpu_write_reg(cpu, pair * 2 + 1, (uint8_t)(data & 0xFu));
      cpu_consume_cycle(cpu);
    } else {
      uint16_t addr = (uint16_t)((cpu_get_pc(cpu) & 0xF00u) |
                                 ((unsigned)cpu_read_reg(cpu, pair * 2) << 4) |
                                 (unsigned)cpu_read_reg(cpu, pair * 2 + 1));
      cpu_set_pc(cpu, addr);
    }
    break;
  }

  case 0x4: { /* JUN addr12 */
    uint8_t lo = cpu_fetch_byte(cpu);
    cpu_set_pc(cpu, (uint16_t)(((uint16_t)opa << 8) | lo));
    break;
  }

  case 0x5: { /* JMS addr12 */
    uint8_t lo = cpu_fetch_byte(cpu);
    cpu->sp = (uint8_t)((cpu->sp + 1u) & 0x7u);
    cpu_set_pc(cpu, (uint16_t)(((uint16_t)opa << 8) | lo));
    break;
  }

  case 0x6: { /* INC Rr */
    Wire dummy_cy = LOW;
    Word4 cur = word4_from_u8(cpu_read_reg(cpu, opa));
    Word4 inc = alu_4040_execute(ALU_INC, cur, cur, LOW, &dummy_cy);
    cpu_write_reg(cpu, opa, word4_to_u8(inc));
    break;
  }

  case 0x7: { /* ISZ Rr, addr8 */
    uint8_t target_lo = cpu_fetch_byte(cpu);
    Wire dummy_cy = LOW;
    Word4 cur = word4_from_u8(cpu_read_reg(cpu, opa));
    Word4 inc = alu_4040_execute(ALU_INC, cur, cur, LOW, &dummy_cy);
    cpu_write_reg(cpu, opa, word4_to_u8(inc));
    if (is_zero_4bit(inc) == LOW) {
      uint16_t pc = (uint16_t)((cpu_get_pc(cpu) & 0xF00u) | target_lo);
      cpu_set_pc(cpu, pc);
    }
    break;
  }

  case 0x8: { /* ADD Rr */
    Wire cy_out = LOW;
    Word4 r_val = word4_from_u8(cpu_read_reg(cpu, opa));
    Word4 res = alu_4040_execute(ALU_ADD, reg4_read_word(&cpu->acc), r_val,
                                 dff_read(&cpu->cy), &cy_out);
    reg4_write_word(&cpu->acc, res);
    dff_write(&cpu->cy, cy_out);
    break;
  }

  case 0x9: { /* SUB Rr */
    Wire cy_out = LOW;
    Word4 r_val = word4_from_u8(cpu_read_reg(cpu, opa));
    Word4 res = alu_4040_execute(ALU_SUB, reg4_read_word(&cpu->acc), r_val,
                                 dff_read(&cpu->cy), &cy_out);
    reg4_write_word(&cpu->acc, res);
    dff_write(&cpu->cy, cy_out);
    break;
  }

  case 0xA: /* LD Rr */
    reg4_write(&cpu->acc, cpu_read_reg(cpu, opa));
    break;

  case 0xB: { /* XCH Rr */
    uint8_t tmp = reg4_read(&cpu->acc);
    reg4_write(&cpu->acc, cpu_read_reg(cpu, opa));
    cpu_write_reg(cpu, opa, tmp);
    break;
  }

  case 0xC: /* BBL data4 */
    cpu->sp = (uint8_t)((cpu->sp - 1u) & 0x7u);
    reg4_write(&cpu->acc, opa);
    break;

  case 0xD: /* LDM data4 */
    reg4_write(&cpu->acc, opa);
    break;

  case 0xE: { /* RAM & I/O Group (addressed via SRC & DCL) */
    uint8_t ram_bank = (uint8_t)(reg4_read(&cpu->dcl_reg) & 0x7u);
    uint8_t s_hi = reg4_read(&cpu->src_hi);
    uint8_t s_lo = reg4_read(&cpu->src_lo);
    uint8_t chip = (uint8_t)((s_hi >> 2) & 0x3u);
    uint8_t reg = (uint8_t)(s_hi & 0x3u);
    uint8_t ch = (uint8_t)(s_lo & 0xFu);
    uint8_t rom_port = (uint8_t)(s_hi & 0xFu);
    uint8_t r_bank = (dff_read(&cpu->rom_bank) == HIGH) ? 1u : 0u;

    switch (opa) {
    case 0x0: /* WRM */
      cpu->ram_main[ram_bank][chip][reg][ch] = reg4_read(&cpu->acc);
      break;
    case 0x1: /* WMP */
      cpu->ram_ports[ram_bank][chip] = reg4_read(&cpu->acc);
      break;
    case 0x2: /* WRR */
      cpu->rom_ports[r_bank][rom_port] = reg4_read(&cpu->acc);
      break;
    case 0x3: { /* WPM: Write ACC to Program RAM half-byte (high then low) */
      uint8_t addr8 = (uint8_t)((s_hi << 4) | s_lo);
      uint8_t acc_v = (uint8_t)(reg4_read(&cpu->acc) & 0xFu);
      if (cpu->wpm_half_latch == 0) {
        cpu->prog_ram[addr8] =
            (uint8_t)((cpu->prog_ram[addr8] & 0x0Fu) |
                      ((unsigned)acc_v << 4));
      } else {
        cpu->prog_ram[addr8] =
            (uint8_t)((cpu->prog_ram[addr8] & 0xF0u) | acc_v);
      }
      cpu->prog_ram_written[addr8] = true;
      cpu->wpm_half_latch ^= 1u;
      break;
    }
    case 0x4:
    case 0x5:
    case 0x6:
    case 0x7: /* WR0..WR3 */
      cpu->ram_status[ram_bank][chip][reg][opa - 0x4u] = reg4_read(&cpu->acc);
      break;
    case 0x8: { /* SBM */
      Wire cy_out = LOW;
      Word4 m_val = word4_from_u8(cpu->ram_main[ram_bank][chip][reg][ch]);
      Word4 res = alu_4040_execute(ALU_SUB, reg4_read_word(&cpu->acc), m_val,
                                   dff_read(&cpu->cy), &cy_out);
      reg4_write_word(&cpu->acc, res);
      dff_write(&cpu->cy, cy_out);
      break;
    }
    case 0x9: /* RDM */
      reg4_write(&cpu->acc, cpu->ram_main[ram_bank][chip][reg][ch]);
      break;
    case 0xA: /* RDR */
      reg4_write(&cpu->acc, cpu->rom_port_inputs[r_bank][rom_port]);
      break;
    case 0xB: { /* ADM */
      Wire cy_out = LOW;
      Word4 m_val = word4_from_u8(cpu->ram_main[ram_bank][chip][reg][ch]);
      Word4 res = alu_4040_execute(ALU_ADD, reg4_read_word(&cpu->acc), m_val,
                                   dff_read(&cpu->cy), &cy_out);
      reg4_write_word(&cpu->acc, res);
      dff_write(&cpu->cy, cy_out);
      break;
    }
    case 0xC:
    case 0xD:
    case 0xE:
    case 0xF: /* RD0..RD3 */
      reg4_write(&cpu->acc, cpu->ram_status[ram_bank][chip][reg][opa - 0xCu]);
      break;
    }
    break;
  }

  case 0xF: { /* Accumulator Group */
    Wire cy_out = LOW;
    switch (opa) {
    case 0x0: /* CLB */
      reg4_write(&cpu->acc, 0);
      dff_write(&cpu->cy, LOW);
      break;
    case 0x1: /* CLC */
      dff_write(&cpu->cy, LOW);
      break;
    case 0x2: { /* IAC */
      Word4 res = alu_4040_execute(ALU_IAC, reg4_read_word(&cpu->acc),
                                   word4_from_u8(0), LOW, &cy_out);
      reg4_write_word(&cpu->acc, res);
      dff_write(&cpu->cy, cy_out);
      break;
    }
    case 0x3: /* CMC */
      dff_write(&cpu->cy, gate_not(dff_read(&cpu->cy)));
      break;
    case 0x4: { /* CMA */
      Word4 res = alu_4040_execute(ALU_CMA, reg4_read_word(&cpu->acc),
                                   word4_from_u8(0), LOW, &cy_out);
      reg4_write_word(&cpu->acc, res);
      break;
    }
    case 0x5: { /* RAL */
      Word4 res =
          alu_4040_execute(ALU_RAL, reg4_read_word(&cpu->acc), word4_from_u8(0),
                           dff_read(&cpu->cy), &cy_out);
      reg4_write_word(&cpu->acc, res);
      dff_write(&cpu->cy, cy_out);
      break;
    }
    case 0x6: { /* RAR */
      Word4 res =
          alu_4040_execute(ALU_RAR, reg4_read_word(&cpu->acc), word4_from_u8(0),
                           dff_read(&cpu->cy), &cy_out);
      reg4_write_word(&cpu->acc, res);
      dff_write(&cpu->cy, cy_out);
      break;
    }
    case 0x7: /* TCC */
      reg4_write(&cpu->acc, (dff_read(&cpu->cy) == HIGH) ? 1u : 0u);
      dff_write(&cpu->cy, LOW);
      break;
    case 0x8: { /* DAC */
      Word4 res = alu_4040_execute(ALU_DAC, reg4_read_word(&cpu->acc),
                                   word4_from_u8(0), LOW, &cy_out);
      reg4_write_word(&cpu->acc, res);
      dff_write(&cpu->cy, cy_out);
      break;
    }
    case 0x9: /* TCS */
      reg4_write(&cpu->acc, (dff_read(&cpu->cy) == HIGH) ? 10u : 9u);
      dff_write(&cpu->cy, LOW);
      break;
    case 0xA: /* STC */
      dff_write(&cpu->cy, HIGH);
      break;
    case 0xB: { /* DAA */
      uint8_t a = reg4_read(&cpu->acc);
      if (a > 9u || dff_read(&cpu->cy) == HIGH) {
        Word4 res = adder_4bit(reg4_read_word(&cpu->acc), word4_from_u8(6), LOW,
                               &cy_out);
        reg4_write_word(&cpu->acc, res);
        if (cy_out == HIGH) {
          dff_write(&cpu->cy, HIGH);
        }
      }
      break;
    }
    case 0xC: { /* KBP */
      uint8_t a = reg4_read(&cpu->acc);
      uint8_t k = (a == 0x0u)   ? 0x0u
                  : (a == 0x1u) ? 0x1u
                  : (a == 0x2u) ? 0x2u
                  : (a == 0x4u) ? 0x3u
                  : (a == 0x8u) ? 0x4u
                                : 0xFu;
      reg4_write(&cpu->acc, k);
      break;
    }
    case 0xD: /* DCL */
      reg4_write(&cpu->dcl_reg, (uint8_t)(reg4_read(&cpu->acc) & 0x7u));
      break;
    default:
      break;
    }
    break;
  }
  }

  cpu->transistor_switches += (silicon_switches_get() - sw_before);
}

#ifndef CPU_NO_MAIN

/* ============================================================================
 * HARDWARE SELF-TEST & INTEL 4040 FIRMWARE VERIFICATION
 * ============================================================================
 */

static bool run_bottom_up_hardware_diagnostics(bool quiet) {
  if (!quiet) {
    printf("================================================================\n");
    printf(" PHASE 1: BOTTOM-UP HARDWARE DIAGNOSTICS (TRANSISTOR -> GATES)\n");
    printf("================================================================\n");
  }

  bool silicon_ok = silicon_verify_primitives();
  if (!quiet) {
    printf("[Layer 1/2/4] MOSFET, CMOS Gates, FA & D-FF Suite... %s\n",
           silicon_ok ? "PASS" : "FAIL");
  }

  bool adder_ok = true;
  for (uint8_t a = 0; a < 16; a++) {
    for (uint8_t b = 0; b < 16; b++) {
      for (uint8_t c = 0; c < 2; c++) {
        Wire cout = LOW;
        Word4 sum = adder_4bit(word4_from_u8(a), word4_from_u8(b),
                               c ? HIGH : LOW, &cout);
        uint8_t expected = (uint8_t)(a + b + c);
        if (word4_to_u8(sum) != (expected & 0xFu) ||
            (cout == HIGH) != ((expected >> 4) & 1u)) {
          adder_ok = false;
        }
      }
    }
  }
  if (!quiet) {
    printf("[Layer 3] 4-Bit Ripple-Carry Adder (512 states)...  %s\n",
           adder_ok ? "PASS" : "FAIL");
  }

  Reg4 test_reg;
  reg4_init(&test_reg);
  bool seq_ok = true;
  for (uint8_t v = 0; v < 16; v++) {
    reg4_write(&test_reg, v);
    if (reg4_read(&test_reg) != v) {
      seq_ok = false;
    }
  }
  if (!quiet) {
    printf("[Layer 4] 4-Bit D-FF Register Read/Write Sweep...   %s\n\n",
           seq_ok ? "PASS" : "FAIL");
  }

  return silicon_ok && adder_ok && seq_ok;
}

static bool run_intel_4040_demo(bool trace, bool quiet) {
  if (!quiet) {
    printf("================================================================\n");
    printf(" PHASE 2: INTEL 4040 CPU EXECUTION (MACHINE CODE VERIFICATION)\n");
    printf("================================================================\n");
  }

  Intel4040 cpu;
  cpu_init(&cpu);
  cpu.trace = trace;

  uint8_t *rom0 = cpu.rom[0];
  uint8_t *rom1 = cpu.rom[1];

  /* Reset Vector (0x000): JUN 0x010 */
  rom0[0x000] = 0x40;
  rom0[0x001] = 0x10;

  /*
   * Interrupt Service Routine at Vector 0x003:
   *   Demonstrates authentic 4040 interrupt hygiene:
   *   - Uses SB1 (Bank 1 registers) to avoid clobbering main Bank 0 state
   *   - Preserves ACC and CY in Bank 1 shared/banked regs during ISR
   *   - Restores SB0 and returns via BBS (restoring SRC & INTA)
   */
  int isr = 0x003;
  rom0[isr++] = 0x0B; /* SB1: Switch to Interrupt Reg Bank 1       */
  rom0[isr++] = 0xB0; /* XCH R0 (Bank1 R0 <- interrupted ACC)      */
  rom0[isr++] = 0xF7; /* TCC    (ACC <- interrupted CY, CY <- 0)   */
  rom0[isr++] = 0xB1; /* XCH R1 (Bank1 R1 <- interrupted CY)       */
  rom0[isr++] = 0x24;
  rom0[isr++] = 0x0F; /* FIM P2, 0x0F (Bank1 R4=0, R5=0xF)         */
  rom0[isr++] = 0x25; /* SRC P2 (Select RAM[15])                   */
  rom0[isr++] = 0xDA; /* LDM 0xA (Interrupt marker nibble)         */
  rom0[isr++] = 0xE0; /* WRM (RAM[15] = 0xA)                       */
  rom0[isr++] = 0xA1; /* LD  R1 (Restore CY)                       */
  rom0[isr++] = 0xF6; /* RAR    (CY <- bit 0 of R1)                */
  rom0[isr++] = 0xA0; /* LD  R0 (Restore ACC)                      */
  rom0[isr++] = 0x0A; /* SB0: Switch back to Bank 0                */
  rom0[isr++] = 0x02; /* BBS: Return & Restore SRC                 */

  /* Main Program at 0x010 */
  int p = 0x010;
  rom0[p++] = 0x0C; /* EIN: Enable Interrupts                    */
  rom0[p++] = 0x20;
  rom0[p++] = 0x01; /* FIM P0, 0x01 (R0=0, R1=1)                 */
  rom0[p++] = 0x22;
  rom0[p++] = 0x00; /* FIM P1, 0x00 (R2=0, R3=0)                 */
  rom0[p++] = 0x24;
  rom0[p++] = 0x09; /* FIM P2, 0x09 (R5=9: 7 iters)              */

  /* Fibonacci loop at 0x017: stores 1, 1, 2, 3, 5, 8, 13 into RAM[0..6] */
  uint8_t loop_addr = (uint8_t)p;
  rom0[p++] = 0x23; /* SRC P1 (Address = R2:R3)                  */
  rom0[p++] = 0xA1; /* LD  R1 (Current Fib)                      */
  rom0[p++] = 0xE0; /* WRM    (Store to RAM[R3])                 */
  rom0[p++] = 0xF1; /* CLC                                       */
  rom0[p++] = 0xA0; /* LD  R0 (Prev Fib)                         */
  rom0[p++] = 0x81; /* ADD R1 (ACC = R0 + R1)                    */
  rom0[p++] = 0xB0; /* XCH R0 (R0 = new, ACC = old R0)           */
  rom0[p++] = 0xB1; /* XCH R1 (R1 = old R0? wait: R1<-R0, swap!) */
  /* Wait: R0 had prev, R1 had cur. After ADD: ACC=new.
   * XCH R1 -> R1=new, ACC=old R1.
   * XCH R0 -> R0=old R1, ACC=old R0.
   * Wait: previous code had XCH R0 then XCH R1 which sets R0=new, R1=old!
   * Let's keep R1=current, R0=prev by doing XCH R1 then XCH R0! */
  p -= 2;
  rom0[p++] = 0xB1; /* XCH R1 (R1 = new, ACC = prev R1)          */
  rom0[p++] = 0xB0; /* XCH R0 (R0 = prev R1, ACC = old R0)       */
  rom0[p++] = 0x63; /* INC R3                                    */
  rom0[p++] = 0x75;
  rom0[p++] = loop_addr; /* ISZ R5, loop_addr                    */

  /* 4040 Bank 1, OR4, AN6, WPM/RPM & Delayed ROM Bank 1 Jump (DB1) */
  rom0[p++] = 0x0B; /* SB1                                       */
  rom0[p++] = 0x24;
  rom0[p++] = 0xC5; /* FIM P2, 0xC5 (Bank1 R4=C, R5=5)           */
  rom0[p++] = 0x26;
  rom0[p++] = 0xE3; /* FIM P3, 0xE3 (Bank1 R6=E, R7=3)           */
  rom0[p++] = 0xD3; /* LDM 0x3                                   */
  rom0[p++] = 0x04; /* OR4 (0x3 | 0xC = 0xF)                     */
  rom0[p++] = 0x06; /* AN6 (0xF & 0xE = 0xE)                     */
  rom0[p++] = 0xE4; /* WR0 (RAM Status[0] = 0xE)                 */

  /* Test WPM + RPM through 4289 half-byte latch (SRC = 0x08 -> Chip 0) */
  rom0[p++] = 0x24;
  rom0[p++] = 0x08; /* FIM P2, 0x08 (src_hi=0 -> Chip 0, Reg 0)  */
  rom0[p++] = 0x25;
  rom0[p++] = 0xE3; /* SRC P2, WPM (write 0xE into hi nibble)    */
  rom0[p++] = 0xD9; /* LDM 0x9                                   */
  rom0[p++] = 0xE3; /* WPM (write 0x9 into lo nibble -> 0xE9)    */
  rom0[p++] = 0x0E; /* RPM (read hi nibble 0xE back into ACC)    */
  rom0[p++] = 0xE5; /* WR1 (RAM Status[1] = 0xE)                 */
  rom0[p++] = 0x0E; /* RPM (read lo nibble 0x9 back into ACC)    */
  rom0[p++] = 0xE6; /* WR2 (RAM Status[2] = 0x9)                 */

  /* Test DB1 3rd-cycle pipeline delay: DB1; JUN 0x100 -> lands in ROM Bank 1! */
  rom0[p++] = 0x09; /* DB1 (switches on 3rd cycle)               */
  rom0[p++] = 0x41;
  rom0[p++] = 0x00; /* JUN 0x100 (fetched from Bank 0!)          */

  /* ROM Bank 1 Target at 0x100 */
  rom1[0x100] = 0x03; /* LCR (CR3=1 ROM Bank 1 -> ACC = 0x8)       */
  rom1[0x101] = 0xE7; /* WR3 (RAM Status[3] = 0x8)                 */
  rom1[0x102] = 0x0A; /* SB0 (Restore Reg Bank 0)                  */
  rom1[0x103] = 0x01; /* HLT                                       */

  int max_steps = 200;
  for (int step = 0; step < max_steps; step++) {
    if (step == 18) {
      if (!quiet) {
        printf("  -> [Cycle %2llu] Asserting External Hardware INT Pin!\n",
               (unsigned long long)cpu.cycles);
      }
      cpu_trigger_interrupt(&cpu);
    }
    cpu_step(&cpu);
    if (dff_read(&cpu.halted) == HIGH) {
      if (!quiet) {
        printf("  -> [Cycle %2llu] CPU Executed HLT Instruction (Halted cleanly).\n\n",
               (unsigned long long)cpu.cycles);
      }
      break;
    }
  }

  static const uint8_t expected_fib[7] = {1, 1, 2, 3, 5, 8, 13};
  bool fib_ok = true;
  for (int i = 0; i < 7; i++) {
    if (cpu.ram_main[0][0][0][i] != expected_fib[i]) {
      fib_ok = false;
    }
  }
  bool int_ok = (cpu.ram_main[0][0][0][15] == 0xAu);
  bool logic_ok = (cpu.ram_status[0][0][0][0] == 0xEu);
  bool wpm_ok = (cpu.ram_status[0][0][0][1] == 0xEu &&
                 cpu.ram_status[0][0][0][2] == 0x9u &&
                 cpu.prog_ram[0x08] == 0xE9u);
  bool db1_ok = (cpu.ram_status[0][0][0][3] == 0x8u);
  bool halted_ok = (dff_read(&cpu.halted) == HIGH);

  bool all_ok = fib_ok && int_ok && logic_ok && wpm_ok && db1_ok && halted_ok;

  if (!quiet) {
    printf("4002 Data RAM Main Memory (Bank 0, Chip 0, Reg 0):\n");
    printf("  Fibonacci Sequence (RAM[0..6]) : ");
    for (int i = 0; i < 7; i++) {
      printf("%u ", cpu.ram_main[0][0][0][i]);
    }
    printf("%s\n", fib_ok ? "(PASS)" : "(FAIL)");
    printf("  Interrupt Marker   (RAM[15])   : 0x%X %s\n",
           cpu.ram_main[0][0][0][15], int_ok ? "(PASS)" : "(FAIL)");
    printf("  4040 OR4/AN6 Result(Status[0]) : 0x%X %s\n",
           cpu.ram_status[0][0][0][0], logic_ok ? "(PASS)" : "(FAIL)");
    printf("  4289 WPM/RPM Latch (0xE9->E,9) : Status[1..2]=0x%X,0x%X %s\n",
           cpu.ram_status[0][0][0][1], cpu.ram_status[0][0][0][2],
           wpm_ok ? "(PASS)" : "(FAIL)");
    printf("  DB1 Bank1 + LCR    (Status[3]) : 0x%X %s\n\n",
           cpu.ram_status[0][0][0][3], db1_ok ? "(PASS)" : "(FAIL)");

    printf("Intel 4040 Banked Index Registers:\n");
    printf("  Bank 0 (R0..R7) : ");
    for (int i = 0; i < 8; i++) {
      printf("R%d=%X ", i, reg4_read(&cpu.index_regs[i]));
    }
    printf("\n  Bank 1 (R0..R7) : ");
    for (int i = 16; i < 24; i++) {
      printf("R%d=%X ", i - 16, reg4_read(&cpu.index_regs[i]));
    }
    printf("\n\n");

    printf("Simulation Statistics:\n");
    printf("  Instructions Executed : %llu\n",
           (unsigned long long)cpu.instructions_executed);
    printf("  Machine Cycles        : %llu (%llu clock periods)\n",
           (unsigned long long)cpu.cycles,
           (unsigned long long)cpu.clock_periods);
    printf("  Transistor Switches   : %llu MOSFET evaluations\n",
           (unsigned long long)cpu.transistor_switches);
    printf("  Verification Status   : %s\n", all_ok ? "ALL PASS" : "FAILED");
    printf("================================================================\n");
  }

  return all_ok;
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

  bool ok1 = run_bottom_up_hardware_diagnostics(quiet);
  bool ok2 = run_intel_4040_demo(trace, quiet);
  return (ok1 && ok2) ? EXIT_SUCCESS : EXIT_FAILURE;
}

#endif /* CPU_NO_MAIN */
