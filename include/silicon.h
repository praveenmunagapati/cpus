/**
 * @file silicon.h
 * @brief Shared CMOS transistor physics, logic gates, combinational adders,
 *        and edge-triggered sequential storage elements (C11, header-only).
 *
 * All four CPU simulators (Intel 4040, Intel 8086, Intel 80386, x86-64) build
 * their arithmetic, control, and register storage exclusively on top of these
 * switch-level primitives so every architectural operation resolves through
 * individual MOSFET evaluations.
 */

#ifndef SILICON_H
#define SILICON_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ============================================================================
 * LAYER 1: SEMICONDUCTOR PHYSICS (FOUR-STATE WIRES & MOSFET TRANSISTORS)
 * ============================================================================
 */

/** Four-state digital logic level on a physical silicon wire node. */
typedef enum {
  LOW = 0,     /**< VSS / Ground (logic 0)                 */
  HIGH = 1,    /**< VDD / Power rail (logic 1)             */
  HIGH_Z = 2,  /**< Floating / High-impedance tri-state    */
  WIRE_ERR = 3 /**< Contention (VDD shorted to VSS)        */
} Wire;

/** Thread-local MOSFET switching counter for lock-free per-thread telemetry. */
static _Thread_local uint64_t g_silicon_transistor_switches = 0;

/** Returns total MOSFET evaluations performed on the current thread. */
static inline uint64_t silicon_switches_get(void) {
  return g_silicon_transistor_switches;
}

/** Resets the current thread's MOSFET evaluation counter to zero. */
static inline void silicon_switches_reset(void) {
  g_silicon_transistor_switches = 0;
}

/**
 * @brief Resolve two transistor drain outputs tied to the same physical node.
 */
static inline Wire wire_resolve(Wire a, Wire b) {
  if (a == HIGH_Z)
    return b;
  if (b == HIGH_Z)
    return a;
  if (a == b)
    return a;
  return WIRE_ERR;
}

/**
 * @brief Switch-level PMOS enhancement MOSFET.
 * Conducts source -> drain when gate is LOW; otherwise high-impedance.
 */
static inline Wire pmos(Wire source, Wire gate) {
  g_silicon_transistor_switches++;
  return (gate == LOW) ? source : HIGH_Z;
}

/**
 * @brief Switch-level NMOS enhancement MOSFET.
 * Conducts source -> drain when gate is HIGH; otherwise high-impedance.
 */
static inline Wire nmos(Wire source, Wire gate) {
  g_silicon_transistor_switches++;
  return (gate == HIGH) ? source : HIGH_Z;
}

/* ============================================================================
 * LAYER 2: CMOS LOGIC GATES (BUILT EXCLUSIVELY FROM PMOS & NMOS TRANSISTORS)
 * ============================================================================
 */

/** CMOS Inverter (NOT gate, 2 transistors). */
static inline Wire gate_not(Wire in) {
  return wire_resolve(pmos(HIGH, in), nmos(LOW, in));
}

/** CMOS 2-input NAND gate (4 transistors: parallel PMOS + series NMOS). */
static inline Wire gate_nand(Wire a, Wire b) {
  Wire pull_up = wire_resolve(pmos(HIGH, a), pmos(HIGH, b));
  Wire pull_down = nmos(nmos(LOW, b), a);
  return wire_resolve(pull_up, pull_down);
}

/** CMOS 2-input NOR gate (4 transistors: series PMOS + parallel NMOS). */
static inline Wire gate_nor(Wire a, Wire b) {
  Wire pull_up = pmos(pmos(HIGH, a), b);
  Wire pull_down = wire_resolve(nmos(LOW, a), nmos(LOW, b));
  return wire_resolve(pull_up, pull_down);
}

/** CMOS 2-input AND gate (NAND followed by inverter). */
static inline Wire gate_and(Wire a, Wire b) {
  return gate_not(gate_nand(a, b));
}

/** CMOS 3-input AND gate. */
static inline Wire gate_and3(Wire a, Wire b, Wire c) {
  return gate_and(gate_and(a, b), c);
}

/** CMOS 2-input OR gate (NOR followed by inverter). */
static inline Wire gate_or(Wire a, Wire b) {
  return gate_not(gate_nor(a, b));
}

/** CMOS 2-input XOR gate (4-NAND topology). */
static inline Wire gate_xor(Wire a, Wire b) {
  Wire n1 = gate_nand(a, b);
  Wire n2 = gate_nand(a, n1);
  Wire n3 = gate_nand(b, n1);
  return gate_nand(n2, n3);
}

/** CMOS 2-input XNOR gate. */
static inline Wire gate_xnor(Wire a, Wire b) {
  return gate_not(gate_xor(a, b));
}

/** 1-bit 2-to-1 Multiplexer: sel == LOW selects a; sel == HIGH selects b. */
static inline Wire gate_mux2(Wire a, Wire b, Wire sel) {
  return gate_or(gate_and(a, gate_not(sel)), gate_and(b, sel));
}

/* ============================================================================
 * LAYER 3: COMBINATIONAL ARITHMETIC PRIMITIVES
 * ============================================================================
 */

/** 1-bit Half Adder (sum = a ^ b, cout = a & b). */
static inline void half_adder(Wire a, Wire b, Wire *sum, Wire *cout) {
  *sum = gate_xor(a, b);
  *cout = gate_and(a, b);
}

/** 1-bit Full Adder built from two Half Adders and an OR gate. */
static inline void full_adder(Wire a, Wire b, Wire cin, Wire *sum, Wire *cout) {
  Wire s1, c1, c2;
  half_adder(a, b, &s1, &c1);
  half_adder(s1, cin, sum, &c2);
  *cout = gate_or(c1, c2);
}

/* ============================================================================
 * LAYER 4: SEQUENTIAL LOGIC (SR-LATCH -> D-LATCH -> MASTER-SLAVE D-FLIP-FLOP)
 * ============================================================================
 */

/** Cross-coupled NOR bistable SR-latch (1-bit storage core). */
typedef struct {
  Wire q;
  Wire q_bar;
} SRLatch;

/** Reset an SR-latch to deterministic logic 0 (Q=LOW, Q_bar=HIGH). */
static inline void sr_latch_init(SRLatch *l) {
  l->q = LOW;
  l->q_bar = HIGH;
}

/** Settle cross-coupled NOR feedback across two gate propagation passes. */
static inline void sr_latch_update(SRLatch *l, Wire s, Wire r) {
  for (int i = 0; i < 2; i++) {
    l->q = gate_nor(r, l->q_bar);
    l->q_bar = gate_nor(s, l->q);
  }
}

/** Level-sensitive gated D-latch built from an SR-latch and steering gates. */
static inline void d_latch_update(SRLatch *l, Wire d, Wire en) {
  Wire not_d = gate_not(d);
  sr_latch_update(l, gate_and(d, en), gate_and(not_d, en));
}

/** Rising-edge-triggered Master-Slave D-Flip-Flop (1-bit register cell). */
typedef struct {
  SRLatch master;
  SRLatch slave;
} DFF;

/** Initialize a D-Flip-Flop to logic 0. */
static inline void dff_init(DFF *ff) {
  sr_latch_init(&ff->master);
  sr_latch_init(&ff->slave);
}

/** Drive a single clock level (CLK=LOW loads master; CLK=HIGH latches slave). */
static inline void dff_clock_phase(DFF *ff, Wire d, Wire clk) {
  Wire not_clk = gate_not(clk);
  d_latch_update(&ff->master, d, not_clk);
  d_latch_update(&ff->slave, ff->master.q, clk);
}

/** Perform a full rising clock edge (LOW -> HIGH) to capture input d. */
static inline void dff_write(DFF *ff, Wire d) {
  dff_clock_phase(ff, d, LOW);
  dff_clock_phase(ff, d, HIGH);
}

/** Read the stored Q output of a D-Flip-Flop without switching transistors. */
static inline Wire dff_read(const DFF *ff) {
  return ff->slave.q;
}

/* ============================================================================
 * BUILT-IN LAYER 1-4 SELF-VERIFICATION
 * ============================================================================
 */

/** Verify MOSFET truth tables, contention detection, CMOS gates, FA, and DFF. */
static inline bool silicon_verify_primitives(void) {
  if (pmos(HIGH, LOW) != HIGH || pmos(HIGH, HIGH) != HIGH_Z)
    return false;
  if (nmos(LOW, HIGH) != LOW || nmos(LOW, LOW) != HIGH_Z)
    return false;
  if (wire_resolve(HIGH, HIGH_Z) != HIGH || wire_resolve(HIGH_Z, LOW) != LOW ||
      wire_resolve(HIGH, LOW) != WIRE_ERR) {
    return false;
  }

  const Wire vals[2] = {LOW, HIGH};
  for (int i = 0; i < 2; i++) {
    if ((gate_not(vals[i]) == HIGH) != (i == 0))
      return false;
    for (int j = 0; j < 2; j++) {
      Wire a = vals[i];
      Wire b = vals[j];
      if ((gate_nand(a, b) == HIGH) != !(i & j))
        return false;
      if ((gate_nor(a, b) == HIGH) != !(i | j))
        return false;
      if ((gate_and(a, b) == HIGH) != (i & j))
        return false;
      if ((gate_or(a, b) == HIGH) != (i | j))
        return false;
      if ((gate_xor(a, b) == HIGH) != (i ^ j))
        return false;
      if ((gate_xnor(a, b) == HIGH) != !(i ^ j))
        return false;
      for (int s = 0; s < 2; s++) {
        Wire exp_mux = s ? b : a;
        if (gate_mux2(a, b, vals[s]) != exp_mux)
          return false;
        Wire sum, cout;
        full_adder(a, b, vals[s], &sum, &cout);
        int expected = i + j + s;
        if ((sum == HIGH) != (expected & 1) ||
            (cout == HIGH) != ((expected >> 1) & 1)) {
          return false;
        }
      }
    }
  }

  DFF ff;
  dff_init(&ff);
  if (dff_read(&ff) != LOW)
    return false;
  /* Master samples LOW while CLK=LOW; changing D with CLK=HIGH must not leak. */
  dff_clock_phase(&ff, HIGH, LOW);
  if (dff_read(&ff) != LOW)
    return false;
  dff_clock_phase(&ff, LOW, HIGH);
  if (dff_read(&ff) != HIGH)
    return false;
  dff_write(&ff, LOW);
  if (dff_read(&ff) != LOW)
    return false;

  return true;
}

#ifdef __cplusplus
}
#endif

#endif /* SILICON_H */
