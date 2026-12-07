# Transistor-to-Architecture CPU Simulators in C11

A bottom-up, switch-level digital hardware simulation suite progressing from **individual PMOS/NMOS MOSFET transistors** and **CMOS logic gates** through **four landmark microprocessor architectures**: **Intel 4040**, **Intel 8086**, **Intel 80386**, and **x86-64 / AMD64**.

Every ALU calculation, barrel shift, carry propagation, and register flip-flop in every CPU evaluates through the shared transistor physics layer in [include/silicon.h](include/silicon.h).

---

## Architecture Stack

```
Layer 6 : Instruction Decode, PLA & Microcode Engine / Long Mode Control
Layer 5 : Memory Subsystem, Segmentation, 2-Level / 4-Level Paging MMU & TLB
Layer 4 : Cross-Coupled NOR SR-Latch -> Master-Slave D-Flip-Flop -> Registers
Layer 3 : Half/Full Adders, Ripple-Carry Adders, Barrel Shifters & Spec ALUs
Layer 2 : CMOS Logic Gates (NOT, NAND, NOR, AND, OR, XOR, XNOR, MUX2)
Layer 1 : Switch-Level PMOS/NMOS Transistors & Four-State Wire Resolution
```

## CPU Specifications Matrix

| Simulator | ISA / Bit Width | Silicon Storage | Memory & MMU | Key Architectural Features |
| :--- | :--- | :--- | :--- | :--- |
| [4040.c](4040.c) | Intel 4040 (4-bit) | 24x `Reg4`, 8x `Reg12` stack | 8 KB banked ROM, 4002 Data/Status RAM, 4289 Program RAM | All 60 opcodes, `DB0`/`DB1` 3rd-cycle latency, `SB0`/`SB1` banks, `WPM`/`RPM` F/L latch, `INT`/`BBS`, `HLT` |
| [8086.c](8086.c) | Intel 8086 (16-bit) | 8x `Reg16`, 4x Segment Regs | 1 MB RAM via 20-bit BIU adder, 6-byte prefetch queue, 64 KB I/O | 21-bit microcode ROM, authentic `PUSH SP` quirk, `AF`/`OF`/`PF` ALU taps, BCD (`DAA`/`DAS`/`AAA`/`AAS`), IVT (`INT`/`IRET`/`#DE`) |
| [80386.c](80386.c) | Intel 80386 (32-bit) | 8x `Reg32` (`EAX..EDI`) | GDT/LDT descriptors, 2-level paging (`CR3`), 32-entry TLB | Protected Mode (`PE`/`PG`), `SIB` scaled indexing, 32-bit `PUSH ESP`, width-aware barrel shifters, `#PF`/`#GP`/`#DE` |
| [x86_64.c](x86_64.c) | AMD64 / x86-64 (64-bit) | 16x `Reg64` (`RAX..R15`) | 4-level paging (`PML4..PT`), 2MB/1GB large pages, 64-entry TLB | Long Mode (`LME`/`LMA`), `REX.W/R/X/B`, 32-bit zero-extension, `RIP`-relative EA, 128-bit `MUL`/`DIV`, `SYSCALL`/`SYSRET`, `CPUID` |

---

## Building & Running

### Option 1: CMake + CTest (Recommended)

```sh
cmake -B build
cmake --build build
ctest --test-dir build --output-on-failure
```

To run the standalone simulator demonstrations individually:

```sh
./build/sim_4040
./build/sim_8086
./build/sim_80386
./build/sim_x86_64
```

All binaries accept `--trace`, `--quiet`, and `--help`.

### Option 2: Direct Single-Command Compilation

Each CPU simulator compiles standalone with strict C11 warnings enabled:

```sh
gcc -std=c11 -O2 -Wall -Wextra -Wpedantic -Wconversion -Wsign-conversion -Wshadow -Werror 4040.c -o 4040
gcc -std=c11 -O2 -Wall -Wextra -Wpedantic -Wconversion -Wsign-conversion -Wshadow -Werror 8086.c -o 8086
gcc -std=c11 -O2 -Wall -Wextra -Wpedantic -Wconversion -Wsign-conversion -Wshadow -Werror 80386.c -o 80386
gcc -std=c11 -O2 -Wall -Wextra -Wpedantic -Wconversion -Wsign-conversion -Wshadow -Werror x86_64.c -o x86_64
```

To embed a CPU engine as a library in another translation unit without `main()`, define `-DCPU_NO_MAIN` (used by the compliance tests in [tests/](tests/)).

---

## Verification & Compliance Testing

- **Self-Contained Hardware & Firmware Diagnostics**: Every simulator verifies Layer 1-4 transistor/gate truth tables and executes an end-to-end machine-code verification payload, returning `EXIT_SUCCESS` (`0`) only when all assertions pass.
- **Compliance & Edge-Case Suites** ([tests/test_4040.c](tests/test_4040.c), [tests/test_8086.c](tests/test_8086.c), [tests/test_80386.c](tests/test_80386.c), [tests/test_x86_64.c](tests/test_x86_64.c)):
  - MCS-40 multi-nibble borrow propagation (`SUB`/`CMC`), `DAA`, `KBP`, 3rd-cycle `DB1` switching, `HLT` interrupt wake
  - 8086 rotate flag preservation (`ROL`/`ROR`/`RCL`/`RCR` preserving `SF`/`ZF`/`PF`/`AF`), 16-bit `moffs`, `DAA`, `REP STOSW`, I/O ports, `#DE` trap
  - 80386 8/16-bit `SAR` sign preservation, `RCL` through `CF`, `SHLD` flags, `CR2` page-fault latching without memory corruption, `IDIV`
  - x86-64 32-bit zero-extension, `2 MB` large pages, 48-bit canonical `#GP` fault protection, ISO C11 128-bit `MUL`/`DIV`, `BSWAP`, `CMOVcc`, `CPUID`
