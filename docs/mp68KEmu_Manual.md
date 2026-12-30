# mp68KEmu — User & Developer Manual

Comprehensive reference for **mp68KEmu**, the standalone C++23 Motorola 68000 (`MC68000`) CPU core emulator, non-destructive disassembler, RAM/ROM/UART memory bus, interactive monitor (`mp68k_emu`), and embeddable library (`mp68k_core`).

---

## Table of Contents

1. [Overview & Architecture](#1-overview--architecture)
2. [Command-Line Interface (`mp68k_emu`)](#2-command-line-interface-mp68k_emu)
   - [Usage & Options](#21-usage--options)
   - [Startup & Initialization Precedence](#22-startup--initialization-precedence)
   - [Exit Codes & CLI Examples](#23-exit-codes--cli-examples)
3. [Interactive Monitor (`m68k>`)](#3-interactive-monitor-m68k)
   - [Monitor Commands](#31-monitor-commands)
   - [Sample Monitor Session](#32-sample-monitor-session)
4. [MC68000 CPU Core Reference](#4-mc68000-cpu-core-reference)
   - [Registers & Status Register](#41-registers--status-register)
   - [Addressing Modes & Alignment](#42-addressing-modes--alignment)
   - [Supported Instruction Set](#43-supported-instruction-set)
   - [Execution Lifecycle](#44-execution-lifecycle)
5. [Exceptions & Interrupts](#5-exceptions--interrupts)
   - [Vector Table](#51-vector-table)
   - [Standard Exception Stack Frame](#52-standard-exception-stack-frame)
   - [Address Error Frame & Double-Fault Halt](#53-address-error-frame--double-fault-halt)
   - [Interrupts & Autovectors](#54-interrupts--autovectors)
6. [Memory Bus & Built-in Devices (`Bus` / `FlatMemoryBus`)](#6-memory-bus--built-in-devices-bus--flatmemorybus)
   - [Default Memory Map](#61-default-memory-map)
   - [Boot ROM & Reset Overlay](#62-boot-rom--reset-overlay)
   - [Memory-Mapped UART (`$FF0000`–`$FF0004`)](#63-memory-mapped-uart-ff0000ff0004)
   - [Loaders & Inspection Helpers](#64-loaders--inspection-helpers)
7. [Disassembler (`m68k::disassemble`)](#7-disassembler-m68kdisassemble)
8. [C++23 Library API & Custom Bus Embedding (`mp68k_core`)](#8-c23-library-api--custom-bus-embedding-mp68k_core)
   - [CMake Integration & Headers](#81-cmake-integration--headers)
   - [Example A: Embedding `FlatMemoryBus` & `Cpu`](#82-example-a-embedding-flatmemorybus--cpu)
   - [Example B: Custom `m68k::Bus` & Vectored Interrupt](#83-example-b-custom-m68kbus--vectored-interrupt)
9. [Performance Architecture & Optimizations](#9-performance-architecture--optimizations)
   - [Direct RAM Fast Path (`FastMemoryView`)](#91-direct-ram-fast-path-fastmemoryview)
   - [Outer-Loop Fault Handling & Combined Event Guard](#92-outer-loop-fault-handling--combined-event-guard)
   - [Specialized Hot Opcode Handlers & Branchless CCR](#93-specialized-hot-opcode-handlers--branchless-ccr)
   - [Whole-Program Optimization (LTCG)](#94-whole-program-optimization-ltcg)
   - [Benchmark Results](#95-benchmark-results)
10. [Building, Testing & Workflow with `mp68Kasm`](#10-building-testing--workflow-with-mp68kasm)
    - [Building & CMake Presets](#101-building--cmake-presets)
    - [Unit Test Suite (`mp68k_emu_tests`)](#102-unit-test-suite-mp68k_emu_tests)
    - [End-to-End Workflow with `mp68Kasm`](#103-end-to-end-workflow-with-mp68kasm)
11. [Troubleshooting & Common Pitfalls](#11-troubleshooting--common-pitfalls)

---

## 1. Overview & Architecture

**mp68KEmu** is a pure, portable C++23 Motorola MC68000 emulator with zero OS/GUI/custom-hardware dependencies (no Win32, video, audio, disk, VIA, blitter, or assembler code):

- **Fast Dispatch**: Static 65,536-entry member-function-pointer dispatch table populated once on first use, mapping every 16-bit opcode word to its handler (or `op_illegal` / `op_line_a` / `op_line_f`).
- **24-Bit Big-Endian Bus**: Abstract `m68k::Bus` interface plus `FlatMemoryBus` supporting configurable RAM (up to 16 MiB), read-only ROM mounting, an optional Boot ROM 8-byte reset vector overlay, raw binary & Motorola S-Record loaders, and a minimal memory-mapped UART.
- **Privilege, Exceptions & Interrupts**: Banked `SSP`/`USP`, full `SR`/`CCR` handling, `TRAP #0`–`#15`, `TRAPV`, `CHK`, `ZeroDivide`, `IllegalInstruction`, `PrivilegeViolation`, `Trace`, `LineA`, `LineF`, Group-0 `AddressError` with 14-byte fault frame and double-fault halt, and IPL 1–7 interrupts (level-triggered 1–6, edge-triggered 7/NMI).
- **Non-Destructive Disassembler**: Reads via `Bus::peek16`, guaranteeing zero side effects on memory-mapped registers.

### Project Targets

| Target | Type | Source Files | Purpose |
| :--- | :--- | :--- | :--- |
| `mp68k_core` | Static library | `include/m68k/{bus,cpu,disassembler,registers,types}.hpp`, `src/{bus,cpu,disassembler,ops_arith,ops_branch,ops_data,ops_logic}.cpp` | Embeddable MC68000 CPU core, bus, and disassembler |
| `mp68k_emu` | Executable | `src/main.cpp` | Portable CLI runner & interactive `m68k>` monitor |
| `mp68k_emu_tests` | Executable | `tests/{test_harness.hpp,test_main.cpp,test_core.cpp,test_ops.cpp,test_programs.cpp}` | Unit test suite (15 tests via CTest) |

---

## 2. Command-Line Interface (`mp68k_emu`)

### 2.1 Usage & Options

```text
mp68k_emu [options]
```

Hexadecimal arguments accept bare hex (`1000`), `0x`/`0X` prefix (`0x1000`), or `$` prefix (`$1000`).

| Option | Argument | Default | Description |
| :--- | :--- | :--- | :--- |
| `--bin <path>` | Path | — | Load a raw binary file into RAM at `--load`. |
| `--load <hex>` | Hex addr | `0x000000` | Base address for `--bin` (masked to 24 bits). |
| `--srec <path>` | Path | — | Load a Motorola S-Record file into RAM. |
| `--rom <path>` | Path | — | Mount a read-only ROM image at `--rom-base`. |
| `--boot-rom <path>` | Path | — | Mount a read-only Boot ROM image at `--rom-base` with the 8-byte reset vector overlay at `$000000`–`$000007`. |
| `--rom-base <hex>` | Hex addr | `0xE00000` | Base address for `--rom` / `--boot-rom` (masked to 24 bits). |
| `--ram <bytes>` | Decimal | `1048576` (1 MiB) | RAM size in bytes (`1`..`16777216`). |
| `--pc <hex>` | Hex addr | *(vector)* | Override the initial `PC` (masked to 24 bits). |
| `--sp <hex>` | Hex addr | *(vector)* | Override the initial `SSP` and `A7`. |
| `--run` | — | *(off)* | Run non-interactively until `STOP`, `HALT`, or `--max-cycles` is reached. |
| `--trace` | — | *(off)* | Disassemble each instruction before executing it (applies to `--run`, and monitor `s`/`c`). |
| `--max-cycles <n>` | Decimal | `10000000` | Cycle limit for `--run`. |
| `--help`, `-h` | — | — | Print usage information and exit with code `0`. |

When `--run` is **not** specified, `mp68k_emu` launches the interactive monitor (`m68k> `).

### 2.2 Startup & Initialization Precedence

1. Construct `FlatMemoryBus(ram_size, true)` and route UART TX (`$FF0000`) directly to `stdout` (with immediate `fflush`).
2. Mount `--rom`, then `--boot-rom`, then load `--bin`, then load `--srec` (if provided).
3. Construct `Cpu(bus)`, which calls `reset()` — reading initial `SSP` from `$000000` and initial `PC` from `$000004` (honoring the Boot ROM reset overlay if mounted).
4. If `--srec` was loaded and `--pc` was **not** specified, apply the S-Record entry point whenever `cpu.regs().pc == 0` or `srec_entry != 0`.
5. Apply explicit `--pc` and `--sp` overrides.
6. If `A7` is still `0` after all vector/override steps, default `SSP` and `A7` to `min($00080000, ram_size)`.

### 2.3 Exit Codes & CLI Examples

In `--run` mode, `mp68k_emu` prints a summary line on termination:

```text
Execution finished (<STATUS>): PC=001016 D0=00000000 D1=00000000 Cycles=140
```

| Exit Code | Meaning |
| :---: | :--- |
| `0` | Execution finished with `STOPPED` or `CYCLE_LIMIT`, interactive monitor exited normally, or `--help` was printed. |
| `1` | Invalid CLI argument, file open/load error, or CPU entered `HALTED` (double Address Error fault). |

```powershell
# Run a Motorola S-Record program until STOP/HALT
.\build\Release\mp68k_emu.exe --srec program.srec --run

# Load a raw binary at $001000, start at $001000, trace every instruction
.\build\Release\mp68k_emu.exe --bin program.bin --load 1000 --pc 1000 --run --trace

# Run with 4 MiB RAM and a custom cycle limit
.\build\Release\mp68k_emu.exe --ram 4194304 --srec program.srec --max-cycles 50000000 --run

# Boot from a ROM image inside the interactive monitor
.\build\Release\mp68k_emu.exe --boot-rom BOOT.ROM --rom-base E00000
```

---

## 3. Interactive Monitor (`m68k>`)

Omitting `--run` drops into the built-in monitor prompt (`m68k> `), displaying the instruction at the initial `PC`. Commands are case-insensitive.

### 3.1 Monitor Commands

| Command | Arguments | Description |
| :--- | :--- | :--- |
| `r` | — | Dump `PC`, `SR` (with decoded `T`, `S`, `IPM`, `X`, `N`, `Z`, `V`, `C`), cycle count, `D0`–`D7`, `A0`–`A7`, `USP`, and `SSP`. |
| `s` | `[n]` | Step `n` instructions (default `1`). Always prints the instruction when `n == 1` or when `--trace` is active; stops early on `STOP` or `HALT`. Updates the disassembly cursor and prints the next instruction. |
| `c` | `[cycles]` | Continue executing until `STOP`, `HALT`, or `cycles` budget (default `10,000,000`). Prints each instruction if `--trace` is active. |
| `d` | `[addr] [n]` | Disassemble `n` instructions (default `10`) starting at hex `addr` (default: current disassembly cursor). Advances cursor. |
| `m` | `<addr> [len]` | Hex + ASCII dump of `len` bytes (default `64`, clamped to `4096`) starting at hex `addr`, using non-destructive `peek8`. |
| `pc` | `[addr]` | Print `PC` if no argument is given; otherwise set `PC` to hex `addr` (masked to 24 bits), sync the disassembly cursor, and display the instruction at the new `PC`. |
| `reset` | — | Call `cpu.reset()`, sync the disassembly cursor, and dump registers. |
| `map` | — | Print the sorted memory map (`start-end`, byte size, region kind, name). |
| `h`, `help`, `?` | — | Print command summary. |
| `q`, `quit`, `exit` | — | Exit the monitor (EOF on `stdin` also exits). |

### 3.2 Sample Monitor Session

```text
m68k> map
  000000-0FFFFF   1048576 bytes  [RAM ]  Chip RAM
  FF0000-FF0004         5 bytes  [MMIO]  UART
m68k> r
PC=001000 SR=2700 [T=0 S=1 IPM=7 X=0 N=0 Z=0 V=0 C=0] Cycles=0
D0=00000000 D1=00000000 D2=00000000 D3=00000000
D4=00000000 D5=00000000 D6=00000000 D7=00000000
A0=00000000 A1=00000000 A2=00000000 A3=00000000
A4=00000000 A5=00000000 A6=00000000 A7=00080000 (USP=00000000 SSP=00080000)
m68k> s 2
m68k> q
```

---

## 4. MC68000 CPU Core Reference

### 4.1 Registers & Status Register

Defined in [include/m68k/registers.hpp](../include/m68k/registers.hpp):

- **Data Registers (`d[0..7]`)**: Eight 32-bit registers. `.B` and `.W` writes modify only the low 8/16 bits and preserve upper bits.
- **Address Registers (`a[0..6]`)**: Seven 32-bit pointer registers. `.W` writes sign-extend to 32 bits.
- **Stack Pointer (`a[7]`, `usp`, `ssp`)**: Automatically banked by `Registers::set_sr(u16)`:
  - Transitioning Supervisor → User (`S: 1 → 0`) saves `a[7]` to `ssp` and loads `usp` into `a[7]`.
  - Transitioning User → Supervisor (`S: 0 → 1`) saves `a[7]` to `usp` and loads `ssp` into `a[7]`.
- **Program Counter (`pc`)**: 32-bit field masked to 24 bits (`$000000`–`$FFFFFF`) on fetches, branches, and returns.
- **Status Register (`sr`)**: Reset value is `$2700` (Supervisor mode, `IPM = 7`, all flags clear). Writes via `set_sr` are masked with `SR_MASK = $A71F`.

| Bit(s) | Constant | Name | Description |
| :---: | :--- | :--- | :--- |
| `15` | `SR_T` (`$8000`) | `T` | Trace mode (fires Vector 9 after each traced instruction) |
| `13` | `SR_S` (`$2000`) | `S` | Supervisor state (`1` = Supervisor, `0` = User) |
| `10..8` | `SR_IPM` (`$0700`) | `IPM` | Interrupt priority mask (`0`..`7`) |
| `4` | `SR_X` (`$0010`) | `X` | Extend (multi-precision carry/borrow) |
| `3` | `SR_N` (`$0008`) | `N` | Negative (MSB of result) |
| `2` | `SR_Z` (`$0004`) | `Z` | Zero |
| `1` | `SR_V` (`$0002`) | `V` | Overflow (signed) |
| `0` | `SR_C` (`$0001`) | `C` | Carry / Borrow |

*(Bits `4..0` form `SR_CCR = $001F`, accessible via `ccr()` / `set_ccr(u8)`.)*

### 4.2 Addressing Modes & Alignment

`Cpu::resolve_ea` implements all 12 MC68000 addressing modes:

- `Dn`, `An`, `(An)`, `(An)+`, `-(An)`, `(d16,An)`, `(d8,An,Xn.W/.L)`
- `(xxx).W`, `(xxx).L`, `(d16,PC)`, `(d8,PC,Xn.W/.L)`, `#imm`

Key hardware rules enforced:
- **`A7` byte-access rule**: `(A7)+` and `-(A7)` increment/decrement `A7` by **`2` bytes** even when the operand size is `Size::Byte`, keeping the stack pointer word-aligned.
- **24-bit address masking & 32-bit `LEA`/`PEA`**: All bus accesses and control transfers (`JMP`, `JSR`, branches, returns) pass through `mask_addr24` (`addr & $00FFFFFF`). Control-address calculation for `LEA` and `PEA` (`calc_control_ea`) preserves the full 32-bit result without truncating the upper 8 bits.
- **Word/longword alignment**: Any `Size::Word`, `Size::Long`, or instruction-fetch access at an odd address raises a Group-0 **Address Error** (`AddressErrorFault`, Vector 3).

### 4.3 Supported Instruction Set

| Group | Source File | Implemented Instructions |
| :--- | :--- | :--- |
| **Data Movement** | `ops_data.cpp` | `MOVE`, `MOVEA`, `MOVEQ`, `MOVEM`, `MOVEP`, `MOVE SR,<ea>`, `MOVE <ea>,CCR`, `MOVE <ea>,SR`*, `MOVE An,USP`*, `MOVE USP,An`*, `EXG`, `SWAP`, `LEA`, `PEA`, `LINK`, `UNLK` |
| **Arithmetic & BCD** | `ops_arith.cpp` | `ADD`, `ADDA`, `ADDI`, `ADDQ`, `ADDX`, `SUB`, `SUBA`, `SUBI`, `SUBQ`, `SUBX`, `CMP`, `CMPA`, `CMPI`, `CMPM`, `NEG`, `NEGX`, `CLR`, `EXT`, `MULU`, `MULS`, `DIVU`, `DIVS`, `CHK`, `ABCD`, `SBCD`, `NBCD`, `TAS`, `TST` |
| **Logic, Shift & Bit** | `ops_logic.cpp` | `AND`, `ANDI`, `ANDI CCR`, `ANDI SR`*, `OR`, `ORI`, `ORI CCR`, `ORI SR`*, `EOR`, `EORI`, `EORI CCR`, `EORI SR`*, `NOT`, `ASL`, `ASR`, `LSL`, `LSR`, `ROL`, `ROR`, `ROXL`, `ROXR` (register & 1-bit memory), `BTST`, `BCHG`, `BCLR`, `BSET`, `Scc` |
| **Control Flow & System** | `ops_branch.cpp` | `BRA`, `BSR`, `Bcc`, `DBcc`, `JMP`, `JSR`, `RTS`, `RTR`, `RTE`*, `NOP`, `RESET`*, `STOP`*, `TRAP #0..#15`, `TRAPV`, `ILLEGAL`, `LINE_A`, `LINE_F` |

*\*Privileged instruction — triggers `vec::PrivilegeViolation` (Vector 8) if executed in User mode (`SR.S == 0`). Consistent with the original MC68000 (not 68010+), `MOVE SR,<ea>` is **not** privileged.*

### 4.4 Execution Lifecycle

Each call to `Cpu::step()` executes in this exact order:

1. **Halt check**: If `halted_`, return `0` immediately.
2. **Pending interrupt**: Calls `process_pending_interrupt()`. If an interrupt is accepted, wakes from `stopped_`, stacks the 6-byte exception frame, loads the vector PC, and returns `44` cycles.
3. **Stop check**: If `stopped_`, adds and returns `4` cycles without fetching.
4. **Fetch & dispatch**: Captures `trace_active = regs_.t()`, saves `instr_pc_ = regs_.pc`, fetches the 16-bit opcode, and invokes `dispatch_table()[op]`.
5. **Trace exception**: If `trace_active` was set **before** the instruction and no other exception or halt occurred, raises `vec::Trace` (Vector 9) and adds `34` cycles.
6. **Address error catch**: If an odd word/longword/fetch access threw `AddressErrorFault`, pushes the 14-byte Address Error frame (`50` cycles). If a fault occurs while already stacking an Address Error (`in_address_error_`), the CPU sets `halted_ = true` and returns `0` cycles.

Additional execution helpers:
- `run_cycles(u64 budget)` — steps until `executed >= budget`, `halted_`, or (`stopped_ && pending_ipl_ == 0`).
- `run_instructions(u64 max_instrs)` — steps until `count >= max_instrs`, `halted_`, or (`stopped_ && pending_ipl_ <= regs_.ipm() && !nmi_pending_`).
- `RESET` (`$4E70`) — invokes `bus_.on_reset()` (`132` cycles) without modifying CPU registers.
- `STOP #imm16` (`$4E72`) — sets `SR` from `#imm16` and sets `stopped_ = true` (`4` cycles).

---

## 5. Exceptions & Interrupts

### 5.1 Vector Table

Vector constants defined in namespace `m68k::vec` ([include/m68k/types.hpp](../include/m68k/types.hpp)):

| Vector # | Address | Constant / Source | Saved PC |
| :---: | :--- | :--- | :--- |
| `0` | `$000000` | `vec::ResetSSP` (initial `SSP` / `A7`) | — |
| `1` | `$000004` | `vec::ResetPC` (initial `PC`) | — |
| `2` | `$000008` | `vec::BusError` *(reserved constant)* | — |
| `3` | `$00000C` | `vec::AddressError` (14-byte frame, 50 cycles) | `instr_pc_` |
| `4` | `$000010` | `vec::IllegalInstruction` | `instr_pc_` |
| `5` | `$000014` | `vec::ZeroDivide` (`DIVU`/`DIVS` by 0) | Next `PC` |
| `6` | `$000018` | `vec::Chk` (`CHK` out of bounds) | Next `PC` |
| `7` | `$00001C` | `vec::TrapV` (`TRAPV` with `V == 1`) | Next `PC` |
| `8` | `$000020` | `vec::PrivilegeViolation` | `instr_pc_` |
| `9` | `$000024` | `vec::Trace` | Next `PC` |
| `10` | `$000028` | `vec::LineA` (`$Axxx` opcodes) | `instr_pc_` |
| `11` | `$00002C` | `vec::LineF` (`$Fxxx` opcodes) | `instr_pc_` |
| `24` | `$000060` | `vec::SpuriousInterrupt` / `vec::AutovectorBase` | Next `PC` |
| `25`–`31` | `$000064`–`$00007C` | Autovectored IRQs IPL 1–7 (`24 + level`) | Next `PC` |
| `32`–`47` | `$000080`–`$0000BC` | `vec::TrapBase + n` (`TRAP #0`–`#15`) | Next `PC` |

*(Custom `Bus::interrupt_ack(level)` implementations may also return user vectors `64`–`255`.)*

### 5.2 Standard Exception Stack Frame

All non-Address-Error exceptions clear `T`, set `S = 1`, swap `A7` to `SSP` if coming from User mode, and push a **6-byte** frame onto `SSP`:

```text
SSP + 0 : Saved SR (16-bit)
SSP + 2 : Saved PC (32-bit, high word at +2, low word at +4)
```

`RTE` pops the 16-bit `SR`, then the 32-bit `PC`, restores privilege state (and `USP`/`SSP`), and resumes execution.

### 5.3 Address Error Frame & Double-Fault Halt

On an odd word/longword read/write or odd instruction fetch, `raise_address_error` switches to Supervisor mode and pushes a **14-byte** Group-0 frame:

```text
SSP + 0  : Special Status Word (SSW, 16-bit)
             bit 4 ($0010): 1 = read, 0 = write
             bit 3 ($0008): 1 = data access, 0 = instruction fetch
             bit 2 ($0004): 1 = was Supervisor mode, 0 = was User mode
             bit 1 ($0002): 1 = instruction fetch (function code)
             bit 0 ($0001): 1 = data access (function code)
SSP + 2  : Faulting Address (32-bit)
SSP + 6  : Instruction Register (IR, 16-bit peeked at instr_pc_)
SSP + 8  : Saved SR (16-bit)
SSP + 10 : Faulting Instruction PC (instr_pc_, 32-bit)
```

If another Address Error occurs while pushing this frame or fetching Vector 3 (for example, an odd `SSP` or odd Vector 3 pointer), the CPU enters **double-fault halt** (`is_halted() == true`) and returns `0` cycles until `Cpu::reset()` is called.

### 5.4 Interrupts & Autovectors

Call `cpu.set_irq(level)` (masked to `0..7`):

- **Levels `1..6`**: **Level-triggered**. Accepted whenever `level > regs().ipm()`. The caller must clear the line via `cpu.set_irq(0)` (or raise `SR.IPM`) once the handler acknowledges the source, otherwise it will re-trigger when `SR.IPM` drops below `level`.
- **Level `7` (NMI)**: **Edge-triggered** on a transition from `< 7` to `7`. Accepted regardless of `SR.IPM` (even when `IPM == 7`).
- When accepted, `cpu.step()` calls `bus_.interrupt_ack(level)` to obtain the vector number (defaulting to `24 + level`), clears `T`, sets `S = 1` and `SR.IPM = level`, clears `stopped_`, stacks the 6-byte frame, and vectors to `read32(vector * 4)`.

---

## 6. Memory Bus & Built-in Devices (`Bus` / `FlatMemoryBus`)

### 6.1 Default Memory Map

| Address Range | Size | Kind | Access | Notes |
| :--- | :--- | :--- | :--- | :--- |
| `$000000`–`$000007` | 8 B | `OVERLAY` | Read *(until disabled)* | Active only after `mount_boot_rom*`; mirrors first 8 bytes of Boot ROM |
| `$000000`–`ram_size - 1` | Default `1 MiB` (max `16 MiB`) | `RAM` | Read / Write | Zero-initialized on construction |
| `<rom_base>`–`+<size-1>` | Per ROM | `ROM` | Read-only | Writes are silently ignored; multiple ROMs may be mounted |
| `$FF0000`–`$FF0004` | 5 B | `MMIO` | Read / Write | Built-in UART (when `enable_uart == true`) |
| *(unmapped)* | — | — | Read → `$FF` | Writes are silently ignored |

Priority on reads: **UART** → **Boot Overlay / ROMs** → **RAM** → **`$FF`**.
Priority on writes: **UART TX** → **ROM (ignored)** → **Boot Overlay disable (`< $000008`)** → **RAM**.

### 6.2 Boot ROM & Reset Overlay

Real MC68000 hardware maps ROM over the reset vectors at power-on so the CPU boots from ROM while keeping low RAM available for runtime exception vectors. `FlatMemoryBus` mirrors this via `mount_boot_rom` / `mount_boot_rom_file`:

- Reads from `$000000`–`$000007` return the first 8 bytes of the Boot ROM (initial `SSP` and `PC`).
- The **very first write** to any address `< $000008` automatically disables the overlay, exposing Chip RAM underneath (so the Boot ROM can install exception vectors and keep them in writable RAM).
- Note that `boot_overlay_active_` is cleared on write and is not re-armed by `Cpu::reset()`.

### 6.3 Memory-Mapped UART (`$FF0000`–`$FF0004`)

| Address | Constant | Read | Write |
| :--- | :--- | :--- | :--- |
| `$00FF0000` | `FlatMemoryBus::UartTxAddr` | Returns `0` | Calls `uart_out_(static_cast<char>(val))` (default: `std::putchar`) |
| `$00FF0002` | `FlatMemoryBus::UartStatusAddr` | Bit `0` = `1` (TX always ready)<br>Bit `1` = `1` if RX queue non-empty | Ignored (falls through to RAM if within `ram_size`) |
| `$00FF0004` | `FlatMemoryBus::UartRxAddr` | Pops & returns front byte of RX queue (`0` if empty) | Ignored (falls through to RAM if within `ram_size`) |

Host-side UART API:
- `bus.set_uart_output(UartOutputCallback cb)` — redirect TX bytes (e.g., into a `std::string`).
- `bus.push_uart_input(std::string_view text)` — enqueue bytes for guest polling via `$FF0002`/`$FF0004`.

### 6.4 Loaders & Inspection Helpers

| Method | Description |
| :--- | :--- |
| `load_binary(span<const u8>, u32 base_addr)` | Copies raw bytes into RAM (clamped to `ram_size`, 24-bit masked). |
| `load_binary_file(path, u32 base_addr)` | Reads file and calls `load_binary`; returns bytes loaded or error string. |
| `load_srec(string_view text)` | Parses Motorola S-Records (`S0`/`S5`/`S6` ignored, `S1`/`S2`/`S3` loaded, `S7`/`S8`/`S9` set entry PC) with strict byte-count and 1's-complement checksum validation. Returns entry PC or error string. |
| `load_srec_file(path)` | Reads file and calls `load_srec`. |
| `mount_rom(base, data, name)` / `mount_rom_file(base, path)` | Mounts a read-only ROM region. |
| `mount_boot_rom(base, data, name)` / `mount_boot_rom_file(base, path)` | Mounts a read-only ROM and activates the 8-byte reset vector overlay. |
| `clear_ram()` | Fills RAM with `0`. |
| `chip_ram()` | Returns `std::span<u8>` (or `const`) view of RAM. |
| `ram_size()` | Returns RAM size in bytes. |
| `memory_map()` | Returns sorted `std::vector<MemoryRegionInfo>` (`OVERLAY`, `RAM`, `ROM`, `MMIO`). |
| `used_ram_spans(u32 merge_gap = 16)` | Scans RAM and returns contiguous non-zero `RamSpan` ranges. |
| `read_be16/32(addr)` / `write_be16/32(addr, val)` | Big-endian convenience accessors (`read_be*` are non-destructive peeks). |
| `set_irq_vector(u8 level, u8 vector)` | Override the vector returned by `interrupt_ack(level)` (defaults to `24 + level`). |
| `reset_count()` | Number of times `RESET` invoked `on_reset()`. |

---

## 7. Disassembler (`m68k::disassemble`)

Declared in [include/m68k/disassembler.hpp](../include/m68k/disassembler.hpp):

```cpp
struct DisasmResult
{
    std::string text;
    u32 bytes{2};
};

DisasmResult disassemble(const Bus& bus, u32 pc);
```

- **Side-effect free**: Uses `Bus::peek16` exclusively, so disassembling over UART RX (`$FF0004`) or custom MMIO never pops queues or triggers hardware side effects.
- **Formatting**: Uppercase mnemonics, `$`-prefixed hex literals, signed displacements (e.g., `-$4(A2,D3.L)`), slash-separated `MOVEM` register lists (`D0/D1/A0`), `LINEA $xxxx` / `LINEF $xxxx` for `$Axxx`/`$Fxxx`, and `DC.W $xxxx` fallback for unrecognized opcodes.
- **Length**: `bytes` reports the exact instruction length (`2`..`10` bytes), suitable for advancing a disassembly cursor: `addr = m68k::mask_addr24(addr + d.bytes)`.

---

## 8. C++23 Library API & Custom Bus Embedding (`mp68k_core`)

### 8.1 CMake Integration & Headers

```cmake
add_subdirectory(path/to/mp68KEmu)
target_link_libraries(my_target PRIVATE mp68k_core)
```

| Header | Contents |
| :--- | :--- |
| `m68k/types.hpp` | `u8`–`u64`, `i8`–`i64`, `Size`, `Condition`, bit/sign/mask helpers, `vec::*` constants |
| `m68k/registers.hpp` | `Registers` struct, `SR_*` constants, flag/condition evaluators, `set_sr` stack swap |
| `m68k/bus.hpp` | Abstract `Bus` interface and `FlatMemoryBus` implementation |
| `m68k/cpu.hpp` | `Cpu` execution engine (`reset`, `step`, `run_cycles`, `run_instructions`, `set_irq`) |
| `m68k/disassembler.hpp` | `DisasmResult` and `disassemble(const Bus&, u32)` |

### 8.2 Example A: Embedding `FlatMemoryBus` & `Cpu`

```cpp
#include "m68k/bus.hpp"
#include "m68k/cpu.hpp"
#include "m68k/disassembler.hpp"

#include <print>
#include <string>

int main()
{
    m68k::FlatMemoryBus bus(1024U * 1024U, /*enable_uart=*/true);

    std::string uart_log;
    bus.set_uart_output([&](char ch) { uart_log.push_back(ch); });

    // Set Reset SSP ($00080000) and Reset PC ($00001000)
    bus.write_be32(0x000000U, 0x00080000U);
    bus.write_be32(0x000004U, 0x00001000U);

    // MOVEQ #42,D0 ; STOP #$2700
    bus.write_be16(0x001000U, 0x702AU);
    bus.write_be16(0x001002U, 0x4E72U);
    bus.write_be16(0x001004U, 0x2700U);

    m68k::Cpu cpu(bus);
    const auto d = m68k::disassemble(bus, cpu.regs().pc);
    std::println("First instr: {} ({} bytes)", d.text, d.bytes);

    cpu.run_cycles(1000U);
    std::println("Stopped={} D0={} Cycles={}", cpu.is_stopped(), cpu.regs().d[0], cpu.total_cycles());
    return 0;
}
```

### 8.3 Example B: Custom `m68k::Bus` & Vectored Interrupt

Implement `m68k::Bus` to attach custom MMIO devices, sparse memory maps, or user-vectored interrupts:

```cpp
#include "m68k/bus.hpp"
#include "m68k/cpu.hpp"

#include <array>

class MyBoardBus final : public m68k::Bus
{
public:
    m68k::u8 read8(m68k::u32 addr) override
    {
        const m68k::u32 a = m68k::mask_addr24(addr);
        if (a == 0xF00000U)
        {
            return my_status_reg_;
        }
        return (a < ram_.size()) ? ram_[a] : 0xFFU;
    }

    m68k::u16 read16(m68k::u32 addr) override
    {
        return static_cast<m68k::u16>((static_cast<m68k::u16>(read8(addr)) << 8U) | read8(addr + 1U));
    }

    m68k::u32 read32(m68k::u32 addr) override
    {
        return (static_cast<m68k::u32>(read16(addr)) << 16U) | read16(addr + 2U);
    }

    void write8(m68k::u32 addr, m68k::u8 val) override
    {
        const m68k::u32 a = m68k::mask_addr24(addr);
        if (a == 0xF00000U)
        {
            my_status_reg_ = val;
            return;
        }
        if (a < ram_.size())
        {
            ram_[a] = val;
        }
    }

    void write16(m68k::u32 addr, m68k::u16 val) override
    {
        write8(addr, static_cast<m68k::u8>(val >> 8U));
        write8(addr + 1U, static_cast<m68k::u8>(val & 0xFFU));
    }

    void write32(m68k::u32 addr, m68k::u32 val) override
    {
        write16(addr, static_cast<m68k::u16>(val >> 16U));
        write16(addr + 2U, static_cast<m68k::u16>(val & 0xFFFFU));
    }

    m68k::u8 peek8(m68k::u32 addr) const override
    {
        const m68k::u32 a = m68k::mask_addr24(addr);
        return (a < ram_.size()) ? ram_[a] : 0xFFU;
    }

    m68k::u16 peek16(m68k::u32 addr) const override
    {
        return static_cast<m68k::u16>((static_cast<m68k::u16>(peek8(addr)) << 8U) | peek8(addr + 1U));
    }

    void on_reset() override
    {
        my_status_reg_ = 0U;
    }

    m68k::u8 interrupt_ack(m68k::u8 level) override
    {
        // Return custom user vector 64 for IPL 3; autovector otherwise
        return (level == 3U) ? m68k::u8{64U} : m68k::Bus::interrupt_ack(level);
    }

private:
    std::array<m68k::u8, 65536> ram_{};
    m68k::u8 my_status_reg_{0};
};
```

---

## 9. Performance Architecture & Optimizations

`mp68KEmu` includes a targeted fast-path interpreter architecture that increases throughput by **>4×** over a naive virtual-bus interpreter while preserving exact MC68000 behavior, cycle counts, exception semantics, and full backward compatibility with custom `m68k::Bus` subclasses.

### 9.1 Direct RAM Fast Path (`FastMemoryView`)

- `m68k::Bus` exposes an optional, defaulted virtual hook:
  ```cpp
  struct FastMemoryView
  {
      u8* ram{nullptr};
      u32 ram_limit{0};
      u32 read_start{0};
      u32 write_start{0};
  };

  virtual const FastMemoryView* fast_memory_view() const noexcept { return nullptr; }
  ```
- `FlatMemoryBus` maintains `fast_view_`, automatically bounded by RAM size, UART base (`$FF0000` when enabled), and the lowest mounted ROM base address. While the Boot ROM reset overlay is active, `read_start` and `write_start` are raised to `8` so low-vector accesses go through the slow path; the very first write below `$000008` disables the overlay and refreshes `fast_view_` back to `0`.
- `Cpu` caches `const FastMemoryView* fast_mem_` at construction. All inline helpers (`read_mem8/16/32`, `write_mem8/16/32`, `fetch16`, `fetch32`) perform a single bounds check plus `std::memcpy` and `std::byteswap` (zero virtual calls and zero byte-by-byte chaining). Any out-of-window access (ROM, UART, Boot overlay) falls back transparently to `bus_`.
- Custom `Bus` subclasses that do not override `fast_memory_view()` automatically return `nullptr` and continue working with no changes.

### 9.2 Outer-Loop Fault Handling & Combined Event Guard

- `Cpu::run_cycles()` and `Cpu::run_instructions()` cache `dispatch_table()` outside the loop and move `try { ... } catch (const AddressErrorFault&)` out of the per-instruction path so the compiler can optimize cleanly across instructions.
- Odd-address checks call a cold `[[noreturn]] Cpu::throw_address_error(...)` helper marked `[[unlikely]]`, keeping the inline fast path compact.
- Inside the inner loop, a single combined guard checks `halted_ || stopped_ || pending_ipl_ != 0U || regs_.t()`. When false (the normal execution path), the loop fetches and dispatches immediately without separate IRQ, `STOP`, `HALT`, or `Trace` branches.
- CLI `--run` mode (without `--trace`) calls `cpu.run_cycles()` directly so headless runs benefit from the tight loop.
- On `AddressErrorFault`, the outer `catch` stacks the exact 14-byte Group-0 frame (50 cycles) and halts on double fault; `run_cycles()` also exits immediately on `STOP` when `pending_ipl_ == 0` so cycle counts remain exact to the single cycle.

### 9.3 Specialized Hot Opcode Handlers & Branchless CCR

- **Compile-time specialized handlers** (instantiated directly in `cpu.cpp` and wired into the 65,536-entry dispatch table):
  - `MOVE.{B,W,L}`: `Dn,Dn`, `An,Dn` (`.W`/`.L`), `#imm,Dn`, `(An)`/`(An)+`/`-(An)`/`d16(An)` ↔ `Dn`, and `(An)+,(Am)+` (preserving the `A7` byte ±2 alignment rule).
  - Arithmetic: `ADD`/`SUB`/`CMP` `Dn,Dn`, `ADDQ`/`SUBQ` on `Dn` and `An`.
  - Control flow: `BRA.S`/`BRA.W`, `BSR.S`/`BSR.W`, `Bcc.S`/`Bcc.W` (all 14 conditions via compile-time `eval_condition_static<CC>()`), and `DBRA`/`DBF`.
- **Branchless CCR updates**: `set_nz`, `set_logic_flags`, `add_with_flags`, and `sub_with_flags` update `SR` with a single mask+OR write instead of 2–5 separate `set_flag` calls.

### 9.4 Whole-Program Optimization (LTCG)

- In `CMakeLists.txt`, Release builds on MSVC automatically enable `/GL` (Whole Program Optimization) and `/LTCG` (Link-Time Code Generation) across `mp68k_core`, `mp68k_emu`, and `mp68k_emu_tests`, allowing cross-translation-unit inlining between the bus, CPU core, and opcode handlers.

### 9.5 Benchmark Results

Measured with the same pure-MC68000 mixed workload (`bench.srec`: 40,000 iterations of `MOVE.L (An)+,(Am)+` buffer copy, `MOVE.W`/`ADD.L`/`SUB.L`/`CMP.L`/`BGE.S`/`BRA.S` ALU loop, `DBRA`, and `BSR.S`/`RTS` calls — **950,327,736 cycles** total, Release x64 MSVC 19.52):

| Build | Run 1 | Run 2 | Run 3 | Median | Effective Speed | Final State |
| :--- | :---: | :---: | :---: | :---: | :---: | :--- |
| **Baseline** (virtual bus, per-step `try`/`catch`, generic handlers) | `1260.42 ms` | `1260.82 ms` | `1256.13 ms` | **`1260.42 ms`** | **~754 MHz** | `PC=001070 D0=3A445C00 D1=01FE8000 Cycles=950327736` |
| **Upgraded** (`FastMemoryView` + `byteswap`, outer `try`, specialized ops, `/GL`+`/LTCG`) | `373.53 ms` | `299.14 ms` | `290.55 ms` | **`299.14 ms`** | **~3.18 GHz** *(best: ~3.27 GHz)* | `PC=001070 D0=3A445C00 D1=01FE8000 Cycles=950327736` |

- **Speedup**: **4.21×** median (**4.34×** best run) with **bit-identical registers and exact cycle counts**.

---

## 10. Building, Testing & Workflow with `mp68Kasm`

### 10.1 Building & CMake Presets

Requires CMake 3.25+ and a C++23 compiler (presets defined in `CMakePresets.json`):

```powershell
# Visual Studio 2026 Release
cmake --preset vs2026
cmake --build --preset vs2026-release
ctest --preset vs2026-release

# Or Ninja MSVC Debug / Release
cmake --preset msvc-release
cmake --build --preset msvc-release
```

### 10.2 Unit Test Suite (`mp68k_emu_tests`)

Run directly via `.\build\Release\mp68k_emu_tests.exe` or `ctest`:

| File | Tests | Coverage |
| :--- | :--- | :--- |
| `test_core.cpp` | `BusBigEndianAndMasking`<br>`BusSrecLoader`<br>`SupervisorAndUserStackSwitching`<br>`AllAddressingModesAndA7ByteRule`<br>`AddressErrorAndDoubleFaultHalt`<br>`PrivilegeViolationTraceAndInterrupts`<br>`FastMemoryPathAndBootOverlayCoherence`<br>`SpecializedOpcodeEquivalence`<br>`CustomBusFallback` | Big-endian bus, 24-bit masking, S-Record loading, `SSP`/`USP` swap, all 12 addressing modes + `A7` `.B` ±2 rule, Address Error 14-byte frame & double-fault halt, Privilege/Trace/IRQ/NMI, `FastMemoryView` + Boot ROM overlay/ROM/UART coherence, specialized opcodes + `run_cycles()` odd-address fault parity, custom `Bus` subclass fallback |
| `test_ops.cpp` | `DataMovementOps`<br>`ArithmeticAndBcdOps`<br>`LogicShiftBitAndBranchOps` | Instruction encoding, flags, edge cases, BCD, shifts/rotates, bit ops, branches, disassembler spot checks |
| `test_programs.cpp` | `RecursiveFactorialProgram`<br>`BubbleSortProgram`<br>`UartTrapAndIrqIntegration` | Full multi-instruction programs, stack frames, UART TX/RX, `TRAP` handlers, IRQ wake-up from `STOP` |

### 10.3 End-to-End Workflow with `mp68Kasm`

```powershell
# 1. Assemble source to Motorola S-Record
..\mp68Kasm\build\Release\mp68k_asm.exe hello.s --srec hello.srec --list hello.lst

# 2. Execute on mp68KEmu
.\build\Release\mp68k_emu.exe --srec hello.srec --run

# Or inspect step-by-step in the monitor
.\build\Release\mp68k_emu.exe --srec hello.srec
```

---

## 11. Troubleshooting & Common Pitfalls

| Symptom | Likely Cause | Fix |
| :--- | :--- | :--- |
| `Execution finished (HALTED)` (exit code `1`) | Double Address Error (e.g., odd `PC`, odd `SSP`, missing/odd Vector 3 handler, or uninitialized reset vectors). | Check reset vectors at `$000000` (even `SSP`) and `$000004` (even `PC`), or pass `--pc` and `--sp` on the CLI. |
| `Execution finished (CYCLE_LIMIT)` | Program loops forever without `STOP` (e.g., `BRA.S *`), or needs more cycles. | End standalone programs with `STOP #$2700`, or raise `--max-cycles`. |
| Writes to `$000000`–`$000007` look wrong right after mounting `--boot-rom` | The Boot ROM overlay stays active until the **first write** below `$000008`, after which Chip RAM is exposed. | Write your runtime vectors to `$000000`–`$000007` during boot to disable the overlay automatically. |
| `--srec` overrides `PC` even though `$000004` is set | By design, if `--pc` is omitted and the S-Record contains a non-zero termination address (`S7`/`S8`/`S9`), it overrides `PC`. | Pass an explicit `--pc <hex>` to force a specific starting address. |
| Disassembling `$FF0004` does not pop UART RX | Intentional — `disassemble()` uses `peek16()`, which has no MMIO side effects. | Only CPU reads (`read8`/`read16`/`read32`) pop the UART RX queue. |
| Interrupt fires repeatedly | Levels `1..6` are level-triggered; leaving `set_irq(level)` asserted re-triggers as soon as `SR.IPM < level`. | Clear the interrupt line with `cpu.set_irq(0)` once acknowledged. |
