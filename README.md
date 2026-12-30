# mp68KEmu

Standalone C++23 Motorola 68000 (`MC68000`) CPU core emulator, disassembler, RAM/ROM/UART bus, portable CLI/monitor (`mp68k_emu`), and unit test suite (`mp68k_emu_tests`).

## Features

- **MC68000 CPU Core (`mp68k_core`)**: Full 68000 instruction set (`ops_data`, `ops_arith`, `ops_logic`, `ops_branch`), Supervisor/User stack switching, exception frames, and autovector/vectored interrupts.
- **High-Throughput Fast Path**: Direct RAM `FastMemoryView` with `std::byteswap`, outer-loop fault handling with a combined event check, branchless CCR updates, compile-time specialized hot handlers (`MOVE`, `ADD`/`SUB`/`CMP`, `ADDQ`/`SUBQ`, `BRA`/`BSR`, `Bcc`, `DBRA`), and Release `/GL` + `/LTCG` (~4.2× faster, >3 GHz emulated MC68000 on a modern x64 desktop).
- **Disassembler**: Decodes 68000 machine code directly from any `m68k::Bus`.
- **Clean Memory Bus (`FlatMemoryBus`)**: Configurable 24-bit flat RAM (default 1 MiB), read-only ROM mounting, optional Boot ROM 8-byte reset vector overlay, raw binary & Motorola S-Record loaders, and minimal memory-mapped UART (`$FF0000` TX, `$FF0002` Status, `$FF0004` RX).
- **Portable CLI & Interactive Monitor (`mp68k_emu`)**: Run binaries, S-Records, or ROM images headless with `--run`/`--trace`, or inspect/step interactively (`r`, `s`, `c`, `d`, `m`, `pc`, `reset`, `map`).

## Building & Testing

Requires CMake 3.25+ and a C++23 compiler (presets in `CMakePresets.json`).

```powershell
cmake --preset vs2026
cmake --build --preset vs2026-release
ctest --preset vs2026-release
# or directly:
.\build\Release\mp68k_emu_tests.exe
```

## Usage

```powershell
# Run an S-Record program to STOP/HALT
.\build\Release\mp68k_emu.exe --srec program.srec --run

# Run a raw binary loaded at $001000 with instruction trace
.\build\Release\mp68k_emu.exe --bin program.bin --load 1000 --pc 1000 --run --trace

# Launch interactive monitor with a mounted ROM
.\build\Release\mp68k_emu.exe --boot-rom BOOT.ROM --rom-base E00000
```

## Release History

- **v1.1.1**: Fixed 32-bit `LEA`/`PEA` effective-address calculation (`Cpu::calc_control_ea`) to preserve the upper 8 bits instead of truncating to 24 bits (required by software such as Amiga Kickstart 2.04 `dos.library`, e.g. `PEA (-1).W` / `PEA $8000xxxx.L`), while keeping 24-bit masking on bus accesses and control transfers (`JMP`/`JSR`/branches/returns). Added regression tests and updated the manual.
- **v1.1.0**: High-throughput fast-path upgrade (`FastMemoryView` + `std::byteswap`, outer-loop fault handling, specialized hot opcode handlers, and Release `/GL` + `/LTCG` — ~4.2× faster).
- **v1.0.0**: Initial standalone MC68000 CPU core, disassembler, RAM/ROM/UART bus, interactive monitor, and unit test suite.

## Documentation

- [mp68KEmu User & Developer Manual](docs/mp68KEmu_Manual.md) — complete CLI, interactive monitor, MC68000 core, exceptions/interrupts, memory bus/UART, disassembler, performance architecture & benchmarks, and C++23 library API reference.

## License

mp68KEmu is released under the PeggSoft Permissive Attribution License. It may be used, modified, distributed, and used commercially for any lawful purpose, provided attribution to D. Matthew Pegg / PeggSoft and a reference to the original source repository are retained. See [LICENSE](LICENSE) for the full terms.
