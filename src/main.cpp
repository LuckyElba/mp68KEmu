#include "m68k/bus.hpp"
#include "m68k/cpu.hpp"
#include "m68k/disassembler.hpp"

#include <algorithm>
#include <cctype>
#include <charconv>
#include <cstdio>
#include <filesystem>
#include <iostream>
#include <optional>
#include <print>
#include <sstream>
#include <string>
#include <string_view>
#include <vector>

namespace
{
std::optional<m68k::u32> parse_hex(std::string_view sv)
{
    if (sv.starts_with("0x") || sv.starts_with("0X"))
    {
        sv.remove_prefix(2);
    }
    else if (sv.starts_with("$"))
    {
        sv.remove_prefix(1);
    }
    if (sv.empty())
    {
        return std::nullopt;
    }

    m68k::u32 val = 0U;
    const auto [ptr, ec] = std::from_chars(sv.data(), sv.data() + sv.size(), val, 16);
    if (ec != std::errc{} || ptr != sv.data() + sv.size())
    {
        return std::nullopt;
    }
    return val;
}

std::optional<m68k::u64> parse_dec(std::string_view sv)
{
    if (sv.empty())
    {
        return std::nullopt;
    }

    m68k::u64 val = 0U;
    const auto [ptr, ec] = std::from_chars(sv.data(), sv.data() + sv.size(), val, 10);
    if (ec != std::errc{} || ptr != sv.data() + sv.size())
    {
        return std::nullopt;
    }
    return val;
}

void print_usage()
{
    std::println("Motorola 68000 (MC68000) Standalone CPU Emulator");
    std::println("Usage: mp68k_emu [options]");
    std::println("  --bin <path>        Load raw binary file (use --load to set base address)");
    std::println("  --load <hex>        Base address for --bin (default: 0x000000)");
    std::println("  --srec <path>       Load Motorola S-Record file");
    std::println("  --rom <path>        Mount read-only ROM image (use --rom-base to set address)");
    std::println("  --boot-rom <path>   Mount Boot ROM image with 8-byte reset vector overlay");
    std::println("  --rom-base <hex>    Base address for --rom / --boot-rom (default: 0xE00000)");
    std::println("  --ram <bytes>       RAM size in bytes (default: {})", m68k::FlatMemoryBus::DefaultRamSize);
    std::println("  --pc <hex>          Override initial PC");
    std::println("  --sp <hex>          Override initial SSP and A7");
    std::println("  --run               Execute until STOP, HALT, or cycle limit");
    std::println("  --trace             Disassemble each instruction before stepping");
    std::println("  --max-cycles <n>    Cycle limit for --run (default: 10000000)");
    std::println("  --help, -h          Show this help message");
}

void dump_registers(const m68k::Cpu& cpu)
{
    const auto& r = cpu.regs();
    std::println(
        "PC={:06X} SR={:04X} [T={} S={} IPM={} X={} N={} Z={} V={} C={}] Cycles={}",
        r.pc,
        r.sr,
        r.t() ? 1 : 0,
        r.s() ? 1 : 0,
        r.ipm(),
        r.x() ? 1 : 0,
        r.n() ? 1 : 0,
        r.z() ? 1 : 0,
        r.v() ? 1 : 0,
        r.c() ? 1 : 0,
        cpu.total_cycles());
    std::println(
        "D0={:08X} D1={:08X} D2={:08X} D3={:08X}",
        r.d[0],
        r.d[1],
        r.d[2],
        r.d[3]);
    std::println(
        "D4={:08X} D5={:08X} D6={:08X} D7={:08X}",
        r.d[4],
        r.d[5],
        r.d[6],
        r.d[7]);
    std::println(
        "A0={:08X} A1={:08X} A2={:08X} A3={:08X}",
        r.a[0],
        r.a[1],
        r.a[2],
        r.a[3]);
    std::println(
        "A4={:08X} A5={:08X} A6={:08X} A7={:08X} (USP={:08X} SSP={:08X})",
        r.a[4],
        r.a[5],
        r.a[6],
        r.a[7],
        r.usp,
        r.ssp);
}

void dump_memory(const m68k::FlatMemoryBus& bus, m68k::u32 addr, m68k::u32 len)
{
    const m68k::u32 clamped = std::min(len, 4096U);
    for (m68k::u32 off = 0U; off < clamped; off += 16U)
    {
        const m68k::u32 row_addr = m68k::mask_addr24(addr + off);
        std::print("{:06X}: ", row_addr);
        std::string ascii;
        ascii.reserve(16U);
        for (m68k::u32 i = 0U; i < 16U; ++i)
        {
            if (off + i < clamped)
            {
                const m68k::u8 b = bus.peek8(m68k::mask_addr24(row_addr + i));
                std::print("{:02X} ", b);
                ascii.push_back((b >= 32U && b < 127U) ? static_cast<char>(b) : '.');
            }
            else
            {
                std::print("   ");
            }
        }
        std::println(" |{}|", ascii);
    }
}

void run_monitor(m68k::Cpu& cpu, m68k::FlatMemoryBus& bus, bool trace)
{
    m68k::u32 disasm_cursor = cpu.regs().pc;
    std::println("MC68000 Monitor (type 'h' for help)");
    const auto first_d = m68k::disassemble(bus, cpu.regs().pc);
    std::println("{:06X}: {}", cpu.regs().pc, first_d.text);

    std::string line;
    while (true)
    {
        std::print("m68k> ");
        std::fflush(stdout);
        if (!std::getline(std::cin, line))
        {
            break;
        }

        std::istringstream iss(line);
        std::string cmd;
        if (!(iss >> cmd))
        {
            continue;
        }
        std::transform(cmd.begin(), cmd.end(), cmd.begin(), [](unsigned char ch)
        {
            return static_cast<char>(std::tolower(ch));
        });

        if (cmd == "q" || cmd == "quit" || cmd == "exit")
        {
            break;
        }
        else if (cmd == "h" || cmd == "help" || cmd == "?")
        {
            std::println("Commands:");
            std::println("  r              Dump registers and flags");
            std::println("  s [n]          Step n instructions (default 1)");
            std::println("  c [cycles]     Continue until STOP/HALT or cycle budget (default 10000000)");
            std::println("  d [addr] [n]   Disassemble n instructions (default 10)");
            std::println("  m <addr> [len] Dump memory bytes (default len 64)");
            std::println("  pc <addr>      Set PC to hex address");
            std::println("  reset          Reset CPU");
            std::println("  map            Show memory map");
            std::println("  h              Show this help");
            std::println("  q              Quit monitor");
        }
        else if (cmd == "r")
        {
            dump_registers(cpu);
        }
        else if (cmd == "s")
        {
            m68k::u64 count = 1U;
            std::string arg;
            if (iss >> arg)
            {
                const auto v = parse_dec(arg);
                if (!v || *v == 0U)
                {
                    std::println("Invalid step count: {}", arg);
                    continue;
                }
                count = *v;
            }
            for (m68k::u64 i = 0U; i < count && !cpu.is_halted(); ++i)
            {
                const auto d = m68k::disassemble(bus, cpu.regs().pc);
                if (trace || count == 1U)
                {
                    std::println("[{:06X}] {}", cpu.regs().pc, d.text);
                }
                cpu.step();
                if (cpu.is_stopped())
                {
                    std::println("CPU stopped.");
                    break;
                }
            }
            disasm_cursor = cpu.regs().pc;
            const auto next_d = m68k::disassemble(bus, cpu.regs().pc);
            std::println("{:06X}: {}", cpu.regs().pc, next_d.text);
        }
        else if (cmd == "c")
        {
            m68k::u64 budget = 10'000'000ULL;
            std::string arg;
            if (iss >> arg)
            {
                const auto v = parse_dec(arg);
                if (!v)
                {
                    std::println("Invalid cycle budget: {}", arg);
                    continue;
                }
                budget = *v;
            }
            const m68k::u64 target = cpu.total_cycles() + budget;
            while (!cpu.is_halted() && !cpu.is_stopped() && cpu.total_cycles() < target)
            {
                if (trace)
                {
                    const auto d = m68k::disassemble(bus, cpu.regs().pc);
                    std::println("[{:06X}] {}", cpu.regs().pc, d.text);
                }
                cpu.step();
            }
            std::println(
                "Stopped ({}): PC={:06X} Cycles={}",
                cpu.is_halted() ? "HALTED" : (cpu.is_stopped() ? "STOPPED" : "CYCLE_LIMIT"),
                cpu.regs().pc,
                cpu.total_cycles());
            disasm_cursor = cpu.regs().pc;
        }
        else if (cmd == "d")
        {
            m68k::u32 addr = disasm_cursor;
            m68k::u64 count = 10U;
            std::string a1;
            std::string a2;
            if (iss >> a1)
            {
                const auto v = parse_hex(a1);
                if (!v)
                {
                    std::println("Invalid address: {}", a1);
                    continue;
                }
                addr = m68k::mask_addr24(*v);
            }
            if (iss >> a2)
            {
                const auto v = parse_dec(a2);
                if (!v)
                {
                    std::println("Invalid instruction count: {}", a2);
                    continue;
                }
                count = *v;
            }
            for (m68k::u64 i = 0U; i < count; ++i)
            {
                const auto d = m68k::disassemble(bus, addr);
                std::println("{:06X}: {}", addr, d.text);
                addr = m68k::mask_addr24(addr + d.bytes);
            }
            disasm_cursor = addr;
        }
        else if (cmd == "m")
        {
            std::string a1;
            if (!(iss >> a1))
            {
                std::println("Usage: m <addr> [len]");
                continue;
            }
            const auto addr = parse_hex(a1);
            if (!addr)
            {
                std::println("Invalid address: {}", a1);
                continue;
            }
            m68k::u32 len = 64U;
            std::string a2;
            if (iss >> a2)
            {
                const auto v = parse_dec(a2);
                if (!v)
                {
                    std::println("Invalid length: {}", a2);
                    continue;
                }
                len = static_cast<m68k::u32>(*v);
            }
            dump_memory(bus, *addr, len);
        }
        else if (cmd == "pc")
        {
            std::string a1;
            if (!(iss >> a1))
            {
                std::println("PC={:06X}", cpu.regs().pc);
                continue;
            }
            const auto addr = parse_hex(a1);
            if (!addr)
            {
                std::println("Invalid address: {}", a1);
                continue;
            }
            cpu.regs().pc = m68k::mask_addr24(*addr);
            disasm_cursor = cpu.regs().pc;
            const auto d = m68k::disassemble(bus, cpu.regs().pc);
            std::println("{:06X}: {}", cpu.regs().pc, d.text);
        }
        else if (cmd == "reset")
        {
            cpu.reset();
            disasm_cursor = cpu.regs().pc;
            std::println("CPU reset.");
            dump_registers(cpu);
        }
        else if (cmd == "map")
        {
            for (const auto& reg : bus.memory_map())
            {
                std::println(
                    "  {:06X}-{:06X}  {:>8} bytes  [{:<4}]  {}",
                    reg.start,
                    reg.end,
                    reg.size,
                    reg.kind,
                    reg.name);
            }
        }
        else
        {
            std::println("Unknown command '{}'. Type 'h' for help.", cmd);
        }
    }
}
} // namespace

int main(int argc, char* argv[])
{
    std::optional<std::filesystem::path> bin_path;
    std::optional<std::filesystem::path> srec_path;
    std::optional<std::filesystem::path> rom_path;
    std::optional<std::filesystem::path> boot_rom_path;
    m68k::u32 load_addr = 0U;
    m68k::u32 rom_base = 0x00E0'0000U;
    m68k::u32 ram_size = m68k::FlatMemoryBus::DefaultRamSize;
    std::optional<m68k::u32> pc_override;
    std::optional<m68k::u32> sp_override;
    bool run_mode = false;
    bool trace = false;
    m68k::u64 max_cycles = 10'000'000ULL;

    for (int i = 1; i < argc; ++i)
    {
        const std::string_view arg = argv[i];
        if (arg == "--help" || arg == "-h")
        {
            print_usage();
            return 0;
        }
        else if (arg == "--bin" && i + 1 < argc)
        {
            bin_path = argv[++i];
        }
        else if (arg == "--load" && i + 1 < argc)
        {
            const auto v = parse_hex(argv[++i]);
            if (!v)
            {
                std::println(stderr, "Invalid --load hex value");
                return 1;
            }
            load_addr = m68k::mask_addr24(*v);
        }
        else if (arg == "--srec" && i + 1 < argc)
        {
            srec_path = argv[++i];
        }
        else if (arg == "--rom" && i + 1 < argc)
        {
            rom_path = argv[++i];
        }
        else if (arg == "--boot-rom" && i + 1 < argc)
        {
            boot_rom_path = argv[++i];
        }
        else if (arg == "--rom-base" && i + 1 < argc)
        {
            const auto v = parse_hex(argv[++i]);
            if (!v)
            {
                std::println(stderr, "Invalid --rom-base hex value");
                return 1;
            }
            rom_base = m68k::mask_addr24(*v);
        }
        else if (arg == "--ram" && i + 1 < argc)
        {
            const auto v = parse_dec(argv[++i]);
            if (!v || *v == 0U || *v > m68k::FlatMemoryBus::MaxAddressSpace)
            {
                std::println(stderr, "Invalid --ram size (1..{})", m68k::FlatMemoryBus::MaxAddressSpace);
                return 1;
            }
            ram_size = static_cast<m68k::u32>(*v);
        }
        else if (arg == "--pc" && i + 1 < argc)
        {
            const auto v = parse_hex(argv[++i]);
            if (!v)
            {
                std::println(stderr, "Invalid --pc hex value");
                return 1;
            }
            pc_override = m68k::mask_addr24(*v);
        }
        else if (arg == "--sp" && i + 1 < argc)
        {
            const auto v = parse_hex(argv[++i]);
            if (!v)
            {
                std::println(stderr, "Invalid --sp hex value");
                return 1;
            }
            sp_override = *v;
        }
        else if (arg == "--run")
        {
            run_mode = true;
        }
        else if (arg == "--trace")
        {
            trace = true;
        }
        else if (arg == "--max-cycles" && i + 1 < argc)
        {
            const auto v = parse_dec(argv[++i]);
            if (!v)
            {
                std::println(stderr, "Invalid --max-cycles value");
                return 1;
            }
            max_cycles = *v;
        }
        else
        {
            std::println(stderr, "Unknown or unexpected argument: {}", arg);
            print_usage();
            return 1;
        }
    }

    m68k::FlatMemoryBus bus(ram_size, true);
    bus.set_uart_output([](char ch)
    {
        std::putchar(static_cast<unsigned char>(ch));
        std::fflush(stdout);
    });

    if (rom_path)
    {
        const auto res = bus.mount_rom_file(rom_base, *rom_path);
        if (!res)
        {
            std::println(stderr, "Error: {}", res.error());
            return 1;
        }
        std::println("Mounted ROM '{}' ({} bytes) at {:06X}", rom_path->string(), *res, rom_base);
    }

    if (boot_rom_path)
    {
        const auto res = bus.mount_boot_rom_file(rom_base, *boot_rom_path);
        if (!res)
        {
            std::println(stderr, "Error: {}", res.error());
            return 1;
        }
        std::println("Mounted Boot ROM '{}' ({} bytes) at {:06X}", boot_rom_path->string(), *res, rom_base);
    }

    if (bin_path)
    {
        const auto res = bus.load_binary_file(*bin_path, load_addr);
        if (!res)
        {
            std::println(stderr, "Error: {}", res.error());
            return 1;
        }
        std::println("Loaded binary '{}' ({} bytes) at {:06X}", bin_path->string(), *res, load_addr);
    }

    std::optional<m68k::u32> srec_entry;
    if (srec_path)
    {
        const auto res = bus.load_srec_file(*srec_path);
        if (!res)
        {
            std::println(stderr, "Error: {}", res.error());
            return 1;
        }
        srec_entry = *res;
        std::println("Loaded S-Record '{}' (entry={:06X})", srec_path->string(), *res);
    }

    m68k::Cpu cpu(bus);
    if (srec_entry && !pc_override && (cpu.regs().pc == 0U || *srec_entry != 0U))
    {
        cpu.regs().pc = m68k::mask_addr24(*srec_entry);
    }
    if (pc_override)
    {
        cpu.regs().pc = *pc_override;
    }
    if (sp_override)
    {
        cpu.regs().ssp = *sp_override;
        cpu.regs().a[7] = *sp_override;
    }
    else if (cpu.regs().a[7] == 0U)
    {
        const m68k::u32 default_sp = std::min<m68k::u32>(0x00080000U, bus.ram_size());
        cpu.regs().ssp = default_sp;
        cpu.regs().a[7] = default_sp;
    }

    if (run_mode)
    {
        if (trace)
        {
            while (!cpu.is_halted() && !cpu.is_stopped() && cpu.total_cycles() < max_cycles)
            {
                const auto d = m68k::disassemble(bus, cpu.regs().pc);
                std::println("[{:06X}] {}", cpu.regs().pc, d.text);
                cpu.step();
            }
        }
        else if (cpu.total_cycles() < max_cycles)
        {
            cpu.run_cycles(max_cycles - cpu.total_cycles());
        }

        const auto& r = cpu.regs();
        std::println(
            "\nExecution finished ({}): PC={:06X} D0={:08X} D1={:08X} Cycles={}",
            cpu.is_halted() ? "HALTED" : (cpu.is_stopped() ? "STOPPED" : "CYCLE_LIMIT"),
            r.pc,
            r.d[0],
            r.d[1],
            cpu.total_cycles());
        return cpu.is_halted() ? 1 : 0;
    }

    run_monitor(cpu, bus, trace);
    return 0;
}
