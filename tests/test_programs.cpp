#include "m68k/bus.hpp"
#include "m68k/cpu.hpp"
#include "test_harness.hpp"

#include <array>
#include <string>
#include <vector>

M68K_TEST(RecursiveFactorialProgram)
{
    // Compute fact(7) = 5040 recursively using LINK/UNLK, BSR.S, MULU.W, RTS.
    // Input: D0 = n. Output: D0 = n!
    m68k::FlatMemoryBus bus;
    bus.write_be32(0x000000U, 0x00080000U);
    bus.write_be32(0x000004U, 0x00001000U);

    static constexpr std::array<m68k::u16, 20> kProg = {
        // main at 0x1000:
        0x7007U,          // 1000: MOVEQ #7, D0
        0x6104U,          // 1002: BSR.S fact (1004 + 4 = 1008)
        0x4E72U, 0x2700U, // 1004: STOP #$2700
        // fact at 0x1008:
        0x4E56U, 0x0000U, // 1008: LINK A6, #0
        0x0C40U, 0x0001U, // 100C: CMPI.W #1, D0
        0x6E06U,          // 1010: BGT.S recurse (1012 + 6 = 1018)
        0x7001U,          // 1012: MOVEQ #1, D0
        0x4E5EU,          // 1014: UNLK A6
        0x4E75U,          // 1016: RTS
        // recurse at 0x1018:
        0x3F00U,          // 1018: MOVE.W D0, -(A7)
        0x5340U,          // 101A: SUBQ.W #1, D0
        0x61EAU,          // 101C: BSR.S fact (101E - 22 = 1008; -22 = 0xEA)
        0xC0DFU,          // 101E: MULU.W (A7)+, D0
        0x4E5EU,          // 1020: UNLK A6
        0x4E75U           // 1022: RTS
    };

    m68k::u32 addr = 0x1000U;
    for (m68k::u16 w : kProg)
    {
        bus.write_be16(addr, w);
        addr += 2U;
    }

    m68k::Cpu cpu(bus);
    cpu.run_instructions(200U);

    EXPECT_TRUE(cpu.is_stopped());
    EXPECT_EQ(cpu.regs().d[0], 5040U);
    EXPECT_EQ(cpu.regs().a[7], 0x00080000U);
}

M68K_TEST(BubbleSortProgram)
{
    // Sort 6 unsigned 16-bit words at 0x2000 using DBRA loops
    m68k::FlatMemoryBus bus;
    bus.write_be32(0x000000U, 0x00080000U);
    bus.write_be32(0x000004U, 0x00001000U);

    static constexpr std::array<m68k::u16, 6> kInput = {42U, 7U, 99U, 1U, 15U, 8U};
    for (m68k::u32 i = 0U; i < kInput.size(); ++i)
    {
        bus.write_be16(0x2000U + i * 2U, kInput[i]);
    }

    // D7 = outer count (n-2 = 4)
    // outer:
    //   LEA $2000.W, A0
    //   MOVE.W D7, D6
    // inner:
    //   MOVE.W (A0)+, D0
    //   CMP.W (A0), D0
    //   BLS.S no_swap
    //   MOVE.W (A0), -2(A0)
    //   MOVE.W D0, (A0)
    // no_swap:
    //   DBRA D6, inner
    //   DBRA D7, outer
    //   STOP #$2700
    static constexpr std::array<m68k::u16, 17> kSort = {
        0x7E04U,          // 1000: MOVEQ #4, D7
        0x41F8U, 0x2000U, // 1002: LEA $2000.W, A0 (outer)
        0x3C07U,          // 1006: MOVE.W D7, D6
        0x3018U,          // 1008: MOVE.W (A0)+, D0 (inner)
        0xB050U,          // 100A: CMP.W (A0), D0
        0x6306U,          // 100C: BLS.S +6 -> 100E + 6 = 1014
        0x3150U, 0xFFFEU, // 100E: MOVE.W (A0), -2(A0)
        0x3080U,          // 1012: MOVE.W D0, (A0)
        0x51CEU, 0xFFF2U, // 1014: DBRA D6, inner (1016 - 14 = 1008; -14 = 0xFFF2)
        0x51CFU, 0xFFE8U, // 1018: DBRA D7, outer (101A - 24 = 1002; -24 = 0xFFE8)
        0x4E72U, 0x2700U  // 101C: STOP #$2700
    };

    m68k::u32 addr = 0x1000U;
    for (m68k::u16 w : kSort)
    {
        bus.write_be16(addr, w);
        addr += 2U;
    }

    m68k::Cpu cpu(bus);
    cpu.run_instructions(500U);

    EXPECT_TRUE(cpu.is_stopped());
    static constexpr std::array<m68k::u16, 6> kExpected = {1U, 7U, 8U, 15U, 42U, 99U};
    for (m68k::u32 i = 0U; i < kExpected.size(); ++i)
    {
        EXPECT_EQ(bus.read16(0x2000U + i * 2U), kExpected[i]);
    }
}

M68K_TEST(UartTrapAndIrqIntegration)
{
    m68k::FlatMemoryBus bus;
    std::string output;
    bus.set_uart_output([&](char ch)
    {
        output.push_back(ch);
    });

    bus.write_be32(0x000000U, 0x00080000U);
    bus.write_be32(0x000004U, 0x00001000U);
    bus.write_be32(m68k::vec::TrapBase * 4U, 0x00002000U); // TRAP #0 = print zero-terminated string at A0
    bus.write_be32((m68k::vec::AutovectorBase + 2U) * 4U, 0x00002100U); // Level 2 IRQ

    // Main program:
    //   MOVE.W #$2000, SR (enable IRQs)
    //   LEA $3000.W, A0
    //   TRAP #0
    //   STOP #$2000
    //   BRA.S -4? No, after IRQ wakes STOP, print '!' and STOP #$2700
    static constexpr std::array<m68k::u16, 13> kMain = {
        0x46FCU, 0x2000U, // MOVE.W #$2000, SR
        0x41F8U, 0x3000U, // LEA $3000.W, A0
        0x4E40U,          // TRAP #0
        0x4E72U, 0x2000U, // STOP #$2000
        0x13FCU, 0x0021U, 0x00FFU, 0x0000U, // MOVE.B #'!', $00FF0000.L
        0x4E72U, 0x2700U  // STOP #$2700
    };

    // TRAP #0 handler at 0x2000: prints (A0)+ until 0, then RTE
    static constexpr std::array<m68k::u16, 9> kTrap0 = {
        0x227CU, 0x00FFU, 0x0000U, // MOVEA.L #$00FF0000, A1
        0x1018U,                   // loop: MOVE.B (A0)+, D0
        0x6704U,                   // BEQ.S +4 -> RTE
        0x1280U,                   // MOVE.B D0, (A1)
        0x60F8U,                   // BRA.S loop
        0x4E73U                    // RTE
    };

    // IRQ 2 handler at 0x2100: prints '*', clears IRQ? (caller clears), RTE
    static constexpr std::array<m68k::u16, 6> kIrq2 = {
        0x13FCU, 0x002AU, 0x00FFU, 0x0000U, // MOVE.B #'*', $00FF0000.L
        0x4E73U                             // RTE
    };

    m68k::u32 addr = 0x1000U;
    for (m68k::u16 w : kMain)
    {
        bus.write_be16(addr, w);
        addr += 2U;
    }
    addr = 0x2000U;
    for (m68k::u16 w : kTrap0)
    {
        bus.write_be16(addr, w);
        addr += 2U;
    }
    addr = 0x2100U;
    for (m68k::u16 w : kIrq2)
    {
        bus.write_be16(addr, w);
        addr += 2U;
    }

    const std::string msg = "OK";
    std::vector<m68k::u8> msg_bytes(msg.begin(), msg.end());
    msg_bytes.push_back(0U);
    bus.load_binary(msg_bytes, 0x3000U);

    m68k::Cpu cpu(bus);
    cpu.run_instructions(50U);
    EXPECT_TRUE(cpu.is_stopped());
    EXPECT_EQ(output, std::string("OK"));

    // Assert level 2 IRQ, step into handler, deassert IRQ, run to final STOP
    cpu.set_irq(2U);
    cpu.step();
    cpu.set_irq(0U);
    cpu.run_instructions(20U);

    EXPECT_TRUE(cpu.is_stopped());
    EXPECT_EQ(output, std::string("OK*!"));
}
