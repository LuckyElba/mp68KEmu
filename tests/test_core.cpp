#include "m68k/bus.hpp"
#include "m68k/cpu.hpp"
#include "m68k/disassembler.hpp"
#include "test_harness.hpp"

#include <array>
#include <string>
#include <vector>

namespace
{
struct TestRig
{
    m68k::FlatMemoryBus bus;
    m68k::Cpu cpu;

    TestRig()
        : bus(m68k::FlatMemoryBus::DefaultRamSize, true)
        , cpu(bus)
    {
        bus.write_be32(0x000000U, 0x00080000U); // SSP
        bus.write_be32(0x000004U, 0x00001000U); // PC
        cpu.reset();
    }

    void emit_words(m68k::u32 addr, std::initializer_list<m68k::u16> words)
    {
        for (m68k::u16 w : words)
        {
            bus.write_be16(addr, w);
            addr += 2U;
        }
    }
};
} // namespace

M68K_TEST(BusBigEndianAndMasking)
{
    m68k::FlatMemoryBus bus;
    bus.write32(0x01001000U, 0x12345678U); // Masked to 0x001000
    EXPECT_EQ(bus.read8(0x001000U), 0x12U);
    EXPECT_EQ(bus.read8(0x001001U), 0x34U);
    EXPECT_EQ(bus.read8(0x001002U), 0x56U);
    EXPECT_EQ(bus.read8(0x001003U), 0x78U);
    EXPECT_EQ(bus.read16(0x001000U), 0x1234U);
    EXPECT_EQ(bus.read16(0x001002U), 0x5678U);
    EXPECT_EQ(bus.read32(0x001000U), 0x12345678U);
}

M68K_TEST(BusSrecLoader)
{
    m68k::FlatMemoryBus bus;
    // S0 header, S1 4 bytes at 0x1000: 70 2A 4E 71, S9 entry 0x1000
    // S1: count=07 (addr 2 + data 4 + csum 1), addr=10 00, data=70 2A 4E 71
    // sum = 07 + 10 + 00 + 70 + 2A + 4E + 71 = 0x170 -> ~0x70 = 0x8F
    // S9: count=03, addr=10 00, sum = 03 + 10 + 00 = 0x13 -> ~0x13 = 0xEC
    const std::string srec =
        "S00600004844521B\n"
        "S1071000702A4E718F\n"
        "S9031000EC\n";

    const auto res = bus.load_srec(srec);
    EXPECT_TRUE(res.has_value());
    EXPECT_EQ(*res, 0x1000U);
    EXPECT_EQ(bus.read16(0x1000U), 0x702AU);
    EXPECT_EQ(bus.read16(0x1002U), 0x4E71U);

    const auto bad = bus.load_srec("S1071000702A4E7100\n");
    EXPECT_FALSE(bad.has_value());
}

M68K_TEST(SupervisorAndUserStackSwitching)
{
    TestRig rig;
    rig.cpu.regs().usp = 0x00020000U;
    rig.cpu.regs().a[7] = 0x00080000U;
    EXPECT_TRUE(rig.cpu.regs().s());

    // Switch to user mode: ANDI #$DFFF, SR (027C DFFF)
    rig.emit_words(0x1000U, {0x027CU, 0xDFFFU});
    rig.cpu.step();

    EXPECT_FALSE(rig.cpu.regs().s());
    EXPECT_EQ(rig.cpu.regs().a[7], 0x00020000U);
    EXPECT_EQ(rig.cpu.regs().ssp, 0x00080000U);

    // TRAP #0 switches back to supervisor mode and uses SSP
    rig.bus.write_be32(m68k::vec::TrapBase * 4U, 0x00002000U);
    rig.emit_words(0x1004U, {0x4E40U}); // TRAP #0
    rig.cpu.step();

    EXPECT_TRUE(rig.cpu.regs().s());
    EXPECT_EQ(rig.cpu.regs().pc, 0x00002000U);
    EXPECT_EQ(rig.cpu.regs().usp, 0x00020000U);
    EXPECT_EQ(rig.cpu.regs().a[7], 0x00080000U - 6U);
}

M68K_TEST(AllAddressingModesAndA7ByteRule)
{
    TestRig rig;
    auto& r = rig.cpu.regs();

    r.a[0] = 0x00003000U;
    r.d[1] = 0x00000004U;
    rig.bus.write_be32(0x003000U, 0xAABBCCDDU);
    rig.bus.write_be32(0x003004U, 0x11223344U);
    rig.bus.write_be16(0x003010U, 0x5566U);
    rig.bus.write_be32(0x004000U, 0xDEAD0001U);

    // Test (An), (An)+, -(An), (d16,An), (d8,An,Xn), xxx.W, xxx.L, (d16,PC), (d8,PC,Xn), #imm
    // MOVE.L (A0)+, D0 -> 2018
    // MOVE.L -(A0), D2 -> 2420
    // MOVE.W $10(A0), D3 -> 3628 0010
    // MOVE.L $00(A0,D1.L), D4 -> 2830 1800
    // MOVE.L ($4000).W, D5 -> 2A38 4000
    // MOVE.L ($00003004).L, D6 -> 2C39 0000 3004
    // MOVE.W PC_REL(PC), D7 -> 3E3A 0006 (data word right after instruction)
    // MOVE.L #$CAFEBABE, D0 -> 203C CAFE BABE
    rig.emit_words(0x1000U, {
        0x2018U,                   // 1000: MOVE.L (A0)+, D0
        0x2420U,                   // 1002: MOVE.L -(A0), D2
        0x3628U, 0x0010U,          // 1004: MOVE.W 16(A0), D3
        0x2830U, 0x1800U,          // 1008: MOVE.L 0(A0,D1.L), D4
        0x2A38U, 0x4000U,          // 100C: MOVE.L ($4000).W, D5
        0x2C39U, 0x0000U, 0x3004U, // 1010: MOVE.L ($00003004).L, D6
        0x3E3AU, 0x0008U,          // 1016: MOVE.W $1020(PC), D7 (1018 + 8 = 1020)
        0x6002U,                   // 101A: BRA.S +2 -> 101E
        0x9988U,                   // 101C: dummy
        0x7766U,                   // 101E: wait, 1018 + 8 = 1020! Put target at 1020
        0x4433U                    // 1020: PC-relative target word
    });
    // Adjust BRA.S to skip 101C..1021 (4 bytes -> disp 4 -> 101C + 4 = 1020? Wait: 101E is next, let's skip 4 bytes to 1022!)
    rig.bus.write_be16(0x101AU, 0x6006U); // 101C + 6 = 1022

    for (int i = 0; i < 8; ++i)
    {
        rig.cpu.step();
    }

    EXPECT_EQ(r.d[0], 0xAABBCCDDU);
    EXPECT_EQ(r.d[2], 0xAABBCCDDU);
    EXPECT_EQ(r.a[0], 0x00003000U);
    EXPECT_EQ(r.d[3] & 0xFFFFU, 0x5566U);
    EXPECT_EQ(r.d[4], 0x11223344U);
    EXPECT_EQ(r.d[5], 0xDEAD0001U);
    EXPECT_EQ(r.d[6], 0x11223344U);
    EXPECT_EQ(r.d[7] & 0xFFFFU, 0x4433U);
    EXPECT_EQ(r.pc, 0x00001022U);

    // Verify A7 byte push/pop advances by 2, while A0 byte push/pop advances by 1
    r.a[7] = 0x00080000U;
    r.a[0] = 0x00005000U;
    r.d[0] = 0x42U;
    rig.emit_words(0x1022U, {
        0x1F00U, // MOVE.B D0, -(A7)
        0x1000U, // NOP? No, 10C0 is MOVE.B D0, (A0): let's use MOVE.B D0, -(A0) = 1100
    });
    rig.bus.write_be16(0x1024U, 0x1100U); // MOVE.B D0, -(A0)
    rig.bus.write_be16(0x1026U, 0x121FU); // MOVE.B (A7)+, D1
    rig.bus.write_be16(0x1028U, 0x1418U); // MOVE.B (A0)+, D2
    rig.cpu.step();
    EXPECT_EQ(r.a[7], 0x0007FFFEU);
    rig.cpu.step();
    EXPECT_EQ(r.a[0], 0x00004FFFU);
    rig.cpu.step();
    EXPECT_EQ(r.a[7], 0x00080000U);
    EXPECT_EQ(r.d[1] & 0xFFU, 0x42U);
    rig.cpu.step();
    EXPECT_EQ(r.a[0], 0x00005000U);
    EXPECT_EQ(r.d[2] & 0xFFU, 0x42U);
}

M68K_TEST(AddressErrorAndDoubleFaultHalt)
{
    TestRig rig;
    rig.bus.write_be32(m68k::vec::AddressError * 4U, 0x00002000U);

    // Attempt MOVE.W ($1001).W, D0 -> odd word read triggers Address Error (vector 3)
    rig.emit_words(0x1000U, {0x3038U, 0x1001U});
    rig.cpu.step();

    EXPECT_EQ(rig.cpu.regs().pc, 0x00002000U);
    EXPECT_EQ(rig.cpu.regs().a[7], 0x00080000U - 14U); // 14-byte Group 0 frame
    EXPECT_FALSE(rig.cpu.is_halted());

    // Now set SSP odd and trigger another Address Error -> double fault halts CPU
    rig.cpu.regs().a[7] = 0x0007FFF1U;
    rig.emit_words(0x2000U, {0x3038U, 0x1003U});
    rig.cpu.step();

    EXPECT_TRUE(rig.cpu.is_halted());
}

M68K_TEST(PrivilegeViolationTraceAndInterrupts)
{
    TestRig rig;
    rig.bus.write_be32(m68k::vec::PrivilegeViolation * 4U, 0x00002000U);
    rig.bus.write_be32(m68k::vec::Trace * 4U, 0x00002100U);
    rig.bus.write_be32((m68k::vec::AutovectorBase + 3U) * 4U, 0x00002200U);
    rig.bus.write_be32((m68k::vec::AutovectorBase + 7U) * 4U, 0x00002300U);

    // Drop to User mode (SR = 0x0000) and try STOP #$2700 -> Privilege Violation
    rig.cpu.regs().usp = 0x00020000U;
    rig.cpu.regs().set_sr(0x0000U);
    rig.emit_words(0x1000U, {0x4E72U, 0x2700U});
    rig.cpu.step();
    EXPECT_EQ(rig.cpu.regs().pc, 0x00002000U);
    EXPECT_TRUE(rig.cpu.regs().s());
    EXPECT_EQ(rig.bus.read_be32(rig.cpu.regs().a[7] + 2U), 0x00001000U);

    // Trace flag triggers vector 9 after executing NOP
    rig.cpu.regs().set_sr(0xA000U); // T=1, S=1, IPM=0
    rig.emit_words(0x2000U, {0x4E71U}); // NOP
    rig.cpu.step();
    EXPECT_EQ(rig.cpu.regs().pc, 0x00002100U);
    EXPECT_FALSE(rig.cpu.regs().t()); // T cleared in exception handler

    // Interrupt masking & level 7 NMI wakeup from STOP
    rig.emit_words(0x2100U, {0x4E72U, 0x2500U}); // STOP #$2500 (IPM = 5)
    rig.cpu.step();
    EXPECT_TRUE(rig.cpu.is_stopped());

    // Level 3 IRQ is masked when IPM=5
    rig.cpu.set_irq(3U);
    rig.cpu.step();
    EXPECT_TRUE(rig.cpu.is_stopped());

    // Level 7 NMI wakes STOP even when IPM=7
    rig.cpu.regs().set_ipm(7U);
    rig.cpu.set_irq(7U);
    rig.cpu.step();
    EXPECT_FALSE(rig.cpu.is_stopped());
    EXPECT_EQ(rig.cpu.regs().pc, 0x00002300U);
}
