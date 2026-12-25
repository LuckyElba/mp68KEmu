#include "m68k/bus.hpp"
#include "m68k/cpu.hpp"
#include "m68k/disassembler.hpp"
#include "test_harness.hpp"

#include <initializer_list>

namespace
{
struct OpRig
{
    m68k::FlatMemoryBus bus;
    m68k::Cpu cpu;

    OpRig()
        : cpu(bus)
    {
        bus.write_be32(0x000000U, 0x00080000U);
        bus.write_be32(0x000004U, 0x00001000U);
        cpu.reset();
    }

    void run_seq(std::initializer_list<m68k::u16> words, m68k::u32 count = 1U)
    {
        m68k::u32 addr = 0x1000U;
        for (m68k::u16 w : words)
        {
            bus.write_be16(addr, w);
            addr += 2U;
        }
        cpu.regs().pc = 0x1000U;
        cpu.run_instructions(count);
    }
};
} // namespace

M68K_TEST(DataMovementOps)
{
    OpRig rig;
    auto& r = rig.cpu.regs();

    // MOVEQ sign extension
    rig.run_seq({0x70FFU}); // MOVEQ #-1, D0
    EXPECT_EQ(r.d[0], 0xFFFF'FFFFU);
    EXPECT_TRUE(r.n());
    EXPECT_FALSE(r.z());

    // MOVEA.W sign extension, no flags modified
    r.set_sr(0x2704U); // Z=1
    rig.run_seq({0x307CU, 0x8004U}); // MOVEA.W #$8004, A0
    EXPECT_EQ(r.a[0], 0xFFFF'8004U);
    EXPECT_TRUE(r.z());

    // MOVEM.L reg->mem with -(A7) including A7 itself, then mem->reg with (A7)+
    r.d[0] = 0x11111111U;
    r.d[1] = 0x22222222U;
    r.a[0] = 0x33333333U;
    r.a[7] = 0x00080000U;
    // MOVEM.L D0-D1/A0/A7, -(A7): reversed mask -> bit 0=A7, bit 7=A0, bit 14=D1, bit 15=D0 => 0xC081
    rig.run_seq({0x48E7U, 0xC081U});
    EXPECT_EQ(r.a[7], 0x0007FFF0U);
    EXPECT_EQ(rig.bus.read_be32(0x0007FFF0U), 0x11111111U); // D0
    EXPECT_EQ(rig.bus.read_be32(0x0007FFF4U), 0x22222222U); // D1
    EXPECT_EQ(rig.bus.read_be32(0x0007FFF8U), 0x33333333U); // A0
    EXPECT_EQ(rig.bus.read_be32(0x0007FFFCU), 0x00080000U); // Initial A7!

    r.d[0] = 0U;
    r.d[1] = 0U;
    r.a[0] = 0U;
    // MOVEM.L (A7)+, D0-D1/A0 -> normal mask bit0=D0, bit1=D1, bit8=A0 => 0x0103
    rig.run_seq({0x4CDFU, 0x0103U});
    EXPECT_EQ(r.d[0], 0x11111111U);
    EXPECT_EQ(r.d[1], 0x22222222U);
    EXPECT_EQ(r.a[0], 0x33333333U);
    EXPECT_EQ(r.a[7], 0x0007FFFCU);

    // MOVEP.L D0, 0(A0) -> 01C8 0000
    r.a[0] = 0x00004001U; // odd address valid for MOVEP!
    r.d[0] = 0xAABBCCDDU;
    rig.run_seq({0x01C8U, 0x0000U});
    EXPECT_EQ(rig.bus.read8(0x4001U), 0xAAU);
    EXPECT_EQ(rig.bus.read8(0x4003U), 0xBBU);
    EXPECT_EQ(rig.bus.read8(0x4005U), 0xCCU);
    EXPECT_EQ(rig.bus.read8(0x4007U), 0xDDU);

    // EXG & SWAP & LEA & PEA & LINK/UNLK
    r.d[2] = 0x12345678U;
    rig.run_seq({0x4842U}); // SWAP D2
    EXPECT_EQ(r.d[2], 0x56781234U);

    r.a[1] = 0xCAFE0000U;
    rig.run_seq({0xC589U}); // EXG D2, A1
    EXPECT_EQ(r.d[2], 0xCAFE0000U);
    EXPECT_EQ(r.a[1], 0x56781234U);

    r.a[6] = 0x11223344U;
    r.a[7] = 0x00080000U;
    rig.run_seq({0x4E56U, 0xFFF8U, 0x4E5EU}, 2U); // LINK A6, #-8; UNLK A6
    EXPECT_EQ(r.a[6], 0x11223344U);
    EXPECT_EQ(r.a[7], 0x00080000U);

    // 32-bit LEA / PEA effective addresses must not be truncated to 24 bits
    r.a[7] = 0x00080000U;
    rig.run_seq({0x4878U, 0xFFFFU}); // PEA (-1).W
    EXPECT_EQ(r.a[7], 0x0007FFFCU);
    EXPECT_EQ(rig.bus.read32(r.a[7]), 0xFFFFFFFFU);

    rig.run_seq({0x4879U, 0x8000U, 0x03E9U}); // PEA $800003E9.L
    EXPECT_EQ(r.a[7], 0x0007FFF8U);
    EXPECT_EQ(rig.bus.read32(r.a[7]), 0x800003E9U);

    rig.run_seq({0x41F8U, 0xFFFFU}); // LEA (-1).W, A0
    EXPECT_EQ(r.a[0], 0xFFFFFFFFU);

    r.a[0] = 0x00000000U;
    rig.run_seq({0x43E8U, 0xFFFCU}); // LEA (-4, A0), A1
    EXPECT_EQ(r.a[1], 0xFFFFFFFCU);

    r.a[0] = 0x80000000U;
    r.d[0] = 0x00000100U;
    rig.run_seq({0x45F0U, 0x0800U}); // LEA (0, A0, D0.L), A2
    EXPECT_EQ(r.a[2], 0x80000100U);
}

M68K_TEST(ArithmeticAndBcdOps)
{
    OpRig rig;
    auto& r = rig.cpu.regs();

    // ADD.B overflow & carry
    r.d[0] = 0x7FU;
    r.d[1] = 0x01U;
    rig.run_seq({0xD200U}); // ADD.B D0, D1
    EXPECT_EQ(r.d[1] & 0xFFU, 0x80U);
    EXPECT_TRUE(r.n());
    EXPECT_TRUE(r.v());
    EXPECT_FALSE(r.c());

    // ADDX sticky Z
    r.set_sr(0x2714U); // X=1, Z=1
    r.d[0] = 0x00U;
    r.d[1] = 0xFFU;
    rig.run_seq({0xD300U}); // ADDX.B D0, D1 -> 0xFF + 0 + 1 = 0x00 (Z stays 1!)
    EXPECT_EQ(r.d[1] & 0xFFU, 0x00U);
    EXPECT_TRUE(r.z());
    EXPECT_TRUE(r.c());
    EXPECT_TRUE(r.x());

    r.set_sr(0x2704U); // X=0, Z=1
    r.d[0] = 0x01U;
    r.d[1] = 0x01U;
    rig.run_seq({0xD300U}); // ADDX.B -> 2, Z cleared
    EXPECT_FALSE(r.z());

    // MULU & MULS
    r.d[0] = 0xFFFFU;
    r.d[1] = 0x0002U;
    rig.run_seq({0xC0C1U}); // MULU D1, D0
    EXPECT_EQ(r.d[0], 0x0001FFFEU);

    r.d[0] = 0xFFFFU; // -1
    r.d[1] = 0xFFFEU; // -2
    rig.run_seq({0xC1C1U}); // MULS D1, D0
    EXPECT_EQ(r.d[0], 2U);

    // DIVS negative remainder sign rule (-7 / 3 = q -2, r -1)
    r.d[0] = static_cast<m68k::u32>(-7);
    r.d[1] = 3U;
    rig.run_seq({0x81C1U}); // DIVS D1, D0
    EXPECT_EQ(static_cast<m68k::i16>(r.d[0] & 0xFFFFU), -2);
    EXPECT_EQ(static_cast<m68k::i16>((r.d[0] >> 16U) & 0xFFFFU), -1);

    // DIVU overflow leaves Dn unchanged and sets V
    r.d[0] = 0x00020000U;
    r.d[1] = 1U;
    rig.run_seq({0x80C1U}); // DIVU D1, D0
    EXPECT_TRUE(r.v());
    EXPECT_EQ(r.d[0], 0x00020000U);

    // DIVU by zero traps to vector 5
    rig.bus.write_be32(m68k::vec::ZeroDivide * 4U, 0x00003000U);
    r.d[1] = 0U;
    rig.run_seq({0x80C1U});
    EXPECT_EQ(r.pc, 0x00003000U);

    // ABCD: 58 + 47 = 105 -> 0x05, C=1, X=1
    r.set_sr(0x2704U); // Z=1, X=0
    r.d[0] = 0x47U;
    r.d[1] = 0x58U;
    rig.run_seq({0xC300U}); // ABCD D0, D1
    EXPECT_EQ(r.d[1] & 0xFFU, 0x05U);
    EXPECT_TRUE(r.c());
    EXPECT_TRUE(r.x());
    EXPECT_FALSE(r.z());

    // SBCD: 23 - 58 = 65 with borrow
    r.set_sr(0x2704U); // Z=1, X=0
    r.d[0] = 0x58U;
    r.d[1] = 0x23U;
    rig.run_seq({0x8300U}); // SBCD D0, D1
    EXPECT_EQ(r.d[1] & 0xFFU, 0x65U);
    EXPECT_TRUE(r.c());
    EXPECT_TRUE(r.x());

    // EXT.W & EXT.L
    r.d[0] = 0x00000080U;
    rig.run_seq({0x4880U, 0x48C0U}, 2U);
    EXPECT_EQ(r.d[0], 0xFFFF'FF80U);
}

M68K_TEST(LogicShiftBitAndBranchOps)
{
    OpRig rig;
    auto& r = rig.cpu.regs();

    // ASL.B #1 on 0x40 -> 0x80 sets V=1 because MSB changed!
    r.d[0] = 0x40U;
    rig.run_seq({0xE300U}); // ASL.B #1, D0
    EXPECT_EQ(r.d[0] & 0xFFU, 0x80U);
    EXPECT_TRUE(r.v());
    EXPECT_FALSE(r.c());

    // ROXL.B with count=0 copies X to C
    r.set_sr(0x2710U); // X=1, C=0
    r.d[1] = 0U; // count 0
    r.d[0] = 0x12U;
    rig.run_seq({0xE330U}); // ROXL.B D1, D0
    EXPECT_TRUE(r.c());
    EXPECT_TRUE(r.x());
    EXPECT_EQ(r.d[0] & 0xFFU, 0x12U);

    // BTST / BSET / BCLR / BCHG
    r.d[0] = 0U;
    rig.run_seq({0x08C0U, 0x0005U}); // BSET #5, D0
    EXPECT_EQ(r.d[0], 0x20U);
    EXPECT_TRUE(r.z()); // bit was 0 before BSET

    rig.run_seq({0x0840U, 0x0005U}); // BCHG #5, D0
    EXPECT_EQ(r.d[0], 0U);
    EXPECT_FALSE(r.z()); // bit was 1 before BCHG

    // Scc
    r.set_sr(0x2704U); // Z=1
    rig.run_seq({0x57C0U, 0x56C1U}, 2U); // SEQ D0; SNE D1
    EXPECT_EQ(r.d[0] & 0xFFU, 0xFFU);
    EXPECT_EQ(r.d[1] & 0xFFU, 0x00U);

    // Disassembler spot checks
    rig.bus.write_be16(0x5000U, 0x4E71U); // NOP
    rig.bus.write_be16(0x5002U, 0x70FFU); // MOVEQ #-1,D0
    const auto d1 = m68k::disassemble(rig.bus, 0x5000U);
    const auto d2 = m68k::disassemble(rig.bus, 0x5002U);
    EXPECT_EQ(d1.text, std::string("NOP"));
    EXPECT_EQ(d1.bytes, 2U);
    EXPECT_EQ(d2.text, std::string("MOVEQ #-1,D0"));
    EXPECT_EQ(d2.bytes, 2U);
}
