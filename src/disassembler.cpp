#include "m68k/disassembler.hpp"

#include <array>
#include <format>
#include <string>

namespace m68k
{
namespace
{
constexpr std::array<const char*, 16> kCcNames = {
    "T", "F", "HI", "LS", "CC", "CS", "NE", "EQ", "VC", "VS", "PL", "MI", "GE", "LT", "GT", "LE"
};

constexpr std::array<const char*, 16> kBccNames = {
    "RA", "SR", "HI", "LS", "CC", "CS", "NE", "EQ", "VC", "VS", "PL", "MI", "GE", "LT", "GT", "LE"
};

constexpr std::array<const char*, 4> kBitOpNames = {
    "BTST", "BCHG", "BCLR", "BSET"
};

constexpr std::array<const char*, 4> kShiftNames = {
    "AS", "LS", "ROX", "RO"
};

const char* size_suffix(Size s) noexcept
{
    switch (s)
    {
    case Size::Byte:
        return ".B";
    case Size::Word:
        return ".W";
    case Size::Long:
        return ".L";
    }
    return "";
}

std::string format_signed16(i16 val)
{
    if (val < 0)
    {
        return std::format("-${:X}", static_cast<u32>(-static_cast<i32>(val)));
    }
    return std::format("${:X}", static_cast<u32>(val));
}

std::string format_signed8(i8 val)
{
    if (val < 0)
    {
        return std::format("-${:X}", static_cast<u32>(-static_cast<i32>(val)));
    }
    return std::format("${:X}", static_cast<u32>(val));
}

std::string format_reg_list(u16 mask, bool reversed)
{
    std::string out;
    bool first = true;

    auto append_reg = [&](u32 idx)
    {
        if (!first)
        {
            out += '/';
        }
        first = false;
        if (idx < 8U)
        {
            out += std::format("D{}", idx);
        }
        else
        {
            out += std::format("A{}", idx - 8U);
        }
    };

    for (u32 i = 0; i < 16U; ++i)
    {
        const u32 bit = reversed ? (15U - i) : i;
        if ((mask & (1U << bit)) != 0U)
        {
            append_reg(i);
        }
    }

    return out.empty() ? std::string("NONE") : out;
}

class Reader
{
public:
    Reader(const Bus& bus, u32 pc)
        : bus_(bus)
        , start_pc_(mask_addr24(pc))
        , cur_pc_(mask_addr24(pc))
    {
    }

    u16 fetch16()
    {
        const u16 val = bus_.peek16(cur_pc_);
        cur_pc_ = mask_addr24(cur_pc_ + 2U);
        return val;
    }

    u32 fetch32()
    {
        const u32 hi = fetch16();
        const u32 lo = fetch16();
        return (hi << 16U) | lo;
    }

    u32 current_pc() const noexcept
    {
        return cur_pc_;
    }

    u32 bytes_read() const noexcept
    {
        return mask_addr24(cur_pc_ - start_pc_);
    }

    std::string format_ea(u8 mode, u8 reg, Size s)
    {
        switch (mode)
        {
        case 0U:
            return std::format("D{}", reg);
        case 1U:
            return std::format("A{}", reg);
        case 2U:
            return std::format("(A{})", reg);
        case 3U:
            return std::format("(A{})+", reg);
        case 4U:
            return std::format("-(A{})", reg);
        case 5U:
        {
            const i16 disp = static_cast<i16>(fetch16());
            return std::format("({},A{})", format_signed16(disp), reg);
        }
        case 6U:
        {
            const u16 ext = fetch16();
            const i8 disp = static_cast<i8>(ext & 0xFFU);
            const u8 xreg = static_cast<u8>((ext >> 12U) & 7U);
            const char xtype = ((ext & 0x8000U) != 0U) ? 'A' : 'D';
            const char* xsize = ((ext & 0x0800U) != 0U) ? ".L" : ".W";
            return std::format("({},A{},{}{}{})", format_signed8(disp), reg, xtype, xreg, xsize);
        }
        case 7U:
            switch (reg)
            {
            case 0U:
            {
                const u16 addr = fetch16();
                return std::format("${:04X}.W", addr);
            }
            case 1U:
            {
                const u32 addr = fetch32();
                return std::format("${:06X}.L", mask_addr24(addr));
            }
            case 2U:
            {
                const u32 base = cur_pc_;
                const i16 disp = static_cast<i16>(fetch16());
                const u32 target = mask_addr24(static_cast<u32>(static_cast<i32>(base) + disp));
                return std::format("${:06X}(PC)", target);
            }
            case 3U:
            {
                const u32 base = cur_pc_;
                const u16 ext = fetch16();
                const i8 disp = static_cast<i8>(ext & 0xFFU);
                const u8 xreg = static_cast<u8>((ext >> 12U) & 7U);
                const char xtype = ((ext & 0x8000U) != 0U) ? 'A' : 'D';
                const char* xsize = ((ext & 0x0800U) != 0U) ? ".L" : ".W";
                const u32 target = mask_addr24(static_cast<u32>(static_cast<i32>(base) + disp));
                return std::format("${:06X}(PC,{}{}{})", target, xtype, xreg, xsize);
            }
            case 4U:
                if (s == Size::Byte)
                {
                    return std::format("#${:02X}", fetch16() & 0xFFU);
                }
                if (s == Size::Word)
                {
                    return std::format("#${:04X}", fetch16());
                }
                return std::format("#${:08X}", fetch32());
            default:
                return "<invalid>";
            }
        default:
            return "<invalid>";
        }
    }

private:
    const Bus& bus_;
    u32 start_pc_;
    u32 cur_pc_;
};

std::string disasm_imm_val(Reader& r, Size s)
{
    if (s == Size::Byte)
    {
        return std::format("#${:02X}", r.fetch16() & 0xFFU);
    }
    if (s == Size::Word)
    {
        return std::format("#${:04X}", r.fetch16());
    }
    return std::format("#${:08X}", r.fetch32());
}

Size decode_sz(u8 sz) noexcept
{
    if (sz == 0U)
    {
        return Size::Byte;
    }
    if (sz == 1U)
    {
        return Size::Word;
    }
    return Size::Long;
}
} // namespace

DisasmResult disassemble(const Bus& bus, u32 pc)
{
    Reader r(bus, pc);
    const u16 op = r.fetch16();
    const u8 top = static_cast<u8>((op >> 12U) & 0xFU);
    const u8 ea_mode = static_cast<u8>((op >> 3U) & 7U);
    const u8 ea_reg = static_cast<u8>(op & 7U);
    const u8 reg_hi = static_cast<u8>((op >> 9U) & 7U);
    const u8 opmode = static_cast<u8>((op >> 6U) & 7U);
    const u8 sz = static_cast<u8>((op >> 6U) & 3U);

    std::string text;

    switch (top)
    {
    case 0x0U:
        if (op == 0x003CU)
        {
            text = std::format("ORI.B #${:02X},CCR", r.fetch16() & 0xFFU);
        }
        else if (op == 0x007CU)
        {
            text = std::format("ORI.W #${:04X},SR", r.fetch16());
        }
        else if (op == 0x023CU)
        {
            text = std::format("ANDI.B #${:02X},CCR", r.fetch16() & 0xFFU);
        }
        else if (op == 0x027CU)
        {
            text = std::format("ANDI.W #${:04X},SR", r.fetch16());
        }
        else if (op == 0x0A3CU)
        {
            text = std::format("EORI.B #${:02X},CCR", r.fetch16() & 0xFFU);
        }
        else if (op == 0x0A7CU)
        {
            text = std::format("EORI.W #${:04X},SR", r.fetch16());
        }
        else if ((op & 0xF138U) == 0x0108U)
        {
            const Size s = ((op & 0x0040U) != 0U) ? Size::Long : Size::Word;
            const i16 disp = static_cast<i16>(r.fetch16());
            if ((op & 0x0080U) != 0U)
            {
                text = std::format("MOVEP{} D{},({},A{})", size_suffix(s), reg_hi, format_signed16(disp), ea_reg);
            }
            else
            {
                text = std::format("MOVEP{} ({},A{}),D{}", size_suffix(s), format_signed16(disp), ea_reg, reg_hi);
            }
        }
        else if ((op & 0x0100U) == 0x0100U)
        {
            const u8 bit_op = static_cast<u8>((op >> 6U) & 3U);
            const Size bs = (ea_mode == 0U) ? Size::Long : Size::Byte;
            text = std::format("{} D{},{}", kBitOpNames[bit_op], reg_hi, r.format_ea(ea_mode, ea_reg, bs));
        }
        else if ((op & 0xFF00U) == 0x0800U)
        {
            const u8 bit_op = static_cast<u8>((op >> 6U) & 3U);
            const u8 bit_num = static_cast<u8>(r.fetch16() & 0xFFU);
            const Size bs = (ea_mode == 0U) ? Size::Long : Size::Byte;
            text = std::format("{} #{},{}", kBitOpNames[bit_op], bit_num, r.format_ea(ea_mode, ea_reg, bs));
        }
        else if (sz <= 2U)
        {
            const Size s = decode_sz(sz);
            const u16 base = op & 0xFF00U;
            const char* mnem = nullptr;
            if (base == 0x0000U)
            {
                mnem = "ORI";
            }
            else if (base == 0x0200U)
            {
                mnem = "ANDI";
            }
            else if (base == 0x0400U)
            {
                mnem = "SUBI";
            }
            else if (base == 0x0600U)
            {
                mnem = "ADDI";
            }
            else if (base == 0x0A00U)
            {
                mnem = "EORI";
            }
            else if (base == 0x0C00U)
            {
                mnem = "CMPI";
            }
            if (mnem != nullptr)
            {
                const std::string imm = disasm_imm_val(r, s);
                text = std::format("{}{} {},{}", mnem, size_suffix(s), imm, r.format_ea(ea_mode, ea_reg, s));
            }
        }
        break;

    case 0x1U:
    case 0x2U:
    case 0x3U:
    {
        const Size s = (top == 0x1U) ? Size::Byte : ((top == 0x3U) ? Size::Word : Size::Long);
        const u8 dst_mode = static_cast<u8>((op >> 6U) & 7U);
        const u8 dst_reg = reg_hi;
        const std::string src_str = r.format_ea(ea_mode, ea_reg, s);
        const std::string dst_str = r.format_ea(dst_mode, dst_reg, s);
        const char* mnem = (dst_mode == 1U) ? "MOVEA" : "MOVE";
        text = std::format("{}{} {},{}", mnem, size_suffix(s), src_str, dst_str);
        break;
    }

    case 0x4U:
        if (op == 0x4AFCU)
        {
            text = "ILLEGAL";
        }
        else if (op == 0x4E70U)
        {
            text = "RESET";
        }
        else if (op == 0x4E71U)
        {
            text = "NOP";
        }
        else if (op == 0x4E72U)
        {
            text = std::format("STOP #${:04X}", r.fetch16());
        }
        else if (op == 0x4E73U)
        {
            text = "RTE";
        }
        else if (op == 0x4E75U)
        {
            text = "RTS";
        }
        else if (op == 0x4E76U)
        {
            text = "TRAPV";
        }
        else if (op == 0x4E77U)
        {
            text = "RTR";
        }
        else if ((op & 0xFFF0U) == 0x4E40U)
        {
            text = std::format("TRAP #{}", op & 0xFU);
        }
        else if ((op & 0xFFF8U) == 0x4E50U)
        {
            text = std::format("LINK A{},#{}", ea_reg, format_signed16(static_cast<i16>(r.fetch16())));
        }
        else if ((op & 0xFFF8U) == 0x4E58U)
        {
            text = std::format("UNLK A{}", ea_reg);
        }
        else if ((op & 0xFFF0U) == 0x4E60U)
        {
            if ((op & 0x0008U) != 0U)
            {
                text = std::format("MOVE.L USP,A{}", ea_reg);
            }
            else
            {
                text = std::format("MOVE.L A{},USP", ea_reg);
            }
        }
        else if ((op & 0xFFC0U) == 0x4E80U)
        {
            text = std::format("JSR {}", r.format_ea(ea_mode, ea_reg, Size::Long));
        }
        else if ((op & 0xFFC0U) == 0x4EC0U)
        {
            text = std::format("JMP {}", r.format_ea(ea_mode, ea_reg, Size::Long));
        }
        else if ((op & 0xF1C0U) == 0x4180U)
        {
            text = std::format("CHK.W {},D{}", r.format_ea(ea_mode, ea_reg, Size::Word), reg_hi);
        }
        else if ((op & 0xF1C0U) == 0x41C0U)
        {
            text = std::format("LEA {},A{}", r.format_ea(ea_mode, ea_reg, Size::Long), reg_hi);
        }
        else if ((op & 0xFFC0U) == 0x40C0U)
        {
            text = std::format("MOVE.W SR,{}", r.format_ea(ea_mode, ea_reg, Size::Word));
        }
        else if ((op & 0xFFC0U) == 0x44C0U)
        {
            text = std::format("MOVE.W {},CCR", r.format_ea(ea_mode, ea_reg, Size::Word));
        }
        else if ((op & 0xFFC0U) == 0x46C0U)
        {
            text = std::format("MOVE.W {},SR", r.format_ea(ea_mode, ea_reg, Size::Word));
        }
        else if ((op & 0xFFC0U) == 0x4AC0U)
        {
            text = std::format("TAS.B {}", r.format_ea(ea_mode, ea_reg, Size::Byte));
        }
        else if ((op & 0xFFF8U) == 0x4840U)
        {
            text = std::format("SWAP D{}", ea_reg);
        }
        else if ((op & 0xFFC0U) == 0x4840U)
        {
            text = std::format("PEA {}", r.format_ea(ea_mode, ea_reg, Size::Long));
        }
        else if ((op & 0xFFF8U) == 0x4880U)
        {
            text = std::format("EXT.W D{}", ea_reg);
        }
        else if ((op & 0xFFF8U) == 0x48C0U)
        {
            text = std::format("EXT.L D{}", ea_reg);
        }
        else if ((op & 0xFF80U) == 0x4880U)
        {
            const Size s = ((op & 0x0040U) != 0U) ? Size::Long : Size::Word;
            const u16 mask = r.fetch16();
            text = std::format("MOVEM{} {},{}", size_suffix(s), format_reg_list(mask, ea_mode == 4U),
                r.format_ea(ea_mode, ea_reg, s));
        }
        else if ((op & 0xFF80U) == 0x4C80U)
        {
            const Size s = ((op & 0x0040U) != 0U) ? Size::Long : Size::Word;
            const u16 mask = r.fetch16();
            text = std::format("MOVEM{} {},{}", size_suffix(s), r.format_ea(ea_mode, ea_reg, s),
                format_reg_list(mask, false));
        }
        else if ((op & 0xFFC0U) == 0x4800U)
        {
            text = std::format("NBCD.B {}", r.format_ea(ea_mode, ea_reg, Size::Byte));
        }
        else if (sz <= 2U)
        {
            const Size s = decode_sz(sz);
            const u16 base = op & 0xFF00U;
            const char* mnem = nullptr;
            if (base == 0x4000U)
            {
                mnem = "NEGX";
            }
            else if (base == 0x4200U)
            {
                mnem = "CLR";
            }
            else if (base == 0x4400U)
            {
                mnem = "NEG";
            }
            else if (base == 0x4600U)
            {
                mnem = "NOT";
            }
            else if (base == 0x4A00U)
            {
                mnem = "TST";
            }
            if (mnem != nullptr)
            {
                text = std::format("{}{} {}", mnem, size_suffix(s), r.format_ea(ea_mode, ea_reg, s));
            }
        }
        break;

    case 0x5U:
        if ((op & 0xF0C0U) == 0x50C0U)
        {
            const u8 cc = static_cast<u8>((op >> 8U) & 0xFU);
            if (ea_mode == 1U)
            {
                const u32 base = r.current_pc();
                const i16 disp = static_cast<i16>(r.fetch16());
                const u32 target = mask_addr24(static_cast<u32>(static_cast<i32>(base) + disp));
                text = std::format("DB{} D{},${:06X}", kCcNames[cc], ea_reg, target);
            }
            else
            {
                text = std::format("S{} {}", kCcNames[cc], r.format_ea(ea_mode, ea_reg, Size::Byte));
            }
        }
        else if (sz <= 2U)
        {
            const Size s = decode_sz(sz);
            const u32 imm = (reg_hi == 0U) ? 8U : reg_hi;
            const char* mnem = ((op & 0x0100U) == 0U) ? "ADDQ" : "SUBQ";
            text = std::format("{}{} #{},{}", mnem, size_suffix(s), imm, r.format_ea(ea_mode, ea_reg, s));
        }
        break;

    case 0x6U:
    {
        const u8 cc = static_cast<u8>((op >> 8U) & 0xFU);
        const u32 base = r.current_pc();
        const i8 disp8 = static_cast<i8>(op & 0xFFU);
        if (disp8 == 0)
        {
            const i16 disp16 = static_cast<i16>(r.fetch16());
            const u32 target = mask_addr24(static_cast<u32>(static_cast<i32>(base) + disp16));
            text = std::format("B{}.W ${:06X}", kBccNames[cc], target);
        }
        else
        {
            const u32 target = mask_addr24(static_cast<u32>(static_cast<i32>(base) + disp8));
            text = std::format("B{}.S ${:06X}", kBccNames[cc], target);
        }
        break;
    }

    case 0x7U:
        if ((op & 0xF100U) == 0x7000U)
        {
            const i8 imm = static_cast<i8>(op & 0xFFU);
            text = std::format("MOVEQ #{},D{}", static_cast<i32>(imm), reg_hi);
        }
        break;

    case 0x8U:
        if ((op & 0xF1C0U) == 0x80C0U)
        {
            text = std::format("DIVU.W {},D{}", r.format_ea(ea_mode, ea_reg, Size::Word), reg_hi);
        }
        else if ((op & 0xF1C0U) == 0x81C0U)
        {
            text = std::format("DIVS.W {},D{}", r.format_ea(ea_mode, ea_reg, Size::Word), reg_hi);
        }
        else if ((op & 0xF1F0U) == 0x8100U)
        {
            if ((op & 0x0008U) != 0U)
            {
                text = std::format("SBCD -(A{}),-(A{})", ea_reg, reg_hi);
            }
            else
            {
                text = std::format("SBCD D{},D{}", ea_reg, reg_hi);
            }
        }
        else if (opmode <= 2U)
        {
            const Size s = decode_sz(opmode);
            text = std::format("OR{} {},D{}", size_suffix(s), r.format_ea(ea_mode, ea_reg, s), reg_hi);
        }
        else if (opmode >= 4U && opmode <= 6U)
        {
            const Size s = decode_sz(static_cast<u8>(opmode - 4U));
            text = std::format("OR{} D{},{}", size_suffix(s), reg_hi, r.format_ea(ea_mode, ea_reg, s));
        }
        break;

    case 0x9U:
    case 0xDU:
    {
        const bool is_add = (top == 0xDU);
        const char* base_mnem = is_add ? "ADD" : "SUB";
        if ((op & 0xF130U) == (is_add ? 0xD100U : 0x9100U) && sz <= 2U)
        {
            const Size s = decode_sz(sz);
            if ((op & 0x0008U) != 0U)
            {
                text = std::format("{}X{} -(A{}),-(A{})", base_mnem, size_suffix(s), ea_reg, reg_hi);
            }
            else
            {
                text = std::format("{}X{} D{},D{}", base_mnem, size_suffix(s), ea_reg, reg_hi);
            }
        }
        else if (opmode == 3U || opmode == 7U)
        {
            const Size s = (opmode == 3U) ? Size::Word : Size::Long;
            text = std::format("{}A{} {},A{}", base_mnem, size_suffix(s), r.format_ea(ea_mode, ea_reg, s), reg_hi);
        }
        else if (opmode <= 2U)
        {
            const Size s = decode_sz(opmode);
            text = std::format("{}{} {},D{}", base_mnem, size_suffix(s), r.format_ea(ea_mode, ea_reg, s), reg_hi);
        }
        else if (opmode >= 4U && opmode <= 6U)
        {
            const Size s = decode_sz(static_cast<u8>(opmode - 4U));
            text = std::format("{}{} D{},{}", base_mnem, size_suffix(s), reg_hi, r.format_ea(ea_mode, ea_reg, s));
        }
        break;
    }

    case 0xAU:
        text = std::format("LINEA ${:04X}", op);
        break;

    case 0xBU:
        if (opmode == 3U || opmode == 7U)
        {
            const Size s = (opmode == 3U) ? Size::Word : Size::Long;
            text = std::format("CMPA{} {},A{}", size_suffix(s), r.format_ea(ea_mode, ea_reg, s), reg_hi);
        }
        else if (opmode <= 2U)
        {
            const Size s = decode_sz(opmode);
            text = std::format("CMP{} {},D{}", size_suffix(s), r.format_ea(ea_mode, ea_reg, s), reg_hi);
        }
        else if (opmode >= 4U && opmode <= 6U)
        {
            const Size s = decode_sz(static_cast<u8>(opmode - 4U));
            if (ea_mode == 1U)
            {
                text = std::format("CMPM{} (A{})+,(A{})+", size_suffix(s), ea_reg, reg_hi);
            }
            else
            {
                text = std::format("EOR{} D{},{}", size_suffix(s), reg_hi, r.format_ea(ea_mode, ea_reg, s));
            }
        }
        break;

    case 0xCU:
        if ((op & 0xF1C0U) == 0xC0C0U)
        {
            text = std::format("MULU.W {},D{}", r.format_ea(ea_mode, ea_reg, Size::Word), reg_hi);
        }
        else if ((op & 0xF1C0U) == 0xC1C0U)
        {
            text = std::format("MULS.W {},D{}", r.format_ea(ea_mode, ea_reg, Size::Word), reg_hi);
        }
        else if ((op & 0xF1F0U) == 0xC100U)
        {
            if ((op & 0x0008U) != 0U)
            {
                text = std::format("ABCD -(A{}),-(A{})", ea_reg, reg_hi);
            }
            else
            {
                text = std::format("ABCD D{},D{}", ea_reg, reg_hi);
            }
        }
        else if ((op & 0xF1F8U) == 0xC140U)
        {
            text = std::format("EXG D{},D{}", reg_hi, ea_reg);
        }
        else if ((op & 0xF1F8U) == 0xC148U)
        {
            text = std::format("EXG A{},A{}", reg_hi, ea_reg);
        }
        else if ((op & 0xF1F8U) == 0xC188U)
        {
            text = std::format("EXG D{},A{}", reg_hi, ea_reg);
        }
        else if (opmode <= 2U)
        {
            const Size s = decode_sz(opmode);
            text = std::format("AND{} {},D{}", size_suffix(s), r.format_ea(ea_mode, ea_reg, s), reg_hi);
        }
        else if (opmode >= 4U && opmode <= 6U)
        {
            const Size s = decode_sz(static_cast<u8>(opmode - 4U));
            text = std::format("AND{} D{},{}", size_suffix(s), reg_hi, r.format_ea(ea_mode, ea_reg, s));
        }
        break;

    case 0xEU:
    {
        const char dir = ((op & 0x0100U) != 0U) ? 'L' : 'R';
        if (sz == 3U)
        {
            const u8 kind = static_cast<u8>((op >> 9U) & 3U);
            text = std::format("{}{}.W {}", kShiftNames[kind], dir, r.format_ea(ea_mode, ea_reg, Size::Word));
        }
        else
        {
            const Size s = decode_sz(sz);
            const u8 kind = static_cast<u8>((op >> 3U) & 3U);
            if ((op & 0x0020U) != 0U)
            {
                text = std::format("{}{}{} D{},D{}", kShiftNames[kind], dir, size_suffix(s), reg_hi, ea_reg);
            }
            else
            {
                const u32 cnt = (reg_hi == 0U) ? 8U : reg_hi;
                text = std::format("{}{}{} #{},D{}", kShiftNames[kind], dir, size_suffix(s), cnt, ea_reg);
            }
        }
        break;
    }

    case 0xFU:
        text = std::format("LINEF ${:04X}", op);
        break;

    default:
        break;
    }

    if (text.empty())
    {
        text = std::format("DC.W ${:04X}", op);
    }

    return DisasmResult{std::move(text), r.bytes_read()};
}
} // namespace m68k
