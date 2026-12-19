#include "m68k/cpu.hpp"

namespace m68k
{
namespace
{
Size decode_size_field(u8 sz) noexcept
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

u32 Cpu::shift_rotate_value(u32 val, Size s, u8 op_type, bool left, u32 count)
{
    const u32 mask = size_mask(s);
    const u32 msb = sign_bit(s);
    const u32 bits = size_bits(s);
    u32 cur = val & mask;

    if (count == 0U)
    {
        regs_.set_nz(cur, s);
        regs_.set_v(false);
        if (op_type == 2U)
        {
            regs_.set_c(regs_.x());
        }
        else
        {
            regs_.set_c(false);
        }
        return cur;
    }

    bool last_bit = false;
    bool msb_changed = false;

    for (u32 i = 0U; i < count; ++i)
    {
        u32 next = cur;
        switch (op_type)
        {
        case 0U: // AS
            if (left)
            {
                last_bit = (cur & msb) != 0U;
                next = (cur << 1U) & mask;
                if (((next ^ cur) & msb) != 0U)
                {
                    msb_changed = true;
                }
            }
            else
            {
                last_bit = (cur & 1U) != 0U;
                next = (cur >> 1U) | (cur & msb);
            }
            break;

        case 1U: // LS
            if (left)
            {
                last_bit = (cur & msb) != 0U;
                next = (cur << 1U) & mask;
            }
            else
            {
                last_bit = (cur & 1U) != 0U;
                next = cur >> 1U;
            }
            break;

        case 2U: // ROX
            if (left)
            {
                last_bit = (cur & msb) != 0U;
                next = ((cur << 1U) | (regs_.x() ? 1U : 0U)) & mask;
                regs_.set_x(last_bit);
            }
            else
            {
                last_bit = (cur & 1U) != 0U;
                next = (cur >> 1U) | (regs_.x() ? msb : 0U);
                regs_.set_x(last_bit);
            }
            break;

        case 3U: // RO
            if (left)
            {
                last_bit = (cur & msb) != 0U;
                next = ((cur << 1U) | (last_bit ? 1U : 0U)) & mask;
            }
            else
            {
                last_bit = (cur & 1U) != 0U;
                next = (cur >> 1U) | (last_bit ? msb : 0U);
            }
            break;

        default:
            break;
        }
        cur = next;
    }

    (void)bits;
    regs_.set_nz(cur, s);
    regs_.set_v((op_type == 0U && left) ? msb_changed : false);
    regs_.set_c(last_bit);
    if (op_type <= 2U)
    {
        regs_.set_x(last_bit);
    }

    return cur;
}

u32 Cpu::op_and(u16 op)
{
    const u8 dn = static_cast<u8>((op >> 9U) & 7U);
    const u8 opmode = static_cast<u8>((op >> 6U) & 7U);
    const u8 mode = static_cast<u8>((op >> 3U) & 7U);
    const u8 reg = static_cast<u8>(op & 7U);

    if (opmode <= 2U)
    {
        const Size s = decode_size_field(opmode);
        const EaLocation src_loc = resolve_ea(mode, reg, s);
        const u32 res = (regs_.d[dn] & read_ea(src_loc, s)) & size_mask(s);
        const EaLocation dn_loc{0U, dn, 0U, 0U, true, false, false};
        write_ea(dn_loc, s, res);
        regs_.set_logic_flags(res, s);
        return (s == Size::Long) ? 8U : 4U;
    }
    else
    {
        const Size s = decode_size_field(static_cast<u8>(opmode - 4U));
        const EaLocation dst_loc = resolve_ea(mode, reg, s);
        const u32 res = (read_ea(dst_loc, s) & regs_.d[dn]) & size_mask(s);
        write_ea(dst_loc, s, res);
        regs_.set_logic_flags(res, s);
        return (s == Size::Long) ? 16U : 12U;
    }
}

u32 Cpu::op_andi(u16 op)
{
    const Size s = decode_size_field(static_cast<u8>((op >> 6U) & 3U));
    const u8 mode = static_cast<u8>((op >> 3U) & 7U);
    const u8 reg = static_cast<u8>(op & 7U);

    const u32 imm = (s == Size::Long) ? fetch32() : (fetch16() & size_mask(s));
    const EaLocation dst_loc = resolve_ea(mode, reg, s);
    const u32 res = (read_ea(dst_loc, s) & imm) & size_mask(s);
    write_ea(dst_loc, s, res);
    regs_.set_logic_flags(res, s);
    return (s == Size::Long) ? 16U : 8U;
}

u32 Cpu::op_andi_ccr(u16)
{
    const u8 imm = static_cast<u8>(fetch16() & 0xFFU);
    regs_.set_ccr(static_cast<u8>(regs_.ccr() & imm));
    return 20U;
}

u32 Cpu::op_andi_sr(u16)
{
    if (!check_privilege())
    {
        return 34U;
    }
    const u16 imm = fetch16();
    regs_.set_sr(static_cast<u16>(regs_.sr & imm));
    return 20U;
}

u32 Cpu::op_or(u16 op)
{
    const u8 dn = static_cast<u8>((op >> 9U) & 7U);
    const u8 opmode = static_cast<u8>((op >> 6U) & 7U);
    const u8 mode = static_cast<u8>((op >> 3U) & 7U);
    const u8 reg = static_cast<u8>(op & 7U);

    if (opmode <= 2U)
    {
        const Size s = decode_size_field(opmode);
        const EaLocation src_loc = resolve_ea(mode, reg, s);
        const u32 res = (regs_.d[dn] | read_ea(src_loc, s)) & size_mask(s);
        const EaLocation dn_loc{0U, dn, 0U, 0U, true, false, false};
        write_ea(dn_loc, s, res);
        regs_.set_logic_flags(res, s);
        return (s == Size::Long) ? 8U : 4U;
    }
    else
    {
        const Size s = decode_size_field(static_cast<u8>(opmode - 4U));
        const EaLocation dst_loc = resolve_ea(mode, reg, s);
        const u32 res = (read_ea(dst_loc, s) | regs_.d[dn]) & size_mask(s);
        write_ea(dst_loc, s, res);
        regs_.set_logic_flags(res, s);
        return (s == Size::Long) ? 16U : 12U;
    }
}

u32 Cpu::op_ori(u16 op)
{
    const Size s = decode_size_field(static_cast<u8>((op >> 6U) & 3U));
    const u8 mode = static_cast<u8>((op >> 3U) & 7U);
    const u8 reg = static_cast<u8>(op & 7U);

    const u32 imm = (s == Size::Long) ? fetch32() : (fetch16() & size_mask(s));
    const EaLocation dst_loc = resolve_ea(mode, reg, s);
    const u32 res = (read_ea(dst_loc, s) | imm) & size_mask(s);
    write_ea(dst_loc, s, res);
    regs_.set_logic_flags(res, s);
    return (s == Size::Long) ? 16U : 8U;
}

u32 Cpu::op_ori_ccr(u16)
{
    const u8 imm = static_cast<u8>(fetch16() & 0xFFU);
    regs_.set_ccr(static_cast<u8>(regs_.ccr() | imm));
    return 20U;
}

u32 Cpu::op_ori_sr(u16)
{
    if (!check_privilege())
    {
        return 34U;
    }
    const u16 imm = fetch16();
    regs_.set_sr(static_cast<u16>(regs_.sr | imm));
    return 20U;
}

u32 Cpu::op_eor(u16 op)
{
    const u8 dn = static_cast<u8>((op >> 9U) & 7U);
    const u8 opmode = static_cast<u8>((op >> 6U) & 7U);
    const Size s = decode_size_field(static_cast<u8>(opmode - 4U));
    const u8 mode = static_cast<u8>((op >> 3U) & 7U);
    const u8 reg = static_cast<u8>(op & 7U);

    const EaLocation dst_loc = resolve_ea(mode, reg, s);
    const u32 res = (read_ea(dst_loc, s) ^ regs_.d[dn]) & size_mask(s);
    write_ea(dst_loc, s, res);
    regs_.set_logic_flags(res, s);
    return (mode == 0U) ? ((s == Size::Long) ? 8U : 4U) : 12U;
}

u32 Cpu::op_eori(u16 op)
{
    const Size s = decode_size_field(static_cast<u8>((op >> 6U) & 3U));
    const u8 mode = static_cast<u8>((op >> 3U) & 7U);
    const u8 reg = static_cast<u8>(op & 7U);

    const u32 imm = (s == Size::Long) ? fetch32() : (fetch16() & size_mask(s));
    const EaLocation dst_loc = resolve_ea(mode, reg, s);
    const u32 res = (read_ea(dst_loc, s) ^ imm) & size_mask(s);
    write_ea(dst_loc, s, res);
    regs_.set_logic_flags(res, s);
    return (s == Size::Long) ? 16U : 8U;
}

u32 Cpu::op_eori_ccr(u16)
{
    const u8 imm = static_cast<u8>(fetch16() & 0xFFU);
    regs_.set_ccr(static_cast<u8>(regs_.ccr() ^ imm));
    return 20U;
}

u32 Cpu::op_eori_sr(u16)
{
    if (!check_privilege())
    {
        return 34U;
    }
    const u16 imm = fetch16();
    regs_.set_sr(static_cast<u16>(regs_.sr ^ imm));
    return 20U;
}

u32 Cpu::op_not(u16 op)
{
    const Size s = decode_size_field(static_cast<u8>((op >> 6U) & 3U));
    const u8 mode = static_cast<u8>((op >> 3U) & 7U);
    const u8 reg = static_cast<u8>(op & 7U);

    const EaLocation dst_loc = resolve_ea(mode, reg, s);
    const u32 res = (~read_ea(dst_loc, s)) & size_mask(s);
    write_ea(dst_loc, s, res);
    regs_.set_logic_flags(res, s);
    return (mode == 0U) ? 4U : 12U;
}

u32 Cpu::op_shift_reg(u16 op)
{
    const u8 reg_hi = static_cast<u8>((op >> 9U) & 7U);
    const bool left = (op & 0x0100U) != 0U;
    const Size s = decode_size_field(static_cast<u8>((op >> 6U) & 3U));
    const bool reg_count = (op & 0x0020U) != 0U;
    const u8 op_type = static_cast<u8>((op >> 3U) & 3U);
    const u8 dst_reg = static_cast<u8>(op & 7U);

    u32 count = 0U;
    if (reg_count)
    {
        count = regs_.d[reg_hi] & 63U;
    }
    else
    {
        count = (reg_hi == 0U) ? 8U : reg_hi;
    }

    const u32 res = shift_rotate_value(regs_.d[dst_reg], s, op_type, left, count);
    const EaLocation dst_loc{0U, dst_reg, 0U, 0U, true, false, false};
    write_ea(dst_loc, s, res);
    return 6U + 2U * count;
}

u32 Cpu::op_shift_mem(u16 op)
{
    const u8 op_type = static_cast<u8>((op >> 9U) & 3U);
    const bool left = (op & 0x0100U) != 0U;
    const u8 mode = static_cast<u8>((op >> 3U) & 7U);
    const u8 reg = static_cast<u8>(op & 7U);

    const EaLocation dst_loc = resolve_ea(mode, reg, Size::Word);
    const u32 val = read_ea(dst_loc, Size::Word);
    const u32 res = shift_rotate_value(val, Size::Word, op_type, left, 1U);
    write_ea(dst_loc, Size::Word, res);
    return 12U;
}

u32 Cpu::op_bit_dyn(u16 op)
{
    const u8 bit_reg = static_cast<u8>((op >> 9U) & 7U);
    const u8 bit_op = static_cast<u8>((op >> 6U) & 3U);
    const u8 mode = static_cast<u8>((op >> 3U) & 7U);
    const u8 reg = static_cast<u8>(op & 7U);

    const Size s = (mode == 0U) ? Size::Long : Size::Byte;
    const u32 bit_num = regs_.d[bit_reg] % size_bits(s);
    const u32 bit_mask = 1U << bit_num;

    const EaLocation dst_loc = resolve_ea(mode, reg, s);
    const u32 val = read_ea(dst_loc, s);
    regs_.set_z((val & bit_mask) == 0U);

    if (bit_op == 1U) // BCHG
    {
        write_ea(dst_loc, s, val ^ bit_mask);
    }
    else if (bit_op == 2U) // BCLR
    {
        write_ea(dst_loc, s, val & ~bit_mask);
    }
    else if (bit_op == 3U) // BSET
    {
        write_ea(dst_loc, s, val | bit_mask);
    }

    return (mode == 0U) ? 8U : 12U;
}

u32 Cpu::op_bit_imm(u16 op)
{
    const u8 bit_op = static_cast<u8>((op >> 6U) & 3U);
    const u8 mode = static_cast<u8>((op >> 3U) & 7U);
    const u8 reg = static_cast<u8>(op & 7U);

    const Size s = (mode == 0U) ? Size::Long : Size::Byte;
    const u32 raw_bit = fetch16() & 0xFFU;
    const u32 bit_num = raw_bit % size_bits(s);
    const u32 bit_mask = 1U << bit_num;

    const EaLocation dst_loc = resolve_ea(mode, reg, s);
    const u32 val = read_ea(dst_loc, s);
    regs_.set_z((val & bit_mask) == 0U);

    if (bit_op == 1U)
    {
        write_ea(dst_loc, s, val ^ bit_mask);
    }
    else if (bit_op == 2U)
    {
        write_ea(dst_loc, s, val & ~bit_mask);
    }
    else if (bit_op == 3U)
    {
        write_ea(dst_loc, s, val | bit_mask);
    }

    return (mode == 0U) ? 12U : 16U;
}

u32 Cpu::op_scc(u16 op)
{
    const Condition cc = static_cast<Condition>((op >> 8U) & 0xFU);
    const u8 mode = static_cast<u8>((op >> 3U) & 7U);
    const u8 reg = static_cast<u8>(op & 7U);

    const EaLocation dst_loc = resolve_ea(mode, reg, Size::Byte);
    const bool cond = regs_.eval_condition(cc);
    write_ea(dst_loc, Size::Byte, cond ? 0xFFU : 0x00U);
    return (mode == 0U) ? (cond ? 6U : 4U) : 8U;
}
} // namespace m68k
