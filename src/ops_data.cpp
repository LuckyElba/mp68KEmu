#include "m68k/cpu.hpp"

namespace m68k
{
u32 Cpu::op_move(u16 op)
{
    const u8 top = static_cast<u8>((op >> 12U) & 0xFU);
    const Size s = (top == 0x1U) ? Size::Byte : ((top == 0x3U) ? Size::Word : Size::Long);

    const u8 src_mode = static_cast<u8>((op >> 3U) & 7U);
    const u8 src_reg = static_cast<u8>(op & 7U);
    const u8 dst_mode = static_cast<u8>((op >> 6U) & 7U);
    const u8 dst_reg = static_cast<u8>((op >> 9U) & 7U);

    const EaLocation src = resolve_ea(src_mode, src_reg, s);
    const u32 val = read_ea(src, s);

    const EaLocation dst = resolve_ea(dst_mode, dst_reg, s);
    write_ea(dst, s, val);

    regs_.set_logic_flags(val, s);
    return (s == Size::Long) ? 12U : 8U;
}

u32 Cpu::op_movea(u16 op)
{
    const u8 top = static_cast<u8>((op >> 12U) & 0xFU);
    const Size s = (top == 0x3U) ? Size::Word : Size::Long;

    const u8 src_mode = static_cast<u8>((op >> 3U) & 7U);
    const u8 src_reg = static_cast<u8>(op & 7U);
    const u8 dst_reg = static_cast<u8>((op >> 9U) & 7U);

    const EaLocation src = resolve_ea(src_mode, src_reg, s);
    const u32 val = read_ea(src, s);

    regs_.a[dst_reg] = (s == Size::Word) ? sign_extend_u32(val, Size::Word) : val;
    return (s == Size::Long) ? 12U : 8U;
}

u32 Cpu::op_moveq(u16 op)
{
    const u8 reg = static_cast<u8>((op >> 9U) & 7U);
    const u32 val = sign_extend_u32(op & 0xFFU, Size::Byte);

    regs_.d[reg] = val;
    regs_.set_logic_flags(val, Size::Long);
    return 4U;
}

u32 Cpu::op_movem(u16 op)
{
    const bool mem_to_reg = (op & 0x0400U) != 0U;
    const Size s = ((op & 0x0040U) != 0U) ? Size::Long : Size::Word;
    const u8 ea_mode = static_cast<u8>((op >> 3U) & 7U);
    const u8 ea_reg = static_cast<u8>(op & 7U);
    const u16 mask = fetch16();

    u32 xfers = 0U;

    if (!mem_to_reg)
    {
        if (ea_mode == 4U)
        {
            const u32 initial_an = regs_.a[ea_reg];
            for (u32 bit = 0U; bit < 16U; ++bit)
            {
                if ((mask & (1U << bit)) != 0U)
                {
                    const u32 reg_idx = 15U - bit;
                    u32 val = 0U;
                    if (reg_idx < 8U)
                    {
                        val = regs_.d[reg_idx];
                    }
                    else
                    {
                        const u32 a_idx = reg_idx - 8U;
                        val = (a_idx == ea_reg) ? initial_an : regs_.a[a_idx];
                    }
                    regs_.a[ea_reg] -= size_bytes(s);
                    write_mem(regs_.a[ea_reg], s, val);
                    ++xfers;
                }
            }
        }
        else
        {
            u32 addr = calc_control_ea(ea_mode, ea_reg);
            for (u32 bit = 0U; bit < 16U; ++bit)
            {
                if ((mask & (1U << bit)) != 0U)
                {
                    const u32 val = (bit < 8U) ? regs_.d[bit] : regs_.a[bit - 8U];
                    write_mem(addr, s, val);
                    addr = mask_addr24(addr + size_bytes(s));
                    ++xfers;
                }
            }
        }
    }
    else
    {
        u32 addr = (ea_mode == 3U) ? regs_.a[ea_reg] : calc_control_ea(ea_mode, ea_reg);
        for (u32 bit = 0U; bit < 16U; ++bit)
        {
            if ((mask & (1U << bit)) != 0U)
            {
                u32 val = read_mem(addr, s, false);
                if (s == Size::Word)
                {
                    val = sign_extend_u32(val, Size::Word);
                }
                addr = mask_addr24(addr + size_bytes(s));
                if (bit < 8U)
                {
                    regs_.d[bit] = val;
                }
                else
                {
                    regs_.a[bit - 8U] = val;
                }
                ++xfers;
            }
        }
        if (ea_mode == 3U)
        {
            regs_.a[ea_reg] = addr;
        }
    }

    const u32 per_reg = (s == Size::Long) ? 8U : 4U;
    return 12U + xfers * per_reg;
}

u32 Cpu::op_movep(u16 op)
{
    const u8 dn = static_cast<u8>((op >> 9U) & 7U);
    const u8 an = static_cast<u8>(op & 7U);
    const bool is_long = (op & 0x0040U) != 0U;
    const bool reg_to_mem = (op & 0x0080U) != 0U;
    const i16 disp = static_cast<i16>(fetch16());
    const u32 base = mask_addr24(static_cast<u32>(static_cast<i32>(regs_.a[an]) + disp));

    if (reg_to_mem)
    {
        const u32 val = regs_.d[dn];
        if (is_long)
        {
            bus_.write8(base, static_cast<u8>((val >> 24U) & 0xFFU));
            bus_.write8(base + 2U, static_cast<u8>((val >> 16U) & 0xFFU));
            bus_.write8(base + 4U, static_cast<u8>((val >> 8U) & 0xFFU));
            bus_.write8(base + 6U, static_cast<u8>(val & 0xFFU));
            return 24U;
        }
        bus_.write8(base, static_cast<u8>((val >> 8U) & 0xFFU));
        bus_.write8(base + 2U, static_cast<u8>(val & 0xFFU));
        return 16U;
    }
    else
    {
        if (is_long)
        {
            const u32 b3 = bus_.read8(base);
            const u32 b2 = bus_.read8(base + 2U);
            const u32 b1 = bus_.read8(base + 4U);
            const u32 b0 = bus_.read8(base + 6U);
            regs_.d[dn] = (b3 << 24U) | (b2 << 16U) | (b1 << 8U) | b0;
            return 24U;
        }
        const u32 b1 = bus_.read8(base);
        const u32 b0 = bus_.read8(base + 2U);
        regs_.d[dn] = (regs_.d[dn] & 0xFFFF'0000U) | (b1 << 8U) | b0;
        return 16U;
    }
}

u32 Cpu::op_move_from_sr(u16 op)
{
    const u8 mode = static_cast<u8>((op >> 3U) & 7U);
    const u8 reg = static_cast<u8>(op & 7U);
    const EaLocation dst = resolve_ea(mode, reg, Size::Word);
    write_ea(dst, Size::Word, regs_.sr);
    return (mode == 0U) ? 6U : 12U;
}

u32 Cpu::op_move_to_ccr(u16 op)
{
    const u8 mode = static_cast<u8>((op >> 3U) & 7U);
    const u8 reg = static_cast<u8>(op & 7U);
    const EaLocation src = resolve_ea(mode, reg, Size::Word);
    const u16 val = static_cast<u16>(read_ea(src, Size::Word));
    regs_.set_ccr(static_cast<u8>(val & 0xFFU));
    return 12U;
}

u32 Cpu::op_move_to_sr(u16 op)
{
    if (!check_privilege())
    {
        return 34U;
    }

    const u8 mode = static_cast<u8>((op >> 3U) & 7U);
    const u8 reg = static_cast<u8>(op & 7U);
    const EaLocation src = resolve_ea(mode, reg, Size::Word);
    const u16 val = static_cast<u16>(read_ea(src, Size::Word));
    regs_.set_sr(val);
    return 12U;
}

u32 Cpu::op_move_usp(u16 op)
{
    if (!check_privilege())
    {
        return 34U;
    }

    const u8 reg = static_cast<u8>(op & 7U);
    const bool to_an = (op & 0x0008U) != 0U;
    if (to_an)
    {
        regs_.a[reg] = regs_.usp;
    }
    else
    {
        regs_.usp = regs_.a[reg];
    }
    return 4U;
}

u32 Cpu::op_exg(u16 op)
{
    const u8 rx = static_cast<u8>((op >> 9U) & 7U);
    const u8 ry = static_cast<u8>(op & 7U);
    const u16 mode = op & 0x00F8U;

    if (mode == 0x0040U)
    {
        std::swap(regs_.d[rx], regs_.d[ry]);
    }
    else if (mode == 0x0048U)
    {
        std::swap(regs_.a[rx], regs_.a[ry]);
    }
    else
    {
        std::swap(regs_.d[rx], regs_.a[ry]);
    }

    return 6U;
}

u32 Cpu::op_swap(u16 op)
{
    const u8 reg = static_cast<u8>(op & 7U);
    const u32 v = regs_.d[reg];
    const u32 swapped = ((v & 0xFFFFU) << 16U) | ((v >> 16U) & 0xFFFFU);
    regs_.d[reg] = swapped;
    regs_.set_logic_flags(swapped, Size::Long);
    return 4U;
}

u32 Cpu::op_lea(u16 op)
{
    const u8 mode = static_cast<u8>((op >> 3U) & 7U);
    const u8 reg = static_cast<u8>(op & 7U);
    const u8 dst_an = static_cast<u8>((op >> 9U) & 7U);
    regs_.a[dst_an] = calc_control_ea(mode, reg);
    return 8U;
}

u32 Cpu::op_pea(u16 op)
{
    const u8 mode = static_cast<u8>((op >> 3U) & 7U);
    const u8 reg = static_cast<u8>(op & 7U);
    const u32 addr = calc_control_ea(mode, reg);
    push32(addr);
    return 12U;
}

u32 Cpu::op_link(u16 op)
{
    const u8 reg = static_cast<u8>(op & 7U);
    const i16 disp = static_cast<i16>(fetch16());
    const u32 old_an = regs_.a[reg];
    push32(old_an);
    regs_.a[reg] = regs_.a[7];
    regs_.a[7] = static_cast<u32>(static_cast<i32>(regs_.a[7]) + disp);
    return 16U;
}

u32 Cpu::op_unlk(u16 op)
{
    const u8 reg = static_cast<u8>(op & 7U);
    regs_.a[7] = regs_.a[reg];
    regs_.a[reg] = pop32();
    return 12U;
}
} // namespace m68k
