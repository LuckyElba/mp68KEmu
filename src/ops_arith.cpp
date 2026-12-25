#include "m68k/cpu.hpp"

#include <limits>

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

u32 Cpu::add_with_flags(u32 src, u32 dst, Size s, bool with_x, bool update_x, bool sticky_z)
{
    const u64 mask = size_mask(s);
    const u64 msb = sign_bit(s);
    const u64 a = dst & mask;
    const u64 b = src & mask;
    const u64 x_in = (with_x && regs_.x()) ? 1ULL : 0ULL;

    const u64 sum = a + b + x_in;
    const u32 res = static_cast<u32>(sum & mask);

    const bool carry = (sum >> size_bits(s)) != 0ULL;
    const bool overflow = (((a ^ sum) & (b ^ sum)) & msb) != 0ULL;

    const u16 clear_mask = static_cast<u16>(
        Registers::SR_N | Registers::SR_Z | Registers::SR_V | Registers::SR_C |
        (update_x ? Registers::SR_X : 0U));
    const u16 z_flag = sticky_z
        ? ((res == 0U) ? static_cast<u16>(regs_.sr & Registers::SR_Z) : 0U)
        : ((res == 0U) ? Registers::SR_Z : 0U);
    const u16 flags = static_cast<u16>(
        ((res & msb) != 0ULL ? Registers::SR_N : 0U) |
        z_flag |
        (overflow ? Registers::SR_V : 0U) |
        (carry ? Registers::SR_C : 0U) |
        ((update_x && carry) ? Registers::SR_X : 0U));
    regs_.sr = static_cast<u16>((regs_.sr & ~clear_mask) | flags);

    return res;
}

u32 Cpu::sub_with_flags(u32 src, u32 dst, Size s, bool with_x, bool update_x, bool sticky_z, bool update_x_flag)
{
    const u64 mask = size_mask(s);
    const u64 msb = sign_bit(s);
    const u64 a = dst & mask;
    const u64 b = src & mask;
    const u64 x_in = (with_x && regs_.x()) ? 1ULL : 0ULL;

    const u64 diff = (a - b - x_in) & mask;
    const u32 res = static_cast<u32>(diff);

    const bool borrow = a < (b + x_in);
    const bool overflow = (((a ^ b) & (a ^ diff)) & msb) != 0ULL;

    const bool write_x = update_x && update_x_flag;
    const u16 clear_mask = static_cast<u16>(
        Registers::SR_N | Registers::SR_Z | Registers::SR_V | Registers::SR_C |
        (write_x ? Registers::SR_X : 0U));
    const u16 z_flag = sticky_z
        ? ((res == 0U) ? static_cast<u16>(regs_.sr & Registers::SR_Z) : 0U)
        : ((res == 0U) ? Registers::SR_Z : 0U);
    const u16 flags = static_cast<u16>(
        ((res & msb) != 0ULL ? Registers::SR_N : 0U) |
        z_flag |
        (overflow ? Registers::SR_V : 0U) |
        (borrow ? Registers::SR_C : 0U) |
        ((write_x && borrow) ? Registers::SR_X : 0U));
    regs_.sr = static_cast<u16>((regs_.sr & ~clear_mask) | flags);

    return res;
}

void Cpu::cmp_with_flags(u32 src, u32 dst, Size s)
{
    (void)sub_with_flags(src, dst, s, false, false, false, false);
}

u8 Cpu::add_bcd(u8 src, u8 dst)
{
    const u32 x_in = regs_.x() ? 1U : 0U;
    const u32 lo = (dst & 0x0FU) + (src & 0x0FU) + x_in;
    const u32 hi = (dst & 0xF0U) + (src & 0xF0U);
    u32 res = lo + hi;

    if (lo > 9U)
    {
        res += 6U;
    }

    const bool carry = res > 0x99U;
    if (carry)
    {
        res -= 0xA0U;
    }

    const u8 out = static_cast<u8>(res & 0xFFU);
    if (out != 0U)
    {
        regs_.set_z(false);
    }
    regs_.set_c(carry);
    regs_.set_x(carry);
    return out;
}

u8 Cpu::sub_bcd(u8 src, u8 dst)
{
    const i32 x_in = regs_.x() ? 1 : 0;
    const i32 lo = static_cast<i32>(dst & 0x0FU) - static_cast<i32>(src & 0x0FU) - x_in;
    const i32 hi = static_cast<i32>(dst & 0xF0U) - static_cast<i32>(src & 0xF0U);
    i32 res = lo + hi;

    if (lo < 0)
    {
        res -= 6;
    }

    const bool borrow = res < 0;
    if (borrow)
    {
        res -= 0x60;
    }

    const u8 out = static_cast<u8>(static_cast<u32>(res) & 0xFFU);
    if (out != 0U)
    {
        regs_.set_z(false);
    }
    regs_.set_c(borrow);
    regs_.set_x(borrow);
    return out;
}

u32 Cpu::op_add(u16 op)
{
    const u8 dn = static_cast<u8>((op >> 9U) & 7U);
    const u8 opmode = static_cast<u8>((op >> 6U) & 7U);
    const u8 mode = static_cast<u8>((op >> 3U) & 7U);
    const u8 reg = static_cast<u8>(op & 7U);

    if (opmode <= 2U)
    {
        const Size s = decode_size_field(opmode);
        const EaLocation src_loc = resolve_ea(mode, reg, s);
        const u32 src = read_ea(src_loc, s);
        const u32 res = add_with_flags(src, regs_.d[dn], s, false, true, false);
        const EaLocation dn_loc{0U, dn, 0U, 0U, true, false, false};
        write_ea(dn_loc, s, res);
        return (s == Size::Long) ? 8U : 4U;
    }
    else
    {
        const Size s = decode_size_field(static_cast<u8>(opmode - 4U));
        const EaLocation dst_loc = resolve_ea(mode, reg, s);
        const u32 dst = read_ea(dst_loc, s);
        const u32 res = add_with_flags(regs_.d[dn], dst, s, false, true, false);
        write_ea(dst_loc, s, res);
        return (s == Size::Long) ? 16U : 12U;
    }
}

u32 Cpu::op_adda(u16 op)
{
    const u8 an = static_cast<u8>((op >> 9U) & 7U);
    const u8 opmode = static_cast<u8>((op >> 6U) & 7U);
    const Size s = (opmode == 3U) ? Size::Word : Size::Long;
    const u8 mode = static_cast<u8>((op >> 3U) & 7U);
    const u8 reg = static_cast<u8>(op & 7U);

    const EaLocation src_loc = resolve_ea(mode, reg, s);
    const u32 src = read_ea(src_loc, s);
    const u32 addend = (s == Size::Word) ? sign_extend_u32(src, Size::Word) : src;
    regs_.a[an] += addend;
    return 8U;
}

u32 Cpu::op_addi(u16 op)
{
    const Size s = decode_size_field(static_cast<u8>((op >> 6U) & 3U));
    const u8 mode = static_cast<u8>((op >> 3U) & 7U);
    const u8 reg = static_cast<u8>(op & 7U);

    const u32 imm = (s == Size::Long) ? fetch32() : (fetch16() & size_mask(s));
    const EaLocation dst_loc = resolve_ea(mode, reg, s);
    const u32 dst = read_ea(dst_loc, s);
    const u32 res = add_with_flags(imm, dst, s, false, true, false);
    write_ea(dst_loc, s, res);
    return (s == Size::Long) ? 16U : 8U;
}

u32 Cpu::op_addq(u16 op)
{
    const Size s = decode_size_field(static_cast<u8>((op >> 6U) & 3U));
    const u8 mode = static_cast<u8>((op >> 3U) & 7U);
    const u8 reg = static_cast<u8>(op & 7U);
    const u32 imm_raw = (op >> 9U) & 7U;
    const u32 imm = (imm_raw == 0U) ? 8U : imm_raw;

    if (mode == 1U)
    {
        regs_.a[reg] += imm;
        return 8U;
    }

    const EaLocation dst_loc = resolve_ea(mode, reg, s);
    const u32 dst = read_ea(dst_loc, s);
    const u32 res = add_with_flags(imm, dst, s, false, true, false);
    write_ea(dst_loc, s, res);
    return (mode == 0U) ? ((s == Size::Long) ? 8U : 4U) : 12U;
}

u32 Cpu::op_addx(u16 op)
{
    const Size s = decode_size_field(static_cast<u8>((op >> 6U) & 3U));
    const u8 rx = static_cast<u8>((op >> 9U) & 7U);
    const u8 ry = static_cast<u8>(op & 7U);
    const bool mem_mode = (op & 0x0008U) != 0U;

    if (!mem_mode)
    {
        const u32 res = add_with_flags(regs_.d[ry], regs_.d[rx], s, true, true, true);
        const EaLocation dst_loc{0U, rx, 0U, 0U, true, false, false};
        write_ea(dst_loc, s, res);
        return (s == Size::Long) ? 8U : 4U;
    }

    const EaLocation src_loc = resolve_ea(4U, ry, s);
    const u32 src = read_ea(src_loc, s);
    const EaLocation dst_loc = resolve_ea(4U, rx, s);
    const u32 dst = read_ea(dst_loc, s);
    const u32 res = add_with_flags(src, dst, s, true, true, true);
    write_ea(dst_loc, s, res);
    return (s == Size::Long) ? 30U : 18U;
}

u32 Cpu::op_sub(u16 op)
{
    const u8 dn = static_cast<u8>((op >> 9U) & 7U);
    const u8 opmode = static_cast<u8>((op >> 6U) & 7U);
    const u8 mode = static_cast<u8>((op >> 3U) & 7U);
    const u8 reg = static_cast<u8>(op & 7U);

    if (opmode <= 2U)
    {
        const Size s = decode_size_field(opmode);
        const EaLocation src_loc = resolve_ea(mode, reg, s);
        const u32 src = read_ea(src_loc, s);
        const u32 res = sub_with_flags(src, regs_.d[dn], s, false, true, false, true);
        const EaLocation dn_loc{0U, dn, 0U, 0U, true, false, false};
        write_ea(dn_loc, s, res);
        return (s == Size::Long) ? 8U : 4U;
    }
    else
    {
        const Size s = decode_size_field(static_cast<u8>(opmode - 4U));
        const EaLocation dst_loc = resolve_ea(mode, reg, s);
        const u32 dst = read_ea(dst_loc, s);
        const u32 res = sub_with_flags(regs_.d[dn], dst, s, false, true, false, true);
        write_ea(dst_loc, s, res);
        return (s == Size::Long) ? 16U : 12U;
    }
}

u32 Cpu::op_suba(u16 op)
{
    const u8 an = static_cast<u8>((op >> 9U) & 7U);
    const u8 opmode = static_cast<u8>((op >> 6U) & 7U);
    const Size s = (opmode == 3U) ? Size::Word : Size::Long;
    const u8 mode = static_cast<u8>((op >> 3U) & 7U);
    const u8 reg = static_cast<u8>(op & 7U);

    const EaLocation src_loc = resolve_ea(mode, reg, s);
    const u32 src = read_ea(src_loc, s);
    const u32 subtrahend = (s == Size::Word) ? sign_extend_u32(src, Size::Word) : src;
    regs_.a[an] -= subtrahend;
    return 8U;
}

u32 Cpu::op_subi(u16 op)
{
    const Size s = decode_size_field(static_cast<u8>((op >> 6U) & 3U));
    const u8 mode = static_cast<u8>((op >> 3U) & 7U);
    const u8 reg = static_cast<u8>(op & 7U);

    const u32 imm = (s == Size::Long) ? fetch32() : (fetch16() & size_mask(s));
    const EaLocation dst_loc = resolve_ea(mode, reg, s);
    const u32 dst = read_ea(dst_loc, s);
    const u32 res = sub_with_flags(imm, dst, s, false, true, false, true);
    write_ea(dst_loc, s, res);
    return (s == Size::Long) ? 16U : 8U;
}

u32 Cpu::op_subq(u16 op)
{
    const Size s = decode_size_field(static_cast<u8>((op >> 6U) & 3U));
    const u8 mode = static_cast<u8>((op >> 3U) & 7U);
    const u8 reg = static_cast<u8>(op & 7U);
    const u32 imm_raw = (op >> 9U) & 7U;
    const u32 imm = (imm_raw == 0U) ? 8U : imm_raw;

    if (mode == 1U)
    {
        regs_.a[reg] -= imm;
        return 8U;
    }

    const EaLocation dst_loc = resolve_ea(mode, reg, s);
    const u32 dst = read_ea(dst_loc, s);
    const u32 res = sub_with_flags(imm, dst, s, false, true, false, true);
    write_ea(dst_loc, s, res);
    return (mode == 0U) ? ((s == Size::Long) ? 8U : 4U) : 12U;
}

u32 Cpu::op_subx(u16 op)
{
    const Size s = decode_size_field(static_cast<u8>((op >> 6U) & 3U));
    const u8 rx = static_cast<u8>((op >> 9U) & 7U);
    const u8 ry = static_cast<u8>(op & 7U);
    const bool mem_mode = (op & 0x0008U) != 0U;

    if (!mem_mode)
    {
        const u32 res = sub_with_flags(regs_.d[ry], regs_.d[rx], s, true, true, true, true);
        const EaLocation dst_loc{0U, rx, 0U, 0U, true, false, false};
        write_ea(dst_loc, s, res);
        return (s == Size::Long) ? 8U : 4U;
    }

    const EaLocation src_loc = resolve_ea(4U, ry, s);
    const u32 src = read_ea(src_loc, s);
    const EaLocation dst_loc = resolve_ea(4U, rx, s);
    const u32 dst = read_ea(dst_loc, s);
    const u32 res = sub_with_flags(src, dst, s, true, true, true, true);
    write_ea(dst_loc, s, res);
    return (s == Size::Long) ? 30U : 18U;
}

u32 Cpu::op_cmp(u16 op)
{
    const u8 dn = static_cast<u8>((op >> 9U) & 7U);
    const u8 opmode = static_cast<u8>((op >> 6U) & 7U);
    const Size s = decode_size_field(opmode);
    const u8 mode = static_cast<u8>((op >> 3U) & 7U);
    const u8 reg = static_cast<u8>(op & 7U);

    const EaLocation src_loc = resolve_ea(mode, reg, s);
    const u32 src = read_ea(src_loc, s);
    cmp_with_flags(src, regs_.d[dn], s);
    return (s == Size::Long) ? 6U : 4U;
}

u32 Cpu::op_cmpa(u16 op)
{
    const u8 an = static_cast<u8>((op >> 9U) & 7U);
    const u8 opmode = static_cast<u8>((op >> 6U) & 7U);
    const Size s = (opmode == 3U) ? Size::Word : Size::Long;
    const u8 mode = static_cast<u8>((op >> 3U) & 7U);
    const u8 reg = static_cast<u8>(op & 7U);

    const EaLocation src_loc = resolve_ea(mode, reg, s);
    const u32 src = read_ea(src_loc, s);
    const u32 src32 = (s == Size::Word) ? sign_extend_u32(src, Size::Word) : src;
    cmp_with_flags(src32, regs_.a[an], Size::Long);
    return 6U;
}

u32 Cpu::op_cmpi(u16 op)
{
    const Size s = decode_size_field(static_cast<u8>((op >> 6U) & 3U));
    const u8 mode = static_cast<u8>((op >> 3U) & 7U);
    const u8 reg = static_cast<u8>(op & 7U);

    const u32 imm = (s == Size::Long) ? fetch32() : (fetch16() & size_mask(s));
    const EaLocation dst_loc = resolve_ea(mode, reg, s);
    const u32 dst = read_ea(dst_loc, s);
    cmp_with_flags(imm, dst, s);
    return (s == Size::Long) ? 14U : 8U;
}

u32 Cpu::op_cmpm(u16 op)
{
    const u8 ax = static_cast<u8>((op >> 9U) & 7U);
    const u8 ay = static_cast<u8>(op & 7U);
    const u8 opmode = static_cast<u8>((op >> 6U) & 7U);
    const Size s = decode_size_field(static_cast<u8>(opmode - 4U));

    const EaLocation src_loc = resolve_ea(3U, ay, s);
    const u32 src = read_ea(src_loc, s);
    const EaLocation dst_loc = resolve_ea(3U, ax, s);
    const u32 dst = read_ea(dst_loc, s);
    cmp_with_flags(src, dst, s);
    return (s == Size::Long) ? 20U : 12U;
}

u32 Cpu::op_neg(u16 op)
{
    const Size s = decode_size_field(static_cast<u8>((op >> 6U) & 3U));
    const u8 mode = static_cast<u8>((op >> 3U) & 7U);
    const u8 reg = static_cast<u8>(op & 7U);

    const EaLocation dst_loc = resolve_ea(mode, reg, s);
    const u32 dst = read_ea(dst_loc, s);
    const u32 res = sub_with_flags(dst, 0U, s, false, true, false, true);
    write_ea(dst_loc, s, res);
    return (mode == 0U) ? 4U : 12U;
}

u32 Cpu::op_negx(u16 op)
{
    const Size s = decode_size_field(static_cast<u8>((op >> 6U) & 3U));
    const u8 mode = static_cast<u8>((op >> 3U) & 7U);
    const u8 reg = static_cast<u8>(op & 7U);

    const EaLocation dst_loc = resolve_ea(mode, reg, s);
    const u32 dst = read_ea(dst_loc, s);
    const u32 res = sub_with_flags(dst, 0U, s, true, true, true, true);
    write_ea(dst_loc, s, res);
    return (mode == 0U) ? 4U : 12U;
}

u32 Cpu::op_clr(u16 op)
{
    const Size s = decode_size_field(static_cast<u8>((op >> 6U) & 3U));
    const u8 mode = static_cast<u8>((op >> 3U) & 7U);
    const u8 reg = static_cast<u8>(op & 7U);

    const EaLocation dst_loc = resolve_ea(mode, reg, s);
    write_ea(dst_loc, s, 0U);
    regs_.set_n(false);
    regs_.set_z(true);
    regs_.set_v(false);
    regs_.set_c(false);
    return (mode == 0U) ? 4U : 12U;
}

u32 Cpu::op_ext(u16 op)
{
    const u8 reg = static_cast<u8>(op & 7U);
    const bool to_long = (op & 0x0040U) != 0U;

    if (to_long)
    {
        const u32 val = sign_extend_u32(regs_.d[reg], Size::Word);
        regs_.d[reg] = val;
        regs_.set_logic_flags(val, Size::Long);
    }
    else
    {
        const u32 val = sign_extend_u32(regs_.d[reg], Size::Byte) & 0xFFFFU;
        regs_.d[reg] = (regs_.d[reg] & 0xFFFF'0000U) | val;
        regs_.set_logic_flags(val, Size::Word);
    }
    return 4U;
}

u32 Cpu::op_mulu(u16 op)
{
    const u8 dn = static_cast<u8>((op >> 9U) & 7U);
    const u8 mode = static_cast<u8>((op >> 3U) & 7U);
    const u8 reg = static_cast<u8>(op & 7U);

    const EaLocation src_loc = resolve_ea(mode, reg, Size::Word);
    const u32 src = read_ea(src_loc, Size::Word) & 0xFFFFU;
    const u32 dst = regs_.d[dn] & 0xFFFFU;
    const u32 res = src * dst;

    regs_.d[dn] = res;
    regs_.set_logic_flags(res, Size::Long);
    return 70U;
}

u32 Cpu::op_muls(u16 op)
{
    const u8 dn = static_cast<u8>((op >> 9U) & 7U);
    const u8 mode = static_cast<u8>((op >> 3U) & 7U);
    const u8 reg = static_cast<u8>(op & 7U);

    const EaLocation src_loc = resolve_ea(mode, reg, Size::Word);
    const i32 src = static_cast<i16>(read_ea(src_loc, Size::Word));
    const i32 dst = static_cast<i16>(regs_.d[dn]);
    const u32 res = static_cast<u32>(src * dst);

    regs_.d[dn] = res;
    regs_.set_logic_flags(res, Size::Long);
    return 70U;
}

u32 Cpu::op_divu(u16 op)
{
    const u8 dn = static_cast<u8>((op >> 9U) & 7U);
    const u8 mode = static_cast<u8>((op >> 3U) & 7U);
    const u8 reg = static_cast<u8>(op & 7U);

    const EaLocation src_loc = resolve_ea(mode, reg, Size::Word);
    const u32 divisor = read_ea(src_loc, Size::Word) & 0xFFFFU;
    if (divisor == 0U)
    {
        raise_exception(vec::ZeroDivide, regs_.pc);
        return 42U;
    }

    const u32 dividend = regs_.d[dn];
    const u32 q = dividend / divisor;
    const u32 r = dividend % divisor;

    if (q > 0xFFFFU)
    {
        regs_.set_v(true);
        regs_.set_c(false);
        return 140U;
    }

    regs_.d[dn] = ((r & 0xFFFFU) << 16U) | (q & 0xFFFFU);
    regs_.set_logic_flags(q, Size::Word);
    return 140U;
}

u32 Cpu::op_divs(u16 op)
{
    const u8 dn = static_cast<u8>((op >> 9U) & 7U);
    const u8 mode = static_cast<u8>((op >> 3U) & 7U);
    const u8 reg = static_cast<u8>(op & 7U);

    const EaLocation src_loc = resolve_ea(mode, reg, Size::Word);
    const i32 divisor = static_cast<i16>(read_ea(src_loc, Size::Word));
    if (divisor == 0)
    {
        raise_exception(vec::ZeroDivide, regs_.pc);
        return 42U;
    }

    const i32 dividend = static_cast<i32>(regs_.d[dn]);
    if (dividend == std::numeric_limits<i32>::min() && divisor == -1)
    {
        regs_.set_v(true);
        regs_.set_c(false);
        return 158U;
    }

    const i64 q = static_cast<i64>(dividend) / divisor;
    const i64 r = static_cast<i64>(dividend) % divisor;

    if (q < -32768 || q > 32767)
    {
        regs_.set_v(true);
        regs_.set_c(false);
        return 158U;
    }

    const u16 q16 = static_cast<u16>(static_cast<i16>(q));
    const u16 r16 = static_cast<u16>(static_cast<i16>(r));
    regs_.d[dn] = (static_cast<u32>(r16) << 16U) | q16;
    regs_.set_logic_flags(q16, Size::Word);
    return 158U;
}

u32 Cpu::op_chk(u16 op)
{
    const u8 dn = static_cast<u8>((op >> 9U) & 7U);
    const u8 mode = static_cast<u8>((op >> 3U) & 7U);
    const u8 reg = static_cast<u8>(op & 7U);

    const EaLocation bound_loc = resolve_ea(mode, reg, Size::Word);
    const i16 bound = static_cast<i16>(read_ea(bound_loc, Size::Word));
    const i16 val = static_cast<i16>(regs_.d[dn] & 0xFFFFU);

    if (val < 0)
    {
        regs_.set_n(true);
        raise_exception(vec::Chk, regs_.pc);
        return 40U;
    }
    if (val > bound)
    {
        regs_.set_n(false);
        raise_exception(vec::Chk, regs_.pc);
        return 40U;
    }

    return 10U;
}

u32 Cpu::op_abcd(u16 op)
{
    const u8 rx = static_cast<u8>((op >> 9U) & 7U);
    const u8 ry = static_cast<u8>(op & 7U);
    const bool mem_mode = (op & 0x0008U) != 0U;

    if (!mem_mode)
    {
        const u8 res = add_bcd(static_cast<u8>(regs_.d[ry] & 0xFFU), static_cast<u8>(regs_.d[rx] & 0xFFU));
        regs_.d[rx] = (regs_.d[rx] & 0xFFFF'FF00U) | res;
        return 6U;
    }

    const EaLocation src_loc = resolve_ea(4U, ry, Size::Byte);
    const u8 src = static_cast<u8>(read_ea(src_loc, Size::Byte));
    const EaLocation dst_loc = resolve_ea(4U, rx, Size::Byte);
    const u8 dst = static_cast<u8>(read_ea(dst_loc, Size::Byte));
    const u8 res = add_bcd(src, dst);
    write_ea(dst_loc, Size::Byte, res);
    return 18U;
}

u32 Cpu::op_sbcd(u16 op)
{
    const u8 rx = static_cast<u8>((op >> 9U) & 7U);
    const u8 ry = static_cast<u8>(op & 7U);
    const bool mem_mode = (op & 0x0008U) != 0U;

    if (!mem_mode)
    {
        const u8 res = sub_bcd(static_cast<u8>(regs_.d[ry] & 0xFFU), static_cast<u8>(regs_.d[rx] & 0xFFU));
        regs_.d[rx] = (regs_.d[rx] & 0xFFFF'FF00U) | res;
        return 6U;
    }

    const EaLocation src_loc = resolve_ea(4U, ry, Size::Byte);
    const u8 src = static_cast<u8>(read_ea(src_loc, Size::Byte));
    const EaLocation dst_loc = resolve_ea(4U, rx, Size::Byte);
    const u8 dst = static_cast<u8>(read_ea(dst_loc, Size::Byte));
    const u8 res = sub_bcd(src, dst);
    write_ea(dst_loc, Size::Byte, res);
    return 18U;
}

u32 Cpu::op_nbcd(u16 op)
{
    const u8 mode = static_cast<u8>((op >> 3U) & 7U);
    const u8 reg = static_cast<u8>(op & 7U);

    const EaLocation dst_loc = resolve_ea(mode, reg, Size::Byte);
    const u8 dst = static_cast<u8>(read_ea(dst_loc, Size::Byte));
    const u8 res = sub_bcd(dst, 0U);
    write_ea(dst_loc, Size::Byte, res);
    return (mode == 0U) ? 6U : 12U;
}

u32 Cpu::op_tas(u16 op)
{
    const u8 mode = static_cast<u8>((op >> 3U) & 7U);
    const u8 reg = static_cast<u8>(op & 7U);

    const EaLocation dst_loc = resolve_ea(mode, reg, Size::Byte);
    const u32 val = read_ea(dst_loc, Size::Byte);
    regs_.set_logic_flags(val, Size::Byte);
    write_ea(dst_loc, Size::Byte, val | 0x80U);
    return (mode == 0U) ? 4U : 14U;
}

u32 Cpu::op_tst(u16 op)
{
    const Size s = decode_size_field(static_cast<u8>((op >> 6U) & 3U));
    const u8 mode = static_cast<u8>((op >> 3U) & 7U);
    const u8 reg = static_cast<u8>(op & 7U);

    const EaLocation src_loc = resolve_ea(mode, reg, s);
    const u32 val = read_ea(src_loc, s);
    regs_.set_logic_flags(val, s);
    return (mode == 0U) ? 4U : 8U;
}
} // namespace m68k
