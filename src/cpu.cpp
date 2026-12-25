#include "m68k/cpu.hpp"

namespace m68k
{
namespace
{
constexpr bool is_valid_ea(u8 mode, u8 reg) noexcept
{
    return mode <= 6U || (mode == 7U && reg <= 4U);
}

constexpr bool is_data_ea(u8 mode, u8 reg) noexcept
{
    return is_valid_ea(mode, reg) && mode != 1U;
}

constexpr bool is_alterable_ea(u8 mode, u8 reg) noexcept
{
    return mode <= 6U || (mode == 7U && reg <= 1U);
}

constexpr bool is_data_alterable_ea(u8 mode, u8 reg) noexcept
{
    return is_data_ea(mode, reg) && is_alterable_ea(mode, reg);
}

constexpr bool is_mem_alterable_ea(u8 mode, u8 reg) noexcept
{
    return mode >= 2U && is_alterable_ea(mode, reg);
}

constexpr bool is_control_ea(u8 mode, u8 reg) noexcept
{
    return mode == 2U || mode == 5U || mode == 6U || (mode == 7U && reg <= 3U);
}

constexpr bool is_movem_reg_to_mem_ea(u8 mode, u8 reg) noexcept
{
    return (is_control_ea(mode, reg) && is_alterable_ea(mode, reg)) || mode == 4U;
}

constexpr bool is_movem_mem_to_reg_ea(u8 mode, u8 reg) noexcept
{
    return is_control_ea(mode, reg) || mode == 3U;
}
} // namespace

Cpu::Cpu(Bus& bus)
    : bus_(bus)
    , fast_mem_(bus.fast_memory_view())
{
    reset();
}

void Cpu::throw_address_error(u32 addr, bool is_write, bool is_instr_fetch)
{
    throw AddressErrorFault{addr, is_write, is_instr_fetch};
}

void Cpu::reset()
{
    regs_ = Registers{};
    regs_.sr = 0x2700U;
    regs_.usp = 0U;
    regs_.ssp = bus_.read32(0U);
    regs_.a[7] = regs_.ssp;
    regs_.pc = bus_.read32(4U);

    instr_pc_ = regs_.pc;
    pending_ipl_ = 0U;
    nmi_pending_ = false;
    stopped_ = false;
    halted_ = false;
    exception_taken_ = false;
    in_address_error_ = false;
    total_cycles_ = 0U;
}

void Cpu::set_irq(u8 level)
{
    const u8 masked = static_cast<u8>(level & 7U);
    if (masked == 7U && pending_ipl_ != 7U)
    {
        nmi_pending_ = true;
    }
    pending_ipl_ = masked;
}

u32 Cpu::process_pending_interrupt()
{
    const bool take_nmi = (pending_ipl_ == 7U) && nmi_pending_;
    const bool take_irq = (pending_ipl_ > regs_.ipm()) && (pending_ipl_ < 7U);

    if (!take_nmi && !take_irq)
    {
        return 0U;
    }

    const u8 level = pending_ipl_;
    if (take_nmi)
    {
        nmi_pending_ = false;
    }
    stopped_ = false;

    const u8 vector = bus_.interrupt_ack(level);
    const u16 old_sr = regs_.sr;

    const u16 new_sr = static_cast<u16>((old_sr & ~Registers::SR_T & ~Registers::SR_IPM) |
        Registers::SR_S | (static_cast<u16>(level) << 8U));
    regs_.set_sr(new_sr);

    push32(regs_.pc);
    push16(old_sr);

    regs_.pc = read_mem(static_cast<u32>(vector) * 4U, Size::Long, true);
    exception_taken_ = true;
    return 44U;
}

u32 Cpu::step_slow(const std::array<Handler, 65536>& table)
{
    if (halted_)
    {
        return 0U;
    }

    if (const u32 irq_cycles = process_pending_interrupt(); irq_cycles != 0U)
    {
        total_cycles_ += irq_cycles;
        return irq_cycles;
    }

    if (stopped_)
    {
        total_cycles_ += 4U;
        return 4U;
    }

    const bool trace_active = regs_.t();
    exception_taken_ = false;
    instr_pc_ = regs_.pc;

    const u16 op = fetch16();
    const Handler handler = table[op];
    u32 cycles = (this->*handler)(op);

    if (trace_active && !exception_taken_ && !halted_)
    {
        raise_exception(vec::Trace, regs_.pc);
        cycles += 34U;
    }

    total_cycles_ += cycles;
    return cycles;
}

u32 Cpu::step()
{
    if (halted_)
    {
        return 0U;
    }

    try
    {
        return step_slow(dispatch_table());
    }
    catch (const AddressErrorFault& fault)
    {
        if (in_address_error_)
        {
            halted_ = true;
            return 0U;
        }
        raise_address_error(fault);
        if (halted_)
        {
            return 0U;
        }
        total_cycles_ += 50U;
        return 50U;
    }
}

u64 Cpu::run_cycles(u64 budget)
{
    const auto& table = dispatch_table();
    u64 executed = 0U;

    while (executed < budget && !halted_)
    {
        try
        {
            while (executed < budget)
            {
                if (halted_ || stopped_ || pending_ipl_ != 0U || regs_.t()) [[unlikely]]
                {
                    const u32 c = step_slow(table);
                    if (c == 0U)
                    {
                        return executed;
                    }
                    executed += c;
                    if (stopped_ && pending_ipl_ == 0U)
                    {
                        return executed;
                    }
                    continue;
                }

                instr_pc_ = regs_.pc;
                const u16 op = fetch16();
                const u32 c = (this->*table[op])(op);
                total_cycles_ += c;
                executed += c;
                if (stopped_ && pending_ipl_ == 0U) [[unlikely]]
                {
                    return executed;
                }
            }
        }
        catch (const AddressErrorFault& fault)
        {
            if (in_address_error_)
            {
                halted_ = true;
                break;
            }
            raise_address_error(fault);
            if (halted_)
            {
                break;
            }
            total_cycles_ += 50U;
            executed += 50U;
        }
    }

    return executed;
}

u64 Cpu::run_instructions(u64 max_instrs)
{
    const auto& table = dispatch_table();
    u64 count = 0U;

    while (count < max_instrs && !halted_)
    {
        try
        {
            while (count < max_instrs)
            {
                if (halted_ || stopped_ || pending_ipl_ != 0U || regs_.t()) [[unlikely]]
                {
                    if (stopped_ && pending_ipl_ <= regs_.ipm() && !nmi_pending_)
                    {
                        return count;
                    }
                    const u32 c = step_slow(table);
                    if (c == 0U)
                    {
                        return count;
                    }
                    ++count;
                    continue;
                }

                instr_pc_ = regs_.pc;
                const u16 op = fetch16();
                const u32 c = (this->*table[op])(op);
                total_cycles_ += c;
                ++count;
            }
        }
        catch (const AddressErrorFault& fault)
        {
            if (in_address_error_)
            {
                halted_ = true;
                break;
            }
            raise_address_error(fault);
            if (halted_)
            {
                break;
            }
            total_cycles_ += 50U;
            ++count;
        }
    }

    return count;
}

void Cpu::push16(u16 val)
{
    regs_.a[7] -= 2U;
    write_mem16(regs_.a[7], val);
}

void Cpu::push32(u32 val)
{
    regs_.a[7] -= 4U;
    write_mem32(regs_.a[7], val);
}

u16 Cpu::pop16()
{
    const u16 val = read_mem16(regs_.a[7], false);
    regs_.a[7] += 2U;
    return val;
}

u32 Cpu::pop32()
{
    const u32 val = read_mem32(regs_.a[7], false);
    regs_.a[7] += 4U;
    return val;
}

namespace
{
template <Size S>
constexpr u32 ea_step_bytes(u8 reg) noexcept
{
    if constexpr (S == Size::Byte)
    {
        return (reg == 7U) ? 2U : 1U;
    }
    return size_bytes(S);
}

template <Size S>
void write_dn_val(Registers& regs, u8 dn, u32 val) noexcept
{
    if constexpr (S == Size::Long)
    {
        regs.d[dn] = val;
    }
    else
    {
        constexpr u32 mask = size_mask(S);
        regs.d[dn] = (regs.d[dn] & ~mask) | (val & mask);
    }
}

template <Size S>
u32 add_with_flags_fast(Registers& regs, u32 src, u32 dst) noexcept
{
    constexpr u64 mask = size_mask(S);
    constexpr u64 msb = sign_bit(S);
    constexpr u32 bits = size_bits(S);

    const u64 a = dst & mask;
    const u64 b = src & mask;
    const u64 sum = a + b;
    const u32 res = static_cast<u32>(sum & mask);

    const bool carry = (sum >> bits) != 0ULL;
    const bool overflow = (((a ^ sum) & (b ^ sum)) & msb) != 0ULL;

    const u16 flags = static_cast<u16>(
        ((res & msb) != 0ULL ? Registers::SR_N : 0U) |
        (res == 0U ? Registers::SR_Z : 0U) |
        (overflow ? Registers::SR_V : 0U) |
        (carry ? (Registers::SR_C | Registers::SR_X) : 0U));
    regs.sr = static_cast<u16>((regs.sr & ~Registers::SR_CCR) | flags);
    return res;
}

template <Size S, bool UpdateX>
u32 sub_with_flags_fast(Registers& regs, u32 src, u32 dst) noexcept
{
    constexpr u64 mask = size_mask(S);
    constexpr u64 msb = sign_bit(S);

    const u64 a = dst & mask;
    const u64 b = src & mask;
    const u64 diff = (a - b) & mask;
    const u32 res = static_cast<u32>(diff);

    const bool borrow = a < b;
    const bool overflow = (((a ^ b) & (a ^ diff)) & msb) != 0ULL;

    constexpr u16 clear_mask = UpdateX ? Registers::SR_CCR : static_cast<u16>(Registers::SR_N | Registers::SR_Z | Registers::SR_V | Registers::SR_C);
    const u16 flags = static_cast<u16>(
        ((res & msb) != 0ULL ? Registers::SR_N : 0U) |
        (res == 0U ? Registers::SR_Z : 0U) |
        (overflow ? Registers::SR_V : 0U) |
        (borrow ? (UpdateX ? (Registers::SR_C | Registers::SR_X) : Registers::SR_C) : 0U));
    regs.sr = static_cast<u16>((regs.sr & ~clear_mask) | flags);
    return res;
}
} // namespace

template <Size S>
u32 Cpu::op_move_dn_dn(u16 op)
{
    const u8 src_reg = static_cast<u8>(op & 7U);
    const u8 dst_reg = static_cast<u8>((op >> 9U) & 7U);
    const u32 val = mask_value(regs_.d[src_reg], S);
    write_dn_val<S>(regs_, dst_reg, val);
    regs_.set_logic_flags(val, S);
    return (S == Size::Long) ? 12U : 8U;
}

template <Size S>
u32 Cpu::op_move_an_dn(u16 op)
{
    const u8 src_reg = static_cast<u8>(op & 7U);
    const u8 dst_reg = static_cast<u8>((op >> 9U) & 7U);
    const u32 val = mask_value(regs_.a[src_reg], S);
    write_dn_val<S>(regs_, dst_reg, val);
    regs_.set_logic_flags(val, S);
    return (S == Size::Long) ? 12U : 8U;
}

template <Size S>
u32 Cpu::op_move_imm_dn(u16 op)
{
    const u8 dst_reg = static_cast<u8>((op >> 9U) & 7U);
    u32 val = 0U;
    if constexpr (S == Size::Byte)
    {
        val = fetch16() & 0xFFU;
    }
    else if constexpr (S == Size::Word)
    {
        val = fetch16();
    }
    else
    {
        val = fetch32();
    }
    write_dn_val<S>(regs_, dst_reg, val);
    regs_.set_logic_flags(val, S);
    return (S == Size::Long) ? 12U : 8U;
}

template <Size S, u8 SrcMode>
u32 Cpu::op_move_mem_dn(u16 op)
{
    const u8 src_reg = static_cast<u8>(op & 7U);
    const u8 dst_reg = static_cast<u8>((op >> 9U) & 7U);
    u32 addr = 0U;
    if constexpr (SrcMode == 2U)
    {
        addr = regs_.a[src_reg];
    }
    else if constexpr (SrcMode == 3U)
    {
        addr = regs_.a[src_reg];
        regs_.a[src_reg] += ea_step_bytes<S>(src_reg);
    }
    else if constexpr (SrcMode == 4U)
    {
        regs_.a[src_reg] -= ea_step_bytes<S>(src_reg);
        addr = regs_.a[src_reg];
    }
    else if constexpr (SrcMode == 5U)
    {
        const i32 disp = static_cast<i16>(fetch16());
        addr = mask_addr24(static_cast<u32>(static_cast<i32>(regs_.a[src_reg]) + disp));
    }

    u32 val = 0U;
    if constexpr (S == Size::Byte)
    {
        val = read_mem8(addr);
    }
    else if constexpr (S == Size::Word)
    {
        val = read_mem16(addr, false);
    }
    else
    {
        val = read_mem32(addr, false);
    }

    write_dn_val<S>(regs_, dst_reg, val);
    regs_.set_logic_flags(val, S);
    return (S == Size::Long) ? 12U : 8U;
}

template <Size S, u8 DstMode>
u32 Cpu::op_move_dn_mem(u16 op)
{
    const u8 src_reg = static_cast<u8>(op & 7U);
    const u8 dst_reg = static_cast<u8>((op >> 9U) & 7U);
    const u32 val = mask_value(regs_.d[src_reg], S);

    u32 addr = 0U;
    if constexpr (DstMode == 2U)
    {
        addr = regs_.a[dst_reg];
    }
    else if constexpr (DstMode == 3U)
    {
        addr = regs_.a[dst_reg];
        regs_.a[dst_reg] += ea_step_bytes<S>(dst_reg);
    }
    else if constexpr (DstMode == 4U)
    {
        regs_.a[dst_reg] -= ea_step_bytes<S>(dst_reg);
        addr = regs_.a[dst_reg];
    }
    else if constexpr (DstMode == 5U)
    {
        const i32 disp = static_cast<i16>(fetch16());
        addr = mask_addr24(static_cast<u32>(static_cast<i32>(regs_.a[dst_reg]) + disp));
    }

    if constexpr (S == Size::Byte)
    {
        write_mem8(addr, static_cast<u8>(val));
    }
    else if constexpr (S == Size::Word)
    {
        write_mem16(addr, static_cast<u16>(val));
    }
    else
    {
        write_mem32(addr, val);
    }

    regs_.set_logic_flags(val, S);
    return (S == Size::Long) ? 12U : 8U;
}

template <Size S>
u32 Cpu::op_move_postinc_postinc(u16 op)
{
    const u8 src_reg = static_cast<u8>(op & 7U);
    const u8 dst_reg = static_cast<u8>((op >> 9U) & 7U);

    const u32 src_addr = regs_.a[src_reg];
    regs_.a[src_reg] += ea_step_bytes<S>(src_reg);
    u32 val = 0U;
    if constexpr (S == Size::Byte)
    {
        val = read_mem8(src_addr);
    }
    else if constexpr (S == Size::Word)
    {
        val = read_mem16(src_addr, false);
    }
    else
    {
        val = read_mem32(src_addr, false);
    }

    const u32 dst_addr = regs_.a[dst_reg];
    regs_.a[dst_reg] += ea_step_bytes<S>(dst_reg);
    if constexpr (S == Size::Byte)
    {
        write_mem8(dst_addr, static_cast<u8>(val));
    }
    else if constexpr (S == Size::Word)
    {
        write_mem16(dst_addr, static_cast<u16>(val));
    }
    else
    {
        write_mem32(dst_addr, val);
    }

    regs_.set_logic_flags(val, S);
    return (S == Size::Long) ? 12U : 8U;
}

template <Size S>
u32 Cpu::op_add_dn_dn(u16 op)
{
    const u8 dn = static_cast<u8>((op >> 9U) & 7U);
    const u8 src = static_cast<u8>(op & 7U);
    const u32 res = add_with_flags_fast<S>(regs_, regs_.d[src], regs_.d[dn]);
    write_dn_val<S>(regs_, dn, res);
    return (S == Size::Long) ? 8U : 4U;
}

template <Size S>
u32 Cpu::op_sub_dn_dn(u16 op)
{
    const u8 dn = static_cast<u8>((op >> 9U) & 7U);
    const u8 src = static_cast<u8>(op & 7U);
    const u32 res = sub_with_flags_fast<S, true>(regs_, regs_.d[src], regs_.d[dn]);
    write_dn_val<S>(regs_, dn, res);
    return (S == Size::Long) ? 8U : 4U;
}

template <Size S>
u32 Cpu::op_cmp_dn_dn(u16 op)
{
    const u8 dn = static_cast<u8>((op >> 9U) & 7U);
    const u8 src = static_cast<u8>(op & 7U);
    (void)sub_with_flags_fast<S, false>(regs_, regs_.d[src], regs_.d[dn]);
    return (S == Size::Long) ? 6U : 4U;
}

template <Size S>
u32 Cpu::op_addq_dn(u16 op)
{
    const u8 reg = static_cast<u8>(op & 7U);
    const u32 imm_raw = (op >> 9U) & 7U;
    const u32 imm = (imm_raw == 0U) ? 8U : imm_raw;
    const u32 res = add_with_flags_fast<S>(regs_, imm, regs_.d[reg]);
    write_dn_val<S>(regs_, reg, res);
    return (S == Size::Long) ? 8U : 4U;
}

template <Size S>
u32 Cpu::op_subq_dn(u16 op)
{
    const u8 reg = static_cast<u8>(op & 7U);
    const u32 imm_raw = (op >> 9U) & 7U;
    const u32 imm = (imm_raw == 0U) ? 8U : imm_raw;
    const u32 res = sub_with_flags_fast<S, true>(regs_, imm, regs_.d[reg]);
    write_dn_val<S>(regs_, reg, res);
    return (S == Size::Long) ? 8U : 4U;
}

u32 Cpu::op_addq_an(u16 op)
{
    const u8 reg = static_cast<u8>(op & 7U);
    const u32 imm_raw = (op >> 9U) & 7U;
    const u32 imm = (imm_raw == 0U) ? 8U : imm_raw;
    regs_.a[reg] += imm;
    return 8U;
}

u32 Cpu::op_subq_an(u16 op)
{
    const u8 reg = static_cast<u8>(op & 7U);
    const u32 imm_raw = (op >> 9U) & 7U;
    const u32 imm = (imm_raw == 0U) ? 8U : imm_raw;
    regs_.a[reg] -= imm;
    return 8U;
}

u32 Cpu::op_bra_short(u16 op)
{
    const i8 disp = static_cast<i8>(op & 0xFFU);
    regs_.pc = mask_addr24(static_cast<u32>(static_cast<i32>(regs_.pc) + disp));
    return 10U;
}

u32 Cpu::op_bra_word(u16)
{
    const u32 base = regs_.pc;
    const i16 disp = static_cast<i16>(fetch16());
    regs_.pc = mask_addr24(static_cast<u32>(static_cast<i32>(base) + disp));
    return 10U;
}

u32 Cpu::op_bsr_short(u16 op)
{
    const u32 base = regs_.pc;
    const i8 disp = static_cast<i8>(op & 0xFFU);
    push32(base);
    regs_.pc = mask_addr24(static_cast<u32>(static_cast<i32>(base) + disp));
    return 18U;
}

u32 Cpu::op_bsr_word(u16)
{
    const u32 base = regs_.pc;
    const i16 disp = static_cast<i16>(fetch16());
    push32(regs_.pc);
    regs_.pc = mask_addr24(static_cast<u32>(static_cast<i32>(base) + disp));
    return 18U;
}

template <Condition CC>
u32 Cpu::op_bcc_short(u16 op)
{
    if (regs_.eval_condition_static<CC>())
    {
        const i8 disp = static_cast<i8>(op & 0xFFU);
        regs_.pc = mask_addr24(static_cast<u32>(static_cast<i32>(regs_.pc) + disp));
        return 10U;
    }
    return 8U;
}

template <Condition CC>
u32 Cpu::op_bcc_word(u16)
{
    const u32 base = regs_.pc;
    const i16 disp = static_cast<i16>(fetch16());
    if (regs_.eval_condition_static<CC>())
    {
        regs_.pc = mask_addr24(static_cast<u32>(static_cast<i32>(base) + disp));
        return 10U;
    }
    return 12U;
}

u32 Cpu::op_dbra(u16 op)
{
    const u8 reg = static_cast<u8>(op & 7U);
    const u32 base = regs_.pc;
    const i16 disp = static_cast<i16>(fetch16());

    const u16 count = static_cast<u16>((regs_.d[reg] & 0xFFFFU) - 1U);
    regs_.d[reg] = (regs_.d[reg] & 0xFFFF'0000U) | count;

    if (count != 0xFFFFU)
    {
        regs_.pc = mask_addr24(static_cast<u32>(static_cast<i32>(base) + disp));
        return 10U;
    }
    return 14U;
}

u32 Cpu::calc_brief_index(u32 base_addr)
{
    const u16 ext = fetch16();
    const i32 disp = static_cast<i8>(ext & 0xFFU);
    const u8 xreg = static_cast<u8>((ext >> 12U) & 7U);
    const bool is_addr_idx = (ext & 0x8000U) != 0U;
    const bool is_long_idx = (ext & 0x0800U) != 0U;

    const u32 raw_idx = is_addr_idx ? regs_.a[xreg] : regs_.d[xreg];
    const i32 idx = is_long_idx ? static_cast<i32>(raw_idx) : static_cast<i32>(static_cast<i16>(raw_idx & 0xFFFFU));

    return mask_addr24(static_cast<u32>(static_cast<i32>(base_addr) + disp + idx));
}

EaLocation Cpu::resolve_ea(u8 mode, u8 reg, Size s)
{
    EaLocation loc{};
    loc.mode = mode;
    loc.reg = reg;

    switch (mode)
    {
    case 0U: // Dn
        loc.is_reg = true;
        loc.is_addr_reg = false;
        break;
    case 1U: // An
        loc.is_reg = true;
        loc.is_addr_reg = true;
        break;
    case 2U: // (An)
        loc.addr = regs_.a[reg];
        break;
    case 3U: // (An)+
    {
        loc.addr = regs_.a[reg];
        u32 step_bytes = size_bytes(s);
        if (reg == 7U && s == Size::Byte)
        {
            step_bytes = 2U;
        }
        regs_.a[reg] += step_bytes;
        break;
    }
    case 4U: // -(An)
    {
        u32 step_bytes = size_bytes(s);
        if (reg == 7U && s == Size::Byte)
        {
            step_bytes = 2U;
        }
        regs_.a[reg] -= step_bytes;
        loc.addr = regs_.a[reg];
        break;
    }
    case 5U: // (d16, An)
    {
        const i32 disp = static_cast<i16>(fetch16());
        loc.addr = mask_addr24(static_cast<u32>(static_cast<i32>(regs_.a[reg]) + disp));
        break;
    }
    case 6U: // (d8, An, Xn)
        loc.addr = calc_brief_index(regs_.a[reg]);
        break;
    case 7U:
        switch (reg)
        {
        case 0U: // (xxx).W
            loc.addr = mask_addr24(static_cast<u32>(static_cast<i32>(static_cast<i16>(fetch16()))));
            break;
        case 1U: // (xxx).L
            loc.addr = mask_addr24(fetch32());
            break;
        case 2U: // (d16, PC)
        {
            const u32 pc_base = regs_.pc;
            const i32 disp = static_cast<i16>(fetch16());
            loc.addr = mask_addr24(static_cast<u32>(static_cast<i32>(pc_base) + disp));
            break;
        }
        case 3U: // (d8, PC, Xn)
        {
            const u32 pc_base = regs_.pc;
            loc.addr = calc_brief_index(pc_base);
            break;
        }
        case 4U: // #imm
            loc.is_imm = true;
            if (s == Size::Byte)
            {
                loc.imm_val = fetch16() & 0xFFU;
            }
            else if (s == Size::Word)
            {
                loc.imm_val = fetch16();
            }
            else
            {
                loc.imm_val = fetch32();
            }
            break;
        default:
            break;
        }
        break;
    default:
        break;
    }

    return loc;
}

u32 Cpu::read_ea(const EaLocation& loc, Size s)
{
    if (loc.is_imm)
    {
        return mask_value(loc.imm_val, s);
    }

    if (loc.is_reg)
    {
        const u32 val = loc.is_addr_reg ? regs_.a[loc.reg] : regs_.d[loc.reg];
        return mask_value(val, s);
    }

    return read_mem(loc.addr, s, false);
}

void Cpu::write_ea(const EaLocation& loc, Size s, u32 val)
{
    if (loc.is_reg)
    {
        if (loc.is_addr_reg)
        {
            if (s == Size::Word)
            {
                regs_.a[loc.reg] = sign_extend_u32(val, Size::Word);
            }
            else
            {
                regs_.a[loc.reg] = val;
            }
        }
        else
        {
            const u32 mask = size_mask(s);
            regs_.d[loc.reg] = (regs_.d[loc.reg] & ~mask) | (val & mask);
        }
        return;
    }

    write_mem(loc.addr, s, val);
}

u32 Cpu::calc_control_ea(u8 mode, u8 reg)
{
    switch (mode)
    {
    case 2U:
        return mask_addr24(regs_.a[reg]);
    case 5U:
    {
        const i32 disp = static_cast<i16>(fetch16());
        return mask_addr24(static_cast<u32>(static_cast<i32>(regs_.a[reg]) + disp));
    }
    case 6U:
        return calc_brief_index(regs_.a[reg]);
    case 7U:
        switch (reg)
        {
        case 0U:
            return mask_addr24(static_cast<u32>(static_cast<i32>(static_cast<i16>(fetch16()))));
        case 1U:
            return mask_addr24(fetch32());
        case 2U:
        {
            const u32 pc_base = regs_.pc;
            const i32 disp = static_cast<i16>(fetch16());
            return mask_addr24(static_cast<u32>(static_cast<i32>(pc_base) + disp));
        }
        case 3U:
        {
            const u32 pc_base = regs_.pc;
            return calc_brief_index(pc_base);
        }
        default:
            break;
        }
        break;
    default:
        break;
    }
    return 0U;
}

bool Cpu::check_privilege()
{
    if (!regs_.s())
    {
        raise_exception(vec::PrivilegeViolation, instr_pc_);
        return false;
    }
    return true;
}

void Cpu::raise_exception(u8 vector, u32 saved_pc)
{
    const u16 old_sr = regs_.sr;
    const u16 new_sr = static_cast<u16>((old_sr & ~Registers::SR_T) | Registers::SR_S);
    regs_.set_sr(new_sr);

    push32(saved_pc);
    push16(old_sr);

    regs_.pc = read_mem(static_cast<u32>(vector) * 4U, Size::Long, true);
    exception_taken_ = true;
}

void Cpu::raise_address_error(const AddressErrorFault& fault)
{
    in_address_error_ = true;

    try
    {
        const u16 old_sr = regs_.sr;
        const u16 new_sr = static_cast<u16>((old_sr & ~Registers::SR_T) | Registers::SR_S);
        regs_.set_sr(new_sr);

        const u16 ir = bus_.peek16(instr_pc_);
        u16 ssw = (old_sr & Registers::SR_S) ? 0x0004U : 0x0000U;
        ssw |= fault.is_instr_fetch ? 0x0002U : 0x0001U;
        if (!fault.is_write)
        {
            ssw |= 0x0010U;
        }
        if (!fault.is_instr_fetch)
        {
            ssw |= 0x0008U;
        }

        push32(instr_pc_);
        push16(old_sr);
        push16(ir);
        push32(fault.addr);
        push16(ssw);

        regs_.pc = read_mem(static_cast<u32>(vec::AddressError) * 4U, Size::Long, true);
        exception_taken_ = true;
    }
    catch (const AddressErrorFault&)
    {
        halted_ = true;
    }

    in_address_error_ = false;
}

const std::array<Cpu::Handler, 65536>& Cpu::dispatch_table()
{
    static std::array<Handler, 65536> table{};
    static const bool initialized = []()
    {
        populate_dispatch_table(table);
        return true;
    }();
    (void)initialized;
    return table;
}

void Cpu::populate_dispatch_table(std::array<Handler, 65536>& table)
{
    table.fill(&Cpu::op_illegal);

    for (u32 i = 0; i < 65536U; ++i)
    {
        const u16 op = static_cast<u16>(i);
        const u8 top = static_cast<u8>((op >> 12U) & 0xFU);
        const u8 ea_mode = static_cast<u8>((op >> 3U) & 7U);
        const u8 ea_reg = static_cast<u8>(op & 7U);
        const u8 opmode = static_cast<u8>((op >> 6U) & 7U);
        const u8 sz = static_cast<u8>((op >> 6U) & 3U);

        switch (top)
        {
        case 0x0U:
            if (op == 0x003CU)
            {
                table[i] = &Cpu::op_ori_ccr;
            }
            else if (op == 0x007CU)
            {
                table[i] = &Cpu::op_ori_sr;
            }
            else if (op == 0x023CU)
            {
                table[i] = &Cpu::op_andi_ccr;
            }
            else if (op == 0x027CU)
            {
                table[i] = &Cpu::op_andi_sr;
            }
            else if (op == 0x0A3CU)
            {
                table[i] = &Cpu::op_eori_ccr;
            }
            else if (op == 0x0A7CU)
            {
                table[i] = &Cpu::op_eori_sr;
            }
            else if ((op & 0xF138U) == 0x0108U)
            {
                table[i] = &Cpu::op_movep;
            }
            else if ((op & 0x0100U) == 0x0100U)
            {
                const u8 bit_op = static_cast<u8>((op >> 6U) & 3U);
                if (bit_op == 0U)
                {
                    if (is_data_ea(ea_mode, ea_reg))
                    {
                        table[i] = &Cpu::op_bit_dyn;
                    }
                }
                else if (is_data_alterable_ea(ea_mode, ea_reg))
                {
                    table[i] = &Cpu::op_bit_dyn;
                }
            }
            else if ((op & 0xFF00U) == 0x0800U)
            {
                const u8 bit_op = static_cast<u8>((op >> 6U) & 3U);
                if (bit_op == 0U)
                {
                    if (is_data_ea(ea_mode, ea_reg) && !(ea_mode == 7U && ea_reg == 4U))
                    {
                        table[i] = &Cpu::op_bit_imm;
                    }
                }
                else if (is_data_alterable_ea(ea_mode, ea_reg))
                {
                    table[i] = &Cpu::op_bit_imm;
                }
            }
            else if (sz <= 2U && is_data_alterable_ea(ea_mode, ea_reg))
            {
                const u16 base = op & 0xFF00U;
                if (base == 0x0000U)
                {
                    table[i] = &Cpu::op_ori;
                }
                else if (base == 0x0200U)
                {
                    table[i] = &Cpu::op_andi;
                }
                else if (base == 0x0400U)
                {
                    table[i] = &Cpu::op_subi;
                }
                else if (base == 0x0600U)
                {
                    table[i] = &Cpu::op_addi;
                }
                else if (base == 0x0A00U)
                {
                    table[i] = &Cpu::op_eori;
                }
                else if (base == 0x0C00U)
                {
                    table[i] = &Cpu::op_cmpi;
                }
            }
            break;

        case 0x1U:
        case 0x2U:
        case 0x3U:
        {
            const u8 dst_mode = static_cast<u8>((op >> 6U) & 7U);
            const u8 dst_reg = static_cast<u8>((op >> 9U) & 7U);
            const bool src_ok = (top == 0x1U) ? is_data_ea(ea_mode, ea_reg) : is_valid_ea(ea_mode, ea_reg);
            if (src_ok)
            {
                if (dst_mode == 1U)
                {
                    if (top != 0x1U)
                    {
                        table[i] = &Cpu::op_movea;
                    }
                }
                else if (is_data_alterable_ea(dst_mode, dst_reg))
                {
                    if (top == 0x1U)
                    {
                        if (dst_mode == 0U && ea_mode == 0U)
                        {
                            table[i] = &Cpu::op_move_dn_dn<Size::Byte>;
                        }
                        else if (dst_mode == 0U && ea_mode == 2U)
                        {
                            table[i] = &Cpu::op_move_mem_dn<Size::Byte, 2U>;
                        }
                        else if (dst_mode == 0U && ea_mode == 3U)
                        {
                            table[i] = &Cpu::op_move_mem_dn<Size::Byte, 3U>;
                        }
                        else if (dst_mode == 0U && ea_mode == 4U)
                        {
                            table[i] = &Cpu::op_move_mem_dn<Size::Byte, 4U>;
                        }
                        else if (dst_mode == 0U && ea_mode == 5U)
                        {
                            table[i] = &Cpu::op_move_mem_dn<Size::Byte, 5U>;
                        }
                        else if (dst_mode == 0U && ea_mode == 7U && ea_reg == 4U)
                        {
                            table[i] = &Cpu::op_move_imm_dn<Size::Byte>;
                        }
                        else if (ea_mode == 0U && dst_mode == 2U)
                        {
                            table[i] = &Cpu::op_move_dn_mem<Size::Byte, 2U>;
                        }
                        else if (ea_mode == 0U && dst_mode == 3U)
                        {
                            table[i] = &Cpu::op_move_dn_mem<Size::Byte, 3U>;
                        }
                        else if (ea_mode == 0U && dst_mode == 4U)
                        {
                            table[i] = &Cpu::op_move_dn_mem<Size::Byte, 4U>;
                        }
                        else if (ea_mode == 0U && dst_mode == 5U)
                        {
                            table[i] = &Cpu::op_move_dn_mem<Size::Byte, 5U>;
                        }
                        else if (ea_mode == 3U && dst_mode == 3U)
                        {
                            table[i] = &Cpu::op_move_postinc_postinc<Size::Byte>;
                        }
                        else
                        {
                            table[i] = &Cpu::op_move;
                        }
                    }
                    else if (top == 0x3U)
                    {
                        if (dst_mode == 0U && ea_mode == 0U)
                        {
                            table[i] = &Cpu::op_move_dn_dn<Size::Word>;
                        }
                        else if (dst_mode == 0U && ea_mode == 1U)
                        {
                            table[i] = &Cpu::op_move_an_dn<Size::Word>;
                        }
                        else if (dst_mode == 0U && ea_mode == 2U)
                        {
                            table[i] = &Cpu::op_move_mem_dn<Size::Word, 2U>;
                        }
                        else if (dst_mode == 0U && ea_mode == 3U)
                        {
                            table[i] = &Cpu::op_move_mem_dn<Size::Word, 3U>;
                        }
                        else if (dst_mode == 0U && ea_mode == 4U)
                        {
                            table[i] = &Cpu::op_move_mem_dn<Size::Word, 4U>;
                        }
                        else if (dst_mode == 0U && ea_mode == 5U)
                        {
                            table[i] = &Cpu::op_move_mem_dn<Size::Word, 5U>;
                        }
                        else if (dst_mode == 0U && ea_mode == 7U && ea_reg == 4U)
                        {
                            table[i] = &Cpu::op_move_imm_dn<Size::Word>;
                        }
                        else if (ea_mode == 0U && dst_mode == 2U)
                        {
                            table[i] = &Cpu::op_move_dn_mem<Size::Word, 2U>;
                        }
                        else if (ea_mode == 0U && dst_mode == 3U)
                        {
                            table[i] = &Cpu::op_move_dn_mem<Size::Word, 3U>;
                        }
                        else if (ea_mode == 0U && dst_mode == 4U)
                        {
                            table[i] = &Cpu::op_move_dn_mem<Size::Word, 4U>;
                        }
                        else if (ea_mode == 0U && dst_mode == 5U)
                        {
                            table[i] = &Cpu::op_move_dn_mem<Size::Word, 5U>;
                        }
                        else if (ea_mode == 3U && dst_mode == 3U)
                        {
                            table[i] = &Cpu::op_move_postinc_postinc<Size::Word>;
                        }
                        else
                        {
                            table[i] = &Cpu::op_move;
                        }
                    }
                    else
                    {
                        if (dst_mode == 0U && ea_mode == 0U)
                        {
                            table[i] = &Cpu::op_move_dn_dn<Size::Long>;
                        }
                        else if (dst_mode == 0U && ea_mode == 1U)
                        {
                            table[i] = &Cpu::op_move_an_dn<Size::Long>;
                        }
                        else if (dst_mode == 0U && ea_mode == 2U)
                        {
                            table[i] = &Cpu::op_move_mem_dn<Size::Long, 2U>;
                        }
                        else if (dst_mode == 0U && ea_mode == 3U)
                        {
                            table[i] = &Cpu::op_move_mem_dn<Size::Long, 3U>;
                        }
                        else if (dst_mode == 0U && ea_mode == 4U)
                        {
                            table[i] = &Cpu::op_move_mem_dn<Size::Long, 4U>;
                        }
                        else if (dst_mode == 0U && ea_mode == 5U)
                        {
                            table[i] = &Cpu::op_move_mem_dn<Size::Long, 5U>;
                        }
                        else if (dst_mode == 0U && ea_mode == 7U && ea_reg == 4U)
                        {
                            table[i] = &Cpu::op_move_imm_dn<Size::Long>;
                        }
                        else if (ea_mode == 0U && dst_mode == 2U)
                        {
                            table[i] = &Cpu::op_move_dn_mem<Size::Long, 2U>;
                        }
                        else if (ea_mode == 0U && dst_mode == 3U)
                        {
                            table[i] = &Cpu::op_move_dn_mem<Size::Long, 3U>;
                        }
                        else if (ea_mode == 0U && dst_mode == 4U)
                        {
                            table[i] = &Cpu::op_move_dn_mem<Size::Long, 4U>;
                        }
                        else if (ea_mode == 0U && dst_mode == 5U)
                        {
                            table[i] = &Cpu::op_move_dn_mem<Size::Long, 5U>;
                        }
                        else if (ea_mode == 3U && dst_mode == 3U)
                        {
                            table[i] = &Cpu::op_move_postinc_postinc<Size::Long>;
                        }
                        else
                        {
                            table[i] = &Cpu::op_move;
                        }
                    }
                }
            }
            break;
        }

        case 0x4U:
            if (op == 0x4AFCU)
            {
                table[i] = &Cpu::op_illegal;
            }
            else if (op == 0x4E70U)
            {
                table[i] = &Cpu::op_reset;
            }
            else if (op == 0x4E71U)
            {
                table[i] = &Cpu::op_nop;
            }
            else if (op == 0x4E72U)
            {
                table[i] = &Cpu::op_stop;
            }
            else if (op == 0x4E73U)
            {
                table[i] = &Cpu::op_rte;
            }
            else if (op == 0x4E75U)
            {
                table[i] = &Cpu::op_rts;
            }
            else if (op == 0x4E76U)
            {
                table[i] = &Cpu::op_trapv;
            }
            else if (op == 0x4E77U)
            {
                table[i] = &Cpu::op_rtr;
            }
            else if ((op & 0xFFF0U) == 0x4E40U)
            {
                table[i] = &Cpu::op_trap;
            }
            else if ((op & 0xFFF8U) == 0x4E50U)
            {
                table[i] = &Cpu::op_link;
            }
            else if ((op & 0xFFF8U) == 0x4E58U)
            {
                table[i] = &Cpu::op_unlk;
            }
            else if ((op & 0xFFF0U) == 0x4E60U)
            {
                table[i] = &Cpu::op_move_usp;
            }
            else if ((op & 0xFFC0U) == 0x4E80U)
            {
                if (is_control_ea(ea_mode, ea_reg))
                {
                    table[i] = &Cpu::op_jsr;
                }
            }
            else if ((op & 0xFFC0U) == 0x4EC0U)
            {
                if (is_control_ea(ea_mode, ea_reg))
                {
                    table[i] = &Cpu::op_jmp;
                }
            }
            else if ((op & 0xF1C0U) == 0x4180U)
            {
                if (is_data_ea(ea_mode, ea_reg))
                {
                    table[i] = &Cpu::op_chk;
                }
            }
            else if ((op & 0xF1C0U) == 0x41C0U)
            {
                if (is_control_ea(ea_mode, ea_reg))
                {
                    table[i] = &Cpu::op_lea;
                }
            }
            else if ((op & 0xFFC0U) == 0x40C0U)
            {
                if (is_data_alterable_ea(ea_mode, ea_reg))
                {
                    table[i] = &Cpu::op_move_from_sr;
                }
            }
            else if ((op & 0xFFC0U) == 0x44C0U)
            {
                if (is_data_ea(ea_mode, ea_reg))
                {
                    table[i] = &Cpu::op_move_to_ccr;
                }
            }
            else if ((op & 0xFFC0U) == 0x46C0U)
            {
                if (is_data_ea(ea_mode, ea_reg))
                {
                    table[i] = &Cpu::op_move_to_sr;
                }
            }
            else if ((op & 0xFFC0U) == 0x4AC0U)
            {
                if (is_data_alterable_ea(ea_mode, ea_reg))
                {
                    table[i] = &Cpu::op_tas;
                }
            }
            else if ((op & 0xFFF8U) == 0x4840U)
            {
                table[i] = &Cpu::op_swap;
            }
            else if ((op & 0xFFC0U) == 0x4840U)
            {
                if (is_control_ea(ea_mode, ea_reg))
                {
                    table[i] = &Cpu::op_pea;
                }
            }
            else if ((op & 0xFFF8U) == 0x4880U || (op & 0xFFF8U) == 0x48C0U)
            {
                table[i] = &Cpu::op_ext;
            }
            else if ((op & 0xFF80U) == 0x4880U)
            {
                if (is_movem_reg_to_mem_ea(ea_mode, ea_reg))
                {
                    table[i] = &Cpu::op_movem;
                }
            }
            else if ((op & 0xFF80U) == 0x4C80U)
            {
                if (is_movem_mem_to_reg_ea(ea_mode, ea_reg))
                {
                    table[i] = &Cpu::op_movem;
                }
            }
            else if ((op & 0xFFC0U) == 0x4800U)
            {
                if (is_data_alterable_ea(ea_mode, ea_reg))
                {
                    table[i] = &Cpu::op_nbcd;
                }
            }
            else if ((op & 0xFF00U) == 0x4000U && sz <= 2U)
            {
                if (is_data_alterable_ea(ea_mode, ea_reg))
                {
                    table[i] = &Cpu::op_negx;
                }
            }
            else if ((op & 0xFF00U) == 0x4200U && sz <= 2U)
            {
                if (is_data_alterable_ea(ea_mode, ea_reg))
                {
                    table[i] = &Cpu::op_clr;
                }
            }
            else if ((op & 0xFF00U) == 0x4400U && sz <= 2U)
            {
                if (is_data_alterable_ea(ea_mode, ea_reg))
                {
                    table[i] = &Cpu::op_neg;
                }
            }
            else if ((op & 0xFF00U) == 0x4600U && sz <= 2U)
            {
                if (is_data_alterable_ea(ea_mode, ea_reg))
                {
                    table[i] = &Cpu::op_not;
                }
            }
            else if ((op & 0xFF00U) == 0x4A00U && sz <= 2U)
            {
                if (is_data_alterable_ea(ea_mode, ea_reg))
                {
                    table[i] = &Cpu::op_tst;
                }
            }
            break;

        case 0x5U:
            if ((op & 0xF0C0U) == 0x50C0U)
            {
                if (ea_mode == 1U)
                {
                    table[i] = ((op & 0x0F00U) == 0x0100U) ? &Cpu::op_dbra : &Cpu::op_dbcc;
                }
                else if (is_data_alterable_ea(ea_mode, ea_reg))
                {
                    table[i] = &Cpu::op_scc;
                }
            }
            else if (sz <= 2U)
            {
                const bool is_subq = (op & 0x0100U) != 0U;
                if (ea_mode == 1U && sz != 0U)
                {
                    table[i] = is_subq ? &Cpu::op_subq_an : &Cpu::op_addq_an;
                }
                else if (ea_mode == 0U)
                {
                    if (sz == 0U)
                    {
                        table[i] = is_subq ? &Cpu::op_subq_dn<Size::Byte> : &Cpu::op_addq_dn<Size::Byte>;
                    }
                    else if (sz == 1U)
                    {
                        table[i] = is_subq ? &Cpu::op_subq_dn<Size::Word> : &Cpu::op_addq_dn<Size::Word>;
                    }
                    else
                    {
                        table[i] = is_subq ? &Cpu::op_subq_dn<Size::Long> : &Cpu::op_addq_dn<Size::Long>;
                    }
                }
                else if (ea_mode != 1U && is_data_alterable_ea(ea_mode, ea_reg))
                {
                    table[i] = is_subq ? &Cpu::op_subq : &Cpu::op_addq;
                }
            }
            break;

        case 0x6U:
        {
            const u8 cc = static_cast<u8>((op >> 8U) & 0xFU);
            const bool is_short = (op & 0xFFU) != 0U;
            switch (cc)
            {
            case 0U:
                table[i] = is_short ? &Cpu::op_bra_short : &Cpu::op_bra_word;
                break;
            case 1U:
                table[i] = is_short ? &Cpu::op_bsr_short : &Cpu::op_bsr_word;
                break;
            case 2U:
                table[i] = is_short ? &Cpu::op_bcc_short<Condition::HI> : &Cpu::op_bcc_word<Condition::HI>;
                break;
            case 3U:
                table[i] = is_short ? &Cpu::op_bcc_short<Condition::LS> : &Cpu::op_bcc_word<Condition::LS>;
                break;
            case 4U:
                table[i] = is_short ? &Cpu::op_bcc_short<Condition::CC> : &Cpu::op_bcc_word<Condition::CC>;
                break;
            case 5U:
                table[i] = is_short ? &Cpu::op_bcc_short<Condition::CS> : &Cpu::op_bcc_word<Condition::CS>;
                break;
            case 6U:
                table[i] = is_short ? &Cpu::op_bcc_short<Condition::NE> : &Cpu::op_bcc_word<Condition::NE>;
                break;
            case 7U:
                table[i] = is_short ? &Cpu::op_bcc_short<Condition::EQ> : &Cpu::op_bcc_word<Condition::EQ>;
                break;
            case 8U:
                table[i] = is_short ? &Cpu::op_bcc_short<Condition::VC> : &Cpu::op_bcc_word<Condition::VC>;
                break;
            case 9U:
                table[i] = is_short ? &Cpu::op_bcc_short<Condition::VS> : &Cpu::op_bcc_word<Condition::VS>;
                break;
            case 10U:
                table[i] = is_short ? &Cpu::op_bcc_short<Condition::PL> : &Cpu::op_bcc_word<Condition::PL>;
                break;
            case 11U:
                table[i] = is_short ? &Cpu::op_bcc_short<Condition::MI> : &Cpu::op_bcc_word<Condition::MI>;
                break;
            case 12U:
                table[i] = is_short ? &Cpu::op_bcc_short<Condition::GE> : &Cpu::op_bcc_word<Condition::GE>;
                break;
            case 13U:
                table[i] = is_short ? &Cpu::op_bcc_short<Condition::LT> : &Cpu::op_bcc_word<Condition::LT>;
                break;
            case 14U:
                table[i] = is_short ? &Cpu::op_bcc_short<Condition::GT> : &Cpu::op_bcc_word<Condition::GT>;
                break;
            case 15U:
                table[i] = is_short ? &Cpu::op_bcc_short<Condition::LE> : &Cpu::op_bcc_word<Condition::LE>;
                break;
            default:
                table[i] = &Cpu::op_bcc;
                break;
            }
            break;
        }

        case 0x7U:
            if ((op & 0xF100U) == 0x7000U)
            {
                table[i] = &Cpu::op_moveq;
            }
            break;

        case 0x8U:
            if ((op & 0xF1C0U) == 0x80C0U)
            {
                if (is_data_ea(ea_mode, ea_reg))
                {
                    table[i] = &Cpu::op_divu;
                }
            }
            else if ((op & 0xF1C0U) == 0x81C0U)
            {
                if (is_data_ea(ea_mode, ea_reg))
                {
                    table[i] = &Cpu::op_divs;
                }
            }
            else if ((op & 0xF1F0U) == 0x8100U)
            {
                table[i] = &Cpu::op_sbcd;
            }
            else if (opmode <= 2U)
            {
                if (is_data_ea(ea_mode, ea_reg))
                {
                    table[i] = &Cpu::op_or;
                }
            }
            else if (opmode >= 4U && opmode <= 6U)
            {
                if (is_mem_alterable_ea(ea_mode, ea_reg))
                {
                    table[i] = &Cpu::op_or;
                }
            }
            break;

        case 0x9U:
            if ((op & 0xF130U) == 0x9100U && sz <= 2U)
            {
                table[i] = &Cpu::op_subx;
            }
            else if (opmode == 3U || opmode == 7U)
            {
                if (is_valid_ea(ea_mode, ea_reg))
                {
                    table[i] = &Cpu::op_suba;
                }
            }
            else if (opmode <= 2U)
            {
                const bool ea_ok = (opmode == 0U) ? is_data_ea(ea_mode, ea_reg) : is_valid_ea(ea_mode, ea_reg);
                if (ea_ok)
                {
                    if (ea_mode == 0U)
                    {
                        table[i] = (opmode == 0U)
                            ? &Cpu::op_sub_dn_dn<Size::Byte>
                            : ((opmode == 1U) ? &Cpu::op_sub_dn_dn<Size::Word> : &Cpu::op_sub_dn_dn<Size::Long>);
                    }
                    else
                    {
                        table[i] = &Cpu::op_sub;
                    }
                }
            }
            else if (opmode >= 4U && opmode <= 6U)
            {
                if (is_mem_alterable_ea(ea_mode, ea_reg))
                {
                    table[i] = &Cpu::op_sub;
                }
            }
            break;

        case 0xAU:
            table[i] = &Cpu::op_line_a;
            break;

        case 0xBU:
            if (opmode == 3U || opmode == 7U)
            {
                if (is_valid_ea(ea_mode, ea_reg))
                {
                    table[i] = &Cpu::op_cmpa;
                }
            }
            else if (opmode <= 2U)
            {
                const bool ea_ok = (opmode == 0U) ? is_data_ea(ea_mode, ea_reg) : is_valid_ea(ea_mode, ea_reg);
                if (ea_ok)
                {
                    if (ea_mode == 0U)
                    {
                        table[i] = (opmode == 0U)
                            ? &Cpu::op_cmp_dn_dn<Size::Byte>
                            : ((opmode == 1U) ? &Cpu::op_cmp_dn_dn<Size::Word> : &Cpu::op_cmp_dn_dn<Size::Long>);
                    }
                    else
                    {
                        table[i] = &Cpu::op_cmp;
                    }
                }
            }
            else if (opmode >= 4U && opmode <= 6U)
            {
                if (ea_mode == 1U)
                {
                    table[i] = &Cpu::op_cmpm;
                }
                else if (is_data_alterable_ea(ea_mode, ea_reg))
                {
                    table[i] = &Cpu::op_eor;
                }
            }
            break;

        case 0xCU:
            if ((op & 0xF1C0U) == 0xC0C0U)
            {
                if (is_data_ea(ea_mode, ea_reg))
                {
                    table[i] = &Cpu::op_mulu;
                }
            }
            else if ((op & 0xF1C0U) == 0xC1C0U)
            {
                if (is_data_ea(ea_mode, ea_reg))
                {
                    table[i] = &Cpu::op_muls;
                }
            }
            else if ((op & 0xF1F0U) == 0xC100U)
            {
                table[i] = &Cpu::op_abcd;
            }
            else if ((op & 0xF1F8U) == 0xC140U || (op & 0xF1F8U) == 0xC148U || (op & 0xF1F8U) == 0xC188U)
            {
                table[i] = &Cpu::op_exg;
            }
            else if (opmode <= 2U)
            {
                if (is_data_ea(ea_mode, ea_reg))
                {
                    table[i] = &Cpu::op_and;
                }
            }
            else if (opmode >= 4U && opmode <= 6U)
            {
                if (is_mem_alterable_ea(ea_mode, ea_reg))
                {
                    table[i] = &Cpu::op_and;
                }
            }
            break;

        case 0xDU:
            if ((op & 0xF130U) == 0xD100U && sz <= 2U)
            {
                table[i] = &Cpu::op_addx;
            }
            else if (opmode == 3U || opmode == 7U)
            {
                if (is_valid_ea(ea_mode, ea_reg))
                {
                    table[i] = &Cpu::op_adda;
                }
            }
            else if (opmode <= 2U)
            {
                const bool ea_ok = (opmode == 0U) ? is_data_ea(ea_mode, ea_reg) : is_valid_ea(ea_mode, ea_reg);
                if (ea_ok)
                {
                    if (ea_mode == 0U)
                    {
                        table[i] = (opmode == 0U)
                            ? &Cpu::op_add_dn_dn<Size::Byte>
                            : ((opmode == 1U) ? &Cpu::op_add_dn_dn<Size::Word> : &Cpu::op_add_dn_dn<Size::Long>);
                    }
                    else
                    {
                        table[i] = &Cpu::op_add;
                    }
                }
            }
            else if (opmode >= 4U && opmode <= 6U)
            {
                if (is_mem_alterable_ea(ea_mode, ea_reg))
                {
                    table[i] = &Cpu::op_add;
                }
            }
            break;

        case 0xEU:
            if (sz == 3U)
            {
                if ((op & 0x0800U) == 0U && is_mem_alterable_ea(ea_mode, ea_reg))
                {
                    table[i] = &Cpu::op_shift_mem;
                }
            }
            else
            {
                table[i] = &Cpu::op_shift_reg;
            }
            break;

        case 0xFU:
            table[i] = &Cpu::op_line_f;
            break;

        default:
            break;
        }
    }
}
} // namespace m68k
