#include "m68k/cpu.hpp"

namespace m68k
{
u32 Cpu::op_bra(u16 op)
{
    const u32 base = regs_.pc;
    const i8 disp8 = static_cast<i8>(op & 0xFFU);
    const i32 disp = (disp8 == 0) ? static_cast<i16>(fetch16()) : disp8;
    regs_.pc = mask_addr24(static_cast<u32>(static_cast<i32>(base) + disp));
    return 10U;
}

u32 Cpu::op_bsr(u16 op)
{
    const u32 base = regs_.pc;
    const i8 disp8 = static_cast<i8>(op & 0xFFU);
    const i32 disp = (disp8 == 0) ? static_cast<i16>(fetch16()) : disp8;
    push32(regs_.pc);
    regs_.pc = mask_addr24(static_cast<u32>(static_cast<i32>(base) + disp));
    return 18U;
}

u32 Cpu::op_bcc(u16 op)
{
    const Condition cc = static_cast<Condition>((op >> 8U) & 0xFU);
    const u32 base = regs_.pc;
    const i8 disp8 = static_cast<i8>(op & 0xFFU);
    const i32 disp = (disp8 == 0) ? static_cast<i16>(fetch16()) : disp8;

    if (regs_.eval_condition(cc))
    {
        regs_.pc = mask_addr24(static_cast<u32>(static_cast<i32>(base) + disp));
        return 10U;
    }

    return (disp8 == 0) ? 12U : 8U;
}

u32 Cpu::op_dbcc(u16 op)
{
    const Condition cc = static_cast<Condition>((op >> 8U) & 0xFU);
    const u8 reg = static_cast<u8>(op & 7U);
    const u32 base = regs_.pc;
    const i16 disp = static_cast<i16>(fetch16());

    if (regs_.eval_condition(cc))
    {
        return 12U;
    }

    const u16 count = static_cast<u16>((regs_.d[reg] & 0xFFFFU) - 1U);
    regs_.d[reg] = (regs_.d[reg] & 0xFFFF'0000U) | count;

    if (count != 0xFFFFU)
    {
        regs_.pc = mask_addr24(static_cast<u32>(static_cast<i32>(base) + disp));
        return 10U;
    }

    return 14U;
}

u32 Cpu::op_jmp(u16 op)
{
    const u8 mode = static_cast<u8>((op >> 3U) & 7U);
    const u8 reg = static_cast<u8>(op & 7U);
    regs_.pc = mask_addr24(calc_control_ea(mode, reg));
    return 8U;
}

u32 Cpu::op_jsr(u16 op)
{
    const u8 mode = static_cast<u8>((op >> 3U) & 7U);
    const u8 reg = static_cast<u8>(op & 7U);
    const u32 target = mask_addr24(calc_control_ea(mode, reg));
    push32(regs_.pc);
    regs_.pc = target;
    return 16U;
}

u32 Cpu::op_rts(u16)
{
    regs_.pc = mask_addr24(pop32());
    return 16U;
}

u32 Cpu::op_rtr(u16)
{
    const u16 ccr = pop16();
    const u32 pc = pop32();
    regs_.set_ccr(static_cast<u8>(ccr & 0xFFU));
    regs_.pc = mask_addr24(pc);
    return 20U;
}

u32 Cpu::op_rte(u16)
{
    if (!check_privilege())
    {
        return 34U;
    }

    const u16 new_sr = pop16();
    const u32 new_pc = pop32();
    regs_.set_sr(new_sr);
    regs_.pc = mask_addr24(new_pc);
    return 20U;
}

u32 Cpu::op_nop(u16)
{
    return 4U;
}

u32 Cpu::op_reset(u16)
{
    if (!check_privilege())
    {
        return 34U;
    }

    bus_.on_reset();
    return 132U;
}

u32 Cpu::op_stop(u16)
{
    if (!check_privilege())
    {
        return 34U;
    }

    const u16 imm = fetch16();
    regs_.set_sr(imm);
    stopped_ = true;
    return 4U;
}

u32 Cpu::op_trap(u16 op)
{
    const u8 vector = static_cast<u8>(vec::TrapBase + (op & 0xFU));
    raise_exception(vector, regs_.pc);
    return 34U;
}

u32 Cpu::op_trapv(u16)
{
    if (regs_.v())
    {
        raise_exception(vec::TrapV, regs_.pc);
        return 34U;
    }
    return 4U;
}

u32 Cpu::op_illegal(u16)
{
    raise_exception(vec::IllegalInstruction, instr_pc_);
    return 34U;
}

u32 Cpu::op_line_a(u16)
{
    raise_exception(vec::LineA, instr_pc_);
    return 34U;
}

u32 Cpu::op_line_f(u16)
{
    raise_exception(vec::LineF, instr_pc_);
    return 34U;
}
} // namespace m68k
