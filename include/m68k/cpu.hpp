#pragma once

#include "m68k/bus.hpp"
#include "m68k/registers.hpp"
#include "m68k/types.hpp"

#include <array>

namespace m68k
{
struct EaLocation
{
    u8 mode{0};
    u8 reg{0};
    u32 addr{0};
    u32 imm_val{0};
    bool is_reg{false};
    bool is_addr_reg{false};
    bool is_imm{false};
};

class Cpu
{
public:
    explicit Cpu(Bus& bus);

    void reset();
    u32 step();
    u64 run_cycles(u64 budget);
    u64 run_instructions(u64 max_instrs);

    void set_irq(u8 level);

    Registers& regs() noexcept
    {
        return regs_;
    }

    const Registers& regs() const noexcept
    {
        return regs_;
    }

    Bus& bus() noexcept
    {
        return bus_;
    }

    const Bus& bus() const noexcept
    {
        return bus_;
    }

    u64 total_cycles() const noexcept
    {
        return total_cycles_;
    }

    bool is_stopped() const noexcept
    {
        return stopped_;
    }

    bool is_halted() const noexcept
    {
        return halted_;
    }

    u32 last_instr_pc() const noexcept
    {
        return instr_pc_;
    }

private:
    struct AddressErrorFault
    {
        u32 addr{0};
        bool is_write{false};
        bool is_instr_fetch{false};
    };

    using Handler = u32 (Cpu::*)(u16 opcode);

    static const std::array<Handler, 65536>& dispatch_table();
    static void populate_dispatch_table(std::array<Handler, 65536>& table);

    // Bus & stack helpers
    u32 read_mem(u32 addr, Size s, bool is_instr_fetch = false);
    void write_mem(u32 addr, Size s, u32 val);
    u16 fetch16();
    u32 fetch32();
    void push16(u16 val);
    void push32(u32 val);
    u16 pop16();
    u32 pop32();

    // Effective address helpers
    EaLocation resolve_ea(u8 mode, u8 reg, Size s);
    u32 read_ea(const EaLocation& loc, Size s);
    void write_ea(const EaLocation& loc, Size s, u32 val);
    u32 calc_control_ea(u8 mode, u8 reg);
    u32 calc_brief_index(u32 base_addr);

    // Exception & interrupt helpers
    bool check_privilege();
    void raise_exception(u8 vector, u32 saved_pc);
    void raise_address_error(const AddressErrorFault& fault);
    u32 process_pending_interrupt();

    // Arithmetic & logic helpers
    u32 add_with_flags(u32 src, u32 dst, Size s, bool with_x, bool update_x, bool sticky_z);
    u32 sub_with_flags(u32 src, u32 dst, Size s, bool with_x, bool update_x, bool sticky_z, bool update_x_flag);
    void cmp_with_flags(u32 src, u32 dst, Size s);
    u8 add_bcd(u8 src, u8 dst);
    u8 sub_bcd(u8 src, u8 dst);
    u32 shift_rotate_value(u32 val, Size s, u8 op_type, bool left, u32 count);

    // Data movement handlers (ops_data.cpp)
    u32 op_move(u16 op);
    u32 op_movea(u16 op);
    u32 op_moveq(u16 op);
    u32 op_movem(u16 op);
    u32 op_movep(u16 op);
    u32 op_move_from_sr(u16 op);
    u32 op_move_to_ccr(u16 op);
    u32 op_move_to_sr(u16 op);
    u32 op_move_usp(u16 op);
    u32 op_exg(u16 op);
    u32 op_swap(u16 op);
    u32 op_lea(u16 op);
    u32 op_pea(u16 op);
    u32 op_link(u16 op);
    u32 op_unlk(u16 op);

    // Arithmetic handlers (ops_arith.cpp)
    u32 op_add(u16 op);
    u32 op_adda(u16 op);
    u32 op_addi(u16 op);
    u32 op_addq(u16 op);
    u32 op_addx(u16 op);
    u32 op_sub(u16 op);
    u32 op_suba(u16 op);
    u32 op_subi(u16 op);
    u32 op_subq(u16 op);
    u32 op_subx(u16 op);
    u32 op_cmp(u16 op);
    u32 op_cmpa(u16 op);
    u32 op_cmpi(u16 op);
    u32 op_cmpm(u16 op);
    u32 op_neg(u16 op);
    u32 op_negx(u16 op);
    u32 op_clr(u16 op);
    u32 op_ext(u16 op);
    u32 op_mulu(u16 op);
    u32 op_muls(u16 op);
    u32 op_divu(u16 op);
    u32 op_divs(u16 op);
    u32 op_chk(u16 op);
    u32 op_abcd(u16 op);
    u32 op_sbcd(u16 op);
    u32 op_nbcd(u16 op);
    u32 op_tas(u16 op);
    u32 op_tst(u16 op);

    // Logic, shift, and bit handlers (ops_logic.cpp)
    u32 op_and(u16 op);
    u32 op_andi(u16 op);
    u32 op_andi_ccr(u16 op);
    u32 op_andi_sr(u16 op);
    u32 op_or(u16 op);
    u32 op_ori(u16 op);
    u32 op_ori_ccr(u16 op);
    u32 op_ori_sr(u16 op);
    u32 op_eor(u16 op);
    u32 op_eori(u16 op);
    u32 op_eori_ccr(u16 op);
    u32 op_eori_sr(u16 op);
    u32 op_not(u16 op);
    u32 op_shift_reg(u16 op);
    u32 op_shift_mem(u16 op);
    u32 op_bit_dyn(u16 op);
    u32 op_bit_imm(u16 op);
    u32 op_scc(u16 op);

    // Control flow & system handlers (ops_branch.cpp)
    u32 op_bra(u16 op);
    u32 op_bsr(u16 op);
    u32 op_bcc(u16 op);
    u32 op_dbcc(u16 op);
    u32 op_jmp(u16 op);
    u32 op_jsr(u16 op);
    u32 op_rts(u16 op);
    u32 op_rtr(u16 op);
    u32 op_rte(u16 op);
    u32 op_nop(u16 op);
    u32 op_reset(u16 op);
    u32 op_stop(u16 op);
    u32 op_trap(u16 op);
    u32 op_trapv(u16 op);
    u32 op_illegal(u16 op);
    u32 op_line_a(u16 op);
    u32 op_line_f(u16 op);

    Registers regs_{};
    Bus& bus_;
    u64 total_cycles_{0};
    u32 instr_pc_{0};
    u8 pending_ipl_{0};
    bool nmi_pending_{false};
    bool stopped_{false};
    bool halted_{false};
    bool exception_taken_{false};
    bool in_address_error_{false};
};
} // namespace m68k
