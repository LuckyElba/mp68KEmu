#pragma once

#include "m68k/bus.hpp"
#include "m68k/registers.hpp"
#include "m68k/types.hpp"

#include <array>
#include <bit>
#include <cstring>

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

    // Bus & stack helpers (inline RAM fast path)
    [[noreturn]] void throw_address_error(u32 addr, bool is_write, bool is_instr_fetch);

    u8 read_mem8(u32 addr)
    {
        const u32 a = mask_addr24(addr);
        if (fast_mem_ != nullptr && a >= fast_mem_->read_start && a < fast_mem_->ram_limit) [[likely]]
        {
            return fast_mem_->ram[a];
        }
        return bus_.read8(a);
    }

    u16 read_mem16(u32 addr, bool is_instr_fetch = false)
    {
        const u32 a = mask_addr24(addr);
        if ((a & 1U) != 0U) [[unlikely]]
        {
            throw_address_error(a, false, is_instr_fetch);
        }
        if (fast_mem_ != nullptr && a >= fast_mem_->read_start && (a + 2U) <= fast_mem_->ram_limit) [[likely]]
        {
            u16 v = 0U;
            std::memcpy(&v, fast_mem_->ram + a, sizeof(v));
            if constexpr (std::endian::native == std::endian::little)
            {
                v = std::byteswap(v);
            }
            return v;
        }
        return bus_.read16(a);
    }

    u32 read_mem32(u32 addr, bool is_instr_fetch = false)
    {
        const u32 a = mask_addr24(addr);
        if ((a & 1U) != 0U) [[unlikely]]
        {
            throw_address_error(a, false, is_instr_fetch);
        }
        if (fast_mem_ != nullptr && a >= fast_mem_->read_start && (a + 4U) <= fast_mem_->ram_limit) [[likely]]
        {
            u32 v = 0U;
            std::memcpy(&v, fast_mem_->ram + a, sizeof(v));
            if constexpr (std::endian::native == std::endian::little)
            {
                v = std::byteswap(v);
            }
            return v;
        }
        return bus_.read32(a);
    }

    void write_mem8(u32 addr, u8 val)
    {
        const u32 a = mask_addr24(addr);
        if (fast_mem_ != nullptr && a >= fast_mem_->write_start && a < fast_mem_->ram_limit) [[likely]]
        {
            fast_mem_->ram[a] = val;
            return;
        }
        bus_.write8(a, val);
    }

    void write_mem16(u32 addr, u16 val)
    {
        const u32 a = mask_addr24(addr);
        if ((a & 1U) != 0U) [[unlikely]]
        {
            throw_address_error(a, true, false);
        }
        if (fast_mem_ != nullptr && a >= fast_mem_->write_start && (a + 2U) <= fast_mem_->ram_limit) [[likely]]
        {
            if constexpr (std::endian::native == std::endian::little)
            {
                val = std::byteswap(val);
            }
            std::memcpy(fast_mem_->ram + a, &val, sizeof(val));
            return;
        }
        bus_.write16(a, val);
    }

    void write_mem32(u32 addr, u32 val)
    {
        const u32 a = mask_addr24(addr);
        if ((a & 1U) != 0U) [[unlikely]]
        {
            throw_address_error(a, true, false);
        }
        if (fast_mem_ != nullptr && a >= fast_mem_->write_start && (a + 4U) <= fast_mem_->ram_limit) [[likely]]
        {
            if constexpr (std::endian::native == std::endian::little)
            {
                val = std::byteswap(val);
            }
            std::memcpy(fast_mem_->ram + a, &val, sizeof(val));
            return;
        }
        bus_.write32(a, val);
    }

    u32 read_mem(u32 addr, Size s, bool is_instr_fetch = false)
    {
        if (s == Size::Byte)
        {
            return read_mem8(addr);
        }
        if (s == Size::Word)
        {
            return read_mem16(addr, is_instr_fetch);
        }
        return read_mem32(addr, is_instr_fetch);
    }

    void write_mem(u32 addr, Size s, u32 val)
    {
        if (s == Size::Byte)
        {
            write_mem8(addr, static_cast<u8>(val & 0xFFU));
        }
        else if (s == Size::Word)
        {
            write_mem16(addr, static_cast<u16>(val & 0xFFFFU));
        }
        else
        {
            write_mem32(addr, val);
        }
    }

    u16 fetch16()
    {
        const u16 val = read_mem16(regs_.pc, true);
        regs_.pc = mask_addr24(regs_.pc + 2U);
        return val;
    }

    u32 fetch32()
    {
        const u32 val = read_mem32(regs_.pc, true);
        regs_.pc = mask_addr24(regs_.pc + 4U);
        return val;
    }

    void push16(u16 val);
    void push32(u32 val);
    u16 pop16();
    u32 pop32();

    u32 step_slow(const std::array<Handler, 65536>& table);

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

    // Specialized hot-path handlers (defined in cpu.cpp)
    template <Size S>
    u32 op_move_dn_dn(u16 op);
    template <Size S>
    u32 op_move_an_dn(u16 op);
    template <Size S>
    u32 op_move_imm_dn(u16 op);
    template <Size S, u8 SrcMode>
    u32 op_move_mem_dn(u16 op);
    template <Size S, u8 DstMode>
    u32 op_move_dn_mem(u16 op);
    template <Size S>
    u32 op_move_postinc_postinc(u16 op);

    template <Size S>
    u32 op_add_dn_dn(u16 op);
    template <Size S>
    u32 op_sub_dn_dn(u16 op);
    template <Size S>
    u32 op_cmp_dn_dn(u16 op);
    template <Size S>
    u32 op_addq_dn(u16 op);
    template <Size S>
    u32 op_subq_dn(u16 op);
    u32 op_addq_an(u16 op);
    u32 op_subq_an(u16 op);

    u32 op_bra_short(u16 op);
    u32 op_bra_word(u16 op);
    u32 op_bsr_short(u16 op);
    u32 op_bsr_word(u16 op);
    template <Condition CC>
    u32 op_bcc_short(u16 op);
    template <Condition CC>
    u32 op_bcc_word(u16 op);
    u32 op_dbra(u16 op);

    Registers regs_{};
    Bus& bus_;
    const FastMemoryView* fast_mem_{nullptr};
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
