#pragma once

#include "m68k/types.hpp"

#include <array>

namespace m68k
{
struct Registers
{
    static constexpr u16 SR_C = 0x0001U;
    static constexpr u16 SR_V = 0x0002U;
    static constexpr u16 SR_Z = 0x0004U;
    static constexpr u16 SR_N = 0x0008U;
    static constexpr u16 SR_X = 0x0010U;
    static constexpr u16 SR_CCR = 0x001FU;
    static constexpr u16 SR_IPM = 0x0700U;
    static constexpr u16 SR_S = 0x2000U;
    static constexpr u16 SR_T = 0x8000U;
    static constexpr u16 SR_MASK = 0xA71FU;

    std::array<u32, 8> d{};
    std::array<u32, 8> a{};
    u32 usp{};
    u32 ssp{};
    u32 pc{};
    u16 sr{0x2700U};

    bool c() const noexcept
    {
        return (sr & SR_C) != 0;
    }

    bool v() const noexcept
    {
        return (sr & SR_V) != 0;
    }

    bool z() const noexcept
    {
        return (sr & SR_Z) != 0;
    }

    bool n() const noexcept
    {
        return (sr & SR_N) != 0;
    }

    bool x() const noexcept
    {
        return (sr & SR_X) != 0;
    }

    bool s() const noexcept
    {
        return (sr & SR_S) != 0;
    }

    bool t() const noexcept
    {
        return (sr & SR_T) != 0;
    }

    u8 ipm() const noexcept
    {
        return static_cast<u8>((sr & SR_IPM) >> 8U);
    }

    u8 ccr() const noexcept
    {
        return static_cast<u8>(sr & SR_CCR);
    }

    void set_flag(u16 mask, bool val) noexcept
    {
        if (val)
        {
            sr = static_cast<u16>(sr | mask);
        }
        else
        {
            sr = static_cast<u16>(sr & ~mask);
        }
    }

    void set_c(bool val) noexcept
    {
        set_flag(SR_C, val);
    }

    void set_v(bool val) noexcept
    {
        set_flag(SR_V, val);
    }

    void set_z(bool val) noexcept
    {
        set_flag(SR_Z, val);
    }

    void set_n(bool val) noexcept
    {
        set_flag(SR_N, val);
    }

    void set_x(bool val) noexcept
    {
        set_flag(SR_X, val);
    }

    void set_t(bool val) noexcept
    {
        set_flag(SR_T, val);
    }

    void set_ipm(u8 level) noexcept
    {
        sr = static_cast<u16>((sr & ~SR_IPM) | ((static_cast<u16>(level) & 7U) << 8U));
    }

    void set_ccr(u8 value) noexcept
    {
        sr = static_cast<u16>((sr & ~SR_CCR) | (static_cast<u16>(value) & SR_CCR));
    }

    void set_sr(u16 value) noexcept
    {
        const u16 masked = static_cast<u16>(value & SR_MASK);
        const bool was_supervisor = s();
        const bool now_supervisor = (masked & SR_S) != 0;

        if (was_supervisor && !now_supervisor)
        {
            ssp = a[7];
            a[7] = usp;
        }
        else if (!was_supervisor && now_supervisor)
        {
            usp = a[7];
            a[7] = ssp;
        }

        sr = masked;
    }

    void set_nz(u32 val, Size sz) noexcept
    {
        const u32 masked = mask_value(val, sz);
        const u16 nz = static_cast<u16>(
            ((masked & sign_bit(sz)) != 0U ? SR_N : 0U) |
            (masked == 0U ? SR_Z : 0U));
        sr = static_cast<u16>((sr & ~(SR_N | SR_Z)) | nz);
    }

    void set_logic_flags(u32 val, Size sz) noexcept
    {
        const u32 masked = mask_value(val, sz);
        const u16 nz = static_cast<u16>(
            ((masked & sign_bit(sz)) != 0U ? SR_N : 0U) |
            (masked == 0U ? SR_Z : 0U));
        sr = static_cast<u16>((sr & ~(SR_N | SR_Z | SR_V | SR_C)) | nz);
    }

    template <Condition CC>
    bool eval_condition_static() const noexcept
    {
        if constexpr (CC == Condition::T)
        {
            return true;
        }
        else if constexpr (CC == Condition::F)
        {
            return false;
        }
        else if constexpr (CC == Condition::HI)
        {
            return (sr & (SR_C | SR_Z)) == 0U;
        }
        else if constexpr (CC == Condition::LS)
        {
            return (sr & (SR_C | SR_Z)) != 0U;
        }
        else if constexpr (CC == Condition::CC)
        {
            return (sr & SR_C) == 0U;
        }
        else if constexpr (CC == Condition::CS)
        {
            return (sr & SR_C) != 0U;
        }
        else if constexpr (CC == Condition::NE)
        {
            return (sr & SR_Z) == 0U;
        }
        else if constexpr (CC == Condition::EQ)
        {
            return (sr & SR_Z) != 0U;
        }
        else if constexpr (CC == Condition::VC)
        {
            return (sr & SR_V) == 0U;
        }
        else if constexpr (CC == Condition::VS)
        {
            return (sr & SR_V) != 0U;
        }
        else if constexpr (CC == Condition::PL)
        {
            return (sr & SR_N) == 0U;
        }
        else if constexpr (CC == Condition::MI)
        {
            return (sr & SR_N) != 0U;
        }
        else if constexpr (CC == Condition::GE)
        {
            return n() == v();
        }
        else if constexpr (CC == Condition::LT)
        {
            return n() != v();
        }
        else if constexpr (CC == Condition::GT)
        {
            return !z() && (n() == v());
        }
        else
        {
            return z() || (n() != v());
        }
    }

    bool eval_condition(Condition cc) const noexcept
    {
        switch (cc)
        {
        case Condition::T:
            return true;
        case Condition::F:
            return false;
        case Condition::HI:
            return !c() && !z();
        case Condition::LS:
            return c() || z();
        case Condition::CC:
            return !c();
        case Condition::CS:
            return c();
        case Condition::NE:
            return !z();
        case Condition::EQ:
            return z();
        case Condition::VC:
            return !v();
        case Condition::VS:
            return v();
        case Condition::PL:
            return !n();
        case Condition::MI:
            return n();
        case Condition::GE:
            return n() == v();
        case Condition::LT:
            return n() != v();
        case Condition::GT:
            return !z() && (n() == v());
        case Condition::LE:
            return z() || (n() != v());
        }
        return false;
    }
};
} // namespace m68k
