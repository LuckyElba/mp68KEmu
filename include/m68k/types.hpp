#pragma once

#include <cstdint>

namespace m68k
{
using u8 = std::uint8_t;
using u16 = std::uint16_t;
using u32 = std::uint32_t;
using u64 = std::uint64_t;

using i8 = std::int8_t;
using i16 = std::int16_t;
using i32 = std::int32_t;
using i64 = std::int64_t;

enum class Size : u8
{
    Byte = 1,
    Word = 2,
    Long = 4
};

constexpr u32 size_bytes(Size s) noexcept
{
    return static_cast<u32>(s);
}

constexpr u32 size_bits(Size s) noexcept
{
    return static_cast<u32>(s) * 8U;
}

constexpr u32 size_mask(Size s) noexcept
{
    switch (s)
    {
    case Size::Byte:
        return 0x0000'00FFU;
    case Size::Word:
        return 0x0000'FFFFU;
    case Size::Long:
        return 0xFFFF'FFFFU;
    }
    return 0xFFFF'FFFFU;
}

constexpr u32 sign_bit(Size s) noexcept
{
    switch (s)
    {
    case Size::Byte:
        return 0x0000'0080U;
    case Size::Word:
        return 0x0000'8000U;
    case Size::Long:
        return 0x8000'0000U;
    }
    return 0x8000'0000U;
}

constexpr u32 mask_value(u32 val, Size s) noexcept
{
    return val & size_mask(s);
}

constexpr i32 sign_extend(u32 val, Size s) noexcept
{
    switch (s)
    {
    case Size::Byte:
        return static_cast<i32>(static_cast<i8>(val & 0xFFU));
    case Size::Word:
        return static_cast<i32>(static_cast<i16>(val & 0xFFFFU));
    case Size::Long:
        return static_cast<i32>(val);
    }
    return static_cast<i32>(val);
}

constexpr u32 sign_extend_u32(u32 val, Size s) noexcept
{
    return static_cast<u32>(sign_extend(val, s));
}

constexpr u32 mask_addr24(u32 addr) noexcept
{
    return addr & 0x00FF'FFFFU;
}

enum class Condition : u8
{
    T = 0,
    F = 1,
    HI = 2,
    LS = 3,
    CC = 4,
    CS = 5,
    NE = 6,
    EQ = 7,
    VC = 8,
    VS = 9,
    PL = 10,
    MI = 11,
    GE = 12,
    LT = 13,
    GT = 14,
    LE = 15
};

namespace vec
{
inline constexpr u8 ResetSSP = 0;
inline constexpr u8 ResetPC = 1;
inline constexpr u8 BusError = 2;
inline constexpr u8 AddressError = 3;
inline constexpr u8 IllegalInstruction = 4;
inline constexpr u8 ZeroDivide = 5;
inline constexpr u8 Chk = 6;
inline constexpr u8 TrapV = 7;
inline constexpr u8 PrivilegeViolation = 8;
inline constexpr u8 Trace = 9;
inline constexpr u8 LineA = 10;
inline constexpr u8 LineF = 11;
inline constexpr u8 SpuriousInterrupt = 24;
inline constexpr u8 AutovectorBase = 24;
inline constexpr u8 TrapBase = 32;
} // namespace vec
} // namespace m68k
