#pragma once

#include "m68k/bus.hpp"
#include "m68k/types.hpp"

#include <string>

namespace m68k
{
struct DisasmResult
{
    std::string text;
    u32 bytes{2};
};

DisasmResult disassemble(const Bus& bus, u32 pc);
} // namespace m68k
