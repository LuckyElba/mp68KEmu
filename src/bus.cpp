#include "m68k/bus.hpp"

#include <algorithm>
#include <bit>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <sstream>

namespace m68k
{
namespace
{
u16 load_be16_fast(const u8* p) noexcept
{
    u16 v = 0U;
    std::memcpy(&v, p, sizeof(v));
    if constexpr (std::endian::native == std::endian::little)
    {
        v = std::byteswap(v);
    }
    return v;
}

u32 load_be32_fast(const u8* p) noexcept
{
    u32 v = 0U;
    std::memcpy(&v, p, sizeof(v));
    if constexpr (std::endian::native == std::endian::little)
    {
        v = std::byteswap(v);
    }
    return v;
}

void store_be16_fast(u8* p, u16 v) noexcept
{
    if constexpr (std::endian::native == std::endian::little)
    {
        v = std::byteswap(v);
    }
    std::memcpy(p, &v, sizeof(v));
}

void store_be32_fast(u8* p, u32 v) noexcept
{
    if constexpr (std::endian::native == std::endian::little)
    {
        v = std::byteswap(v);
    }
    std::memcpy(p, &v, sizeof(v));
}

std::expected<u8, std::string> parse_hex_byte(std::string_view sv)
{
    if (sv.size() < 2)
    {
        return std::unexpected("Truncated hex byte in S-Record");
    }

    auto hex_nibble = [](char ch) -> int
    {
        if (ch >= '0' && ch <= '9')
        {
            return ch - '0';
        }
        if (ch >= 'A' && ch <= 'F')
        {
            return 10 + (ch - 'A');
        }
        if (ch >= 'a' && ch <= 'f')
        {
            return 10 + (ch - 'a');
        }
        return -1;
    };

    const int hi = hex_nibble(sv[0]);
    const int lo = hex_nibble(sv[1]);
    if (hi < 0 || lo < 0)
    {
        return std::unexpected("Invalid hex character in S-Record");
    }

    return static_cast<u8>((hi << 4) | lo);
}
} // namespace

FlatMemoryBus::FlatMemoryBus(u32 ram_size, bool enable_uart)
    : ram_(std::min(ram_size, MaxAddressSpace), 0U)
    , enable_uart_(enable_uart)
{
    for (u8 i = 0; i < 8; ++i)
    {
        irq_vectors_[i] = static_cast<u8>(vec::AutovectorBase + i);
    }

    uart_out_ = [](char ch)
    {
        std::putchar(static_cast<unsigned char>(ch));
    };
    refresh_fast_view();
}

void FlatMemoryBus::refresh_fast_view() noexcept
{
    u32 limit = static_cast<u32>(ram_.size());
    if (enable_uart_ && UartTxAddr < limit)
    {
        limit = UartTxAddr;
    }
    for (const auto& r : roms_)
    {
        if (!r.data.empty() && r.base < limit)
        {
            limit = r.base;
        }
    }

    const u32 overlay_start = (boot_overlay_active_ && boot_rom_idx_.has_value()) ? 8U : 0U;
    fast_view_.ram = ram_.empty() ? nullptr : ram_.data();
    fast_view_.ram_limit = limit;
    fast_view_.read_start = overlay_start;
    fast_view_.write_start = overlay_start;
}

bool FlatMemoryBus::is_uart_addr(u32 addr24) const noexcept
{
    if (!enable_uart_)
    {
        return false;
    }

    return addr24 == UartTxAddr || addr24 == UartStatusAddr || addr24 == UartRxAddr;
}

bool FlatMemoryBus::read_rom_byte(u32 addr24, u8& out_val) const noexcept
{
    if (boot_overlay_active_ && boot_rom_idx_.has_value() && addr24 < 8U)
    {
        const auto& boot_data = roms_[*boot_rom_idx_].data;
        if (addr24 < boot_data.size())
        {
            out_val = boot_data[addr24];
            return true;
        }
    }

    for (const auto& r : roms_)
    {
        if (addr24 >= r.base && (addr24 - r.base) < r.data.size())
        {
            out_val = r.data[addr24 - r.base];
            return true;
        }
    }

    return false;
}

bool FlatMemoryBus::is_rom_addr(u32 addr24) const noexcept
{
    for (const auto& r : roms_)
    {
        if (addr24 >= r.base && (addr24 - r.base) < r.data.size())
        {
            return true;
        }
    }
    return false;
}

u8 FlatMemoryBus::read8(u32 addr)
{
    const u32 a = mask_addr24(addr);
    if (enable_uart_)
    {
        if (a == UartStatusAddr)
        {
            u8 status = 0x01U; // TX ready
            if (!uart_rx_queue_.empty())
            {
                status |= 0x02U; // RX ready
            }
            return status;
        }
        if (a == UartRxAddr)
        {
            if (uart_rx_queue_.empty())
            {
                return 0U;
            }
            const u8 ch = uart_rx_queue_.front();
            uart_rx_queue_.pop_front();
            return ch;
        }
        if (a == UartTxAddr)
        {
            return 0U;
        }
    }

    u8 rom_val = 0U;
    if (read_rom_byte(a, rom_val))
    {
        return rom_val;
    }

    if (a < ram_.size())
    {
        return ram_[a];
    }
    return 0xFFU;
}

u16 FlatMemoryBus::read16(u32 addr)
{
    const u32 a = mask_addr24(addr);
    if (a >= fast_view_.read_start && (a + 2U) <= fast_view_.ram_limit) [[likely]]
    {
        return load_be16_fast(fast_view_.ram + a);
    }
    if (is_uart_addr(a))
    {
        const u8 hi = read8(a);
        const u8 lo = read8(a + 1U);
        return static_cast<u16>((static_cast<u16>(hi) << 8U) | lo);
    }

    return peek16(a);
}

u32 FlatMemoryBus::read32(u32 addr)
{
    const u32 a = mask_addr24(addr);
    if (a >= fast_view_.read_start && (a + 4U) <= fast_view_.ram_limit) [[likely]]
    {
        return load_be32_fast(fast_view_.ram + a);
    }
    const u32 hi = read16(a);
    const u32 lo = read16(a + 2U);
    return (hi << 16U) | lo;
}

void FlatMemoryBus::write8(u32 addr, u8 val)
{
    const u32 a = mask_addr24(addr);
    if (enable_uart_ && a == UartTxAddr)
    {
        if (uart_out_)
        {
            uart_out_(static_cast<char>(val));
        }
        return;
    }

    if (is_rom_addr(a))
    {
        return;
    }

    if (boot_overlay_active_ && a < 8U)
    {
        boot_overlay_active_ = false;
        refresh_fast_view();
    }

    if (a < ram_.size())
    {
        ram_[a] = val;
    }
}

void FlatMemoryBus::write16(u32 addr, u16 val)
{
    const u32 a = mask_addr24(addr);
    if (a >= fast_view_.write_start && (a + 2U) <= fast_view_.ram_limit) [[likely]]
    {
        store_be16_fast(fast_view_.ram + a, val);
        return;
    }
    const u8 hi = static_cast<u8>((val >> 8U) & 0xFFU);
    const u8 lo = static_cast<u8>(val & 0xFFU);
    write8(a, hi);
    write8(a + 1U, lo);
}

void FlatMemoryBus::write32(u32 addr, u32 val)
{
    const u32 a = mask_addr24(addr);
    if (a >= fast_view_.write_start && (a + 4U) <= fast_view_.ram_limit) [[likely]]
    {
        store_be32_fast(fast_view_.ram + a, val);
        return;
    }
    write16(a, static_cast<u16>((val >> 16U) & 0xFFFFU));
    write16(a + 2U, static_cast<u16>(val & 0xFFFFU));
}

u8 FlatMemoryBus::peek8(u32 addr) const
{
    const u32 a = mask_addr24(addr);
    u8 rom_val = 0U;
    if (read_rom_byte(a, rom_val))
    {
        return rom_val;
    }

    if (a < ram_.size())
    {
        return ram_[a];
    }
    return 0xFFU;
}

u16 FlatMemoryBus::peek16(u32 addr) const
{
    const u32 a = mask_addr24(addr);
    if (a >= fast_view_.read_start && (a + 2U) <= fast_view_.ram_limit) [[likely]]
    {
        return load_be16_fast(fast_view_.ram + a);
    }
    const u8 hi = peek8(a);
    const u8 lo = peek8(a + 1U);
    return static_cast<u16>((static_cast<u16>(hi) << 8U) | lo);
}

void FlatMemoryBus::on_reset()
{
    ++reset_count_;
}

u8 FlatMemoryBus::interrupt_ack(u8 level)
{
    return irq_vectors_[level & 7U];
}

void FlatMemoryBus::clear_ram()
{
    std::fill(ram_.begin(), ram_.end(), u8{0});
}

void FlatMemoryBus::load_binary(std::span<const u8> data, u32 base_addr)
{
    for (size_t i = 0; i < data.size(); ++i)
    {
        const u32 addr = mask_addr24(base_addr + static_cast<u32>(i));
        if (addr < ram_.size())
        {
            ram_[addr] = data[i];
        }
    }
}

std::expected<u32, std::string> FlatMemoryBus::load_binary_file(const std::filesystem::path& path, u32 base_addr)
{
    std::ifstream ifs(path, std::ios::binary | std::ios::ate);
    if (!ifs)
    {
        return std::unexpected("Unable to open binary file: " + path.string());
    }

    const std::streamsize size = ifs.tellg();
    if (size < 0)
    {
        return std::unexpected("Failed to determine file size: " + path.string());
    }

    ifs.seekg(0, std::ios::beg);
    std::vector<u8> buffer(static_cast<size_t>(size));
    if (size > 0 && !ifs.read(reinterpret_cast<char*>(buffer.data()), size))
    {
        return std::unexpected("Failed reading binary file: " + path.string());
    }

    load_binary(buffer, base_addr);
    return static_cast<u32>(buffer.size());
}

std::expected<u32, std::string> FlatMemoryBus::load_srec(std::string_view text)
{
    u32 entry_pc = 0U;
    std::istringstream iss{std::string(text)};
    std::string line;
    u32 line_no = 0U;

    while (std::getline(iss, line))
    {
        ++line_no;
        while (!line.empty() && (line.back() == '\r' || line.back() == ' ' || line.back() == '\t'))
        {
            line.pop_back();
        }
        if (line.empty())
        {
            continue;
        }
        if (line.size() < 4 || line[0] != 'S')
        {
            return std::unexpected("Invalid S-Record header at line " + std::to_string(line_no));
        }

        const char type = line[1];
        const auto count_res = parse_hex_byte(std::string_view(line).substr(2, 2));
        if (!count_res)
        {
            return std::unexpected(count_res.error());
        }

        const u8 count = *count_res;
        if (line.size() != static_cast<size_t>(4 + count * 2U))
        {
            return std::unexpected("S-Record byte count mismatch at line " + std::to_string(line_no));
        }

        std::vector<u8> bytes;
        bytes.reserve(count);
        u32 sum = count;

        for (u32 i = 0; i < count; ++i)
        {
            const auto b_res = parse_hex_byte(std::string_view(line).substr(4U + i * 2U, 2));
            if (!b_res)
            {
                return std::unexpected(b_res.error());
            }
            bytes.push_back(*b_res);
            if (i + 1U < count)
            {
                sum += *b_res;
            }
        }

        if (bytes.empty())
        {
            return std::unexpected("Missing checksum in S-Record at line " + std::to_string(line_no));
        }

        const u8 expected_checksum = static_cast<u8>(~sum & 0xFFU);
        if (bytes.back() != expected_checksum)
        {
            return std::unexpected("Checksum mismatch in S-Record at line " + std::to_string(line_no));
        }

        auto read_addr = [&](u32 addr_bytes) -> u32
        {
            u32 addr = 0U;
            for (u32 i = 0; i < addr_bytes; ++i)
            {
                addr = (addr << 8U) | bytes[i];
            }
            return addr;
        };

        switch (type)
        {
        case '0':
        case '5':
        case '6':
            break;
        case '1':
        case '2':
        case '3':
        {
            const u32 addr_bytes = static_cast<u32>((type - '1') + 2);
            if (bytes.size() < addr_bytes + 1U)
            {
                return std::unexpected("Malformed S-Record data line " + std::to_string(line_no));
            }
            const u32 base = read_addr(addr_bytes);
            const size_t data_len = bytes.size() - addr_bytes - 1U;
            load_binary(std::span<const u8>(bytes.data() + addr_bytes, data_len), base);
            break;
        }
        case '7':
        case '8':
        case '9':
        {
            const u32 addr_bytes = static_cast<u32>(('9' - type) + 2);
            if (bytes.size() < addr_bytes + 1U)
            {
                return std::unexpected("Malformed S-Record termination line " + std::to_string(line_no));
            }
            entry_pc = read_addr(addr_bytes);
            break;
        }
        default:
            return std::unexpected("Unsupported S-Record type at line " + std::to_string(line_no));
        }
    }

    return entry_pc;
}

std::expected<u32, std::string> FlatMemoryBus::load_srec_file(const std::filesystem::path& path)
{
    std::ifstream ifs(path);
    if (!ifs)
    {
        return std::unexpected("Unable to open S-Record file: " + path.string());
    }

    std::ostringstream oss;
    oss << ifs.rdbuf();
    return load_srec(oss.str());
}

void FlatMemoryBus::write_be16(u32 addr, u16 val)
{
    write16(addr, val);
}

void FlatMemoryBus::write_be32(u32 addr, u32 val)
{
    write32(addr, val);
}

u16 FlatMemoryBus::read_be16(u32 addr) const
{
    return peek16(addr);
}

u32 FlatMemoryBus::read_be32(u32 addr) const
{
    return (static_cast<u32>(peek16(addr)) << 16U) | static_cast<u32>(peek16(addr + 2U));
}

void FlatMemoryBus::set_uart_output(UartOutputCallback cb)
{
    uart_out_ = std::move(cb);
}

void FlatMemoryBus::push_uart_input(std::string_view text)
{
    for (char ch : text)
    {
        uart_rx_queue_.push_back(static_cast<u8>(ch));
    }
}

void FlatMemoryBus::set_irq_vector(u8 level, u8 vector)
{
    irq_vectors_[level & 7U] = vector;
}

void FlatMemoryBus::mount_rom(u32 base_addr, std::span<const u8> data, std::string name)
{
    const u32 base = mask_addr24(base_addr);
    roms_.push_back(RomRegion{base, std::vector<u8>(data.begin(), data.end()), std::move(name)});
    refresh_fast_view();
}

std::expected<u32, std::string> FlatMemoryBus::mount_rom_file(u32 base_addr, const std::filesystem::path& path)
{
    std::ifstream ifs(path, std::ios::binary | std::ios::ate);
    if (!ifs)
    {
        return std::unexpected("Unable to open ROM file: " + path.string());
    }

    const std::streamsize size = ifs.tellg();
    if (size < 0)
    {
        return std::unexpected("Failed to determine ROM file size: " + path.string());
    }

    ifs.seekg(0, std::ios::beg);
    std::vector<u8> buffer(static_cast<size_t>(size));
    if (size > 0 && !ifs.read(reinterpret_cast<char*>(buffer.data()), size))
    {
        return std::unexpected("Failed reading ROM file: " + path.string());
    }

    mount_rom(base_addr, buffer, path.filename().string());
    return static_cast<u32>(buffer.size());
}

void FlatMemoryBus::mount_boot_rom(u32 base_addr, std::span<const u8> data, std::string name)
{
    mount_rom(base_addr, data, std::move(name));
    boot_rom_idx_ = roms_.size() - 1U;
    boot_overlay_active_ = true;
    refresh_fast_view();
}

std::expected<u32, std::string> FlatMemoryBus::mount_boot_rom_file(u32 base_addr, const std::filesystem::path& path)
{
    const auto res = mount_rom_file(base_addr, path);
    if (!res)
    {
        return res;
    }
    boot_rom_idx_ = roms_.size() - 1U;
    boot_overlay_active_ = true;
    refresh_fast_view();
    return res;
}

std::vector<FlatMemoryBus::MemoryRegionInfo> FlatMemoryBus::memory_map() const
{
    std::vector<MemoryRegionInfo> regions;

    if (boot_overlay_active_ && boot_rom_idx_.has_value())
    {
        const u32 overlay_size = static_cast<u32>(std::min<size_t>(8U, roms_[*boot_rom_idx_].data.size()));
        if (overlay_size > 0U)
        {
            regions.push_back(MemoryRegionInfo{
                0x000000U,
                overlay_size - 1U,
                overlay_size,
                "OVERLAY",
                "Boot Reset Vectors"});
        }
    }

    if (!ram_.empty())
    {
        const u32 sz = static_cast<u32>(ram_.size());
        regions.push_back(MemoryRegionInfo{0x000000U, sz - 1U, sz, "RAM", "Chip RAM"});
    }

    for (const auto& r : roms_)
    {
        if (!r.data.empty())
        {
            const u32 sz = static_cast<u32>(r.data.size());
            regions.push_back(MemoryRegionInfo{
                r.base,
                mask_addr24(r.base + sz - 1U),
                sz,
                "ROM",
                r.name.empty() ? std::string("ROM") : r.name});
        }
    }

    if (enable_uart_)
    {
        regions.push_back(MemoryRegionInfo{UartTxAddr, UartRxAddr, (UartRxAddr - UartTxAddr) + 1U, "MMIO", "UART"});
    }

    std::stable_sort(regions.begin(), regions.end(), [](const MemoryRegionInfo& a, const MemoryRegionInfo& b)
    {
        return a.start < b.start;
    });

    return regions;
}

std::vector<FlatMemoryBus::RamSpan> FlatMemoryBus::used_ram_spans(u32 merge_gap) const
{
    std::vector<RamSpan> spans;
    bool in_span = false;
    u32 span_start = 0U;
    u32 last_nonzero = 0U;
    u32 nonzero_count = 0U;

    for (u32 addr = 0U; addr < static_cast<u32>(ram_.size()); ++addr)
    {
        if (ram_[addr] != 0U)
        {
            if (!in_span)
            {
                in_span = true;
                span_start = addr;
                nonzero_count = 1U;
            }
            else if ((addr - last_nonzero - 1U) > merge_gap)
            {
                spans.push_back(RamSpan{
                    span_start,
                    last_nonzero,
                    last_nonzero - span_start + 1U,
                    nonzero_count});
                span_start = addr;
                nonzero_count = 1U;
            }
            else
            {
                ++nonzero_count;
            }
            last_nonzero = addr;
        }
    }

    if (in_span)
    {
        spans.push_back(RamSpan{
            span_start,
            last_nonzero,
            last_nonzero - span_start + 1U,
            nonzero_count});
    }

    return spans;
}
} // namespace m68k
