#pragma once

#include "m68k/types.hpp"

#include <deque>
#include <expected>
#include <filesystem>
#include <functional>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <vector>

namespace m68k
{
struct FastMemoryView
{
    u8* ram{nullptr};
    u32 ram_limit{0};
    u32 read_start{0};
    u32 write_start{0};
};

class Bus
{
public:
    virtual ~Bus() = default;

    virtual u8 read8(u32 addr) = 0;
    virtual u16 read16(u32 addr) = 0;
    virtual u32 read32(u32 addr) = 0;

    virtual void write8(u32 addr, u8 val) = 0;
    virtual void write16(u32 addr, u16 val) = 0;
    virtual void write32(u32 addr, u32 val) = 0;

    virtual u8 peek8(u32 addr) const = 0;
    virtual u16 peek16(u32 addr) const = 0;

    virtual void on_reset()
    {
    }

    virtual u8 interrupt_ack(u8 level)
    {
        return static_cast<u8>(vec::AutovectorBase + level);
    }

    virtual const FastMemoryView* fast_memory_view() const noexcept
    {
        return nullptr;
    }
};

class FlatMemoryBus final : public Bus
{
public:
    static constexpr u32 DefaultRamSize = 1024U * 1024U; // 1 MiB
    static constexpr u32 MaxAddressSpace = 16U * 1024U * 1024U; // 16 MiB (24-bit)
    static constexpr u32 UartTxAddr = 0x00FF'0000U;
    static constexpr u32 UartStatusAddr = 0x00FF'0002U;
    static constexpr u32 UartRxAddr = 0x00FF'0004U;

    struct MemoryRegionInfo
    {
        u32 start{0};
        u32 end{0};
        u32 size{0};
        std::string kind;
        std::string name;
    };

    struct RamSpan
    {
        u32 start{0};
        u32 end{0};
        u32 size{0};
        u32 nonzero_bytes{0};
    };

    using UartOutputCallback = std::function<void(char)>;

    explicit FlatMemoryBus(u32 ram_size = DefaultRamSize, bool enable_uart = true);

    u8 read8(u32 addr) override;
    u16 read16(u32 addr) override;
    u32 read32(u32 addr) override;

    void write8(u32 addr, u8 val) override;
    void write16(u32 addr, u16 val) override;
    void write32(u32 addr, u32 val) override;

    u8 peek8(u32 addr) const override;
    u16 peek16(u32 addr) const override;

    void on_reset() override;
    u8 interrupt_ack(u8 level) override;
    const FastMemoryView* fast_memory_view() const noexcept override
    {
        return &fast_view_;
    }

    void clear_ram();
    void load_binary(std::span<const u8> data, u32 base_addr);
    std::expected<u32, std::string> load_binary_file(const std::filesystem::path& path, u32 base_addr);
    std::expected<u32, std::string> load_srec(std::string_view text);
    std::expected<u32, std::string> load_srec_file(const std::filesystem::path& path);

    void mount_rom(u32 base_addr, std::span<const u8> data, std::string name = "ROM");
    std::expected<u32, std::string> mount_rom_file(u32 base_addr, const std::filesystem::path& path);
    void mount_boot_rom(u32 base_addr, std::span<const u8> data, std::string name = "BOOT ROM");
    std::expected<u32, std::string> mount_boot_rom_file(u32 base_addr, const std::filesystem::path& path);

    std::span<u8> chip_ram() noexcept
    {
        return ram_;
    }

    std::span<const u8> chip_ram() const noexcept
    {
        return ram_;
    }

    std::vector<MemoryRegionInfo> memory_map() const;
    std::vector<RamSpan> used_ram_spans(u32 merge_gap = 16U) const;

    void write_be16(u32 addr, u16 val);
    void write_be32(u32 addr, u32 val);
    u16 read_be16(u32 addr) const;
    u32 read_be32(u32 addr) const;

    void set_uart_output(UartOutputCallback cb);
    void push_uart_input(std::string_view text);
    void set_irq_vector(u8 level, u8 vector);
    u32 reset_count() const noexcept
    {
        return reset_count_;
    }

    u32 ram_size() const noexcept
    {
        return static_cast<u32>(ram_.size());
    }

private:
    struct RomRegion
    {
        u32 base{0};
        std::vector<u8> data;
        std::string name;
    };

    bool is_uart_addr(u32 addr24) const noexcept;
    bool read_rom_byte(u32 addr24, u8& out_val) const noexcept;
    bool is_rom_addr(u32 addr24) const noexcept;
    void refresh_fast_view() noexcept;

    std::vector<u8> ram_;
    FastMemoryView fast_view_{};
    std::vector<RomRegion> roms_;
    std::optional<size_t> boot_rom_idx_;
    bool boot_overlay_active_{false};
    bool enable_uart_{true};
    UartOutputCallback uart_out_;
    std::deque<u8> uart_rx_queue_;
    u8 irq_vectors_[8]{};
    u32 reset_count_{0};
};
} // namespace m68k
