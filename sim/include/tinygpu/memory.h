#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <unordered_map>

namespace tinygpu {

// Sparse 4 KiB-paged memory backing for the 2 GiB device DRAM aperture
// [0x80000000, 0xFFFFFFBF] without allocating 2 GiB of host RAM.
class SparseMemory {
public:
    static constexpr uint32_t kPageShift = 12;
    static constexpr uint32_t kPageSize  = 1u << kPageShift;
    static constexpr uint32_t kPageMask  = kPageSize - 1u;

    void clear();

    uint8_t  read_u8(uint32_t addr) const;
    uint16_t read_u16(uint32_t addr) const;
    uint32_t read_u32(uint32_t addr) const;

    void write_u8(uint32_t addr, uint8_t val);
    void write_u16(uint32_t addr, uint16_t val);
    void write_u32(uint32_t addr, uint32_t val);

    void read_bytes(uint32_t addr, void *dst, size_t len) const;
    void write_bytes(uint32_t addr, const void *src, size_t len);
    void zero_bytes(uint32_t addr, size_t len);

private:
    using Page = std::array<uint8_t, kPageSize>;
    std::unordered_map<uint32_t, Page> pages_;
};

}  // namespace tinygpu
