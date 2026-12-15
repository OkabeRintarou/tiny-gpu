#include "tinygpu/memory.h"

#include <algorithm>
#include <cstring>

namespace tinygpu {

void SparseMemory::clear() {
    pages_.clear();
}

uint8_t SparseMemory::read_u8(uint32_t addr) const {
    const uint32_t page_idx = addr >> kPageShift;
    const auto it = pages_.find(page_idx);
    if (it == pages_.end()) {
        return 0;
    }
    return it->second[addr & kPageMask];
}

uint16_t SparseMemory::read_u16(uint32_t addr) const {
    uint16_t lo = read_u8(addr);
    uint16_t hi = read_u8(addr + 1u);
    return static_cast<uint16_t>(lo | (hi << 8));
}

uint32_t SparseMemory::read_u32(uint32_t addr) const {
    const uint32_t off = addr & kPageMask;
    if (off <= kPageSize - 4u) {
        const auto it = pages_.find(addr >> kPageShift);
        if (it == pages_.end()) {
            return 0;
        }
        uint32_t val = 0;
        std::memcpy(&val, &it->second[off], sizeof(val));
        return val;
    }
    uint32_t b0 = read_u8(addr);
    uint32_t b1 = read_u8(addr + 1u);
    uint32_t b2 = read_u8(addr + 2u);
    uint32_t b3 = read_u8(addr + 3u);
    return b0 | (b1 << 8) | (b2 << 16) | (b3 << 24);
}

void SparseMemory::write_u8(uint32_t addr, uint8_t val) {
    const uint32_t page_idx = addr >> kPageShift;
    auto it = pages_.find(page_idx);
    if (it == pages_.end()) {
        if (val == 0) {
            return;
        }
        it = pages_.emplace(page_idx, Page{}).first;
    }
    it->second[addr & kPageMask] = val;
}

void SparseMemory::write_u16(uint32_t addr, uint16_t val) {
    write_u8(addr, static_cast<uint8_t>(val & 0xFFu));
    write_u8(addr + 1u, static_cast<uint8_t>((val >> 8) & 0xFFu));
}

void SparseMemory::write_u32(uint32_t addr, uint32_t val) {
    const uint32_t off = addr & kPageMask;
    if (off <= kPageSize - 4u) {
        const uint32_t page_idx = addr >> kPageShift;
        auto it = pages_.find(page_idx);
        if (it == pages_.end()) {
            if (val == 0) {
                return;
            }
            it = pages_.emplace(page_idx, Page{}).first;
        }
        std::memcpy(&it->second[off], &val, sizeof(val));
        return;
    }
    write_u8(addr, static_cast<uint8_t>(val & 0xFFu));
    write_u8(addr + 1u, static_cast<uint8_t>((val >> 8) & 0xFFu));
    write_u8(addr + 2u, static_cast<uint8_t>((val >> 16) & 0xFFu));
    write_u8(addr + 3u, static_cast<uint8_t>((val >> 24) & 0xFFu));
}

void SparseMemory::read_bytes(uint32_t addr, void *dst, size_t len) const {
    auto *out = static_cast<uint8_t *>(dst);
    size_t done = 0;
    while (done < len) {
        const uint32_t cur = addr + static_cast<uint32_t>(done);
        const uint32_t off = cur & kPageMask;
        const size_t chunk = std::min(len - done, static_cast<size_t>(kPageSize - off));
        const auto it = pages_.find(cur >> kPageShift);
        if (it == pages_.end()) {
            std::memset(out + done, 0, chunk);
        } else {
            std::memcpy(out + done, &it->second[off], chunk);
        }
        done += chunk;
    }
}

void SparseMemory::write_bytes(uint32_t addr, const void *src, size_t len) {
    const auto *in = static_cast<const uint8_t *>(src);
    size_t done = 0;
    while (done < len) {
        const uint32_t cur = addr + static_cast<uint32_t>(done);
        const uint32_t off = cur & kPageMask;
        const size_t chunk = std::min(len - done, static_cast<size_t>(kPageSize - off));
        const uint32_t page_idx = cur >> kPageShift;
        auto it = pages_.find(page_idx);
        if (it == pages_.end()) {
            it = pages_.emplace(page_idx, Page{}).first;
        }
        std::memcpy(&it->second[off], in + done, chunk);
        done += chunk;
    }
}

void SparseMemory::zero_bytes(uint32_t addr, size_t len) {
    size_t done = 0;
    while (done < len) {
        const uint32_t cur = addr + static_cast<uint32_t>(done);
        const uint32_t off = cur & kPageMask;
        const size_t chunk = std::min(len - done, static_cast<size_t>(kPageSize - off));
        const uint32_t page_idx = cur >> kPageShift;
        const auto it = pages_.find(page_idx);
        if (it != pages_.end()) {
            if (off == 0 && chunk == kPageSize) {
                pages_.erase(it);
            } else {
                std::memset(&it->second[off], 0, chunk);
            }
        }
        done += chunk;
    }
}

}  // namespace tinygpu
