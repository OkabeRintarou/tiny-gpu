#include "tinygpu/runtime.h"
#include "tinygpu/iss.h"

#include <cstring>
#include <fstream>
#include <stdexcept>
#include <vector>

namespace tinygpu {

namespace {

// Minimal ELF32 definitions (little-endian RISC-V)
struct Elf32Ehdr {
    uint8_t  e_ident[16];
    uint16_t e_type;
    uint16_t e_machine;
    uint32_t e_version;
    uint32_t e_entry;
    uint32_t e_phoff;
    uint32_t e_shoff;
    uint32_t e_flags;
    uint16_t e_ehsize;
    uint16_t e_phentsize;
    uint16_t e_phnum;
    uint16_t e_shentsize;
    uint16_t e_shnum;
    uint16_t e_shstrndx;
};

struct Elf32Phdr {
    uint32_t p_type;
    uint32_t p_offset;
    uint32_t p_vaddr;
    uint32_t p_paddr;
    uint32_t p_filesz;
    uint32_t p_memsz;
    uint32_t p_flags;
    uint32_t p_align;
};

struct Elf32Shdr {
    uint32_t sh_name;
    uint32_t sh_type;
    uint32_t sh_flags;
    uint32_t sh_addr;
    uint32_t sh_offset;
    uint32_t sh_size;
    uint32_t sh_link;
    uint32_t sh_info;
    uint32_t sh_addralign;
    uint32_t sh_entsize;
};

struct Elf32Sym {
    uint32_t st_name;
    uint32_t st_value;
    uint32_t st_size;
    uint8_t  st_info;
    uint8_t  st_other;
    uint16_t st_shndx;
};

constexpr uint16_t kEmRiscv  = 243;
constexpr uint32_t kPtLoad   = 1;
constexpr uint32_t kShtSymtab = 2;

uint64_t align_up(uint64_t v, uint64_t align) {
    return (v + align - 1ULL) & ~(align - 1ULL);
}

}  // namespace

uint32_t LoadedElf::symbol_addr(const std::string &name) const {
    const auto it = symbols.find(name);
    if (it == symbols.end()) {
        throw std::runtime_error("ELF symbol not found: " + name);
    }
    return it->second;
}

LoadedElf load_elf32(Simulator &sim, const std::string &path) {
    if (sim.is_busy()) {
        throw std::runtime_error("Cannot load ELF while device is busy");
    }

    std::ifstream ifs(path, std::ios::binary | std::ios::ate);
    if (!ifs) {
        throw std::runtime_error("Failed to open ELF file: " + path);
    }
    const auto file_size = static_cast<size_t>(ifs.tellg());
    if (file_size < sizeof(Elf32Ehdr)) {
        throw std::runtime_error("ELF file too small: " + path);
    }
    ifs.seekg(0, std::ios::beg);
    std::vector<uint8_t> bytes(file_size);
    if (!ifs.read(reinterpret_cast<char *>(bytes.data()), static_cast<std::streamsize>(file_size))) {
        throw std::runtime_error("Failed to read ELF file: " + path);
    }

    Elf32Ehdr ehdr{};
    std::memcpy(&ehdr, bytes.data(), sizeof(ehdr));
    if (ehdr.e_ident[0] != 0x7Fu || ehdr.e_ident[1] != 'E' ||
        ehdr.e_ident[2] != 'L'  || ehdr.e_ident[3] != 'F') {
        throw std::runtime_error("Invalid ELF magic: " + path);
    }
    if (ehdr.e_ident[4] != 1 || ehdr.e_ident[5] != 1) {
        throw std::runtime_error("Expected little-endian ELF32: " + path);
    }
    if (ehdr.e_machine != kEmRiscv) {
        throw std::runtime_error("Expected RISC-V ELF machine: " + path);
    }

    // Load PT_LOAD segments into kernel image aperture [0x80000000, 0x80FFFFFF]
    constexpr uint64_t kImageEndEx = static_cast<uint64_t>(kImageLimit) + 1ULL;
    for (uint16_t i = 0; i < ehdr.e_phnum; ++i) {
        const size_t off = static_cast<size_t>(ehdr.e_phoff) +
                           static_cast<size_t>(i) * ehdr.e_phentsize;
        if (off + sizeof(Elf32Phdr) > bytes.size()) {
            throw std::runtime_error("ELF program header out of bounds");
        }
        Elf32Phdr phdr{};
        std::memcpy(&phdr, bytes.data() + off, sizeof(phdr));
        if (phdr.p_type != kPtLoad || phdr.p_memsz == 0) {
            continue;
        }
        if (phdr.p_filesz > phdr.p_memsz ||
            static_cast<uint64_t>(phdr.p_offset) + phdr.p_filesz > bytes.size()) {
            throw std::runtime_error("ELF PT_LOAD segment out of file bounds");
        }
        const uint64_t seg_start = phdr.p_vaddr;
        const uint64_t seg_end   = seg_start + phdr.p_memsz;
        if (seg_start < kImageBase || seg_end > kImageEndEx) {
            throw std::runtime_error("ELF PT_LOAD segment outside kernel image aperture");
        }
        if (phdr.p_filesz > 0) {
            sim.host_write_dram(phdr.p_vaddr, bytes.data() + phdr.p_offset, phdr.p_filesz);
        }
        if (phdr.p_memsz > phdr.p_filesz) {
            sim.host_zero_dram(phdr.p_vaddr + phdr.p_filesz, phdr.p_memsz - phdr.p_filesz);
        }
    }

    // Ensure fixed exit stub tg.exit (0x0000000b) is installed at 0x80000000
    sim.host_write_u32(kExitStubAddr, kExitStubWord);

    LoadedElf result{};
    result.entry_pc = ehdr.e_entry;

    // Parse .symtab for kernel symbol lookup
    if (ehdr.e_shoff != 0 && ehdr.e_shnum > 0 && ehdr.e_shentsize >= sizeof(Elf32Shdr)) {
        auto read_shdr = [&](uint16_t idx) -> Elf32Shdr {
            const size_t off = static_cast<size_t>(ehdr.e_shoff) +
                               static_cast<size_t>(idx) * ehdr.e_shentsize;
            if (off + sizeof(Elf32Shdr) > bytes.size()) {
                throw std::runtime_error("ELF section header out of bounds");
            }
            Elf32Shdr sh{};
            std::memcpy(&sh, bytes.data() + off, sizeof(sh));
            return sh;
        };

        for (uint16_t s = 0; s < ehdr.e_shnum; ++s) {
            const Elf32Shdr sh = read_shdr(s);
            if (sh.sh_type != kShtSymtab || sh.sh_entsize < sizeof(Elf32Sym) ||
                sh.sh_link >= ehdr.e_shnum) {
                continue;
            }
            const Elf32Shdr str_sh = read_shdr(static_cast<uint16_t>(sh.sh_link));
            if (static_cast<uint64_t>(str_sh.sh_offset) + str_sh.sh_size > bytes.size() ||
                static_cast<uint64_t>(sh.sh_offset) + sh.sh_size > bytes.size()) {
                continue;
            }
            const size_t count = sh.sh_size / sh.sh_entsize;
            for (size_t idx = 0; idx < count; ++idx) {
                Elf32Sym sym{};
                std::memcpy(&sym, bytes.data() + sh.sh_offset + idx * sh.sh_entsize, sizeof(sym));
                if (sym.st_name == 0 || sym.st_name >= str_sh.sh_size) {
                    continue;
                }
                const char *name_ptr =
                    reinterpret_cast<const char *>(bytes.data() + str_sh.sh_offset + sym.st_name);
                const size_t max_len = str_sh.sh_size - sym.st_name;
                const size_t len = strnlen(name_ptr, max_len);
                if (len > 0) {
                    result.symbols.emplace(std::string(name_ptr, len), sym.st_value);
                }
            }
        }
    }

    return result;
}

ArenaAllocator::ArenaAllocator(uint32_t base, uint64_t limit_ex)
    : base_(base), limit_ex_(limit_ex), cursor_(base) {
    if (base_ < kArenaBase || limit_ex_ > kArenaEndEx || base_ > limit_ex_) {
        throw std::invalid_argument("Invalid arena allocator bounds");
    }
    cursor_ = align_up(base_, kAlignment);
}

uint32_t ArenaAllocator::alloc(uint64_t bytes) {
    const uint64_t aligned_start = align_up(cursor_, kAlignment);
    const uint64_t padded = (bytes == 0) ? kAlignment : align_up(bytes, kAlignment);
    if (padded < bytes || aligned_start > limit_ex_ || padded > (limit_ex_ - aligned_start)) {
        throw std::runtime_error("Arena allocator out of device memory");
    }
    cursor_ = aligned_start + padded;
    return static_cast<uint32_t>(aligned_start);
}

void ArenaAllocator::reset() {
    cursor_ = align_up(base_, kAlignment);
}

HostRuntime::HostRuntime(Simulator &sim)
    : sim_(sim), arena_(kArenaBase, kArenaEndEx), arg_cursor_(kArgSlabBase),
      next_tail_(sim.mmio_read(mmio::kTail)) {}

LoadedElf HostRuntime::load_kernel_elf(const std::string &path) {
    return load_elf32(sim_, path);
}

uint32_t HostRuntime::upload_args(const void *data, uint32_t bytes) {
    if (bytes == 0) {
        return 0;
    }
    const uint64_t start  = align_up(arg_cursor_, 16ULL);
    const uint64_t padded = align_up(bytes, 16ULL);
    if (start > kArgSlabEndEx || padded > (kArgSlabEndEx - start)) {
        throw std::runtime_error("Argument slab region exhausted");
    }
    const uint32_t addr = static_cast<uint32_t>(start);
    if (!sim_.host_write_dram(addr, data, bytes)) {
        throw std::runtime_error("Failed to write argument slab");
    }
    arg_cursor_ = start + padded;
    return addr;
}

void HostRuntime::reset_args() {
    arg_cursor_ = kArgSlabBase;
}

void HostRuntime::copy_to_device(uint32_t dev_addr, const void *host_src, size_t bytes) {
    if (!sim_.host_write_dram(dev_addr, host_src, bytes)) {
        throw std::runtime_error("Host->device copy out of DRAM aperture");
    }
}

void HostRuntime::copy_from_device(void *host_dst, uint32_t dev_addr, size_t bytes) const {
    if (!sim_.host_read_dram(dev_addr, host_dst, bytes)) {
        throw std::runtime_error("Device->host copy out of DRAM aperture");
    }
}

uint32_t HostRuntime::submit_raw(const CommandDescriptor &desc) {
    const uint32_t head = sim_.mmio_read(mmio::kHead);
    if (static_cast<uint32_t>(next_tail_ - head) >= kRingSlots) {
        throw std::runtime_error("Command ring full");
    }
    const uint32_t slot_addr = kRingBase + kRingSlotBytes * (next_tail_ & (kRingSlots - 1u));
    for (uint32_t i = 0; i < 16; ++i) {
        sim_.host_write_u32(slot_addr + i * 4u, desc.words[i]);
    }
    next_tail_ += 1u;
    sim_.mmio_write(mmio::kTail, next_tail_);
    return next_tail_;
}

uint32_t HostRuntime::submit_launch(const LaunchParams &p) {
    CommandDescriptor desc{};
    desc.words[0]  = kCmdLaunch;
    desc.words[1]  = p.entry_pc;
    desc.words[2]  = p.args_ptr;
    desc.words[3]  = p.args_bytes;
    desc.words[4]  = p.grid_x;
    desc.words[5]  = p.grid_y;
    desc.words[6]  = p.grid_z;
    desc.words[7]  = p.block_x;
    desc.words[8]  = p.block_y;
    desc.words[9]  = p.block_z;
    desc.words[10] = p.shared_bytes;
    desc.words[11] = p.req_features;
    return submit_raw(desc);
}

uint32_t HostRuntime::submit_copy(uint32_t dst_addr, uint32_t src_addr, uint32_t bytes) {
    CommandDescriptor desc{};
    desc.words[0] = kCmdCopy;
    desc.words[1] = dst_addr;
    desc.words[2] = src_addr;
    desc.words[3] = bytes;
    return submit_raw(desc);
}

bool HostRuntime::wait_idle(uint64_t max_steps) {
    return sim_.run_until_idle(max_steps);
}

void HostRuntime::reset_device() {
    sim_.mmio_write(mmio::kReset, 1u);
    next_tail_ = 0;
    arg_cursor_ = kArgSlabBase;
}

}  // namespace tinygpu
