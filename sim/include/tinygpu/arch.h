#pragma once

#include <cstdint>

namespace tinygpu {

// ABI version (docs/architecture.md Section 3)
inline constexpr uint32_t kAbiVersion = 1;

// Feature bits (MMIO offset 0x04, CSR 0xCD2, LAUNCH offset 0x2C)
inline constexpr uint32_t kFeatureF   = 1u << 0;
inline constexpr uint32_t kFeatureBF  = 1u << 1;
inline constexpr uint32_t kFeatureMMA = 1u << 2;

// Physical memory map (inclusive ranges, 32-bit physical addresses)
inline constexpr uint32_t kMmioBase      = 0x00000000u;
inline constexpr uint32_t kMmioLimit     = 0x00000FFFu;

inline constexpr uint32_t kSharedBase    = 0x10000000u;
inline constexpr uint32_t kSharedLimit   = 0x1000FFFFu;

inline constexpr uint32_t kImageBase     = 0x80000000u;
inline constexpr uint32_t kImageLimit    = 0x80FFFFFFu;
inline constexpr uint32_t kExitStubAddr  = 0x80000000u;
inline constexpr uint32_t kExitStubWord  = 0x0000000Bu;  // tg.exit

inline constexpr uint32_t kRingBase      = 0x81000000u;
inline constexpr uint32_t kRingLimit     = 0x81003FFFu;
inline constexpr uint32_t kRingSlots     = 256u;
inline constexpr uint32_t kRingSlotBytes = 64u;

inline constexpr uint32_t kArgSlabBase   = 0x81004000u;
inline constexpr uint32_t kArgSlabLimit  = 0x81FFFFFFu;
inline constexpr uint64_t kArgSlabEndEx  = 0x82000000ULL;

inline constexpr uint32_t kStackBase     = 0x82000000u;
inline constexpr uint32_t kStackLimit    = 0x82FFFFFFu;
inline constexpr uint32_t kStackPerLane  = 8192u;  // 8 KiB

inline constexpr uint32_t kArenaBase     = 0x83000000u;
inline constexpr uint32_t kArenaLimit    = 0xFFFFFFBFu;
inline constexpr uint64_t kArenaEndEx    = 0xFFFFFFC0ULL;

inline constexpr uint32_t kGuardBase     = 0xFFFFFFC0u;
inline constexpr uint32_t kGuardLimit    = 0xFFFFFFFFu;

// MMIO register offsets (aligned u32)
namespace mmio {
inline constexpr uint32_t kAbiVersion   = 0x00u;
inline constexpr uint32_t kFeatures     = 0x04u;
inline constexpr uint32_t kGeometry     = 0x08u;  // C | (P<<8) | (W<<16) | (L<<24)
inline constexpr uint32_t kSharedCap    = 0x0Cu;
inline constexpr uint32_t kHead         = 0x10u;
inline constexpr uint32_t kTail         = 0x14u;
inline constexpr uint32_t kStatus       = 0x18u;
inline constexpr uint32_t kError        = 0x1Cu;
inline constexpr uint32_t kFaultPc      = 0x20u;
inline constexpr uint32_t kFaultBlock   = 0x24u;
inline constexpr uint32_t kFaultThread  = 0x28u;
inline constexpr uint32_t kReset        = 0x2Cu;
}  // namespace mmio

// STATUS bits
inline constexpr uint32_t kStatusBusy    = 1u << 0;
inline constexpr uint32_t kStatusFaulted = 1u << 1;

// Error codes (MMIO offset 0x1C)
enum class ErrorCode : uint32_t {
    None            = 0,
    QueueDescriptor = 1,
    IllegalInsn     = 2,
    AddressAlign    = 3,
    Collective      = 4,
};

// Command opcodes (descriptor word 0)
inline constexpr uint32_t kCmdLaunch = 1u;
inline constexpr uint32_t kCmdCopy   = 2u;

// Device CSR numbers (read-only, CSRRS with rs1=x0)
namespace csr {
inline constexpr uint32_t kThreadIdxX = 0xCC0u;
inline constexpr uint32_t kThreadIdxY = 0xCC1u;
inline constexpr uint32_t kThreadIdxZ = 0xCC2u;
inline constexpr uint32_t kBlockIdxX  = 0xCC3u;
inline constexpr uint32_t kBlockIdxY  = 0xCC4u;
inline constexpr uint32_t kBlockIdxZ  = 0xCC5u;
inline constexpr uint32_t kBlockDimX  = 0xCC6u;
inline constexpr uint32_t kBlockDimY  = 0xCC7u;
inline constexpr uint32_t kBlockDimZ  = 0xCC8u;
inline constexpr uint32_t kGridDimX   = 0xCC9u;
inline constexpr uint32_t kGridDimY   = 0xCCAu;
inline constexpr uint32_t kGridDimZ   = 0xCCBu;
inline constexpr uint32_t kLaneId     = 0xCCCu;
inline constexpr uint32_t kWarpId     = 0xCCDu;
inline constexpr uint32_t kWarpWidth  = 0xCCEu;
inline constexpr uint32_t kWarpMaskA  = 0xCCFu;
inline constexpr uint32_t kValidMaskV = 0xCD0u;
inline constexpr uint32_t kSharedBytes = 0xCD1u;
inline constexpr uint32_t kFeatures   = 0xCD2u;
}  // namespace csr

// Configurable machine geometry
struct MachineConfig {
    uint32_t num_cores       = 1;      // C: 1..8
    uint32_t warps_per_core  = 4;      // P: 1..16
    uint32_t warp_width      = 8;      // W: 8 or 16
    uint32_t alus_per_core   = 8;      // L: divides W
    uint32_t shared_capacity = 32768;  // bytes/core: 16/32/64 KiB
    uint32_t features        = 0;      // integer bring-up default: no F/BF/MMA
};

// 64-byte ring command descriptor (16 x u32)
struct CommandDescriptor {
    uint32_t words[16] = {};
};

}  // namespace tinygpu
