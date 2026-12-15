#include "tinygpu/trace.h"

#include <cstdio>
#include <sstream>

namespace tinygpu {

namespace {

std::string hex32(uint32_t v) {
    char buf[16];
    std::snprintf(buf, sizeof(buf), "0x%08x", v);
    return std::string(buf);
}

const char *mem_kind_str(MemEffect::Kind k) {
    switch (k) {
        case MemEffect::Kind::Load:       return "ld";
        case MemEffect::Kind::Store:      return "st";
        case MemEffect::Kind::AtomicAdd:  return "add.w";
        case MemEffect::Kind::AtomicSwap: return "swap.w";
    }
    return "unknown";
}

}  // namespace

std::string format_retire_jsonl(const RetireRecord &rec) {
    std::ostringstream os;
    os << "{\"seq\":" << rec.seq
       << ",\"core\":" << rec.core
       << ",\"block\":" << rec.block
       << ",\"warp\":" << rec.warp
       << ",\"pc\":\"" << hex32(rec.pc) << "\""
       << ",\"insn\":\"" << hex32(rec.insn) << "\""
       << ",\"mask\":\"" << hex32(rec.active_mask) << "\""
       << ",\"next_pc\":[";
    bool first = true;
    for (uint32_t lane = 0; lane < 16; ++lane) {
        if ((rec.active_mask >> lane) & 1u) {
            if (!first) os << ",";
            first = false;
            os << "[" << lane << ",\"" << hex32(rec.next_pc[lane]) << "\"]";
        }
    }
    os << "],\"x_writes\":[";
    for (size_t i = 0; i < rec.x_writes.size(); ++i) {
        if (i != 0) os << ",";
        const auto &w = rec.x_writes[i];
        os << "[" << static_cast<unsigned>(w.lane)
           << "," << static_cast<unsigned>(w.rd)
           << ",\"" << hex32(w.value) << "\"]";
    }
    os << "],\"mem\":[";
    for (size_t i = 0; i < rec.mem_effects.size(); ++i) {
        if (i != 0) os << ",";
        const auto &m = rec.mem_effects[i];
        os << "{\"lane\":" << static_cast<unsigned>(m.lane)
           << ",\"kind\":\"" << mem_kind_str(m.kind) << "\""
           << ",\"addr\":\"" << hex32(m.addr) << "\""
           << ",\"size\":" << static_cast<unsigned>(m.size)
           << ",\"r\":\"" << hex32(m.read_val) << "\""
           << ",\"w\":\"" << hex32(m.write_val) << "\"}";
    }
    os << "],\"fault\":" << rec.fault_err
       << ",\"fault_thread\":" << rec.fault_thread
       << "}";
    return os.str();
}

}  // namespace tinygpu
