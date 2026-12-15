/* tiny-gpu v0.1 device SDK header: read-only SIMT CSRs and custom-0 instructions.
 * Matches docs/architecture.md Section 2.
 */

#ifndef TINYGPU_DEVICE_H
#define TINYGPU_DEVICE_H

#include <stdint.h>

#define TG_SHARED_BASE ((uintptr_t)0x10000000u)

/* Device read-only CSRs (CC0..CD2) */
static inline uint32_t tg_thread_idx_x(void) {
    uint32_t v;
    __asm__ volatile("csrr %0, 0xCC0" : "=r"(v));
    return v;
}

static inline uint32_t tg_thread_idx_y(void) {
    uint32_t v;
    __asm__ volatile("csrr %0, 0xCC1" : "=r"(v));
    return v;
}

static inline uint32_t tg_thread_idx_z(void) {
    uint32_t v;
    __asm__ volatile("csrr %0, 0xCC2" : "=r"(v));
    return v;
}

static inline uint32_t tg_block_idx_x(void) {
    uint32_t v;
    __asm__ volatile("csrr %0, 0xCC3" : "=r"(v));
    return v;
}

static inline uint32_t tg_block_idx_y(void) {
    uint32_t v;
    __asm__ volatile("csrr %0, 0xCC4" : "=r"(v));
    return v;
}

static inline uint32_t tg_block_idx_z(void) {
    uint32_t v;
    __asm__ volatile("csrr %0, 0xCC5" : "=r"(v));
    return v;
}

static inline uint32_t tg_block_dim_x(void) {
    uint32_t v;
    __asm__ volatile("csrr %0, 0xCC6" : "=r"(v));
    return v;
}

static inline uint32_t tg_block_dim_y(void) {
    uint32_t v;
    __asm__ volatile("csrr %0, 0xCC7" : "=r"(v));
    return v;
}

static inline uint32_t tg_block_dim_z(void) {
    uint32_t v;
    __asm__ volatile("csrr %0, 0xCC8" : "=r"(v));
    return v;
}

static inline uint32_t tg_grid_dim_x(void) {
    uint32_t v;
    __asm__ volatile("csrr %0, 0xCC9" : "=r"(v));
    return v;
}

static inline uint32_t tg_grid_dim_y(void) {
    uint32_t v;
    __asm__ volatile("csrr %0, 0xCCA" : "=r"(v));
    return v;
}

static inline uint32_t tg_grid_dim_z(void) {
    uint32_t v;
    __asm__ volatile("csrr %0, 0xCCB" : "=r"(v));
    return v;
}

static inline uint32_t tg_lane_id(void) {
    uint32_t v;
    __asm__ volatile("csrr %0, 0xCCC" : "=r"(v));
    return v;
}

static inline uint32_t tg_warp_id(void) {
    uint32_t v;
    __asm__ volatile("csrr %0, 0xCCD" : "=r"(v));
    return v;
}

static inline uint32_t tg_warp_width(void) {
    uint32_t v;
    __asm__ volatile("csrr %0, 0xCCE" : "=r"(v));
    return v;
}

static inline uint32_t tg_warp_mask_a(void) {
    uint32_t v;
    __asm__ volatile("csrr %0, 0xCCF" : "=r"(v));
    return v;
}

static inline uint32_t tg_valid_mask_v(void) {
    uint32_t v;
    __asm__ volatile("csrr %0, 0xCD0" : "=r"(v));
    return v;
}

static inline uint32_t tg_shared_bytes(void) {
    uint32_t v;
    __asm__ volatile("csrr %0, 0xCD1" : "=r"(v));
    return v;
}

static inline uint32_t tg_features(void) {
    uint32_t v;
    __asm__ volatile("csrr %0, 0xCD2" : "=r"(v));
    return v;
}

/* Custom-0 (0x0B) SIMT & memory instructions */

/* tg.exit: permanently retire lane (0x0000000b) */
static inline void tg_exit(void) {
    __asm__ volatile(".insn r 0x0b, 0, 0, x0, x0, x0" ::: "memory");
}

/* tg.split d, a, b: if a != 0 fall through, else jump to absolute b.
 * d gets mask within A choosing this lane's arm.
 * Exposed as a helper macro for safe label-based two-arm dispatch in assembly
 * as well as a low-level wrapper.
 */
static inline uint32_t tg_split_raw(uint32_t pred, uint32_t else_target) {
    uint32_t arm_mask;
    __asm__ volatile(".insn r 0x0b, 1, 0, %0, %1, %2"
                     : "=r"(arm_mask)
                     : "r"(pred), "r"(else_target)
                     : "memory");
    return arm_mask;
}

/* tg.join: warp rendezvous at this PC */
static inline void tg_join(void) {
    __asm__ volatile(".insn r 0x0b, 2, 0, x0, x0, x0" ::: "memory");
}

/* tg.bar: block rendezvous and memory fence */
static inline void tg_bar(void) {
    __asm__ volatile(".insn r 0x0b, 3, 0, x0, x0, x0" ::: "memory");
}

/* tg.ballot d, a, 0: mask of lanes in A with a != 0 */
static inline uint32_t tg_ballot(uint32_t pred) {
    uint32_t out;
    __asm__ volatile(".insn r 0x0b, 4, 0, %0, %1, x0"
                     : "=r"(out)
                     : "r"(pred)
                     : "memory");
    return out;
}

/* tg.shfl d, a, b: lane b's value of a (0 if b >= W or source outside A) */
static inline uint32_t tg_shfl(uint32_t val, uint32_t src_lane) {
    uint32_t out;
    __asm__ volatile(".insn r 0x0b, 5, 0, %0, %1, %2"
                     : "=r"(out)
                     : "r"(val), "r"(src_lane)
                     : "memory");
    return out;
}

/* tg.ld.s d, a, 0: read 32-bit word from shared SRAM at byte offset a */
static inline uint32_t tg_ld_s(uint32_t byte_offset) {
    uint32_t out;
    __asm__ volatile(".insn r 0x0b, 0, 1, %0, %1, x0"
                     : "=r"(out)
                     : "r"(byte_offset)
                     : "memory");
    return out;
}

/* tg.st.s 0, a, b: write 32-bit word b to shared SRAM at byte offset a */
static inline void tg_st_s(uint32_t byte_offset, uint32_t val) {
    __asm__ volatile(".insn r 0x0b, 1, 1, x0, %0, %1"
                     :
                     : "r"(byte_offset), "r"(val)
                     : "memory");
}

/* tg.add.w d, a, b: atomic fetch-add at address a with operand b; returns old word */
static inline uint32_t tg_add_w(volatile uint32_t *addr, uint32_t val) {
    uint32_t old_val;
    __asm__ volatile(".insn r 0x0b, 0, 2, %0, %1, %2"
                     : "=r"(old_val)
                     : "r"(addr), "r"(val)
                     : "memory");
    return old_val;
}

/* tg.swap.w d, a, b: atomic exchange at address a with b; returns old word */
static inline uint32_t tg_swap_w(volatile uint32_t *addr, uint32_t val) {
    uint32_t old_val;
    __asm__ volatile(".insn r 0x0b, 1, 2, %0, %1, %2"
                     : "=r"(old_val)
                     : "r"(addr), "r"(val)
                     : "memory");
    return old_val;
}

/* Convenience linear IDs (x-fastest per Section 2) */
static inline uint32_t tg_linear_tid(void) {
    return tg_thread_idx_x() +
           tg_block_dim_x() * (tg_thread_idx_y() + tg_block_dim_y() * tg_thread_idx_z());
}

static inline uint32_t tg_linear_bid(void) {
    return tg_block_idx_x() +
           tg_grid_dim_x() * (tg_block_idx_y() + tg_grid_dim_y() * tg_block_idx_z());
}

#endif /* TINYGPU_DEVICE_H */
