/* tiny-gpu v0.1 freestanding RV32IMF + Zicsr C smoke kernel.
 * Verifies:
 *  - freestanding RV32IMF+Zicsr compilation with Clang + LLD (-nostdlib)
 *  - inline FMADD.S (__builtin_fmaf) and FSQRT.S (__builtin_sqrtf) with NO libm calls
 *    at both -O0 and -O2 (per docs/architecture.md Section 4)
 *  - inline custom-0/custom-1 SIMT volatile asm wrappers
 */

#include <stdint.h>

extern uint32_t simt_custom_words_smoke(uint32_t a, uint32_t b);

typedef struct {
    const float *a;
    const float *b;
    const float *c;
    float *out;
    uint32_t n;
} SmokeArgs;

static inline uint32_t tg_thread_idx_x(void) {
    uint32_t v;
    __asm__ volatile("csrr %0, 0xCC0" : "=r"(v));
    return v;
}

static inline void tg_bar(void) {
    __asm__ volatile(".insn r 0x0b, 3, 0, x0, x0, x0" ::: "memory");
}

static inline uint32_t tg_shfl(uint32_t val, uint32_t src_lane) {
    uint32_t out;
    __asm__ volatile(".insn r 0x0b, 5, 0, %0, %1, %2"
                     : "=r"(out)
                     : "r"(val), "r"(src_lane));
    return out;
}

static inline uint32_t tg_pack(uint32_t lo_fp32_bits, uint32_t hi_fp32_bits) {
    uint32_t out;
    __asm__ volatile(".insn r 0x2b, 0, 0, %0, %1, %2"
                     : "=r"(out)
                     : "r"(lo_fp32_bits), "r"(hi_fp32_bits));
    return out;
}

/* Keep non-inlined FP helper so both -O0 and -O2 disassembly clearly contain
 * fmadd.s and fsqrt.s without external symbol references.
 */
__attribute__((noinline))
float smoke_fma_sqrt(float a, float b, float c) {
    float acc = __builtin_fmaf(a, b, c);
    return __builtin_sqrtf(acc);
}

void smoke_kernel(const SmokeArgs *args) {
    uint32_t tid = tg_thread_idx_x();
    if (tid < args->n) {
        float r = smoke_fma_sqrt(args->a[tid], args->b[tid], args->c[tid]);
        uint32_t bits = simt_custom_words_smoke(tid, args->n);
        uint32_t sh = tg_shfl(bits, 0U);
        uint32_t pk = tg_pack(sh, bits);
        if (pk == 0U) {
            r = 0.0f;
        }
        args->out[tid] = r;
    }
    tg_bar();
}
