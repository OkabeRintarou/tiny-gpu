/* M1 kernel (b): divergent branch, tg.split / tg.join, tg.ballot, and tg.shfl. */

#include "tinygpu_device.h"

typedef struct {
    const int32_t *in;
    int32_t       *out_branch;
    uint32_t      *out_split_mask;
    uint32_t      *out_ballot;
    int32_t       *out_shfl;
    uint32_t       n;
} DivShflArgs;

/* Assembly helper exercising tg.split (with uniform else label) + tg.join.
 * Returns the arm mask reported by tg.split for this lane.
 * If pred != 0: *val_out = in_val + 100; else: *val_out = in_val - 100.
 */
static inline uint32_t split_and_join_transform(uint32_t pred, int32_t in_val, int32_t *val_out) {
    uint32_t arm_mask;
    int32_t  res;
    uint32_t else_addr;
    __asm__ volatile(
        "lla    %[ea], 1f\n\t"
        ".insn r 0x0b, 1, 0, %[am], %[pr], %[ea]\n\t"  /* tg.split arm_mask, pred, else_addr */
        "addi   %[rs], %[iv], 100\n\t"
        "j      2f\n\t"
        "1:\n\t"
        "addi   %[rs], %[iv], -100\n\t"
        "2:\n\t"
        ".insn r 0x0b, 2, 0, x0, x0, x0\n\t"           /* tg.join */
        : [am] "=&r"(arm_mask), [rs] "=&r"(res), [ea] "=&r"(else_addr)
        : [pr] "r"(pred), [iv] "r"(in_val)
        : "memory");
    *val_out = res;
    return arm_mask;
}

void divergent_branch_shfl_kernel(const DivShflArgs *args) {
    uint32_t tid  = tg_linear_tid();
    uint32_t lane = tg_lane_id();
    uint32_t w    = tg_warp_width();

    /* All valid lanes in warp participate in tg.split/tg.join and tg.ballot/tg.shfl */
    int32_t x = (tid < args->n) ? args->in[tid] : 0;

    /* 1. Ordinary C if/else divergence with different path lengths */
    int32_t branch_res;
    if ((lane & 1u) == 0u) {
        int32_t t = x * 3 + 7;
        branch_res = t ^ 0x55;
    } else {
        int32_t t = x - 11;
        t = t * 5;
        branch_res = t + 19;
    }

    /* Guarantee reconvergence across the warp before collective ballot/shfl */
    tg_join();

    /* 2. tg.ballot on predicate (x > 0) across full reconverged warp A == V */
    uint32_t ballot = tg_ballot((x > 0) ? 1u : 0u);

    /* 3. tg.shfl: read from (lane ^ 1); also test out-of-range / inactive source -> 0 */
    uint32_t partner = lane ^ 1u;
    uint32_t shfl_val = tg_shfl((uint32_t)x, partner);

    /* 4. Explicit tg.split + tg.join */
    int32_t split_val = 0;
    uint32_t arm_mask = split_and_join_transform((lane < (w / 2u)) ? 1u : 0u, branch_res, &split_val);

    if (tid < args->n) {
        args->out_branch[tid]     = split_val;
        args->out_split_mask[tid] = arm_mask;
        args->out_ballot[tid]     = ballot;
        args->out_shfl[tid]       = (int32_t)shfl_val;
    }
}
