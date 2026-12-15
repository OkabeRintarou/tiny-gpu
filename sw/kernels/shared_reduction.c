/* Device kernel: block-wide shared memory reduction using tg.st.s, tg.ld.s, and tg.bar.
 * Works for arbitrary block_threads (including non-power-of-two / partial tail warps).
 */

#include "tinygpu_device.h"

typedef struct {
    const int32_t *in;
    int32_t       *block_sums;
    uint32_t       n;
} SharedRedArgs;

void shared_reduction_kernel(const SharedRedArgs *args) {
    uint32_t tid = tg_linear_tid();
    uint32_t bid = tg_linear_bid();
    uint32_t block_threads = tg_block_dim_x() * tg_block_dim_y() * tg_block_dim_z();
    uint32_t gid = bid * block_threads + tid;

    int32_t val = (gid < args->n) ? args->in[gid] : 0;
    tg_st_s(tid * 4u, (uint32_t)val);
    tg_bar();

    /* Tree reduction over active count; handles non-power-of-two block_threads cleanly */
    uint32_t active = block_threads;
    while (active > 1u) {
        uint32_t half = (active + 1u) >> 1;
        if (tid < (active >> 1)) {
            int32_t lo = (int32_t)tg_ld_s(tid * 4u);
            int32_t hi = (int32_t)tg_ld_s((tid + half) * 4u);
            tg_st_s(tid * 4u, (uint32_t)(lo + hi));
        }
        tg_bar();
        active = half;
    }

    if (tid == 0u) {
        args->block_sums[bid] = (int32_t)tg_ld_s(0u);
    }
}
