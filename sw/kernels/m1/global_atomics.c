/* M1 kernel (d): global & shared atomics contention test (tg.add.w, tg.swap.w). */

#include "tinygpu_device.h"

typedef struct {
    uint32_t *global_sum;
    uint32_t *global_swap_cell;
    uint32_t *old_add_vals;
    uint32_t *old_swap_vals;
    uint32_t *shared_sum_out;
    uint32_t  iters;
} AtomicsArgs;

void global_atomics_kernel(const AtomicsArgs *args) {
    uint32_t tid = tg_linear_tid();
    uint32_t bid = tg_linear_bid();
    uint32_t block_threads = tg_block_dim_x() * tg_block_dim_y() * tg_block_dim_z();
    uint32_t gid = bid * block_threads + tid;

    /* Initialize shared atomic counter at offset 0 */
    if (tid == 0u) {
        tg_st_s(0u, 0u);
    }
    tg_bar();

    volatile uint32_t *shared_counter = (volatile uint32_t *)TG_SHARED_BASE;
    uint32_t last_old_add = 0u;
    for (uint32_t k = 0; k < args->iters; ++k) {
        last_old_add = tg_add_w(args->global_sum, gid + 1u);
        (void)tg_add_w(shared_counter, 1u);
    }
    args->old_add_vals[gid] = last_old_add;

    /* Contended atomic swap into a single global cell: every thread puts (gid + 100)
     * and collects the previous value; the set of (old_vals U {final_cell}) must equal
     * {initial_cell} U {100 .. 100 + total_threads - 1}.
     */
    uint32_t old_sw = tg_swap_w(args->global_swap_cell, gid + 100u);
    args->old_swap_vals[gid] = old_sw;

    tg_bar();
    if (tid == 0u) {
        args->shared_sum_out[bid] = tg_ld_s(0u);
    }
}
