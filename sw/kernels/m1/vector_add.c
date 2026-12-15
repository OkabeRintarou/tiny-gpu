/* M1 kernel (a): integer vector_add with tail mask support (W=8 or W=16). */

#include "tinygpu_device.h"

typedef struct {
    const int32_t *a;
    const int32_t *b;
    int32_t       *out;
    uint32_t       n;
} VecAddArgs;

void vector_add_kernel(const VecAddArgs *args) {
    uint32_t block_threads = tg_block_dim_x() * tg_block_dim_y() * tg_block_dim_z();
    uint32_t gid = tg_linear_bid() * block_threads + tg_linear_tid();
    if (gid < args->n) {
        args->out[gid] = args->a[gid] + args->b[gid];
    }
}
