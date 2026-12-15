/* Shared exit stub for all tiny-gpu device kernels.
 * Placed at 0x80000000 by sw/smoke/link.ld (0x0000000b = tg.exit).
 */

    .section .text.exit_stub, "ax", @progbits
    .align 2
    .globl _exit_stub
_exit_stub:
    .insn r 0x0b, 0, 0, x0, x0, x0
