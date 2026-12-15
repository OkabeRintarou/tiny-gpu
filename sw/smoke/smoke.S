/* tiny-gpu v0.1 freestanding RV32IMF + SIMT custom-word smoke assembly.
 * Exercises fixed exit stub at 0x80000000, read-only device CSRs, and
 * custom-0 (0x0B) / custom-1 (0x2B) R-type instruction encodings from
 * docs/architecture.md Section 2.
 */

    .section .text.exit_stub, "ax", @progbits
    .align 2
    .globl _exit_stub
_exit_stub:
    /* tg.exit: opcode=0x0B, funct7=0x00, funct3=0, rd=0, rs1=0, rs2=0 -> 0x0000000b */
    .insn r 0x0b, 0, 0, x0, x0, x0

    .section .text, "ax", @progbits
    .align 2
    .globl simt_custom_words_smoke
/* uint32_t simt_custom_words_smoke(uint32_t a, uint32_t b)
 * Placed to verify exact binary encodings via llvm-objdump.
 */
simt_custom_words_smoke:
    /* Device CSR reads (read-only CSRRS with rs1=x0) */
    csrr    t0, 0xCC0           /* threadIdx.x */
    csrr    t1, 0xCCC           /* lane i */
    csrr    t2, 0xCD0           /* valid mask V */

    /* custom-0 (0x0B) encodings */
    /* tg.shfl: opcode=0x0B, funct3=5, funct7=0x00; docs example: a0, a1, a2 -> 0x00c5d50b */
    mv      a1, a0
    mv      a2, t1
    .insn r 0x0b, 5, 0, a0, a1, a2

    /* tg.ballot: opcode=0x0B, funct3=4, funct7=0x00, rd=t3, rs1=a0, rs2=x0 */
    .insn r 0x0b, 4, 0, t3, a0, x0

    /* tg.split: opcode=0x0B, funct3=1, funct7=0x00, rd=t4, rs1=t3, rs2=a1 */
    .insn r 0x0b, 1, 0, t4, t3, a1

    /* tg.join: opcode=0x0B, funct3=2, funct7=0x00, rd=x0, rs1=x0, rs2=x0 */
    .insn r 0x0b, 2, 0, x0, x0, x0

    /* tg.bar: opcode=0x0B, funct3=3, funct7=0x00, rd=x0, rs1=x0, rs2=x0 */
    .insn r 0x0b, 3, 0, x0, x0, x0

    /* tg.st.s: opcode=0x0B, funct3=1, funct7=0x01, rd=x0, rs1=x0, rs2=a0 */
    .insn r 0x0b, 1, 1, x0, x0, a0

    /* tg.ld.s: opcode=0x0B, funct3=0, funct7=0x01, rd=t5, rs1=x0, rs2=x0 */
    .insn r 0x0b, 0, 1, t5, x0, x0

    /* tg.add.w: opcode=0x0B, funct3=0, funct7=0x02, rd=t6, rs1=a1, rs2=t5 */
    .insn r 0x0b, 0, 2, t6, a1, t5

    /* tg.swap.w: opcode=0x0B, funct3=1, funct7=0x02, rd=a0, rs1=a1, rs2=t6 */
    .insn r 0x0b, 1, 2, a0, a1, t6

    /* custom-1 (0x2B) BF16/matrix encodings */
    /* tg.pack: opcode=0x2B, funct3=0, funct7=0x00, rd=a0, rs1=a1, rs2=a2 */
    .insn r 0x2b, 0, 0, a0, a1, a2

    /* tg.bfma: opcode=0x2B, funct3=1, funct7=0x00, fD=f0 (reg 0), rs1=a1, rs2=a2 */
    .insn r 0x2b, 1, 0, x0, a1, a2

    /* tg.mma8: opcode=0x2B, funct3=0, funct7=0x01, fD=f8 (reg 8), rs1=x4, rs2=x8 */
    .insn r 0x2b, 0, 1, x8, x4, x8

    ret
