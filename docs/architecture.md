# tiny-gpu v0.1 — architecture, ISA and implementation roadmap

**Design contract, not implementation status.** Build a small, inspectable RV32 SIMT
machine that runs ordinary freestanding C kernels. The end test is ResNet-50
inference **and parameter updates** on the same device binaries in the ISS and
RTL. Start with correctness on one core; add throughput without changing the
programming model. The delivery gates below define acceptance criteria.

## 1. Machine

```text
 Python graph + PyTorch reference
          | static plan, tensors
 C++ host runtime --- MMIO tail/head ---> command reader / block dispatcher
          | host transfers                       | grid blocks
          |                          +-----------v-------------------------+
          |                          | core x C: warp scheduler, PC groups |
          |                          | fetch -> decode -> banked x/f RF    |
          |                          |   | integer/M | [F] | [BF16 MMA]    |
          |                          |   +----- LSU / atomics -----+       |
          |                          |    shared SRAM        coalescer     |
          |                          |        ^                    |       |
          |                          +--------|--------------------|-------+
          |                             [tile DMA]                 |
          +---------------------> arbiter <---+--------------------+
                                    |  instruction, data, queue, copy
                              physical DRAM
```

| Build parameter | Default | Contract |
|---|---:|---|
| `C` cores, `P` resident warps/core | 1, 4 | 1–8, 1–16 respectively; one block/core |
| `W` lanes/warp, `L` physical ALUs/core | 8, 8 | W = 8 or 16; L divides W; serialize groups over W/L beats |
| Shared SRAM/core | 32 KiB | 16/32/64 KiB; 8 banks, one 32-bit word/bank/cycle |
| `F / BF / MMA` | 1 / 0 / 0 | MMA requires BF, BF requires F; integer bring-up may omit F |
| DRAM port | 128 bits | 16-byte beats, 64-byte aligned coalescing sectors; 2 GiB addressable |

- Dispatch linear blocks in increasing order to free cores. A block fits entirely
  or launch fails. No preemption, virtual memory, cache coherence or grid barrier.
  Use kernel boundaries between dependent blocks; never spin on an unscheduled block.
- Round-robin ready warps. Start with one instruction in flight per core, then
  allow one per warp with a busy bit until all beats and writebacks finish.
  Each lane owns 32 × 32-bit x registers (x0 fixed zero), optionally 32 × 32-bit
  f registers, PC and FP state. Bank by lane modulo L, index by warp, lane slice
  and register. Stage extra operand reads (FMA, MMA); no multiported RF assumption.
- Shared bank = `(byte_offset >> 2) % 8`; broadcast identical reads and replay
  conflicts. Group global accesses by sector, preserve lane/byte enables,
  split discontiguous requests, and gather load results by lane. Start with a
  blocking ready/valid port, one outstanding burst, stable payload under stall,
  per-byte write strobes, in-order responses and explicit write acknowledgments.
- Use software tiling and explicit loads/stores first. Later overlap double-buffered
  tiles with optional DRAM↔SRAM DMA; require a completion wait before consuming
  or reusing buffers. No asynchronous opcode in v0.1. Measure bytes transferred,
  bank replays and idle cycles: 64 MAC/cycle at 200 MHz needs 3.2 FLOP/byte at
  8 GB/s sustained (two FLOPs/MAC). These are sizing examples, not measured rates.

## 2. Execution and ISA

### Scalar contract and scheduling

Little-endian, 32-bit instructions, IALIGN=32. Target RV32IMF + Zicsr,
unprivileged, freestanding, no C/A/D or privileged software. The integer bring-up
profile is RV32IM + Zicsr. Implement standard M divide corner cases, F including
fused operations, division, square root, conversions and per-lane
`fflags/frm/fcsr` (0x001–003 with F). Reset FP state to zero. Unsupported
instructions/CSR accesses, invalid rounding modes, ECALL and EBREAK fault the
command. Naturally align every access; misaligned data or taken targets fault.
No self-modifying code. FENCE drains the issuing warp's earlier memory operations.

Dimensions are positive. Flatten threads and blocks x-fastest:
`linear = x + dim.x * (y + dim.y * z)`. Warp `w = tid / W`, lane `i = tid % W`.
The **valid** mask V contains exactly lanes with `w*W+i < block_threads`;
the tail never participates. Live lanes are valid lanes that have not exited.

Each warp has a rotating lane cursor, initially 0. Pick the first runnable lane
from the cursor cyclically, then issue **all runnable lanes at its PC** as mask
A. Advance the cursor past the chosen leader. Snapshot operands and A before
any writeback. Only A executes; each lane independently updates its PC, including
on ordinary branches, calls and indirect returns. Thus unmodified RV32 branches
can diverge; no compiler postdominator pass or bounded divergence stack is needed.
Equal PCs may regroup opportunistically; use `join` for guaranteed reconvergence.

### CSRs and custom instructions

Device CSRs are read-only, zero-extended u32. Bit i denotes lane i; high bits
are zero. Use `csrr` (`CSRRS` with rs1=x0); writes fault.

| CSR (hex) | Value |
|---|---|
| CC0, CC1, CC2 | threadIdx.x, y, z within block |
| CC3, CC4, CC5 | blockIdx.x, y, z within grid |
| CC6, CC7, CC8 | blockDim.x, y, z |
| CC9, CCA, CCB | gridDim.x, y, z |
| CCC, CCD, CCE, CCF | lane i, warp w within block, W, warpMask A |
| CD0, CD1, CD2 | valid mask V, allocated shared bytes, feature bits as in MMIO |

Use RISC-V **custom-0** (0x0B) for SIMT/memory and **custom-1** (0x2B) for
BF16/matrix. All are R-type: `[31:25]=funct7, [24:20]=rs2, [19:15]=rs1,
[14:12]=funct3, [11:7]=rd, [6:0]=opcode`. All table numbers are hex.
`0` in an operand column requires field value zero. `d,a,b` denote x registers;
`fD` selects an f register by the same five-bit index. Unlisted encodings,
bad fields and absent features fault. A discarded x0 result does not suppress
effects. Unless specified, advance PC by 4.

| Opcode | funct7 | funct3 | Mnemonic | rd, rs1, rs2 | Effect per issuing lane |
|---|---|---|---|---|---|
| 0B | 00 | 0 | tg.exit | 0,0,0 | Permanently retire lane; word `0x0000000b` |
| 0B | 00 | 1 | tg.split | d,a,b | If a≠0 fall through, else jump to absolute b (uniform within A); d gets mask within A choosing this lane's arm |
| 0B | 00 | 2 | tg.join | 0,0,0 | Rendezvous V at this PC; resume together at PC+4 |
| 0B | 00 | 3 | tg.bar | 0,0,0 | Block rendezvous and memory fence |
| 0B | 00 | 4 | tg.ballot | d,a,0 | d = mask of lanes in A with a≠0 |
| 0B | 00 | 5 | tg.shfl | d,a,b | d = lane b's a; zero if unsigned b≥W or source outside A |
| 0B | 01 | 0 | tg.ld.s | d,a,0 | Read shared word at unsigned byte offset a |
| 0B | 01 | 1 | tg.st.s | 0,a,b | Write b to shared word at unsigned byte offset a |
| 0B | 02 | 0 | tg.add.w | d,a,b | Atomic fetch-add modulo 2³², address a, operand b; d = old word |
| 0B | 02 | 1 | tg.swap.w | d,a,b | Atomic exchange at address a with b; d = old word |
| 2B | 00 | 0 | tg.pack | d,a,b | BF: convert FP32 bit patterns a,b to BF16; a low, b high |
| 2B | 00 | 1 | tg.bfma | fD,a,b | BF: fD = fused BF16(a.low16) × BF16(b.low16) + old fD |
| 2B | 01 | 0 | tg.mma8 | fD,a,b | MMA: accumulate two distributed 8×8 BF16 tiles into FP32 (below) |

`tg.split` is an explicit branch with a partition result; no implicit join.
Its b register value must agree across A or fault. As an encoding example,
`.insn r 0x0b, 5, 0, a0, a1, a2` encodes `tg.shfl` as `0x00c5d50b`.
Use volatile assembly wrappers with a compiler memory clobber for synchronization
and memory effects; keep mask-sensitive sequences together in assembly.

**Rendezvous.** Park arriving lanes. Each warp has one reusable join slot; each
block has one reusable barrier slot. The first arrival latches the PC. Require
the same PC for all arrivals at that slot in that generation; clear on release.
A barrier requires **all originally launched threads** in the block, including
the valid tail. It drains prior shared and global writes before any participant
continues. Join alone is not a memory fence. After release a warp issues with V.
Different arrival PCs, an exited required participant or a resident block with
no possible progress (all remaining lanes parked, no work outstanding) fault.
Kernels must reach collectives in matching order; infinite loops need host reset.

**Memory.** Ordinary RV32 loads/stores also address shared SRAM by pointer.
Shared-offset instructions check the whole word against the allocation before
adding the base. v0.1 serializes each lane's memory operations in program order;
arbiters provide a sequentially consistent interleaving, with conflicting lanes
of one instruction ordered by increasing i. Aligned word atomics are indivisible
against all accesses to the same word, in block scope for shared and device scope
for global data. Do not coalesce away atomic updates. Use atomics or barriers for
conflicting accesses; cross-warp order is unspecified. Block completion drains
all writes; no state in shared SRAM survives by contract.

**FP and tile layout.** Standard F uses RISC-V rounding/flags, canonical arithmetic
NaNs and gradual underflow. Custom FP uses fixed nearest-even, tininess after
rounding, sticky per-lane IEEE flags, no flush-to-zero. BF16 is sign/8 exponent/7
fraction with FP32 bias; widen by appending 16 zeros. Narrow once, preserving
signed zero and infinity; canonicalize NaN to `0x7fc0`, flag signaling NaNs invalid.
BFMA widens exactly then performs one FP32 FMA (one rounding, no BF16 product).

`tg.mma8` requires a full physical warp (`A = V = (1<<W)-1`); otherwise fault.
Each consecutive octet independently computes `D += A_tile × B_tile`. In local
lane r, x[a..a+3] holds row r of A_tile, x[b..b+3] holds column r of B_tile;
each pair stores k even low, k odd high. a,b ∈ {4,8,…,28}; D ∈ {0,8,16,24}.
Lane r owns f[D+j] for j=0..7. For each j, update that accumulator by eight
BFMAs in increasing k, taking B from lane j of this octet. OR flags for outputs
owned by r. Zero-pad edges. A serialized implementation is bit-equivalent;
use an assembly microkernel declaring the entire register footprint.

## 3. Host/device ABI v1

All pointers are 32-bit physical byte addresses, little-endian. Intervals below
are inclusive. Check lengths, products and exclusive ends in wider arithmetic;
even a C one-past-end pointer must fit in 32 bits without wrapping.

| Address range (hex) | Use |
|---|---|
| 00000000–00000FFF | Host-only MMIO, aligned u32 |
| 10000000–1000FFFF | Block-private shared alias; only first shared_bytes accessible |
| 80000000–80FFFFFF | Kernel image, device read/execute; fixed exit stub at 80000000 |
| 81000000–81003FFF | Host→dispatcher ring, 256 × 64 bytes; inaccessible to lanes |
| 81004000–81FFFFFF | Argument slabs, device read-only |
| 82000000–82FFFFFF | Downward stacks, 8 KiB per physical lane |
| 83000000–FFFFFFBF | Global tensor/workspace arena, read/write |
| FFFFFFC0–FFFFFFFF | Reserved guard sector; no allocations or accesses |

Other addresses and protection violations fault. Fetch only from the image.
The runtime loads a statically linked ELF32 image at its linked addresses while
idle; reserve the first word for `tg.exit`. Use aligned globals in the arena,
no writable image data, TLS, OS calls or runtime dynamic linking.

### MMIO and submission

| Offset (hex) | Access | Meaning |
|---|---|---|
| 00 | R | ABI version = 1 |
| 04 | R | Features: bit 0 F, 1 BF, 2 MMA |
| 08 | R | Bytes low→high: C, P, W, L |
| 0C | R | Shared capacity in bytes/core |
| 10 | R | HEAD, number of completed commands modulo 2³² |
| 14 | R/W | TAIL, number published modulo 2³²; write = doorbell |
| 18 | R | STATUS: bit 0 busy, bit 1 faulted |
| 1C | R | First error: 0 none, 1 queue/descriptor, 2 illegal instruction, 3 address/alignment, 4 collective |
| 20, 24, 28 | R | First fault PC, linear block, linear thread; FFFFFFFF if inapplicable |
| 2C | W | Write 1: halt issue, drain, discard outstanding commands, clear counters/faults and return idle |

Reserved bits read zero, write zero. Single producer, in-order consumer. Ring slot
n is at `0x81000000 + 64*(n & 255)`. Start counters at zero. The host acquires
HEAD and keeps unsigned `TAIL-HEAD ≤ 256`; advancing beyond free space faults.
Write inputs, arguments and descriptors before a release write to TAIL. The
dispatcher acquires TAIL, runs one command at a time, then publishes HEAD+1
with release ordering after all writes are visible. Host acquire-reads HEAD
before reading outputs or recycling storage. Use coherent mappings or explicit
host flush/invalidate; host transfers use the DRAM aperture. On fault stop
issue, drain, latch diagnostics, leave HEAD on the failed command and require
reset. Writes may be partial; discard affected outputs. Poll STATUS as well
as HEAD; wait for busy to clear after reset.

### Command and kernel entry

Each slot is one 64-byte descriptor, 16 aligned u32 words, no host pointers.
Offsets are hex bytes; unused words must be zero. Reject unknown operations.

| Offset | LAUNCH (op = 1) |
|---|---|
| 00 | op |
| 04 | 4-byte aligned entry PC in image |
| 08, 0C | 16-byte aligned argument slab pointer and byte count (both zero if none) |
| 10, 14, 18 | gridDim.x, y, z |
| 1C, 20, 24 | blockDim.x, y, z |
| 28 | shared_bytes, multiple of 16 |
| 2C | required features, subset of MMIO features |
| 30–3C | reserved |

COPY (op = 2) uses 04/08/0C for destination/source/byte count; require nonempty,
nonoverlapping arena spans. Validate the entire descriptor before dispatch:
grid product ≤ 2³²−1, block product ≤ P×W, shared_bytes ≤ capacity, and ranges
as above. Argument contents follow the kernel's explicit ILP32 struct layout;
the host serializes fields at fixed offsets, including padding.

Each valid lane starts at entry, `a0=args`, `ra=0x80000000`,
`sp=0x82000000 + 8192*(core_id*P*W + tid + 1)` (16-byte aligned).
Of the stack region only its own slice is accessible. Other x/f bits start zero; SRAM and
stack contents are undefined. A normal C return executes the exit stub.
Launch completes when all valid lanes of all blocks exit and writes drain.

Use a 64-byte aligned arena bump allocator. Require `base ≥ 0x83000000` and
`base + padded_bytes ≤ 0xFFFFFFC0` before narrowing, including alignment padding.
The exclusive limit is representable but must never be dereferenced. Reserve
persistent parameters, gradients and optimizer state first. Reuse temporary offsets by
static last use, including backward consumers and residual branches. Rewind
only after the last referencing command completes. Reject oversized plans or
retile, checkpoint or reduce microbatch size before submission.

## 4. Software and numerical plan

- Build bare-metal kernels with RISC-V GCC + GNU binutils or Clang
  `--target=riscv32-unknown-elf` + LLD, `-march=rv32imf_zicsr -mabi=ilp32f
  -ffreestanding -fno-pic -msmall-data-limit=0 -mno-relax -ffp-contract=off
  -fno-math-errno`.
  Use `rv32im_zicsr/ilp32` without F. Link with a device linker script and
  `-nostdlib`; supply needed builtins, explicit FMAs and custom op wrappers.
  The same ELF and queue bytes feed both backends.
- Python via `uv`: freeze shapes and training/eval mode in PyTorch FX, or import
  a supported static ONNX inference graph. Normalize layouts (initially NCHW,
  OIHW weights), infer shapes/types, select kernels and plan lifetimes. Generate
  explicit backward and SGD nodes for training from FX; ONNX inference alone
  supplies no gradients. Fail on unsupported nodes; no silent CPU fallback.
- C++ runtime owns ELF loading, tensor transfers, allocation, launch and polling.
  Keep activations and optimizer state on device. Python controls batches and
  compares checkpoints; kernels perform reductions, backward and updates.

| Operation | Device plan |
|---|---|
| Conv2d / linear | Implicit GEMM: M=Nbatch·Hout·Wout, N=Cout, K=Cin·R·S; derive input addresses per tile with stride, padding and dilation. No global im2col. Gather dX via inverse stride mapping; reduce dW over M and db over outputs. Tile 1×1 directly. |
| Residual add / ReLU | Preserve skip input until add, sum gradients at fan-in; save or recompute positive mask (zero derivative at zero). |
| BatchNorm | Eval: fold frozen statistics and affine into conv. Train: FP32 per-channel mean/variance over batch and spatial axes, save mean and inverse std, update running stats. Backward reduces dbeta=Σdy, dgamma=Σ(dy·xhat); dx=gamma·invstd·(dy−mean(dy)−xhat·mean(dy·xhat)). |
| Pooling | Max: save first winning index for backward. Global average: reduce then distribute gradient divided by area. |
| Softmax + cross-entropy | Subtract row max, use log-sum-exp, mean loss, dlogits=(probability−one_hot)/batch. |
| SGD + momentum | FP32 master w, v initially zero; v=μv+g+λw, w=w−ηv; refresh low-precision weights. No Nesterov or dampening. |

Use staged reductions and kernel boundaries for inter-block sums. Match PyTorch
BN defaults: ε=1e−5, momentum 0.1, biased variance for normalization, unbiased
for running variance (require >1 sample/channel). Start with FP32 throughout,
explicit reduction order and no fast math. With F, require `__builtin_fmaf` and
`__builtin_sqrtf` to emit FMADD.S and FSQRT.S inline, without libm calls;
check disassembly and the freestanding link at -O0 and -O2. Use FDIV.S for
division and 1/sqrt(x); implement exp/log with range reduction and tested
polynomials in device software. Test zeros, infinities, NaNs and extreme logits.
Then store eligible weights/activations in BF16, with FP32 accumulation,
normalization, loss, gradient reductions and updates. Defer FP16 loss scaling
and FP8 calibration.

**Capacity check.** ResNet-50 v1.5, 224×224, 1,000 classes: ~25.6M parameters,
~4.09 GMAC/image forward, roughly 3× for forward+dX+dW. FP32 weights, gradients
and momentum total ~307 MB; a BF16 weight copy adds ~51 MB. Saving just one
BF16 output for each convolution costs ~22 MB/image (~711 MB at batch 32),
before other saved tensors or workspace. Inference recycles dead activations.
For training, budget peak live bytes, recompute checkpoints without reapplying
BN updates, and accumulate sample-weighted gradients before one optimizer step.
Microbatch BN differs from full-batch BN; use the same grouping in the reference.

## 5. Verification and delivery gates

Only free/open-source tools. Write synthesizable IEEE 1800-2012 SystemVerilog,
no Chisel. From the first RTL commit, every supported DUT configuration
must pass all three checks: Verilator 5.020 `--lint-only`, Icarus Verilog 12
`-g2012 -s <top>` elaboration and Yosys 0.33 `read_verilog -sv …; synth -top <top>`.
Reject unimplemented constructs even on a zero exit status. Icarus including
all bits in an `always_comb` sensitivity list is conservative, not missing logic.

| DUT subset allowed | Excluded |
|---|---|
| Plain modules, value parameters/localparams, explicitly sized scalar or flat vector ports; flatten lanes as `[W*32-1:0]` with indexed `+: 32` slices | Interfaces, `parameter type`, multidimensional packed ports and unpacked array ports |
| Packed structs and enums, package-qualified `pkg::name`; copy a packed field to a local vector before variable indexing | Package `import` in headers or bodies, variable indexing of struct members such as `req.mask[i]` |
| Continuous assignments, `always_comb`, `always_ff`, synchronous internal memories, bounded loops, generate, `if` and `case` with default | `inside`, assignment patterns such as `'{default:'0}` (use `'0` for a packed vector) |
| Functions assigning the result to the function name; sized literals, slices, concatenation and `$signed`/`$unsigned` | Function `return` statements, type casts such as `op_t'(x)`, classes, DPI and vendor IP |

Keep tracing, reference arithmetic and simulation-only checks in the harness.

1. **PyTorch golden ↔ C++ ISS:** fix seeds, weights, data, layouts, reductions
   and BN mode; compare intermediates, loss, dX/dW, BN buffers and updated
   parameters. Require `|error| ≤ tol = atol + rtol·|reference|`, (1e−5, 1e−4)
   for FP32 and (1e−2, 2e−2) for BF16 against a matched-cast reference.
   Record max errors and worst index; require finite training outputs. Validate
   tiny gradients independently by finite differences away from nondifferentiable points.
   In addition to end-to-end training, **teacher-force each kernel**: replay the
   same frozen PyTorch operands, saved activations, upstream gradients and
   pre-update state on the ISS. Compare every output and state change at the
   same tolerance. Never feed a device result into the next isolated replay.
   Include nonzero backward fixtures even when initialization masks a branch.
2. **C++ functional ISS ↔ Verilator RTL:** implement the same masks, faults,
   queue and address map. Use an independent bit-level F reference (e.g. Berkeley
   SoftFloat). At each instruction retirement compare core/block/warp, PC,
   instruction, A, next PCs, x/f/CSR changes, FP flags, per-lane memory effects
   and faults **exactly**, independent of cycle count. Replay legal issue and
   memory arbitration order for multicores; check scheduling invariants separately.
   Compare final DRAM and HEAD. Save seed and first mismatch, enable FST on replay.
3. **RTL robustness:** randomize memory stalls and exercise both warp widths,
   tail masks, divergent loops, nested calls, repeated barriers, conflicting banks,
   atomic contention, bad descriptors, counter wrap, reset and FP edge cases.
   Cross-check small tests in Icarus; lint and synthesize each supported build.

**Training fixture and calibration (ResNet-18 / ResNet-50).** Seed PyTorch with 2 immediately
before constructing layers with their default initializers; then zero the
last BN scale in each residual branch. Fix SGD at
η=0.01, μ=0.9, λ=1e−4. For the ResNet-50 smoke batch, seed the CPU generator with 0,
draw `randn(8,3,224,224)` then `randint(0,1000,(8,))`, and use one BN group.
Save the actual tensors, initial state, library versions and thread counts.

Before judging device FP32 results, run the same fixture with oneDNN FP32,
native PyTorch FP32 and native FP64 (widen the frozen FP32 inputs and weights).
Use 12 CPU threads except for the native FP32 single-step check (one thread).
Record the maximum pairwise reference spread per tensor and worst index.
Require every element's spread ≤ `tol/10` for the numerical comparisons above,
and the final loss spread ≤ `max(0.01, 0.05·|reference loss|)/10` for the
independent 20-step runs. Use native FP32 as the reference for these bounds.
If calibration fails, reject the fixture before device comparison; do not
raise tolerances or count an uncalibrated run as a pass.

| Gate | Required demonstration before advancing |
|---|---|
| Toolchain bring-up | Pin open tools and uv dependencies; build and disassemble a freestanding RV32 ELF with custom words. Run a trivial DUT in Verilator 5.020 and Icarus; Yosys synth smoke test. |
| RV32 SIMT bring-up | C++ ISS and one-core integer RTL: boot from ring, run C vector add, divergent branch/shuffle, shared reduction and atomic tests in retirement lockstep. Pass fault and randomized stall tests. |
| MNIST MLP (FP32) | Add full scalar F, arena/runtime and FP32 kernels. Match forward, backward and one SGD step on ISS and small RTL fixtures; demonstrate decreasing training loss on ISS. |
| ResNet-18 (CIFAR-10) | Lower CIFAR-10 graph, validate residual/BN/conv forward and backward on ISS, train a fixed subset; lockstep representative layer tiles in RTL. Profile bytes/cycles, then validate optional BF and MMA against scalar FMA. |
| ResNet-50 (ImageNet-scale) | Run complete 224×224 inference and training steps on ISS plus teacher-forced kernel checks; compare logits, top-1, gradients, BN and momentum updates with PyTorch. Lockstep sampled layer tiles and edge cases in RTL. Overfit the calibrated 8-image batch for 20 steps without teacher forcing: both losses must fall and final FP32 loss must agree within 5% relative or 0.01 absolute. Record seed, weights, LR schedule and batch grouping. Repeat with BF16 against matched precision when enabled. |

At 64 MAC/cycle, even ideal forward compute takes ~64 million cycles/image
(~11 minutes at a hypothetical 100 k simulated cycles/s); scalar RTL and
backprop cost more. Keep whole-model regressions on the ISS, use small
lockstep fixtures in CI, and reserve full RTL runs for optional long tests or
FPGA. The convergence gate checks learning, not ImageNet-scale accuracy.
