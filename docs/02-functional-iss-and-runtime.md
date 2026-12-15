# 02 · 功能 ISS 与运行时深读

本文以仓库当前提交的 C++20 代码为准，逐层走读 tiny-gpu 的功能 ISS
（instruction-set simulator）与 host runtime：

```text
sim/include/tinygpu/arch.h     常量总表（ABI、地址映射、MMIO、CSR、参数）
sim/include/tinygpu/memory.h   SparseMemory 接口
sim/include/tinygpu/iss.h      Simulator 状态结构与调度接口
sim/include/tinygpu/runtime.h  ELF 加载器、ArenaAllocator、HostRuntime
sim/include/tinygpu/trace.h    retire 记录与 JSONL 格式化
sim/src/memory.cpp             4 KiB 分页稀疏存储实现
sim/src/iss.cpp                配置校验、MMIO、ring 校验/取数、块分派、lane 访存检查
sim/src/iss_exec.cpp           fetch / decode / execute（全文核心，约 870 行）
sim/src/runtime.cpp            load_elf32、ArenaAllocator、HostRuntime
sim/src/trace.cpp              format_retire_jsonl
sw/include/tinygpu_device.h    设备 SDK（CSR 访问器、custom-0 包装）
sw/kernels/*.c                 4 个设备 kernel
tests/iss/test_iss.cpp         788 行测试套件（12 个命名用例）
```

阅读顺序建议：先看第 1–2 节建立常量与状态模型，再看第 3–7 节的主干
（调度 → fetch → 快照 → 执行 → retire），第 8–16 节是各子系统的展开，
最后一节给出动手验证的方法。

> 当前实现范围（重要）：`MachineConfig::features` 默认值为 `0`，即整数 bring-up
> 配置。ISS 因此只执行 RV32IM + Zicsr + custom-0（`0x0B`）；浮点与 custom-1
> （`0x2B`）在执行层会报 illegal instruction fault（第 9 节）。本文所有“已实现”
> 的描述都指这个范围；契约中超出范围的部分会明确标注。

---

## 1. 常量总表 `sim/include/tinygpu/arch.h`

`arch.h` 是代码与设计契约之间的一一映射表，任何学习者先在这里对齐数字：

### 1.1 特征位（feature bits）

| 常量 | 值 | 位置 |
|---|---|---|
| `kFeatureF` | `1<<0` | MMIO `0x04`、CSR `0xCD2`、LAUNCH 描述符 `0x2C` |
| `kFeatureBF` | `1<<1` | 同上 |
| `kFeatureMMA` | `1<<2` | 同上 |
| `kAbiVersion` | `1` | MMIO `0x00`，ABI v1 |

### 1.2 物理地址映射（32 位，区间含端点）

| 区间（hex） | 常量 | 用途 | lane 可见性 |
|---|---|---|---|
| `00000000–00000FFF` | `kMmioBase`–`kMmioLimit` | host-only MMIO（4 KiB） | ✗（lane 访问即 fault） |
| `10000000–1000FFFF` | `kSharedBase`–`kSharedLimit` | 块私有共享别名 | ✓ 仅前 `shared_bytes` |
| `80000000–80FFFFFF` | `kImageBase`–`kImageLimit` | 内核镜像（read/execute） | ✓ 只读（数据）；取指唯一来源 |
| `81000000–81003FFF` | `kRingBase`–`kRingLimit` | 256 槽 × 64 B 命令环 | ✗ 仅 host/dispatcher |
| `81004000–81FFFFFF` | `kArgSlabBase`–`kArgSlabLimit`（end-ex `0x82000000`） | 参数 slab 只读区 | ✓ 只读 |
| `82000000–82FFFFFF` | `kStackBase`–`kStackLimit`（`kStackPerLane` = 8192） | 向下栈，每物理 lane 8 KiB | ✓ 仅自身栈 slice |
| `83000000–FFFFFFBF` | `kArenaBase`–`kArenaLimit`（end-ex `0xFFFFFFC0`） | 全局张量/工作区 arena | ✓ 读写 |
| `FFFFFFC0–FFFFFFFF` | `kGuardBase`–`kGuardLimit` | 保留 guard sector | ✗（不允许任何访问） |

地址布局的形状值得从“为什么这样分”去读：低地址是 host 控制面（MMIO 别名），
中段 `0x10000000` 是每核共享 SRAM 的别名窗口，`0x80000000` 起是约为 2 GiB 的
设备 DRAM 孔径（host aperture），内部再切成镜像 / ring / 参数 / 栈 / arena /
guard——host 侧 `host_write_dram` 等接口只接受落在
`[0x80000000, 0xFFFFFFC0)` 内的区间（`range_within` 检查，见第 5 节）。

### 1.3 MMIO 偏移（`namespace mmio`）

| 偏移 | 常量 | 访问 | 含义 |
|---|---|---|---|
| `0x00` | `kAbiVersion` | R | ABI 版本 = 1 |
| `0x04` | `kFeatures` | R | `cfg_.features`（feature bits） |
| `0x08` | `kGeometry` | R | 低→高字节：C、P、W、L |
| `0x0C` | `kSharedCap` | R | 每核共享容量（字节） |
| `0x10` | `kHead` | R | 已完成命令数（mod 2³²） |
| `0x14` | `kTail` | R/W | 已发布命令数（mod 2³²），写 = doorbell |
| `0x18` | `kStatus` | R | bit0 busy，bit1 faulted |
| `0x1C` | `kError` | R | 首错误码（1–4，见第 11 节） |
| `0x20` | `kFaultPc` | R | 首 fault PC；`0xFFFFFFFF` = 不适用 |
| `0x24` | `kFaultBlock` | R | 首 fault 线性 block；同上 |
| `0x28` | `kFaultThread` | R | 首 fault 线性 thread；同上 |
| `0x2C` | `kReset` | W | 写 1 复位（halt、清计数与 fault） |

`kStatusBusy = 1u<<0`，`kStatusFaulted = 1u<<1`。
`ErrorCode` 枚举：`None=0, QueueDescriptor=1, IllegalInsn=2, AddressAlign=3, Collective=4`。

### 1.4 命令 opcode 与描述符

| 常量 | 值 | 说明 |
|---|---|---|
| `kCmdLaunch` | 1 | 启动 kernel grid |
| `kCmdCopy` | 2 | arena 内拷贝（dst/src 均为 arena 区间、禁止重叠） |
| `kRingSlots` | 256 | ring 槽数 |
| `kRingSlotBytes` | 64 | 每槽字节数 |

`CommandDescriptor` 是 `{ uint32_t words[16] }`，即 64 字节描述符、16 个 u32 字段，
host 侧不使用指针。LAUNCH/COPY 的字段布局与校验在第 12 节展开。

### 1.5 CSR 编号（`namespace csr`，只读、零扩展 u32）

| CSR | 常量 | 每 lane 值 |
|---|---|---|
| `0xCC0`–`0xCC2` | `kThreadIdxX/Y/Z` | block 内线程坐标（x-fastest 展开） |
| `0xCC3`–`0xCC5` | `kBlockIdxX/Y/Z` | grid 内 block 坐标 |
| `0xCC6`–`0xCC8` | `kBlockDimX/Y/Z` | block 维度 |
| `0xCC9`–`0xCCB` | `kGridDimX/Y/Z` | grid 维度 |
| `0xCCC` | `kLaneId` | lane `i` |
| `0xCCD` | `kWarpId` | warp `w`（block 内） |
| `0xCCE` | `kWarpWidth` | `W` |
| `0xCCF` | `kWarpMaskA` | 本次发射的 active mask A |
| `0xCD0` | `kValidMaskV` | valid mask V |
| `0xCD1` | `kSharedBytes` | 已分配共享字节数 |
| `0xCD2` | `kFeatures` | feature bits（同 MMIO `0x04`） |

### 1.6 机器参数 `MachineConfig`

```cpp
uint32_t num_cores       = 1;      // C: 1..8
uint32_t warps_per_core  = 4;      // P: 1..16
uint32_t warp_width      = 8;      // W: 8 或 16
uint32_t alus_per_core   = 8;      // L: 必须整除 W
uint32_t shared_capacity = 32768;  // 16/32/64 KiB
uint32_t features        = 0;      // 整数 bring-up：无 F/BF/MMA
```

`validate_config()` 在构造时检查范围；注意 `L` 在 ISS 里只影响 MMIO 几何值
的报告，执行是功能级的“一拍完成所有 lane”，不模拟 `W/L` 拍的串行化
（L 仅作为几何参数被校验与上报）。

## 2. 状态模型 `sim/include/tinygpu/iss.h`

`Simulator` 的核心状态按“host 控制面 / core / warp / lane”分层：

```text
Simulator
├─ cfg_ : MachineConfig
├─ dram_ : SparseMemory                     （device DRAM 孔径的稀疏后端）
├─ cores_[C] : CoreState
│    ├─ active, linear_block, block_idx_x/y/z
│    ├─ block_threads, block_warps, warp_rr_cursor
│    ├─ bar_slot : BarSlot                 （整 block 一个可复用 barrier 槽）
│    ├─ warps[P] : WarpState
│    │    ├─ lanes[16] : LaneState        （x[32]、pc）   ← 每 lane 独立 PC 与寄存器堆
│    │    ├─ valid_mask (V)：终身不变
│    │    ├─ exited_mask：已退休 lane 的位图
│    │    ├─ parked_mask：被 join/bar 停泊的 lane 位图
│    │    ├─ cursor：lane 轮转选择游标
│    │    └─ join_slot：每 warp 一个可复用 join 槽（active / pc / arrived）
│    └─ shared_sram : vector<uint8_t>      （容量 = shared_capacity，块启动时清零）
├─ head_, tail_, status_, error_, fault_pc_/block_/thread_
├─ launch_ : LaunchState                  （当前 LAUNCH 的 grid/block 参数与进度）
└─ retire_seq_、retire_cb_                 （退役序号与 trace 回调）
```

几个需要刻进脑子里的数据结构语义：

- **LaneState 只有 `x[32]` 与 `pc`**：当前 ISS 没有浮点寄存器堆
  （features=0），F 扩展的整表状态（f0–f31、`fflags/frm/fcsr`）等待其实现时加入。
- **warp 的三张位图是全部“线程生命周期”**：`valid` 分配、`exited` 退休、
  `parked` 等待 rendezvous。Runnable 的定义就是
  `valid & ~exited & ~parked`，调度与执行里到处复现这个表达式。
- **每个 warp 一个 join 槽、每个 block 一个 barrier 槽**（`JoinSlot` /
  `BarSlot{ arrived[16] }` 按 warp 索引），复用规则见第 8 节。
- **shared SRAM 是每核一块连续缓冲**，容量随配置（16/32/64 KiB），
  每次新 block 分派到该核时整块清零——这就是契约“no state in shared SRAM
  survives”的实现方式。

## 3. 顶层调度步进：`step()` 与 `run_until_idle()`

主入口 `Simulator::step()`（`sim/src/iss_exec.cpp`）每次完成一件最小工作
（“一步” = 一条 warp 指令、一次命令完成、或一次分派推进）：

```text
step():
  if faulted: 返回 false
  if !launch_.active:
      return fetch_and_start_command()     ← 从 ring 取下一条命令校验并启动
  否则在 active 的 cores 中轮转找一个：
      step_core(c)                          ← 一条 warp 指令；无 active core 时收尾推进 HEAD
```

它呈现的是一个精确的轮转结构：core 层 round-robin（`core_rr_cursor_`）、
warp 层 round-robin（`warp_rr_cursor`）、lane 层 round-robin（`warp.cursor`，
第 6 节）。三层轮转让“单核 1 条在途、warp 间轮转”的契约调度在功能级等价
实现——功能级不模拟周期，但调度顺序（尤其在多核原子争用下谁先谁后）
对结果是可观察的，轮转规则保证了确定性。

`step_core()` 的流程：

1. 若 block 完成（`is_block_done`：所有 warp 的 `valid & ~exited == 0`），
   标记 core 空闲、`done_blocks++`、分派新 block；若全部完成则推进 `HEAD`
   并视情况清 busy。
2. 否则在 block 的 warps 里 round-robin 选第一个有 runnable lane 的 warp，
   执行 `execute_warp_instruction()`。
3. 执行后再次检查：若 block 刚完成则同上收尾；
   若没有任何 runnable lane 且 block 未完成——“驻留 block 无可能进展”——
   报 collective fault（error 4）。这个检查是契约 deadlock 条款的落点之一
   （第 11 节）。

`run_until_idle(max_steps)` 让 `step()` 循环直到 faulted 或既无 active launch
又无未完成命令（`head == tail`）；超过步数上限返回 false
（`HostRuntime::wait_idle()` 默认上限 10'000'000）。

## 4. 命令取数与分派：`fetch_and_start_command()` 与 ring

### 4.1 doorbell 与 HEAD/TAIL 握手（`mmio_write`）

- 写 `kTail`：若已 faulted 则忽略（fault 后必须 reset 才能再提交）；
  计算 `pending = value - head_`（无符号，自然处理 2³² 回绕），
  `pending > 256` 立即报 QueueDescriptor fault；
  否则存 `tail_`，且若 `tail != head` 置 busy 位。
  host 侧 `submit_raw()` 还先以同样的不等式预检 ring 满（`>= 256` 抛异常），
  双重防护。
- 读 `kHead` 是 host “已完成多少条”的凭据；host 推进前必须 acquire 读 HEAD，
  ISS（及未来 RTL 契约）以此定义“所有写已可见”的释放边界。

### 4.2 `fetch_and_start_command()`（`sim/src/iss.cpp`）

```text
if head == tail: 清 busy，返回 false（无命令）
slot_addr = kRingBase + 64 * (head & 255)
逐字读回 16 个 u32 组成 CommandDescriptor

op == COPY(2):
    validate_copy() 不通过 → fault(error=1, pc/block/thread = 0xFFFFFFFF)
    通过 → dram 临时缓冲拷贝（一次 read_bytes + write_bytes）→ head++、必要时清 busy

op == LAUNCH(1):
    validate_launch() 不通过 → fault(error=1, ...)
    通过 → 填充 LaunchState（grid/block/entry/args/shared/total_blocks…）
         → dispatch_blocks_to_free_cores() → 返回 true

其他 opcode → fault(error=1, ...)
```

注意 fault 时 `HEAD` **留在失败命令上不推进**，诊断寄存器锁存第一个错误；
`raise_fault()` 只在第一次写入 error 与 fault 坐标（后续 fault 不 overwrites），
并清 busy、置 faulted、停掉全部 core 与 launch。

### 4.3 block 分派与 lane 初始化（`dispatch_blocks_to_free_cores` / `init_core_for_block`）

分派规则：线性 block 按编号递增顺序送到第一个空闲 core；一个 block 要么
整个放进一个 core，要么 launch 失败（校验阶段保证 `block_threads ≤ P*W`，
所以“放得下”为真必然成立）。

新 block 的初始化（`init_core_for_block`）是 ABI 启动契约的落点：

```cpp
core.block_idx_x = linear_block % grid_x;
core.block_idx_y = (linear_block / grid_x) % grid_y;
core.block_idx_z = linear_block / (grid_x * grid_y);
core.block_threads = block_x * block_y * block_z;
core.block_warps   = ceil(block_threads / W);

// 每 warp 的 V：lane i 有效 ⟺ tid = w*W + i < block_threads；尾部 warp 的高位 lane 不在 V 中
// 每有效 lane:
lane.x.fill(0);
lane.x[1]  = kExitStubAddr;                                        // ra = 0x80000000
lane.x[2]  = kStackBase + kStackPerLane * (core_id * P*W + tid + 1); // sp（8 KiB 对齐栈顶）
lane.x[10] = launch_.args_ptr;                                     // a0 = 参数 slab
lane.pc    = launch_.entry_pc;
```

要点：

- `sp` 公式是“该物理 lane 栈 slice 的上界地址”（slice 起点在
  `kStackBase + 8192*(core_id*P*W + tid)`，栈顶为其加一个 slice 大小），
  这是契约里 `0x82000000 + 8192*(core_id*P*W + tid + 1)`。
- 除 `ra/sp/a0` 外所有 x 寄存器清零；栈内容与 SRAM 视为未定义
  （SRAM 代码清零只是实现细节，不构成契约保证）。
- 线性编号的展开（block 坐标还原、tid 展开）与 CSR 计算（第 10 节）共用
  x-fastest 规则。

## 5. 稀疏内存 `SparseMemory`：4 KiB 分页的 2 GiB 后端

`sim/include/tinygpu/memory.h` / `sim/src/memory.cpp` 的
`SparseMemory` 解决一个很实际的问题：device DRAM 孔径是约 2 GiB
（`0x80000000–0xFFFFFFBF`），host 机器上不可能真分配 2 GiB 数组给每个测试。

```text
地址 addr ──(>>12)──▶ 页号 page_idx ──▶ unordered_map<uint32_t, Page>
                    └──(& 0xFFF)──▶ 页内偏移（Page = array<uint8_t, 4096>）
```

- 未分配页读 0；写 0 到新页时懒分配优化（`write_u8`/`write_u32` 中跳过）。
- `read_u32/write_u32` 在 `off <= 4092`（不跨页）时直接 `memcpy`，
  跨页时逐字节拼装——保证页边界处的数据正确性（测试里专门写入了
  `kArenaLimit - 3 = 0xFFFFFFBC` 的高端 4 字节并验证，
  见 `test_mmio_and_arena`）。对齐要求由上层 lane 访问检查负责，
  `SparseMemory` 本身只做存储语义。
- `read_bytes/write_bytes` 按“页内剩余”切块循环，缺页时填 0。
- `zero_bytes` 整页覆盖时直接 `erase` 掉页表项，部分覆盖时 `memset`。

host 接口的范围纪律：`host_write_dram/read_dram/zero_dram` 全部走
`range_within(addr, len, 0x80000000, 0xFFFFFFC0)`——用 64 位算术做
`start + size`，避免 32 位溢出绕过；超出孔径（例如写入 guard
`0xFFFFFFC0`）返回 false。例外是 `host_read_u32/host_write_u32`（不范围校验），
只供内部可信路径（如 ring 描述符写入、exit stub 安装）。

学习要点：**稀疏分页是“逻辑地址空间”与“物理内存占用”解耦的标准做法**，
与真实 GPU 的页表在思想上同构，只是这里页永远可填、没有缺页异常——
地址合法性由上层区间检查负责，`SparseMemory` 只负责存储语义。

## 6. 取指与 active mask 的形成（`execute_warp_instruction` 上半）

这是全 ISS 最重要的 40 行逻辑，值得逐句读：

```cpp
runnable = valid_mask & ~exited_mask & ~parked_mask;
leader = 从 warp.cursor 起循环找第一个 runnable lane（找不到返回 false）
pc = lanes[leader].pc
active_mask = { i | runnable(i) ∧ lanes[i].pc == pc }
warp.cursor = (leader + 1) % W
```

契约的原话就是这三步：

> Each warp has a rotating lane cursor, initially 0. Pick the first runnable lane
> from the cursor cyclically, then issue **all runnable lanes at its PC** as mask A.
> Advance the cursor past the chosen leader.

几个推论立即成立，不需要额外机制：

1. **A 每次发射都从 leader 重新收拢**：在同一 PC 的 runnable lane 自动同组执行；
   PC 不同的 lane 不合组——于是 `divergent_branch_shfl_kernel` 里的普通
   `if/else` 分叉不需要编译器后支配分析，也不需要有界 divergence stack，
   两条路径自然被分成两批 A 轮流执行，靠程序员写的 `tg.join` 保证汇合。
2. **等 PC 偶然重合即 regroup**：没有显式 join，两臂走到同一 PC 时也会自动合组——
   所以代码里用 join 的地方是“需要保证”而非“唯一手段”。
3. **cursor 推进过 leader** 保证同 PC 集合宽度不为 1 时轮转公平，
   也决定了 ballot/shfl 的源 lane 选择语义（下一节）。

随后取指立即做检查：`pc` 必须 4 字节对齐且落在镜像区
`[0x80000000, 0x80FFFFFF]`（代码判 `pc > kImageLimit - 3`），
否则 fault(error=3, fault_thread = warp_id*W + leader)。
合法则 `insn = dram_.read_u32(pc)`——取指只允许来自镜像区这一条
在 `check_lane_access` 之外的单独约束。

### 6.1 操作数快照：一条 warp 指令的原子性边界

取到指令后、解码前，代码把 A 中每条 lane 的 32 个 x 寄存器整体拷进
`orig_x[16][32]`。此后本指令的所有读操作只读 `orig_x`：

- `tg.shfl` 从快照里取源 lane 的值（写回发生在本指令后段，所以多条 lane 写同一 rd 互不干扰）；
- `JALR` 的目标在写任何 rd 之前从快照算好整表 `targets[]` 再统一提交；
- 存储类与原子类先用快照算好每 lane 的地址/值。

同理 PC 的更新也迟到提交：每条 lane 各自记录 `next_pc`，统一在指令后段写入
`warp.lanes[i].pc`。契约说得直接：

> Snapshot operands and A before any writeback. Only A executes; each lane
> independently updates its PC, including on ordinary branches, calls and
> indirect returns.

这一句是 ISS 与 RTL 逐指令对照（retire lockstep）的根基：**一条 warp 指令的
语义是“A 中 lane 并行读旧状态、各自写新状态”**。RTL 即使流水化，retire 时刻
观测到的也必须是这个结果。

## 7. 解码与执行：RV32IM + Zicsr（`iss_exec.cpp` 主 switch）

解码提取标准字段 `opcode/rd/funct3/rs1/rs2/funct7`，按 opcode 分发。已实现清单：

| opcode | 指令组 | 关键语义（快照读、逐 lane 写） |
|---|---|---|
| `0x37` LUI | `imm_u` 直接写 rd（`& 0xFFFFF000`） | 符号位不特殊处理，imm 本就是 32 位值 |
| `0x17` AUIPC | `pc + imm_u` | 以本指令 PC 为基 |
| `0x6F` JAL | `target = pc + imm_j`；目标不对齐 → error 3；rd 写 `pc+4` | 目标在提交前预计算 |
| `0x67` JALR | `funct3` 必须 0；`target = (orig[rs1] + imm) & ~1`；先整表算 `targets[]` 并逐 lane 校验对齐，再统一写 rd/pc | `& ~1` 清最低位（IALIGN=32 下任何奇目标已由对齐检查拒绝） |
| `0x63` BRANCH | BEQ/BNE/BLT/BGE/BLTU/BGEU（funct3 0/1/4/5/6/7，其余 illegal）；每 lane 独立决定 taken，目标 `pc+imm_b` 或 `pc+4` | 分叉的物理机制：lane 各自 next_pc 不同 → 下次发射自动分批 |
| `0x03` LOAD | LB/LH/LW/LBU/LHU（`sext` 符号扩展、U 型零扩展）；逐 lane `lane_load`，后段才 write_rd | 读失败（地址/对齐/保护）→ error 3，fault_thread 为该 lane 的 tid |
| `0x23` STORE | SB/SH/SW；**两段式**：先对 A 全员 `check_lane_access` 预校验（任一失败整体 fault、不留部分写痕），再按 lane 号递增逐个 `lane_store` | 第 7.1 节展开 |
| `0x13` OP-IMM | ADDI/SLLI/SLTI/SLTIU/XORI/SRLI/SRAI/ORI/ANDI；移位 funct7 校验（SLLI 须 0，SRLI/SRAI 须 0 或 `0x20`） | shamt 取 `[24:20]` 低 5 位 |
| `0x33` OP | RV32I ALU（ADD/SUB/SLL/SLT/SLTU/XOR/SRL/SRA/OR/AND，funct7 `0x00`/`0x20` 且 SUB/SRA 约束 funct3）；RV32M 在 funct7=`0x01`：MUL/MULH/MULHSU/MULHU/DIV/DIVU/REM/REMU | 除零与溢出角见下 |
| `0x0F` MISC-MEM | 仅 FENCE（funct3=0），其余 illegal；功能级直接放行 | ISS 串行执行语义下 FENCE 无额外动作；契约“drain 本 warp 先行访存”由串行模型天然满足 |
| `0x73` SYSTEM | 仅 `CSRRS`（funct3=2）且 `rs1==x0` 的只读读，CSR 号 `(insn>>20)&0xFFF`；其余（CSRRW 等写、ECALL `0x00000073`、EBREAK `0x00100073`）一律 illegal（error 2） | 对应设备 CSR 读先例的唯一合法形式 |
| `0x0B` | custom-0（第 8 节） | |
| 其他 | `default` → illegal（error 2） | 包含 `0x07`（FLW/F 扩展类）、`0x2B`（custom-1）、压缩指令等一切未实现编码 |

`imm_i/imm_s/imm_b/imm_u/imm_j/sext` 是与 RISC-V 规范字面对应的辅助函数
（文件头匿名命名空间内），学符号扩展时可直接对照。

### 7.1 STORE 的两段式与“同指令内冲突 lane 按 i 递增”

STORE 与原子操作共用一个模式：

```text
段一：对 A 中每条 lane 用快照地址调 check_lane_access（不改状态）
      —— 任一条失败 → 整体 fault，地址已校验的 lane 不产生留痕
段二：按 lane 号 i = 0,1,…,W-1 依次 lane_store
      —— 同址写冲突时“后写者覆盖先写者”，顺序由 increasing i 决定
```

这是契约“v0.1 serializes each lane's memory operations in program order;
conflicting lanes of one instruction ordered by increasing i”的逐字实现。
LOAD 是单段直接执行（读不留痕，无所谓两段式）。原子操作的“校验后不可分割提交”
在第 8.3 节展开。

### 7.2 RV32M 除法角（设备语义，与 RISC-V 规范一致）

`funct7==0x01` 分支逐个处理规范定义的角情形（`test_rv32m_corner_cases` 覆盖
`INT_MIN/-1`、除以 0、`-16/3`、`INT_MIN*INT_MIN` 的 MULH/MULHSU/MULHU）：

| 指令 | 除数为 0 | `INT_MIN / -1` 溢出 |
|---|---|---|
| DIV | `-1`（`0xFFFFFFFF`） | `INT_MIN`（`0x80000000`） |
| DIVU | `-1` | 不适用（符号不参与） |
| REM | 被除数 `a` 本身 | `0` |
| REMU | 被除数 `a` 本身 | 不适用 |

乘法类用 64 位中间量取高 32 位：
MULH（有符号×有符号）、MULHSU（有符号×无符号）、MULHU（无符号×无符号），
均可由单个 64 位乘法得到，是 ISS 实现这类指令的标准技巧。

### 7.3 访存检查与执行：`check_lane_access` / `lane_load` / `lane_store`

每条 lane 访存先走 `check_lane_access(core, tid, addr, size, is_write, is_shared)`：

1. **自然对齐**：`(addr & (size-1)) != 0` 直接拒绝（size 为 1/2/4 的自然对齐）。
2. **shared 别名** `0x10000000–0x1000FFFF`：偏移 `off = addr - kSharedBase`，
   经 `check_shared_offset(off, size)`（`size` 整除 `off` 且
   `off + size ≤ shared_bytes`）—— 整字必须落入已分配额度而不是容量。
3. **镜像区** `[0x80000000, 0x81000000)`：只读（`!is_write` 才放行，数据 load 可读）。
4. **参数 slab** `[0x81004000, 0x82000000)`：只读。
5. **栈 slice**：`slice_base = kStackBase + 8192*(core_id*P*W + tid)`，
   仅当整个访问落入该 slice 才放行——本 lane 看不见兄弟 lane 的栈。
6. **arena** `[0x83000000, 0xFFFFFFC0)`：读写放行。
7. 其余（MMIO、ring、他人栈、guard、未映射）→ 拒绝。

通过后 `lane_load/lane_store` 分流：shared 走 `cores_[core].shared_sram`
（1/2/4 字节经 `memcpy`），其余走 `dram_` 的 `read_u8/u16/u32` 系列；
字节序均为小端（`memcpy` 到 host 的 little-endian 变量即成立，因为 x86-64 host
也是小端——这在 ISS 里是隐含的 host 假设，读代码时值得留意）。

普通 RV32 load/store 同样可以经共享别名访问 SRAM——这正是契约
“Ordinary RV32 loads/stores also address shared SRAM by pointer” 的实现，
`tg.ld.s/tg.st.s` 与普通访存共用同一内存纪律，只是检查方式不同
（偏移检查 vs 绝对地址检查）。

## 8. custom-0（`0x0B`）：SIMT 指令与 rendezvous 状态机

`case 0x0B` 依次按 `(funct7, funct3)` 分派十条指令。前两条（exit/split）与后五条
（ballot/shfl/ld.s/st.s/add.w/swap.w）语义相对独立；中间的 `join` 与 `bar`
是本节的主角。

### 8.1 `tg.exit`（funct7=0，funct3=0；`0x0000000b`）

字段纪律：`rd/rs1/rs2` 必须全 0，否则 illegal。
语义：`exited_mask |= A`，lane 永久退休；retire 记录里 `next_pc` 保持 `pc`（自指）。
一个重要约束：若本 warp 的 join 槽或本 block 的 barrier 槽处于 active 状态时
有人执行 `tg.exit`，直接报 collective fault——因为契约要求 rendezvous 的
“required participants”是一个冻结集合，途中退出即破坏所有权。barrier 尤其
要求全体原启动线程（包括 valid 尾部）参与，退出即违约。

### 8.2 `tg.split d, a, b`（funct7=0，funct3=1）

```text
target_b = orig_x[leader][rs2]
校验环：A 中任一 lane 的 orig[rs2] != target_b → fault(error=4, collective)
fall_mask = {i ∈ A | orig[i][rs1] != 0}， jump_mask = A \ fall_mask
若 jump_mask 非空且 target_b 不 4 字节对齐 → fault(error=3)，fault_thread 为首个 jump lane
提交：fall lane 写 rd=fall_mask，pc=pc+4；jump lane 写 rd=jump_mask，pc=target_b
```

设计要点：

- **b 必须在整条 A 上一致**（uniform），不一致报 collective 而非地址错误——
  这是“显式分支”语义的合同：split 把 A 切成两组，跳转目标不能因 lane 而异。
- **对齐检查只在真有 lane 跳转时触发**：fall_mask 覆盖全员时，
  即使寄存器里装着奇数目标（从未被用），fault 也不发生；这与 JALR 的
  “逐 lane 校验其实际 target”一脉相承。
- **不产生隐式 join**：split 之后两组在不同 PC 发射，直到程序主动 `tg.join`
  （或偶然同 PC regroup）。`rd` 给每个 lane 回填“选中本 lane 的那一臂在 A 内的 mask”，
  供后续 ballot 类操作或断言使用。

### 8.3 `tg.join` 与 `tg.bar`：两个可复用槽的 rendezvous

这是 SIMT 执行模型的核心状态机，契约的一句话是：

> Park arriving lanes. Each warp has one reusable join slot; each block has one
> reusable barrier slot. The first arrival latches the PC. Require the same PC
> for all arrivals at that slot in that generation; clear on release.

实现拆解（`tg.join`，funct7=0/funct3=2）：

```text
字段：rd/rs1/rs2 全零校验
退出检查：warp 已有退出 lane（exited & valid != 0）→ collective fault
PC 一致性：join_slot.active && join_slot.pc != pc → collective fault
登记：join_slot.active = true; join_slot.pc = pc（首到者锁存）;
      join_slot.arrived |= A; parked_mask |= A
若 arrived == valid_mask(V):
    释放：清空槽；parked_mask &= ~V；
    V 中所有 lane 的 pc = pc+4（包括尚未到达本条指令的 lane——它们必须同 PC 汇合，
    本轮收拢后一次到位；已有语义由 PC 一致性检查把关）
否则：
    parked lanes 的 next_pc 保持 pc（retire 记录自指，等待后续发射汇合）
```

`tg.bar`（funct7=0/funct3=3）是同样的状态机、更大的作用域：

- 退出检查升级为整 block：任一 warp 出现“valid 但已退出”即 collective fault——
  barrier 要求包括 valid 尾部在内的全部原启动线程，tail 的退出也违约。
- 槽位是 `core.bar_slot`（整 block 一个），`arrived[warp]` 按 warp 索引并位。
- 释放条件是每 warp 的 `arrived[w] == valid_mask(w)`；
  释放时全 block 的 parked lane 一并 `pc = pc+4` 解除停泊。
- **barrier 是内存 fence**：它“drains prior shared and global writes”——
  ISS 串行模型下先行写已落内存，barrier 的 fence 语义在功能上自动满足；
  join 明确不是 fence（契约原话），实现上两者都没有额外 fence 动作，
  区别在契约层与未来 RTL 流水线层。

reuse 语义：槽释放即清零（`JoinSlot{} / BarSlot{}`），下一 generation 的
首个到达者重新锁存 PC。同一 generation 内不同 PC 到达同一槽 → collective fault。
这正是“kernels must reach collectives in matching order”的机械化定义。

rd 检查的边界：`tg.join/bar/exit` 三条都要求 `rd/rs1/rs2 == 0`；
`tg.ballot` 要求 `rs2 == 0`；`tg.st.s` 要求 `rd == 0`；`tg.ld.s` 要求 `rs2 == 0`。
违反报 illegal（error 2）。换句话说，编码表里写 `0` 的列不是建议，是硬约束。

### 8.4 `tg.ballot`、`tg.shfl` 及其与快照的配合

- `ballot`（funct7=0/funct3=4）：`ballot = {i ∈ A | orig[i][rs1] != 0}`，
  每条 A lane 都拿到同一份 ballot 值（写到各自 rd）。快照保证这是一个
  “同时读完所有 lane 再统一广播”的操作，不存在半更新。
- `shfl`（funct3=5）：每条 lane `i` 读 `orig[i][rs2]` 得 `src_lane`；
  若 `src_lane < W` 且该源 lane 在 A 内，取 `orig[src_lane][rs1]`；
  否则（越界或源 lane 不在本次 A 中）结果为 0。这正是契约
  “d = lane b's a; zero if unsigned b≥W or source outside A”。

`divergent_branch_shfl_kernel` 用了最容易验证的形式：普通 if/else 分叉之后先
`tg_join()` 保证整 warp 汇合（A==V），再 `ballot` 与 `shfl(lane^1)`；split 臂
（`split_and_join_transform` 的内联汇编块）用 `lla label, 1f` 取 else 目标地址，
两臂落点值 `in+100` / `in-100` 后紧跟 `tg.join`。测试对 ballot 的非平凡性做了
专门输入（`x = i - 4`，含正负号混合），shfl 的尾部情形（partner 越出有效 lane
数时期望 0）也有断言。

### 8.5 `tg.ld.s / tg.st.s`（funct7=1）：偏移式共享访问

- `ld.s`（funct3=0）：每 lane 先 `check_shared_offset(off, 4)`（off 必须 4 对齐
  且整字 ≤ shared_bytes），拷贝进 `vals[]`，第二段循环统一写 rd；
  故障在首段即止、error=3。retire 的 `MemEffect.addr` 记录为
  `kSharedBase + off`，与普通访存的绝对地址记录形式一致。
- `st.s`（funct3=1）：同样的两段式（校验后按 i 递增写入），
  `rd` 必须为 0。

shared 的检查点在契约里刻意与普通访存分开表述：“Shared-offset instructions
check the whole word against the allocation before adding the base”——
先查额度再拼基址，对应代码里 `check_shared_offset` 在任何
`kSharedBase + off` 计算之前执行。

### 8.6 `tg.add.w / tg.swap.w`（funct7=2，funct3=0/1）：lane 顺序原子操作

```text
段一：A 全员 check_lane_access(addr, 4, is_write=true) 预校验（可达共享或全局）
段二（i 递增）：old = lane_load(addr); new = is_add ? old + b : b;
                lane_store(addr, new); write_rd(old);
                mem_effect 记录 kind=AtomicAdd/AtomicSwap，read_val=old，write_val=new
```

语义与契约逐条对应：

- **不可分割**：一次 load+store 在本指令内连续执行，其他 warp 的指令不可能插入；
  同指令内同址的 lane 按 i 递增顺序串行——于是 8 条 lane 对同一地址并发
  `add.w` 时，old 值的集合恰好是 `{0, 1, …, 7}` 的某种排列（实际由执行顺序决定）。
- **作用域**：shared 地址为 block scope、全局地址为 device scope，
  在 ISS 里都退化为同一个内存对象上的串行 RMW；区别只体现在地址合法域。
- **不做合并优化**：“Do not coalesce away atomic updates”在 ISS 里天然成立——
  逐 lane 真实读写共享缓存行（内存对象）。
- **add 的回绕**：`old + b` 以 u32 自然回绕（mod 2³²）。

`global_atomics_kernel` 的最终和与 swap 排列测试（第 14.3 节）正是为这组语义
准备的验收。

## 9. 未实现部分在 ISS 中的行为（缺省即 fault）

| 编码族 | ISS 行为 | fault error |
|---|---|---|
| FLW/F 扩展（opcode `0x07` 等） | `default` 分支 → illegal | 2（IllegalInsn） |
| custom-1 `0x2B`（`tg.pack/bfma/mma8`） | `default` 分支 → illegal | 2 |
| SYSTEM 中非 `CSRRS+rs1=x0` 的形式、ECALL/EBREAK | `case 0x73` 内校验拒绝 | 2 |
| 未列的 custom-0 funct7/funct3 组合、
  字段非零违规（见 8.3） | `else` 分支 → illegal | 2 |
| `FENCE` 之外的 MISC-MEM（funct3≠0） | 校验拒绝 | 2 |

这与契约 “Unlisted encodings, bad fields and absent features fault” 一致：
**未实现 ≠ 忽略，而是显式 fault**。将来加 F 支持时，opcode `0x07`、浮点寄存器
堆、`fflags/frm/fcsr`（CSR `0x001–0x003`）都会在 `iss_exec.cpp` 里新开分支；
现在 `read_csr` 对 `0x001` 等返回 false、走 illegal 路径，也是同一纪律。

## 10. 设备 CSR 读取：`read_csr()`

`read_csr(core, warp, lane, active_mask, csr_num)` 是纯函数式映射
（`sim/src/iss_exec.cpp`）：由 `tid = warp*W + lane` 反推
`tx = tid % block_x`、`ty = (tid / block_x) % block_y`、
`tz = tid / (block_x * block_y)`，再填各 CSR。`0xCCF`（A）返回本次发射的
active mask，`0xCD0`（V）返回 warp 的 valid mask，`0xCD1` 返回
`launch_.shared_bytes`，`0xCD2` 返回 `cfg_.features`。未知编号返回 false
→ illegal fault。

学习要点：同一份信息在设备上有两条读取路径，设计上互相印证——
`threadIdx` 可由 CSR 读，也可由软件自己用线性编号算；`tg_warp_mask_a()`
让 kernel 在运行时知道“这一批谁和我同组”，这是写 ballot/shfl 类代码
做条件汇合的常用手法（`divergent_branch_shfl_kernel` 的思路）。

## 11. Fault 体系：四个错误码与锁存纪律

`mmio 0x1C` 的首错误码（`ErrorCode`）：

| 码 | 名称 | 触发示例（代码落点） |
|---|---|---|
| 1 | QueueDescriptor | ring 溢出（`mmio_write` 的 TAIL 检查）、未知 opcode、LAUNCH/COPY 校验失败（`fetch_and_start_command`） |
| 2 | IllegalInsn | 未实现 opcode/编码、CSR 写尝试、ECALL/EBREAK、字段非零违规、未知 CSR 号 |
| 3 | AddressAlign | 取指越界/不对齐、数据访问对齐/保护/越界、split 跳转目标不对齐 |
| 4 | Collective | rendezvous 中退出、PC 不一致、无进展 deadlock、split 的 b 非 uniform |

`raise_fault()`（`sim/src/iss.cpp`）的纪律：

```text
仅当尚未 faulted 时写入 error_ 与 fault_pc_/block_/thread_（“first error”语义）
恒置 kStatusFaulted、launch_.active = false、所有 cores inactive
HEAD 不推进（停留在失败命令）；必须 MMIO 复位后才能恢复
```

`MMIO kReset` 写入 1 → `do_reset()`：head/tail/status/error 与三 fault 寄存器
复位（fault 寄存器回到 `0xFFFFFFFF`），launch 与 core 状态清空、shared SRAM
清零。注意 DRAM 内容不清空——复位是控制面语义，数据面由 host 按需重写。
`HostRuntime::reset_device()` 在写复位寄存器后同步复位自己的 `next_tail_` 与
参数 cursor，保证 host/设备计数一致地从 0 重新开始。

## 12. 描述符校验：ABI v1 的双命令校验器

`fetch_and_start_command` 读回描述符后，先校验再执行。两个校验器
（`sim/src/iss.cpp` 的 `validate_launch` / `validate_copy`）：

### 12.1 LAUNCH 校验（op=1）

| word | 字段 | 校验 |
|---|---|---|
| 10（`0x28`） | `shared_bytes` | 16 字节对齐且 ≤ `shared_capacity` |
| 11（`0x2C`） | `req_features` | ⊆ 设备 features（`(req & ~features) == 0`） |
| 1（`0x04`） | `entry_pc` | 4 字节对齐且落入镜像区、整字不越界 |
| 2,3（`0x08`,`0x0C`） | `args_ptr/args_bytes` | 两者皆 0（无参数）或：bytes≠0、ptr 16 对齐、整区间 ⊆ `[0x81004000, 0x82000000)` |
| 4–6 / 7–9 | grid / block 三维 | 全部 > 0 |
| 乘积 | grid 总数 | ≤ 2³²−1（64 位逐乘检查，中间积超限即拒） |
| 乘积 | block 线程数 | ≤ P×W（同上逐步检查） |
| 12–15（`0x30`–`0x3C`） | reserved | 必须全 0 |

乘积检查用 64 位中间量是刻意防溢出的：三个 u32 相乘在 32 位下远在
表达范围之外溢出，任何“先乘后比 2³²”的写法都是错的。

### 12.2 COPY 校验（op=2）

`words[4..15]` 必须全 0；`dst/src` 两区间均须 ⊆ arena `[0x83000000, 0xFFFFFFC0)`、
字节数非 0（用 64 位 `range_within`，连 one-past-end 都不许回绕出 32 位），
且两区间不重叠（`dst_end ≤ src_start || src_end ≤ dst_start`）。
执行时经临时缓冲整段拷贝，`HEAD+1`。

### 12.3 与 `docs/architecture.md` 第 3 节的对应关系

契约说 “Validate the entire descriptor before dispatch”，且每个整数宽度检查
都须在更宽的算术中完成。两条校验器即该句的实现。host 侧的环节
（写入时间序、acquire/release）在单进程 ISS 里退化为函数调用顺序，
但契约的内存序要求（写 TAIL 前内容可见）在 RTL 阶段会以正式总线协议出现。

## 13. Host runtime：ELF 加载、Arena、ring 提交

### 13.1 `load_elf32()`（`sim/src/runtime.cpp`）

```text
前提：sim 未 busy（忙时抛 runtime_error）
读入整个文件到内存 → 校验 ELF 头（magic、EI_CLASS=1(32 位)、EI_DATA=1(小端)、
     e_machine=243 (EM_RISCV)）
遍历 program headers：仅 PT_LOAD(1) 且 p_memsz>0；
     校验 p_filesz ≤ p_memsz、文件内偏移合界；
     段区间 [p_vaddr, p_vaddr+p_memsz) ⊆ [0x80000000, 0x81000000) 否则抛错；
     p_filesz 部分 host_write_dram 拷入，memsz>filesz 部分 host_zero_dram 清零
强制写入 exit stub：host_write_u32(0x80000000, 0x0000000b)
解析 .symtab（sh_type==2，sh_link 指向 strtab）→ symbols 名到地址的映射；
     LoadedElf::symbol_addr(name) 供测试/host 按符号名取入口
return { entry_pc = e_entry, symbols }
```

`.symtab` 存在是这套流程的前提：kernel 以 `-e <name>_kernel` 链接，
`llvm-readelf` 可见符号；loader 读它让 host 侧不必硬编码入口地址，
成本是镜像里多保留符号表（这也是“静态链接 ELF”在调试期可用的标准形态）。

### 13.2 `ArenaAllocator`（64 字节 bump 分配器）

```cpp
ArenaAllocator(base = 0x83000000, limit_ex = 0xFFFFFFC0)
alloc(bytes): start = align_up(cursor, 64); padded = align_up(bytes, 64)
              bytes==0 时 padded = 64（最小单位占用）
              若 padded 越过 limit_ex（64 位比较）抛 runtime_error
              cursor = start + padded; 返回 start
reset(): cursor 回到 align_up(base, 64)
remaining(): limit_ex - cursor
```

契约要求 “Require base ≥ 0x83000000 and base + padded_bytes ≤ 0xFFFFFFC0
before narrowing”，实现即 64 位推进、越界抛错、返回窄化后的 u32 地址。
测试验证了 13 字节分配占用整 64 字节单位、超大申请抛错、cursor 递进。
`reset()` 的存在支持“最后一引用命令完成后 rewind”的重用模式
（契约第 3 节），但 ISS 层不做自动生命周期分析——由 host 决策何时 rewind。

### 13.3 `HostRuntime` 门面

`HostRuntime(Simulator&)` 组合了 `ArenaAllocator` 与参数 slab 分配，并把 runtime
的两个游标（`arg_cursor_`、`next_tail_`）与 MMIO 状态保持一致：

| 方法 | 行为 |
|---|---|
| `load_kernel_elf(path)` | 调 `load_elf32(sim_, path)` |
| `upload_args(data, bytes)` | 16 字节对齐 bump 分配参数 slab（区间 `[0x81004000, 0x82000000)`），拷贝入 DRAM，返回地址；`bytes==0` 直接返回 0 |
| `reset_args()` | `arg_cursor_` 回到 `0x81004000` |
| `copy_to_device / copy_from_device` | 经 `host_write_dram/host_read_dram`（孔径校验失败抛 `runtime_error`） |
| `submit_raw(desc)` | 检查 ring 未满（`next_tail - head ≥ 256` 抛错）→ 逐字写入 slot `(next_tail & 255)` → `next_tail++` → 写 MMIO TAIL（doorbell） |
| `submit_launch(LaunchParams)` | 按 ABI 字段顺序组装描述符（words[0]=1，entry/args/grid/block/shared/req_features 依次填 1–11，保留位 0） |
| `submit_copy(dst, src, bytes)` | words[0]=2、[1]=dst、[2]=src、[3]=bytes |
| `wait_idle(max_steps)` | 转发到 `sim.run_until_idle` |
| `reset_device()` | 写 MMIO `kReset=1`；复位 `next_tail_` 与 `arg_cursor_` |

`submit_launch` 填的描述符字段顺序正是契约表格：
offset `0x00` op、`0x04` entry、`0x08/0x0C` args ptr/bytes、
`0x10/0x14/0x18` grid、`0x1C/0x20/0x24` block、`0x28` shared、`0x2C` required features。

## 14. 四个设备 kernel 与它们的验收方式

四个 kernel 都在 `sw/kernels/`，由 `sw/kernels/Makefile` 以
`-march=rv32im_zicsr -mabi=ilp32 -O2` 构建，入口分别是
`vector_add_kernel`、`divergent_branch_shfl_kernel`、`shared_reduction_kernel`、
`global_atomics_kernel`，链接用同一个 `sw/smoke/link.ld` 与
`sw/kernels/crt0.S` 的 exit stub。每个 kernel 的参数是一个 ILP32 布局的
struct 指针（`a0 = args`），host 侧把 struct 的**字段值字面填成设备地址**
（`uint32_t` 占位而非 host 指针）——这是 ABI “no host pointers in descriptors”
在 kernel 参数层面的对应物。

### 14.1 `vector_add.c`：尾部 mask 与线性编号

```c
gid = tg_linear_bid() * block_threads + tg_linear_tid();
if (gid < args->n) out[gid] = a[gid] + b[gid];
```

纯教学型 kernel：线性全局编号 + 越界 guard + CSR 读。
测试（`test_vector_add(W)`）取 `N=53`、`block_threads=21/29`，
让尾 warp 只有部分 lane 在 V 中，验证尾 lane 不执行（对比结果全等、
trace 计数 > 0 且首行 JSONL 含 `"seq":1`）。

### 14.2 `divergent_branch_shfl.c`：普通分叉、split/join、ballot、shfl 综合

结构分段（文件内注释即逻辑顺序）：

1. 输入 `x = (tid < n) ? in[tid] : 0`；
2. 普通 C `if ((lane & 1) == 0)` 两条不同长路径（乘法量不同，ISS 中形成两个交替的 A）；
3. `tg_join()` 保证回合同一 PC（V 全员）；
4. `tg_ballot(x > 0)`；
5. `tg_shfl(x, lane ^ 1)`；
6. 内联汇编 `split_and_join_transform()`：`lla ea, 1f` 取 else 目标、
   裸 `tg.split`、两臂 `+100/-100`、`tg.join` 收束；pred = `lane < W/2`。

测试用 `N = W + W/2 + 1`（一满 warp + 一尾 warp），
逐 tid 手算期望：普通分支值、split arm mask、ballot 位集合，
shfl 越界 partner（尾 warp 最后一 lane 的 partner 超出 valid 数）期望 0。
这份 kernel 是第 8 节语义的端到端证明。

### 14.3 `shared_reduction.c`：共享树归约与多轮 barrier

```text
每 tid 把值 tg_st_s(tid*4, val) → tg_bar()
循环 active = block_threads:
    tid < active/2 时读 offset tid 与 tid+half 相加写回 tid；
    每轮 tg_bar()；active = ceil(active/2)
tid==0 写 block_sums[bid] = tg_ld_s(0)
```

写法对非 2 的幂线程数稳健（用 `(active+1)>>1` 的 half 与
`active>>1` 的活跃上限）。测试用 `block_threads = 27/51`、grid=3、`N` 略小于
满额，`shared_bytes` 按 `align_up(block_threads*4, 16)` 提交，
期望值对 gid<N 的元素求和——覆盖了多 warp block、尾部、
以及 shared 额度恰好贴合分配的边界。

### 14.4 `global_atomics.c`：全局与共享原子争用

```text
tid==0 初始化 shared[0]=0；tg_bar()
每 tid 循环 iters 次：tg_add_w(global_sum, gid+1)；tg_add_w(shared_counter@TG_SHARED_BASE, 1)
old_add_vals[gid] = 最后一次 add 的 old
tg_swap_w(global_swap_cell, gid+100) → old_swap_vals[gid]
tg_bar()；tid==0 输出 shared_sum_out[bid] = tg_ld_s(0)
```

验收（`test_global_atomics(W)`，2 核）：

- final sum 应等于 `iters * T(T+1)/2`（`T = block_threads*grid_x`），
  因为每个 gid 在每轮贡献 `gid+1`，且原子 add 不可分割；
- swap 的 **permutation 检查**：{old 集合} ∪ {最终值}
  应恰等于 {初始值} ∪ {100..100+T-1}——旧值不重不漏是原子性的最强证据；
- 每 block 的共享计数应等于 `block_threads * iters`。

注意共享原子演示了一种书写惯例：shared counter 用
`(volatile uint32_t*)TG_SHARED_BASE` 传给 `tg_add_w`——地址走普通指针通道，
再由 ISS 按地址域判定为 shared。`tg_ld_s/tg_st_s` 走偏移通道，两种窗口
并存且规则一致。

## 15. 测试套件 `tests/iss/test_iss.cpp`

测试基于 CMake/CTest（`verify_iss.sh` 第 2、3 步）：
`cmake -S . -B build/cmake` 构建静态库 `tinygpu_sim`
（`memory/trace/iss/iss_exec/runtime` 五个源文件，`-std=c++20 -Wall -Wextra
-Werror`），可执行文件 `iss_tests` 链接之并定义
`TINYGPU_KERNEL_DIR=build/kernels` 找到设备 ELF。

12 个命名用例（`main()` 顺序执行，失败返回 1）：

| 用例 | 对象 | 测什么 |
|---|---|---|
| `mmio_and_arena` | MMIO/内存 | 几何寄存器值、稀疏内存高址跨页读写、guard 写拒绝、Arena 对齐与溢出抛错 |
| `vector_add_W8` / `W16` | kernel | 尾 mask、trace 首行、结果全等 |
| `divergent_branch_shfl_W8` / `W16` | kernel | 分叉/ballot/shfl/split 四路逐 tid 期望 |
| `shared_reduction_W8` / `W16` | kernel | 多 warp 归约、shared 额度、barrier 多轮 |
| `global_atomics_W8` / `W16` | kernel | 双核争用、和公式、swap 排列、共享计数 |
| `rv32m_corner_cases` | 手工程序 | DIV/REM/DIVU/REMU 角情形与 MULH 三件 |
| `copy_command` | COPY | 成功拷贝；重叠 COPY 拒绝（error 1、HEAD 停留在 1）；reset 恢复 |
| `fault_categories_and_reset` | fault 体系 | 见下若干子情形 |

`fault_categories_and_reset` 一个用例里塞了契约四类 fault 的完整负面清单（共 14 个子情形）：

- 队列/描述符（error 1）：未知 opcode 99；block_threads=33 > P×W=32（默认配置 P=4、W=8）；
  请求 F feature（设备 features=0）；
- 非法指令（error 2）：ECALL、EBREAK、`tg.exit` 带 rd≠0、`CSRRW` 写只读 CSR——
  并断言 `fault_pc == entry`、`fault_block == 0`（其中含 `tg.exit` 自身 entry PC 的情形）；
- 地址/对齐（error 3）：guard 读（`0xFFFFFFC0`）、未对齐 LW
  （`0x83000002`）、写只读参数 slab、shared 越界读（`shared_bytes=16` 读 offset 16）；
- 集合（error 4）：两 lane 在不同 PC 到 `tg.bar`；lane 0 在他人 parked 于
  `tg.join` 时退出（deadlock）；`tg.split` 的 b 寄存器逐 lane 不同（非 uniform），

每子情形后都 reset，并以一条正常 `jalr x0, 0(ra)` 程序收尾再次验证
“reset 后可继续跑”（HEAD=1、error=0）。

手工程序用文件内的 `enc_r/enc_i/enc_s/enc_u/enc_b` 编码器直接拼机器字
（`load_raw_program` 写到 `0x80000010`），不需要汇编器——
这也是它能精确构造 fault PC 与未对齐地址的原因。

## 16. Retire trace：为 RTL 对照而生的结构化记录

`sim/include/tinygpu/trace.h` 定义 `RetireRecord`：

```text
seq, core, block, warp, pc, insn, active_mask(A),
next_pc[16]（仅 A 有效）, x_writes[{lane, rd, value}],
mem_effects[{lane, kind(Load/Store/AtomicAdd/AtomicSwap), addr, size, r(read_val), w(write_val)}],
fault_err, fault_thread        （fault 时填首错信息，正常为 0 / 0xFFFFFFFF）
```

`format_retire_jsonl()`（`sim/src/trace.cpp`）把一条记录格式化为一行 JSON，
键名与契约第 5 节要求的对比项逐项对应
（core/block/warp、PC、insn、A、next PC、x 写回、每 lane 内存效应、fault）。
通过 `Simulator::set_retire_callback()` 可注入聚合或落盘；
`test_vector_add` 里即用此验证了首条记录为 `seq=1`。

这个格式在架构文档里的定位是：ISS ↔ RTL 在每条指令“retirement”时
**逐项 exact 对比**（忽略周期数），保存 seed 与首 mismatch、开 FST 重放。
换言之，本节的 `RetireRecord` 是未来 RTL lockstep harness 的接口草案，
先在 ISS 一侧以稳定格式落地。

## 17. scratch：把系统学清楚的三个自测实验

以下实验不需要改源码、只读文件 + 跑现成命令，适合学完后自测：

1. **改 W 跑同一 kernel**：`test_vector_add(8)` 与 `(16)` 只差构造参数，
   对比 `mmio::kGeometry` 与 full/partial warp 的 V 形成——回答“尾部怎么来的”。
2. **反汇编一遍产物**：`llvm-objdump-18 -d build/kernels/vector_add.elf`
   找 `csrr` 与 `.insn` 生成的 `.word`，再在 `smoke_O2.raw.dis` 里搜
   `0b d5 c5 00`，亲手对一遍第 8 节的编码表。
3. **构一个负面情形**：照 `fault_categories_and_reset` 的
   `load_raw_program` 写法，把 `tg.join` 换成不同 PC 的两个 `tg.bar`，
   预测 fault code 与 fault_thread 后再跑测试断言核对自己——
   能预测对四类 fault 的落点，说明状态机已经内化。

## 18. 总结：一条指令在 ISS 里的完整一生

```text
  step() 轮转选 core ── step_core() 轮转选 warp ── leader 选择 + A 形成（cursor 前进）
        │
        ▼
  取指（镜像区+对齐检查）→ orig_x 快照 → opcode/ funct 分派
        │
        ├─ 普通 ALU/分支/跳转：整表预计算 → 一次写回各 lane 的 x/pc
        ├─ LOAD：逐 lane 读取 → 后段统一写 rd
        ├─ STORE/原子：A 全员预校验 → 按 i 递增提交
        ├─ split：uniform 校验 → 两臂 mask/PC 一次写回
        ├─ join/bar：parked 登记 → 满员一次释放
        └─ CSRRS：read_csr() 逐 lane 求值
        │
        ▼
  retire 回调（RetireRecord）→ 下一步的 core/warp 轮转
  （fault 则：emit 记录 → raise_fault 停机锁存 → 等待 MMIO 复位）
```

这就是本 ISS 的全部执行哲学，压缩成一句话：**warp 是同步发射的单位，
lane 的独立性通过 PC 分叉与 mask 表达；快照与预校验保证一条指令要么
干净整齐地完成、要么完整 fault，永远不留半截状态。** RTL 阶段所有实现
复杂度（流水线、bank 冲突、访存仲裁）都不能改变这句语义——这正是它
值得被独立成“功能 ISS”并在文档里逐段走读的原因。
