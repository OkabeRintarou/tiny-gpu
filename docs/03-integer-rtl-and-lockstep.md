# 03 — 单核整数 RV32IM+SIMT RTL 与 Verilator lockstep 协同仿真

本文讲清 tiny-gpu 的整数 RTL 如何实现：一个单核（`C=1`）、单发射阻塞式的
RV32IM + Zicsr + custom-0（SIMT）GPU，在同一份 ELF 字节上与 C++ 功能 ISS
逐指令 retirement 对齐，并通过随机停顿注入、故障用例与三工具静态检查三重验证。

阅读本文件前，建议先看 02 号文档（ISS 功能语义）——本文件反复用
“ISS 这样做，RTL 这样复刻”的对照方式组织，所以每条 RTL 规则背后
都对应着 ISS 的一个确定性选择。02 号文档 §18 的一句话是本文件的纲领：

> warp 是同步发射的单位，lane 的独立性通过 PC 分叉与 mask 表达；
> 快照与预校验保证一条指令要么干净整齐地完成、要么完整 fault，永远不留半截状态。

对应代码：

```text
rtl/tiny_gpu_top.sv       单核整机（~1980 行）：MMIO、命令环、FSM、lane 执行引擎
rtl/tg_decoder.sv         RV32IM+Zicsr+custom-0 译码 + 合法性
rtl/tg_int_alu.sv         单 lane 组合整数 ALU（含 MULH 符号校正）与分支比较
rtl/tg_int_div.sv         迭代式 32 位恢复除法器（DIV/DIVU/REM/REMU）
rtl/tg_addr_check.sv      地址/对齐/保护组合检查（物理内存图）
rtl/tg_csr_read.sv        只读 CSR CC0–CD2 生成器
rtl/tg_warp_sched.sv      组合 warp/lane 调度选择器
rtl/tg_desc_check.sv      LAUNCH/COPY 描述符组合校验器
rtl/tg_regfile.sv         同步单端口寄存器堆（P×W×32 字）
rtl/tg_shared_sram.sv     同步字节选通共享 SRAM
tb/tiny_gpu_lockstep_tb.cpp   Verilator C++ lockstep 测试台（~970 行）
scripts/verify_rtl.sh     三工具检查 + lockstep/fault/stall 门槛脚本
```

---

## 1. 整机概览：tiny_gpu_top 的边界与参数

`tiny_gpu_top` 是单核参数化顶层，参数为
`P`（每核驻留 warp 数，默认 4）、`W`（warp 宽度，8 或 16，默认 8）、
`L`（每核 ALU 数，默认 8）、`SHARED_CAPACITY`（每核共享 SRAM 字节，默认 32768）。
头注释声明实现的契约章节 §1、§2、§3、§5 与冻结的工具版本
（Verilator 5.020 / Icarus 12 / Yosys 0.33）。

端口分四组：

| 组 | 信号 | 含义 |
|---|---|---|
| 时钟复位 | `clk`、`rst_n`（异步低有效） | 整机单时钟；复位后状态回 `ST_IDLE` |
| Host MMIO | `mmio_wr_en_i`、`mmio_addr_i[11:0]`、`mmio_wdata_i`、`mmio_rdata_o`（组合读） | 对齐 u32 地址窗口 `0x000–0xFFF`，写为单周期脉冲 |
| 全局内存 | `mem_req_valid_o/ready_i`、`mem_req_we_o`、`mem_req_addr_o`、`mem_req_wdata_o`、`mem_req_wstrb_o[3:0]`、`mem_rsp_valid_i`、`mem_rsp_rdata_i` | 阻塞式 ready/valid 32 位端口，任意停顿背压，payload 在 stall 期间须稳定 |
| Lockstep 追踪 | `ret_valid_o`（单周期脉冲）、`ret_block_o`、`ret_warp_o`、`ret_pc_o`、`ret_insn_o`、`ret_active_mask_o`、`ret_next_pc_o[W*32-1:0]`、`ret_rd_we_o`、`ret_rd_o`、`ret_rd_val_o`、`ret_mem_valid_o`、`ret_mem_kind_o`（0=ld,1=st,2=add.w,3=swap.w）、`ret_mem_size_o`、`ret_mem_addr_o`、`ret_mem_rval_o`、`ret_mem_wval_o`、`ret_fault_err_o`、`ret_fault_thread_o` | 每条 warp 指令退休/故障的逐 lane 结构化记录，与 ISS 的 `RetireRecord` 一一对应（02 号文档 §16） |

派生位宽用纯 `localparam` 三元表达式而非 `$clog2`：寄存器堆地址
`RF_ADDR_W` 按 `P*W ≤ 32/64/128` 取 10/11/12/13，SRAM 地址 `SRAM_ADDR_W`
按 `SHARED_CAPACITY ≤ 256/16384/32768` 取 6/12/13/14，warp 索引宽
`PW` 按 `P ≤ 2/4/8` 取 1/2/3/4，lane 索引宽 `LW` 按 `W ≤ 8` 取 3/4 ——
这样参数化在只支持简单整数表达式的工具上展开行为最稳定（见 §11）。

### 1.1 模块划分与实例化关系

```text
tiny_gpu_top
├─ tg_desc_check   (#P,#W,#SHARED_CAPACITY,#FEATURES) —— 描述符组合校验
├─ tg_warp_sched   (#P,#W) —— 调度选择（纯组合）
├─ tg_decoder      —— 译码与 illegal 判定（纯组合）
├─ tg_int_alu      —— 单 lane ALU 结果与 branch_taken（纯组合）
├─ tg_int_div      —— DIV/REM 迭代 FSM（有状态）
├─ tg_regfile      (#P,#W,#ADDR_W) —— 同步单端口寄存器堆
├─ tg_shared_sram  (#SHARED_BYTES,#ADDR_W) —— 同步字节选通 SRAM
├─ tg_addr_check   —— 每 lane 访存合法性（纯组合，顶层按 lane_idx 逐 lane 复用）
└─ tg_csr_read     (#W,#FEATURES) —— CSR 值生成（纯组合）
```

设计取向是“组合判定 + 单一顺序 FSM”：所有判定（合法性、地址、CSR 值）都是组合模块；
所有时序推进集中在顶层一个 `always_ff` 大 FSM 与除法器子 FSM 里。
这让每条指令的执行边界（快照、预校验、提交、退休）可以用状态转移逐字审计，
也是 lockstep 能逐拍复刻 ISS 语义的前提。

## 2. 顶层 FSM：31 个状态服务一条阻塞式流水线

顶层状态机 `state_q[4:0]` 共 31 个状态（`ST_IDLE=0` … `ST_GRID_MUL=30`），
单发射、阻塞式：一条 warp 指令在 FSM 里走完
“调度→取指→译码→读操作数→执行→訪存→写回→退休”全程后才回 `ST_SCHED`
选下一条。内存端口的 REQ/RSP 两拍拆分正是为背压留的接口（§10）。

状态分组：

| 阶段 | 状态 | 作用 |
|---|---|---|
| 命令接收 | `ST_IDLE`、`ST_DESC_RD_REQ/RSP`、`ST_DESC_CHECK` | `head≠tail` 时置 busy，逐字读回 ring 槽（16×u32），交 `tg_desc_check` 校验 |
| 网格参数 | `ST_GRID_MUL` | 两拍串行 64 位乘法算 `grid_x*grid_y*grid_z`，高 32 位非零即报队列错误（防 u32 溢出，见 §8） |
| COPY | `ST_COPY_RD_REQ/RSP`、`ST_COPY_WR_REQ/RSP` | 按字节读—写循环搬运，正确处理任意字节偏移的 strobe |
| Block 初始化 | `ST_BLK_INIT`、`ST_RF_INIT` | 按 tid 逐通道写 V/PC，并逐 lane 逐寄存器清 RF（见 §5） |
| 调度取指 | `ST_SCHED`、`ST_FETCH_REQ`、`ST_FETCH_RSP`、`ST_DECODE_CHK` | 选 warp/leader/A、取指合法性、镜像区校验、译码 illegal 检查 |
| 操作数读 | `ST_RF_RS1_REQ/CAP`、`ST_RF_RS2_REQ/CAP` | 按 lane 把 rs1/rs2 从同步 RF 读进快照寄存器（下节详解） |
| 执行 | `ST_EXEC_LANE`、`ST_DIV_WAIT` | collective 一次性处理或逐 lane ALU/BRANCH/JAL/JALR/CSR/ballot/shfl；除法等待 |
| 访存 | `ST_MEM_CHK`、`ST_MEM_STEP`、`ST_SRAM_RD_WAIT`、`ST_MEM_RD_REQ/RSP`、`ST_MEM_WR_REQ/RSP` | 全 lane 预校验、逐 lane 串行提交、SRAM/全局两条路径 |
| 收尾 | `ST_WB_RF`、`ST_RETIRE`、`ST_FAULT` | 逐 lane 写回 RF、发单周期退休脉冲；故障停机待复位 |

时序纪律三点：

1. **内存端口稳定**：`mem_req_valid_o` 及 payload 只在对应 REQ 状态组合产生；
   在 `ready_i=0` 的停顿周期，FSM 停留在该状态，payload 自然不变——
   testbench 的 hold 断言专门验这一点（§14）。
2. **响应单拍落字**：RSP 状态等 `mem_rsp_valid_i`，落字后推进；命令描述符用
   `desc_idx_q` 逐字累积进 `desc_q[16*32-1:0]`。
3. **MMIO 复位同步覆盖**：任一周期检测到写 `0x02C` 且 bit0=1，FSM 立即回
   `ST_IDLE`、清 head/tail/busy/faulted/error 与三 fault 寄存器、清 join/bar
   active 与退休 fault 输出；DRAM 内容不由 RTL 清除（与 ISS 一致，02 号文档 §11）。

**TAIL doorbell**（写 `0x014`）：已 fault 时忽略；pending 超过 256 立即
报 `ERR_QDSC`（error 1）；否则记 `tail_q`、若 `tail≠head` 置 busy。
FSM 的 `case` 被“非 fault 且本次写入未触发溢出 fault”这一条件门控，
避免 doorbell 与状态推进同周期冲突。

**HEAD 推进点**只有两处：COPY 最后一字节完成；LAUNCH 的最后一个 block
在 `ST_SCHED` 判定 done 时。故障时 HEAD 停留在失败命令（与 ISS 一致）。

## 3. MMIO 与命令环在硬件中的形态

读通路是组合多路选择（`mmio_rdata_o`）：地址低两位非 0 直接返回 0，
其余按 12 位偏移分发——`0x000` ABI=1、`0x004` `K_FEATURES=0`、
`0x008` 几何 `{L,W,P,8'd1}`（低→高字节 C=1、P、W、L）、`0x00C` 共享容量、
`0x010` head、`0x014` tail、`0x018` `{faulted,busy}`、`0x01C` error、
`0x020/024/028` 三 fault 寄存器，未定义偏移读 0。这与 ISS 的 `mmio_read` 逐字对应。

写通路只认两个偏移：`0x014` TAIL、`0x02C` RESET（其余写入被忽略——
只读寄存器在硬件上就是“没有写逻辑”，比软件拒绝更彻底）。

命令环槽地址：`K_RING_BASE(0x81000000) + {head_q[7:0], desc_idx_q, 2'b00}`，
即 `64 * (head & 255) + 4*idx`，与 ISS 的槽计算一致；64 字节描述符逐字读回后
一次性校验，再分发到 COPY 字节循环或 LAUNCH 参数锁存。

## 4. 描述符校验：tg_desc_check 如何做到无大乘法器

ISS 用 64 位中间量逐乘校验乘积；RTL 侧 module 头注释点明策略：
“Grid/block dimension bounds are checked without wide 64x64 combinational
multipliers so synthesis stays compact and fast.” 两半分工：

- **Block 线程数**在 `tg_desc_check` 里组合算：三维都 ≤ `MAX_THREADS=P*W`
  （≤256，各维用低 9 位）时才允许做 18 位乘法
  `bxy18 = w7[8:0]*w8[8:0]`、`bxyz18 = bxy18[8:0]*w9[8:0]`（18 位宽，
  256³ 也不会溢出），结果即 `block_threads_o`；`b_small` 门确保乘法操作数自身不越界。
- **Grid 乘积** `grid_x*grid_y*grid_z ≤ 2³²−1` 在顶层 `ST_GRID_MUL` 两拍串行
  64 位乘法里完成（`grid_mul_res`），任一拍高 32 位非零 → `ERR_QDSC`；
  之后保存 `total_blocks_q`。

LAUNCH 校验细则：保留字 `w12..w15` 全 0；entry 4 对齐且四字落入镜像区；
args 双零或（bytes≠0、ptr 16 对齐、`ptr+bytes ≤ 0x82000000`）的 slab 区间；
六维全非零；`shared_bytes` 16 对齐且 ≤ 容量；`req_features ⊆ 0`（即须为 0）。
COPY 校验：`w4..w15` 全 0；bytes≠0；dst/src 区间 ⊆ arena 且不重叠
（33 位端点避免回绕，溢出即 `end > 0xFFFFFFC0` 被拒）。未知 opcode 两路皆假，
`valid_o=0`。与 ISS `validate_launch/validate_copy` 字段级一致（02 号文档 §12）。

## 5. Block 初始化：两段式写 V 与三段式清寄存器堆

`ST_BLK_INIT` 一次完成元数据：`block_warps_q = ceil(block_threads/W)`
（组合 `block_warps_calc = (threads + W − 1) >> LW`，用移位代替除法）、
游标与三位图清零、join/bar 槽清零，
并循环置 `valid_mask_q[t] = (t < block_threads)`、每 lane `pc = entry_pc_q`
—— V 在这一拍对整块 P×W lane 一次成型，之后终身不变（仅 exited/parked 位图变化）。

`ST_RF_INIT` 逐 tid × 逐寄存器（32 个）写 RF：
- x1 (ra) = `K_EXIT_STUB = 0x80000000`；
- x2 (sp) = `0x82000000 + 8192*(tid+1)`（单核公式，见 §9 的栈 slice）；
- x10 (a0) = `args_ptr_q`；其余寄存器写 0。
- 顺带在每个 tid 的 reg0 周期把 thread 坐标从增量计数器
  （`init_tx/ty/tz_q` 按 block 维回绕前进）写进 `thread_x/y/z_q` 影子寄存器——
  CSR 读坐标时直接用现成值，避免组合除法器（`tg_csr_read` 头注释同理）。

这个两段式设计对应 ISS `init_core_for_block` 的启动契约（02 号文档 §4.3，块分派与 lane 初始化）：
“清 x 寄存器、只填 ra/sp/a0、pc=entry”。P=16/W=8 时是 128 lane × 32 寄存器
= 4096 拍初始化——慢但只发生一次，且保证了满 block 容量路径被真实走过
（§16 的 P=16 覆盖用例依赖这一点）。

## 6. 调度器 tg_warp_sched：竞争规则的组合实现

`tg_warp_sched` 每周期由三位图算出
`warp_live = V & ~exited`、`warp_runnable = live & ~parked`（仅统计
`w < block_warps` 的 warp），输出 `block_done_o = ~|warp_live`、
`has_runnable_o = |warp_runnable`。

warp 选择与 lane leader 选择用同一种**逆序扫描**技巧实现 round-robin：
从 cursor 起逐 k 累加并取模（用减法版 mod 2 的条件减法代替 `%` 运算），
对每个候选若 runnable 就写 `sel`——因为循环从远端往近端扫，
最后一次写命中的是“离 cursor 最近的 runnable”，等价于 ISS 的循环扫描
（02 号文档 §6）。下一次 cursor = `sel+1`（越界回 0）：
next_warp_rr 与 chosen warp 的 next_lane_cursor 都在调度输出里预先算好，
顶层在 `ST_SCHED` 一拍锁存。

active mask 在调度器输出端组合形成：`sel_runnable & (lane_pc == sel_pc)`。
于是 FSM 的 `ST_SCHED` 只需做三件事：done 则推进 block/grid 或收尾 HEAD；
无 runnable 则报 collective deadlock（fault_pc 取 `deadlock_pc`——bar 槽或
任一 active join 槽的 PC）；否则锁存选择、清本指令缓冲、做取指地址合法性
检查（pc 4 对齐且 `0x80000000 ≤ pc ≤ 0x80FFFFFC`），pc 非法直接发退休故障
记录并停机。取指本身是标准 REQ/RSP 两拍（`ST_FETCH_REQ/RSP`）。

## 7. 译码器 tg_decoder：所有合法性判定在一处收敛

`t_decoder` 是纯组合译码器，输出字段切片 + 五组 imm 立即数
（I/S/B/U/J 的符号扩展在此一处完成，顶层与 ALU 不再各自拼 imm）+
11 个类标志（`is_load/store/branch/jal/jalr/fence/csr/div/custom0` 与
`writes_rd`）+ 10 个 custom-0 子标志（`is_tg_exit/split/join/bar/ballot/shfl/lds/sts/addw/swapw`）
+ `illegal_o`。非法条件集中在这一处触发：

| 族 | illegal 条件 |
|---|---|
| JALR | `funct3 != 0` |
| BRANCH | `funct3 ∈ {2,3}` |
| LOAD | `funct3 ∈ {3,6,7}` |
| STORE | `funct3 ∉ {0,1,2}` |
| OP-IMM | SLLI 须 funct7=0；SRLI/SRAI 的 funct7 ∈ {0, `0x20`} |
| OP | funct7=`0x20` 仅 SUB/SRA；funct7 ∉ {0,`0x20`,`0x01`} 非法；funct7=`0x01` 且 funct3≥4 置 `is_div_o` |
| FENCE | funct3≠0 |
| SYSTEM | 仅 `CSRRS + rs1=x0 + 0xCC0 ≤ csr ≤ 0xCD2` 合法；其余（写、ECALL、EBREAK、未知 CSR）一律 illegal |
| custom-0 | 未列 `(funct7,funct3)` 组合、以及 exit/join/bar 的 `rd/rs1/rs2≠0`、ballot/ld.s 的 `rs2≠0`、st.s 的 `rd≠0` |
| 默认 | 其余 opcode（含 `0x07` FLW 扩展、`0x2B` custom-1）illegal |

顶层在 `ST_DECODE_CHK` 收到 `dec_illegal` 立刻发故障退休记录
（`err=ERR_ILL=2`、`fault_thread=leader tid`）并停机。ISS 的默认分支同样
报 illegal——两级实现在“未实现即 fault”上对齐（02 号文档 §9）。

## 8. 执行引擎：快照、逐 lane 推进与三类提交路径

### 8.1 操作数快照：同步 RF 的两拍读协议

寄存器堆是同步单端口（§9），所以读操作数天然是 REQ/CAP 两拍：
`ST_RF_RS1_REQ` 把地址摆在端口上，`CAP` 周期 rf_rdata 有效后锁进
`snap_rs1_q[lane]`；rs2 同理。lane_idx 每拍递进，W 个 lane 共 4W 拍
全部读完后才进执行——或者在访存类指令时先经 `ST_MEM_CHK`（见下）。

快照的语义要点与 ISS 完全一致：
rs1/rs2 都读自快照寄存器（`snap_rs1_q`/`snap_rs2_q`）；
x0 读得 0（CAP 时对 `rs==0` 直接写 0，不发 RF 读）；
`shfl` 更是直接从快照取源 lane 的 rs1 值（组合逻辑 `shfl_val`），
`ballot/split` 的 mask 也由整排快照在组合块里一次算出。
写回在 `ST_WB_RF` 逐 lane 进行（同两拍 RF 写协议），rd=x0 时不写。

### 8.2 非访存指令：collective 一次推进，标量逐 lane 收敛

- **collective 四指令**（exit/split/join/bar）在 `ST_EXEC_LANE` 入口按
  指令级条件一次性处理（不走逐 lane 循环）：exit 查 join/bar active；
  split 查 b uniform 与跳转对齐、一次写两臂 mask 与 PC；
  join/bar 查退出与 PC 一致、满员释放后整 warp/block 写 `pc+4`。
  细节状态机与 ISS §8.3 一字对应（下节单列）。
- **逐 lane 指令**（ALU/比较/CSR/ballot/shfl/branch/JAL/JALR/FENCE）：
  每 lane 在 EXEC_LANE 算 `lane_next_pc_val` 与结果，存进
  `next_pc_buf_q`/`res_rd_q` 缓冲；最后一个有效 lane 处理完时，
  再把**整排**缓冲一次性写进 `lane_pc_q` 并进写回。
  这是硬件里实现“快照读、各自写”的方式：PC 状态在指令完整算完之前
  不被部分修改。

分支/JAL/JALR 的对齐在逐 lane 计算时同步判（`lane_target_misaligned`）：
任一 active lane 目标低两位非 0 → 立即故障退休
（`err=ERR_ADDR=3`、`fault_thread=cur_tid`、其余退休字段清零）。

### 8.3 rendezvous 状态机在硬件中的形态

每 warp 一个 join 槽（`join_active_q[P]`、`join_pc_q[P*32]`、
`join_arrived_q[P*W]`），每 block 一个 bar 槽（`bar_active_q`、`bar_pc_q`、
`bar_arrived_q[P*W]`），与 ISS 的 `JoinSlot`/`BarSlot` 同构。

| 指令 | 故障条件 | 登记/释放 |
|---|---|---|
| `tg.exit` | 本 warp join active 或 bar active → ERR_COLL(4) | `exited_mask |= A`；退休记录 next_pc = 本指令 PC（自指） |
| `tg.join` | 本 warp 已有 exited∩valid，或槽 active 且 PC 不同 → ERR_COLL | `arrived_next = arrived \| A`；parked |= A；满员 (==V) 时清槽、parked &= ~V、整 warp lane_pc 写 `pc+4`；未满时 next_pc 自指等待 |
| `tg.bar` | `any_warp_exited`（整 block 任一 warp valid∩exited）或槽 active 且 PC 不同 → ERR_COLL | `bar_arrived_next` 按 warp 置位；满员判据 `bar_all_arrived_next` = 每 warp arrived==V；释放清槽、全 block parked 清除、整 block lane_pc 写 `pc+4` |

满员判断 `join_arrived_next == cur_warp_valid` 在组合块里先算出“加上本条 A
后”的到达集再比较——这样最后一批 lane 到达时直接走释放分支，
不出现“登记一拍、下一发射才发现满员”的多余往返。
“无进展 deadlock”不由 join/bar 自己报，而是 `ST_SCHED` 在
`!has_runnable && !block_done` 时统一报 ERR_COLL，fault_pc 取当前
bar/join 槽 PC（`deadlock_pc`）——对应 ISS `step_core` 的同款检查。

分叉与重收敛的叙事在硬件上和 ISS 完全同构：branch 逐 lane 写不同
next_pc → 下次调度自然分批（active mask 按 PC 收拢）；是否同 PC 再次
合组由调度器的 A 形成决定；`tg.join` 是程序员显式保证的汇合点。

### 8.4 访存指令：预校验全排，然后逐 lane 串行提交

访存路径是全引擎最讲究“整条指令原子性”的部分：

1. **`ST_MEM_CHK`**：lane_idx 逐个过 `tg_addr_check`（当前 lane 的
   快照地址、size、写方向、tid、shared_bytes）；
   任一 active lane 不合法，立刻故障退休停机，**已校验 lane 不产生任何
   副作用**（此时没有任何状态被改）。
2. 全部通过后锁存 `mem_kind_buf`（ld/st/add.w/swap.w）与 size，
   进 `ST_MEM_STEP` 逐 lane 提交：
   - shared 且 store（含 `tg.st.s`）：本拍写 SRAM（组合 strobe 选通），
     按 lane 号占用地址，`mem_wval` 记录写入值；
   - shared 且 load/atomic：进 `ST_SRAM_RD_WAIT` 等同步 SRAM 数据，
     atomic 在此拍用读回的 `sram_rdata + rs2`（add.w）或 `rs2`（swap.w）
     准备写回值；
   - 全局且 load：`ST_MEM_RD_REQ/RSP` 两拍取字，atomic 在 RSP 拍
     算出新值并转 `ST_MEM_WR_REQ` 发起 RMW 写；
   - 全局且 store：直接发写请求。

   每 lane 的退休记录字段（addr/kind/size/rval/wval）随提交逐 lane 填进
   缓冲向量，`ST_RETIRE` 时一次性发出。atomic 因此是“先读后写、同一指令内
   不可插入”的 RMW，冲突 lane 顺序 = lane_idx 递增——与 ISS 的
   lane-ordered 原子语义逐值一致（02 号文档 §8.6）。
3. 子词 load 的字节抽取/符号扩展在组合块 `load_fmt_val` 里完成：
   按 `cur_mem_addr_q[1:0]` 选字节、按 funct3 符号扩展。
   全局路径永远按 32 位对齐字请求，子词选择在响应之后做。

### 8.5 除法走独立子 FSM

`tg_int_div`（§10）需要 32 拍迭代，所以顶层在逐 lane EXEC 时若
`dec_is_div`，该 lane 进 `ST_DIV_WAIT` 等 `div_done`，取 `div_res` 写缓冲后
继续推进 lane_idx；`start_i` 是 `ST_EXEC_LANE && active && is_div` 的单拍脉冲。
除法结果按 lane 顺序逐个算——与 ISS 的“整条 warp 指令并行算”在结果上等价，
只是周期数不同（lockstep 只比退休记录，不比周期，见 §14）。

## 9. 存储子系统：寄存器堆、共享 SRAM、地址检查

### 9.1 tg_regfile：同步单端口的取舍

`tg_regfile` 是 `P*W*32` 字的同步单端口存储：
`always_ff` 里写使能写一拍、读数据同步输出（`rdata_o <= mem[addr_i]`）。
单端口意味着 rs1/rs2 读与 rd 写不能同拍——顶层 FSM 的 REQ/CAP 两拍读与
`ST_WB_RF` 独占写状态正是为此而设。地址布局
`{warp, lane, reg}` 拼接，一次读出 `x[tid]` 的某寄存器。

地址宽度由顶层参数化传入：`RF_ADDR_W` ∈ {10..13}（P=16/W=8 时深度
4096 字，13 位）。小深度配置下 `logic [31:0] mem [0:DEPTH-1]` 的 unpacked 数组
由 Yosys 直接展开为触发器（合成冒烟用小 SRAM 逃过此膨胀，见 §13）。

### 9.2 tg_shared_sram：四字节平面实现按字节选通

`tg_shared_sram` 把每个 32 位字拆成四个字节平面数组
`mem_b0..b3[0:DEPTH-1]`，写时按 `wstrb_i` 逐字节选通，读时四平面同址并行
拼回 `{b3,b2,b1,b0}`（读寄存后组合拼接）。这是三工具子集内的标准做法：
用四个同步小存储代替“一个存储 + 字节选通”的多端口/部分写语义，
Yosys 能把每个平面映射到同步 RAM 风格。深度 = `SHARED_BYTES/4`，
32 KiB 时每平面 8192 字节。

顶层对共享子词 store 的写选通在组合块里按 funct3 算：
SB = `4'b0001 << addr[1:0]`，SH = `addr[1] ? 4'b1100 : 4'b0011`，SW = 全选；
`tg.st.s` 恒全选（整字）。全局 store 走同一 `store_wstrb/store_wdata` 逻辑拼装。

### 9.3 tg_addr_check：33 位端点的区间判据

组合模块输入 `(addr, size∈{1,2,4}, is_write, tid, shared_bytes)`，用 33 位
内部量 `(start, end=start+size)` 防 u32 回绕，对五个窗口分别判据
再 OR（对齐是前置门）：

| 窗口 | 判据 |
|---|---|
| shared 别名 `0x10000000–0x1000FFFF` | `shared_end = (addr−base)+size ≤ shared_bytes` —— 整字须落入分配额度先于基址拼接 |
| 镜像 `0x80000000–0x81000000` | 只读（`!is_write`） |
| 参数 slab `0x81004000–0x82000000` | 只读 |
| 栈 slice | `[0x82000000 + 8192*tid, +8192)` 本 lane slice（单核 tid 即全局 tid） |
| arena `0x83000000–0xFFFFFFC0` | 读写；`end ≤ 0xFFFFFFC0` 把 guard sector 排除在外 |

与 ISS 的 `check_lane_access` 同判据（02 号文档 §7.3）。`tg.ld.s/st.s`
的偏移在顶层组合块里先按 ≤`0xFFFF` 拼基址（`cur_eff_addr`），
超界偏移把地址钉成 `0xFFFFFFFC` 保证必 fault——因为偏移本身
就是无符号 32 位寄存器值，>64 KiB 必越界。

## 10. 计算子模块：tg_int_alu 与 tg_int_div

**tg_int_alu** 是单 lane 纯组合：输入译码字段与本 lane 的快照值
（rs1/rs2 快照值、PC、imm），输出 `res_o` 与 `branch_taken_o`。
乘法类（MULH/MULHSU）只用一个 32×32 无符号乘法器加符号校正：
`mulh_su = uu[63:32] − (a[31] ? b : 0)`，
`mulh_ss = mulh_su − (b[31] ? a : 0)`——由
`signed(a) = a − a[31]·2³²` 恒等式推导，避免综合出有符号乘法器与符号扩展网络。
DIV/REM 的 funct3≥4 在 ALU 里回 0、由除法器接管。

**tg_int_div** 是手写迭代恢复除法：三状态 FSM
（`ST_IDLE/ST_RUN/ST_DONE`），`ST_RUN` 每拍做一次
“移位—试减—选商位”，32 拍（`cnt_q` 从 32 递减到 1）后锁存。
除零与 `INT_MIN/−1` 在启动拍走 `use_special_q` 快通道：
DIV 结果分别 `0xFFFFFFFF`/`0x80000000`，REM 结果回被除数/0——
与 ISS 及 RISC-V 规范的角情形表逐条一致（02 号文档 §7.2）。
有符号除在启动时取绝对值、`neg_quot`/`neg_rem` 记号，结束时按记号取负；
余数符号跟被除数。

## 11. CSR 读取 tg_csr_read：坐标硬件预登记

ISS 是软件反推 `tx/ty/tz`；RTL 在 block 初始化时用增量计数器把
每个 tid 的坐标写进 `thread_x/y/z_q` 影子表（§5），`tg_csr_read`
只做纯组合选择：A/V 掩码零扩展到 32 位、lane/warp id 零扩展、
`0xCCE` 返回参数 `W`、`0xCD2` 返回参数 `FEATURES=0`，
未知号回 0（但译码器已先把未知号判 illegal，顶层不会走到这里）。
这样消掉了“tid 除以 block 维”的组合除法网络，与 ISS 结果一致而面积小得多。

## 12. 退休追踪端口：硬件版 RetireRecord

退休脉冲 `ret_valid_q` 在故障即发与正常退休两条路径上都发：
正常路径在 `ST_RETIRE` 把缓冲整排锁进 `ret_*_q` 并置 valid 一拍；
故障路径（取指非法、译码非法、控制对齐、访存预校验、collective 条件）
在检测当拍即锁存含 `ret_fault_err_q`（1–4）与 `ret_fault_thread_q`
的记录。负载字段在故障记录中清零、`ret_next_pc_q` 清零——
这与 ISS 的 `emit_and_fault` 一致：lockstep 比较器对故障记录只看
`err/thread/pc/insn/A`，不比较 next_pc 与写回（§14 的比较器正是如此）。

注意故障记录的 `insn`：取指 PC 非法时填 0（指令根本没取到），
译码/执行类故障填实际指令字。这一点和 ISS 的取指检查路径完全对应。

## 13. 三工具静态门槛：verify_rtl.sh 前两步

`scripts/verify_rtl.sh` 头注释即验收标准，分 5 步：

```text
[RTL 1/5] setup_tools + env 激活；make sw/kernels；cmake 构建 tinygpu_sim
[RTL 2/5] 三工具静态检查（W=8 与 W=16 各一份）
[RTL 3/5] Verilator lockstep 套件 (P=4, W=8)
[RTL 4/5] Verilator lockstep 套件 (P=4, W=16)
[RTL 5/5] Verilator lockstep 套件 (P=16, W=8) —— 满块 128 线程
```

静态检查细节（10 个 RTL 源文件全量参与，顺序与 `RTL_SRCS` 数组一致）：

- **Verilator 5.020 lint**：`--lint-only -Wall --top-module tiny_gpu_top
  -GW=8` 与 `-GW=16`，-Wall 全开；
- **Icarus 12 elaboration**：`-g2012 -Wall -Ptiny_gpu_top.W=8/16 -s tiny_gpu_top`，
  日志过 `check_iverilog_log` 过滤器——只豁免已知的
  “constant selects … (all bits will be included)” 良性诊断
  （01 号文档 §6.4），其余 `sorry|error|unimplemented|syntax|warning` 一律失败；
- **Yosys 0.33**：`read_verilog -sv` 后
  `hierarchy -check -top tiny_gpu_top; proc; check -assert` 在 W=8/W=16
  两种配置全过；完整门级 `synth -top tiny_gpu_top` 只在 W=8 且
  `chparam -set SHARED_CAPACITY 256` 后跑——注释说得很直白：32 KiB SRAM
  全量展开会变成 262k 离散触发器把 `memory_map` 拖垮。日志过
  `check_yosys_log`：`^warning:|^error:|unimplemented` 即失败。

子集合规的具体手法在各文件头注释与 §11 总结的惯例中可见：
扁平向量 + 索引 part-select（`[W*32-1:0]`、`[i*32 +: 32]`）、
函数给函数名赋值（`tg_int_alu` 没有 return）、
`case` 带 `default`、`'0` 清零 packed 向量、不使用 `inside`/赋值模式/
类型转换/`import`。调度器的逆序扫描与忙等循环都只用有界 `for`。

### 13.1 一条容易误读的覆盖声明

**小 SRAM 合成冒烟**只验证逻辑可综合、参数可裁剪（`SHARED_CAPACITY=256`），
不等于“32 KiB 配置的门级面积/时序已验证”。SRAM 在真实流片/FPGA 映射时
应综合为块 RAM；当前 `tg_shared_sram` 的四平面写在通用 `synth` 下的映射
行为以 Verilator 仿真与 Yosys elaboration 检查为界。阅读结果时请勿把
“PASS”误读为 tape-out 级综合证据。

## 14. Lockstep 测试台：RtlHarness 与逐字段比较器

`tb/tiny_gpu_lockstep_tb.cpp` 用 Verilator 生成的 `Vtiny_gpu_top` 做 DUT，
把 C++ host 侧的内存模型做成一个“可控 backpressure 的 DRAM 从设备”：

```text
RtlHarness
├─ dut_ : Vtiny_gpu_top
├─ dram_ : SparseMemory                     （与 ISS 同款 4 KiB 分页后端）
├─ stall 控制：rng_（固定种子 xorshift）、req_stall_pct_、rsp_delay_max_
└─ 从设备状态：pending_rsp_/pending_rdata_/rsp_countdown_
               + prev_req_*（上拍未被接受请求 payload 的留存，用于 hold 断言）
```

每周期 `step_cycle()`：按 stall 配置决定 `mem_req_ready_i`（随机拒绝概率
`req_stall_pct_%`，一条响应挂起期间强制 ready=0）；
在上升沿采样 fire 条件（`valid & ready`），写请求按 wstrb 逐字节合并进
`dram_`，读请求取整字，响应排入 countdown 队列随机延迟
`0..rsp_delay_max_` 拍；上升沿前后比较“被 stall 的请求 payload 是否变了”
（变了即计失败并打印）——这正是契约里 “stable payload under stall” 的机械化检查。

退休记录采集：每拍若 `ret_valid_o`，把扁平化的 `ret_next_pc_o` /
`ret_rd_val_o` / `ret_mem_*_o` 按 lane 拆回 `RetireRecord` 结构
（`wide_word()` 对 Verilator `VlWide` 向量逐字取用），
`seq` 按采集顺序续号，`core` 恒 0（单核）。

比较器 `compare_traces()` 逐条逐字段对比并在首 mismatch 处打印两边 JSONL：

```text
长度、core/block/warp/pc/insn/active_mask/fault_err/fault_thread、
x_writes 条数与每项 (lane, rd, value)、
mem_effects 条数与每项 (lane, kind, addr, size, read_val, write_val)；
仅 fault_err==0 时比较 active lane 的 next_pc
（故障记录的 next_pc 按 §12 的约定为占位 0，ISS 侧同样语义）
```

`run_lockstep_launch()` 是所有成功用例的公共入口：把 ISS 侧的镜像前 64 KiB、
参数 slab 与 arena 已用字节镜像到 RTL 的 `dram_`，同一描述符分别写入
两边的 ring 槽 0，统一从 TAIL=1 提交；ISS 侧 `run_until_idle()` 收 trace、
RTL 侧带随机 stall 同步运行；收尾断言两边都成功、HEAD 相等、trace 全等、
**最终 arena 字节逐字节相等**。这四层检查（trace + HEAD + 成功标志 + 终态内存）
让“功能等价”不依赖单点证据。

## 15. 测试套件：7 个用例 × 3 种配置

`main()` 顺序跑 7 个用例（任一失败计入 `g_failures`，全过打印
`ALL RTL LOCKSTEP + FAULT/STALL TESTS PASSED [P=<P> W=<W>]`）：

| 用例 | 对象 | 注入的 stall |
|---|---|---|
| `lockstep_vector_add` | 向量加（部分尾 warp） | 35% ready 拒绝、响应延迟 ≤3 |
| `lockstep_full_block_vector_add` | 满块向量加，`N=P*W` | 20%、延迟 ≤2 |
| `lockstep_divergent_branch_shfl` | 分叉/ballot/shfl/split 综合 | 40%、≤2 |
| `lockstep_shared_reduction` | 共享归约（多轮 bar） | 30%、≤2 |
| `lockstep_global_atomics` | 全局+共享原子 | 45%、≤3 |
| `rtl_rv32m_and_copy_stalls` | DIV/REM 角 + COPY | COPY 段 60%/≤4；RV32M 段 50%/≤2 |
| `rtl_faults_and_reset` | 四类 fault + RESET 恢复 | 25%、≤2（故障期间也在 stall） |

配置参数在编译期注入：`-DTG_P/-DTG_W` 与 Verilator 的 `-GP/-GW` 同步；
`TG_W` 也决定比较器比较 lane 数上限（`kW`）。三轮构建依次是
`(P=4,W=8)`、`(P=4,W=16)`、`(P=16,W=8)`，最后一轮即 §16 说的满块容量测试。

## 16. 故障与覆盖要点：混合 lane fault 与满块

### 16.1 四类故障在两边的逐项对齐

`test_rtl_faults_and_reset` 的 `run_fault_case` 模板是：
同程序同描述符在 ISS 与 RTL 各跑一遍，断言两边都失败、
`kError` 等于期望码、fault 三寄存器逐项相等、`rtl HEAD==0`、
且 `compare_traces` 全量比较两边（含故障退休记录）。子情形清单：

- **error 1（队列/描述符）**：未知 opcode 99；block_threads = `P*W+1` 超限；
- **error 2（非法指令）**：ECALL、EBREAK、CSRRW 写只读 CSR；
- **error 3（地址）**：guard 读 `0xFFFFFFC0`、未对齐 load（`0x83000002`）、
  shared 越界读（`shared_bytes=16` 读 offset 16）；以及下面两条混合 lane 情形；
- **error 4（集合）**：`tg.bar` 两处 PC、join 时退出的 deadlock、split 的 b 非 uniform。

用例最后验证 RESET：写 `0x02C=1` 后 status/error/head/tail 清零，
再提交一条合法 launch 能正常完成 HEAD=1——覆盖“停机后须复位才能恢复”的契约。

### 16.2 混合 lane（mixed-lane）加载故障：预校验的决定性用例

两条手写汇编程序专门考验“一条指令里部分 lane 合法、部分 lane 故障”：

1. `err3_mixed_lw`：`lane 0` 地址 `0x83000000`（合法），
   `lane 1` 地址 `0x83000002`（未对齐）；
2. `err3_mixed_lds`：`tg.ld.s` 时 lane 0 偏移 0（在 `shared_bytes=16` 内）、
   lane 1 偏移 16（越界）。

这正是 §8.4 的 `ST_MEM_CHK` 存在的理由：任何一 lane 不合法就整体故障，
且合法 lane 在本条指令内**不留任何 load 结果或写回痕迹**。
lockstep 比较器断言两边 trace 的 fault_thread 都落在 lane 1 对应的 tid，
且内存最终状态无部分提交。ISS 是软件逐 lane 校验循环、RTL 是硬件预校验状态，
两种实现错误的方式不同、结果必须一致——这是 lockstep 最有价值的一类用例。

### 16.3 满块容量：P=16、W=8、N=128 的真实走查

`test_lockstep_full_block_vector_add` 用 `N = P*W`、
`grid_x=1`、`block_x=N`，使单个 block 恰好填满全部驻留 warp。
在 P=16/W=8 配置上（128 线程）这条路径真实走过：RD 地址宽 13 位满深度、
`lane_cursor`/`valid_mask` 16 warp 全用、thread 坐标表 128 项初始化——
若任意一处按 P=4 写死常量，这个用例立刻在 lockstep 比较处炸开。
历史上这条用例正是 HEAD 提交（"Fix P=16/256-thread warp sizing and
faulting load trace parity"）的修复对象：该提交一并处理了
“P=16 时 256 线程（W=16 假设）的位宽/慢路径”与故障 load 的 trace 一致性。
P=16/W=16（256 线程）不在自动门槛内，留作可选手动档
（脚本以 `-GP=16 -GW=16 -DTG_P=16 -DTG_W=16` 即可构建同一 testbench）。

## 17. 设计取舍小结

| 决策 | 依据 | 代价 |
|---|---|---|
| 单核单发射阻塞 FSM（31 状态） | retirement 语义审计简单；与 ISS 逐字段对齐可机器验证 | 吞吐低（1 条 warp 指令多拍）；多核/多发射留给后续流水线改造 |
| 同步单端口 RF（REQ/CAP 两拍） | 三工具可综合、面积/时序可控 | 操作数读取串行化（4W 拍读 rs1/rs2） |
| 逐 lane 串行访存 + 预校验门 | 原子性与“整条指令全有或全无”由构造保证 | 访存吞吐 = 每 lane 一往返；W/L 分组优化待后续 |
| 网格乘积顶层两拍 64 位乘、block 乘积组合 18 位 | 避免宽组合乘法器网络同时守住溢出检查 | 网格参数比 block 参数晚一拍就绪（描述符校验分两处） |
| CSR 坐标硬件预登记而非组合除法 | 面积小、无除法器 | 初始化多一轮坐标写入（§5） |
| 除法迭代 32 拍子 FSM | 面积小；单周期除法器不可综合 | DIV 指令多 lane 逐个 32 拍串行；周期数不被 lockstep 比较 |

## 18. 从 ISS 到 RTL 的验证方法论（一页纸）

```text
1. 先有功能 ISS（确定性软件模型）
   02 号文档 §3-§8 的调度/快照/预校验语义就是验收标准本身
2. RTL 按 retirement 语义逐项复刻（本文件 §2-§12）
   每条指令的边界、故障码、fault_thread、trace 字段都对齐
3. 协同仿真 lockstep（§14-§16）
   同程序双跑 → trace 逐字段比 → HEAD/终态内存比 → 故障双边同码同坐标
   外加：随机 ready/valid 停顿 + payload 稳定断言
4. 静态三工具门槛（§13）
   lint -Wall、elaboration 零诊断（Icarus 良性单豁免）、
   Yosys elaboration + 小 SRAM 门级 synth 零警告
```

每条 RTL 规则在本文都能找到 ISS 对侧的出处；
读代码时遇到“为什么这样写”，先问“ISS 的对应行为是什么”，
多半会发现它被 lockstep 比较器钉死了。

## 19. 动手复现

```bash
source scripts/env.sh                     # 激活用户空间工具（见 01 号文档 §5）
./scripts/verify_rtl.sh                   # 三工具检查 + 三配置 lockstep 全套件
make -C sw/smoke clean check              # 冒烟 ELF 检查（可选、01 号文档）
./scripts/verify_iss.sh                   # ISS 对侧测试（可选、02 号文档 §15）
```

跑通后应看到 `[RTL 1/5]` 到 `[RTL 5/5]` 五步依次通过，
每个配置打印 7 行 `[PASS P=… W=…]` 与
`ALL RTL LOCKSTEP + FAULT/STALL TESTS PASSED`，
最后 `=== [RTL] All RTL 3-tool + lockstep + fault/stall checks PASSED ===`。
手工调试单个用例时，先在 `compare_traces` 的 mismatch 输出里定位首条
分歧记录，再回 §8 的状态说明反查是预校验、快照还是提交环节的问题。
