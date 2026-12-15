# tiny-gpu 学习指南

本目录是从「设计契约」到「已实现代码」的学习路径。所有描述均对应仓库中**已提交**的源码；
阅读时建议同时打开对应的 `.c/.cpp/.h/.sv` 文件对照。

## 阅读顺序

| 顺序 | 文档 | 内容 | 对应源码 |
|---:|---|---|---|
| 0 | [architecture.md](architecture.md) | 整机设计契约：SIMT 机器模型、RV32IMF+Zicsr 与 custom-0/1 指令、Host/Device ABI v1、软件与数值计划、三工具验收门槛。这是**需求**，不是现状。 | — |
| 1 | [01-toolchain-and-sv-subset.md](01-toolchain-and-sv-subset.md) | 如何用 clang + LLD 生成可载入设备的 freestanding RV32 ELF（链接脚本、退出桩、custom word 编码），如何在无 root 环境下封装 EDA 工具，以及三工具 SystemVerilog-2012 子集规则与 CI 验证流程。 | `sw/smoke/*`、`sw/kernels/*`、`scripts/*`、`rtl/smoke_alu.sv`、`tb/*` |
| 2 | [02-functional-iss-and-runtime.md](02-functional-iss-and-runtime.md) | 功能级 C++20 SIMT ISS：取指/译码/执行、warp 调度与活动掩码（A/V/parked/exited 位图 + join/bar 汇合槽）、CSR、lane 序原子、4 KiB 分页内存、MMIO 环形队列、fault 码、ELF 装载、Arena 分配器与 4 个设备内核。 | `sim/include/tinygpu/*`、`sim/src/*`、`sw/include/tinygpu_device.h`、`tests/iss/test_iss.cpp` |
| 3 | [03-integer-rtl-and-lockstep.md](03-integer-rtl-and-lockstep.md) | 单核整数 RV32IM+SIMT RTL：31 状态顶层 FSM、warp 调度与分叉/重收敛、join/bar/exit 状态机、同步寄存器堆与字节选通 SRAM、地址检查、迭代除法器；Verilator lockstep 协同仿真（trace 逐字段比较、随机停顿注入、四类 fault 与混合 lane 加载故障、满块容量覆盖）与三工具静态门槛。 | `rtl/tiny_gpu_top.sv`、`rtl/tg_*.sv`、`tb/tiny_gpu_lockstep_tb.cpp`、`scripts/verify_rtl.sh` |

建议的纵向切入方式：先读 `docs/architecture.md` §2（ISA）与 §3（ABI），
再读 `sim/include/tinygpu/arch.h`——它是契约在代码中的字面投影（地址常量、CSR 号、fault 码、
命令描述符布局都在这里），然后进入 02 号文档的执行细节。

## 概念地图

```text
                 +-------------------- 01 工具链 --------------------+
                 | clang --target=riscv32-unknown-elf               |
                 |   -> .o  (RV32IM[F]+Zicsr, custom words)         |
                 | ld.lld-18 -T link.ld -nostdlib -e <kernel>       |
                 |   -> .elf (0x80000000 起, 无 .data/.bss)         |
                 | Verilator / Icarus / Yosys 三工具 SV-2012 子集   |
                 +-------------------------+------------------------+
                                           | 同一份 ELF 字节
                                           v
                 +-------------------- 02 ISS -----------------------+
                 | load_elf32 -> PT_LOAD 写入影像窗口                |
                 | HostRuntime -> 参数 slab / arena / 64B 描述符     |
                 | MMIO TAIL 门铃 -> 块调度 -> warp/lane 执行        |
                 | 收集 HEAD、STATUS、fault 诊断                    |
                 +--------------------------------------------------+
                                           | 同一份 ELF 与 trace 语义
                                           v
                 +-------------------- 03 RTL + lockstep ------------+
                 | tiny_gpu_top 单核 FSM -> 逐指令退休               |
                 | 与 ISS trace 逐字段比较 + 随机停顿/fault 套件     |
                 | Verilator / Icarus / Yosys 三工具静态门槛         |
                 +--------------------------------------------------+
```

## 一条命令验证全部内容

```bash
./scripts/verify_toolchain.sh   # 工具链 + ELF 反汇编断言 + 三工具 RTL smoke
./scripts/verify_iss.sh         # 4 个设备内核 + CMake/CTest ISS 测试
./scripts/verify_rtl.sh         # 三工具静态检查 + Verilator lockstep/fault/stall 套件（P=4/W=8、P=4/W=16、P=16/W=8）
uv run pytest -q tests/         # Python/PyTorch 环境
```

CI（`.github/workflows/ci.yml`）在 `ubuntu-24.04` 上依次执行 toolchain、ISS 与 pytest 检查；整数 RTL 门槛用 `./scripts/verify_rtl.sh` 在本地运行。

## 术语速查

| 术语 | 含义 | 代码锚点 |
|---|---|---|
| `A`（active mask） | 本轮真正执行指令的 lane 集合 | `execute_warp_instruction()` 中的 `active_mask` |
| `V`（valid mask） | block 内实际存在的 lane 集合（尾部 lane 不在其中） | `WarpState::valid_mask` |
| parked / exited | 在 join/bar 处挂起 / 已 `tg.exit` 退休 | `parked_mask`、`exited_mask` |
| lane cursor | warp 内轮转选择 leader lane 的指针 | `WarpState::cursor` |
| 描述符 | 64 字节（16×u32）环形队列条目 | `CommandDescriptor` |
| 影像窗口 | `0x80000000–0x80FFFFFF`，load 取指的唯一来源 | `kImageBase`/`kImageLimit` |
| arena | `0x83000000–0xFFFFFFBF` 全局张量/工作区 | `ArenaAllocator` |
| retirement / lockstep | 每条 warp 指令在固定时刻发出的结构化记录；ISS 与 RTL 逐字段比较 | `RetireRecord`（ISS）、`ret_*` 端口（RTL） |
