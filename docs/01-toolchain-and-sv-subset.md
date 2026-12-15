# 01 — 工具链、freestanding ELF 与 SystemVerilog-2012 子集

本文讲清两件事：

1. 一份普通的 C / 汇编源码，如何变成一个**只有物理地址、没有操作系统、没有 libc**
   的 RV32 ELF，其字节可以被 ISS 直接放进 `0x80000000` 起的影像窗口执行。
2. 这套工具链如何在没有 root 权限的机器上被"自举"出来，以及 RTL 必须满足的
   三工具（Verilator / Icarus / Yosys）可综合子集。

对应代码：

```text
scripts/setup_tools.sh            无 root 下载/解包 EDA 与 LLD
scripts/env.sh                    激活 PATH / LD_LIBRARY_PATH / VERILATOR_ROOT
scripts/verify_toolchain.sh       端到端验证门（本文件全部断言都在这里）
sw/smoke/Makefile  smoke.c  smoke.S  link.ld   工具链冒烟用例
sw/kernels/Makefile crt0.S  *.c                设备内核
rtl/smoke_alu.sv  tb/smoke_alu_tb.sv  tb/smoke_alu_tb.cpp
.github/workflows/ci.yml
```

---

## 1. freestanding RV32 ELF 的生成

### 1.1 编译选项逐项解释

`sw/smoke/Makefile` 中的 `COMMON_FLAGS`（设备内核另见 §1.5）：

```make
--target=riscv32-unknown-elf   -march=rv32imf_zicsr   -mabi=ilp32f
-ffreestanding -fno-pic -msmall-data-limit=0 -mno-relax
-ffp-contract=off -fno-math-errno -Wall -Wextra -Werror
```

| 选项 | 作用 | 去掉会怎样 |
|---|---|---|
| `--target=riscv32-unknown-elf` | 让 clang 直接产出裸机 RV32 目标文件 | 宿主目标的 x86 指令 |
| `-march=rv32imf_zicsr` | 冒烟用例启用整数、`M` 乘除、`F` 单精度、`Zicsr`；ISS 目前只执行其中的整数子集（F 指令会 fault，见 02 号文档 §9） | 生成 A/C/D 指令 → ISS 判非法 |
| `-mabi=ilp32f` | 32 位指针/长整型，`float` 参数经 `fa0..`（与 `-march` 的 F 配套）；设备内核改用 `-mabi=ilp32` | 与 `-march` 的 F 扩展不匹配时链接期报 ABI 错误 |
| `-ffreestanding` | 不假设有宿主环境，不内联 libc 语义 | 可能引用 `memcpy`/`errno` 等外部符号 |
| `-fno-pic` | 生成绝对地址，不做 GOT/PLT | 设备端无动态链接器 |
| `-msmall-data-limit=0` | 关闭 `gp` 相对小数据段寻址 | 访问 `.sdata` 需要 `gp` 初始化，而设备无 crt 初始化 `gp` |
| `-mno-relax` | 禁止链接器 relaxation 重写指令 | 可能把 `auipc+jalr` 折叠，破坏自定义字指令的字节级断言 |
| `-ffp-contract=off` | 不把 `a*b+c` 自动收缩为 FMA | 反汇编断言与实际 FP 语义随优化等级漂移 |
| `-fno-math-errno` | 数学函数不写 `errno` | 产生外部符号 |
| `-Wall -Wextra -Werror` | 警告即错误 | 悄悄引入未定义行为 |

链接：

```make
LDFLAGS := -T link.ld -nostdlib -m elf32lriscv -e smoke_kernel
```

`-nostdlib` 是关键：不链接启动代码与 libc；设备端需要的 `crt0` 由内核 Makefile 显式提供
（`sw/kernels/crt0.S`）。`-m elf32lriscv` 选择 32 位小端 RISC-V 仿真器。

### 1.2 链接脚本：把整个镜像钉在影像窗口

`sw/smoke/link.ld`：

```ld
OUTPUT_ARCH(riscv)
ENTRY(_exit_stub)

MEMORY
{
    IMAGE (rx) : ORIGIN = 0x80000000, LENGTH = 16M
}

SECTIONS
{
    . = ORIGIN(IMAGE);

    .text.exit_stub : ALIGN(4)
    {
        KEEP(*(.text.exit_stub))
    } > IMAGE

    .text : ALIGN(4)
    {
        *(.text.startup*)
        *(.text*)
    } > IMAGE

    .rodata : ALIGN(16)
    {
        *(.rodata*)
        *(.srodata*)
    } > IMAGE

    .data : ALIGN(4)
    {
        *(.data*)
        *(.sdata*)
    } > IMAGE
    ASSERT(SIZEOF(.data) == 0, "tiny-gpu kernel image must not contain writable .data")

    .bss (NOLOAD) : ALIGN(4)
    {
        *(.bss*)
        *(.sbss*)
        *(COMMON)
    } > IMAGE
    ASSERT(SIZEOF(.bss) == 0, "tiny-gpu kernel image must not contain writable .bss")

    /DISCARD/ :
    {
        *(.comment)
        *(.eh_frame*)
        *(.note*)
        *(.riscv.attributes)
    }
}
```

三个设计意图：

1. **`.text.exit_stub` 排在最前**，`KEEP` 防止被 gc；于是 `_exit_stub` 恰好落在
   `0x80000000`，而 `0x80000000` 的第一个字就是 `tg.exit`（`0x0000000b`）。
   设备上 `ra` 的初值即 `0x80000000`，C 函数 `ret` 天然执行退出。
2. **禁止可写镜像数据**。契约（`docs/architecture.md` §3）规定设备端"no writable
   image data"；`ASSERT(SIZEOF(.data) == 0)` 与 `ASSERT(SIZEOF(.bss) == 0)`
   在链接期就把违规变成硬错误——内核只能写 arena / 栈。
3. **丢弃元数据段**，避免 `.riscv.attributes` 之类在加载时被误当作 `PT_LOAD`。

> 注意 `ENTRY(_exit_stub)` 只是 ELF 头的默认值；命令行 `-e <kernel>_kernel`
> （内核）或 `-e smoke_kernel`（冒烟）会覆盖 `e_entry`。ISS 侧
> `load_elf32()` 读取 `e_entry`，测试则用 `elf.symbol_addr("vector_add_kernel")`
> 取内核入口——两者都可用，测试偏好后者以便换入口。

### 1.3 crt0：一行汇编的退出桩

`sw/kernels/crt0.S` 全文：

```asm
    .section .text.exit_stub, "ax", @progbits
    .align 2
    .globl _exit_stub
_exit_stub:
    .insn r 0x0b, 0, 0, x0, x0, x0
```

`tg.exit` 的 R 型字段全零，只有 opcode 是 `0x0B`，因此整字为 `0x0000000b`。
没有 `crt0` 做 `sp`、`gp`、`bss` 清零：这些全部由 ISS 在块初始化时完成
（见 `02-functional-iss-and-runtime.md` §6）。

`load_elf32()` 还会**强制**把 `kExitStubWord` 写回 `0x80000000`，作为第二道保险：
即便某个内核忘了链接 `crt0.o`，返回路径依然有效。

### 1.4 custom word 编码与反汇编断言

自定义指令全部是 R 型：

```text
bit: 31        25 24    20 19    15 14   12 11    7 6       0
     funct7      rs2       rs1      funct3    rd       opcode
```

`sw/smoke/Makefile` 的 `check` 目标把"编码正确"变成可执行断言。它先生成两份反汇编：

```make
$(OBJDUMP) --mattr=+m,+f,+zicsr -d -M no-aliases --no-show-raw-insn $elf > $dis
$(OBJDUMP) --mattr=+m,+f,+zicsr -d -M no-aliases               $elf > $raw
```

第二份带原始字节（小端内存序），用于逐字节匹配：

| 指令 | 字段 | 整字 | 内存字节 | Makefile 断言 |
|---|---|---|---:|---|
| `tg.exit` | op=0B, f3=0 | `0x0000000b` | `0b 00 00 00` @ `0x80000000` | `80000000: 0b 00 00 00` |
| `tg.shfl a0,a1,a2` | op=0B, f3=5, rd=10, rs1=11, rs2=12 | `0x00c5d50b` | `0b d5 c5 00` | `0b d5 c5 00` |
| `tg.bar` | op=0B, f3=3 | `0x0000300b` | `0b 30 00 00` | `0b 30 00 00` |
| `tg.join` | op=0B, f3=2 | `0x0000200b` | `0b 20 00 00` | `0b 20 00 00` |
| `tg.pack a0,a1,a2` | op=2B, f3=0, rs1=11, rs2=12 | `0x00c5852b` | `2b 85 c5 00` | `2b 85 c5 00` |
| `tg.bfma f0,a1,a2` | op=2B, f3=1, rd=0, rs1=11, rs2=12 | `0x00c5902b` | `2b 90 c5 00` | `2b 90 c5 00` |
| `tg.mma8 f8,x4,x8` | op=2B, f3=0, funct7=1, rd=8, rs1=4, rs2=8 | `0x0282042b` | `2b 04 82 02` | `2b 04 82 02` |

编码示例（`tg.shfl a0,a1,a2`）的手工推导：

```text
funct7=0x00            -> 0x00000000
rs2=12                 -> 12 << 20 = 0x00C00000
rs1=11                 -> 11 << 15 = 0x00058000
funct3=5               ->  5 << 12 = 0x00005000
rd=10                  -> 10 <<  7 = 0x00000500
opcode=0x0B            ->             0x0000000B
                        --------------------------
                        = 0x00C5D50B
```

同一个 `check` 目标还验证：

```make
grep -qE "\bfmadd\.s\b" $dis    # __builtin_fmaf 内联为 FMADD.S
grep -qE "\bfsqrt\.s\b" $dis    # __builtin_sqrtf 内联为 FSQRT.S
readelf -s $elf | awk '$7=="UND" && $8!="" {found=1} END{exit !found}'
```

最后一条要求**没有任何未定义符号**——这是"完全自包含 freestanding"的判定式。
`smoke.c` 特意用 `__attribute__((noinline))` 包住 `smoke_fma_sqrt()`，保证在
`-O0` 与 `-O2` 两档下都能在反汇编里看到真实的 `fmadd.s` / `fsqrt.s`，
而不是被常量折叠掉。

冒烟用例 `smoke.S` 里还排列了 `tg.ballot`、`tg.split`、`tg.st.s`、`tg.ld.s`、
`tg.add.w`、`tg.swap.w` 的装箱序列，用于确认 `.insn r` 三段式写法
（`.insn r <opcode>, <funct3>, <funct7>, <rd>, <rs1>, <rs2>`）能覆盖所有变体。

### 1.5 设备内核的编译差异

`sw/kernels/Makefile` 与冒烟用例的差别体现在三处：

| 项目 | `sw/smoke` | `sw/kernels` |
|---|---|---|
| `-march` | `rv32imf_zicsr` | `rv32im_zicsr`（整数 bring-up，无 F） |
| `-mabi` | `ilp32f` | `ilp32` |
| 入口 | `-e smoke_kernel` | `-e $*_kernel`（`vector_add_kernel` 等） |
| 优化 | `-O0` 与 `-O2` 双档 | 固定 `-O2` |
| 额外 | — | `-I../include` 提供 `tinygpu_device.h`，显式链接 `crt0.o` |
| 共享 | `-T ../smoke/link.ld`（内核复用同一份链接脚本） | 同左 |

`check` 目标对每个内核 ELF 做同样的"无未定义符号"检查。

---

## 2. 无 root 的 EDA 工具封装

### 2.1 为什么不能直接 apt install

`scripts/setup_tools.sh` 的目标是：在任意用户目录内得到一个"够用即可"的工具集，
不需要 `sudo`。做法是 **`apt-get download` 拿 `.deb` + `dpkg-deb -x` 解包到私有前缀**，
再用一小层 wrapper 修正那些"硬编码 `/usr`"的二进制。

```text
TOOLS_DIR = ${TINY_GPU_TOOLS_DIR:-$HOME/.local/share/tiny-gpu-eda}
PACKAGES  = verilator iverilog yosys yosys-abc lld-18
STAMP     = $TOOLS_DIR/<stamp 文件>        # 存在则直接退出（幂等）
```

流程：

```text
[1] stamp 存在？ --是--> 打印提示并 exit 0
[2] mkdir -p $TOOLS_DIR；mktemp -d 临时目录（trap 清理）
[3] (cd $TMP; apt-get download <PACKAGES>)
[4] for deb in $TMP/*.deb: dpkg-deb -x $deb $TOOLS_DIR
[5] 生成 $TOOLS_DIR/wrappers/{iverilog,vvp,verilator,yosys}
[6] 补 symlink: ld.lld, ld.lld-18, llvm-objdump, llvm-readelf
[7] 写 stamp（安装时间 + 包文件名）
```

### 2.2 wrapper 各自的修复点

| 工具 | 解包后的问题 | wrapper 的修复 |
|---|---|---|
| `iverilog` | 运行时按 `/usr/lib/x86_64-linux-gnu/ivl` 找 `ivl` 库 | 显式传 `-B <IVL_DIR>`；调用方已给 `-B` 则不再追加 |
| `vvp` | 同上，按 `-M` 找库 | 显式传 `-M <IVL_DIR>`；已给 `-M` 则尊重调用方 |
| `verilator` | 依赖 `VERILATOR_ROOT` 下的 `bin/`、`include/` | `export VERILATOR_ROOT=$TOOLS_DIR/usr/share/verilator`，并把 `verilator_bin*` symlink 进 `$VERILATOR_ROOT/bin/` |
| `yosys` | 需要同目录的 `yosys-abc` 与 `share/yosys` | 把 `$TOOLS_DIR/usr/bin` 前置进 `PATH` |

`IVL_DIR` 的探测顺序：`usr/lib/x86_64-linux-gnu/ivl` → `usr/lib/ivl` →
`find $TOOLS_DIR/usr/lib -maxdepth 3 -type d -name ivl`。找不到则直接报错退出——
宁可失败，也不要让 Icarus 在运行期给出晦涩的错误。

### 2.3 `env.sh`：把私有前缀接回环境

```bash
source scripts/env.sh
```

| 变量 | 值 |
|---|---|
| `TINY_GPU_ROOT` | 仓库根 |
| `TINY_GPU_TOOLS_DIR` | 默认 `$HOME/.local/share/tiny-gpu-eda` |
| `VERILATOR_ROOT` | `$TOOLS_DIR/usr/share/verilator`（存在时） |
| `PATH` 前置 | `wrappers`、`usr/bin`、`usr/lib/llvm-18/bin`（各目录按存在性、去重后追加） |
| `LD_LIBRARY_PATH` 前置 | `usr/lib/x86_64-linux-gnu`、`usr/lib/llvm-18/lib`、`usr/lib` |
| `PATH` 追加 | `$TINY_GPU_ROOT/.venv/bin` |

`LD_LIBRARY_PATH` 是必需项：`symlink` 到系统 `llvm-objdump-18` 的工具需要
`libLLVM-18.so` 等共享库；而解包出来的 verilator 也需要私有目录下的库。
脚本对每个目录做去重，重复 `source` 不会把 `PATH` 撑长。

### 2.4 端到端验证门 `scripts/verify_toolchain.sh`

五个阶段（原文打印 `[toolchain n/5]`）：

```text
1/5  ./scripts/setup_tools.sh；source scripts/env.sh
     检查命令: clang ld.lld-18 llvm-objdump-18 llvm-readelf-18
               verilator iverilog vvp yosys uv
     打印各工具版本
2/5  uv sync --frozen；uv run pytest -q tests/test_env.py
3/5  make -C sw/smoke clean check        （§1 的全部编码断言）
4/5  Verilator lint + C++ 仿真 / Icarus elaboration + vvp / Yosys synth
5/5  全部通过
```

`uv sync --frozen` 与 `uv.lock`（含 `pyproject.toml` 中 `pytorch-cpu` 专属 index、
`torch>=2.5,<3`、`numpy>=1.26,<3`、`pytest>=8.0`）保证 Python 侧可复现；
`tests/test_env.py` 断言 `"+cpu" in torch.__version__` 且 `cuda` 不可用。

---

## 3. 三工具 SystemVerilog-2012 子集

### 3.1 规则

契约（`docs/architecture.md` §5）要求：从第一份 RTL 提交起，每个受支持的 DUT 配置
都要同时通过 Verilator 5.020、Icarus Verilog 12、Yosys 0.33。三者交集很小：

| 允许 | 禁止 |
|---|---|
| 普通 `module`；`parameter` / `localparam`；显式位宽标量或扁平向量端口；lane 用 `[W*32-1:0]` 扁平化并以 `+: 32` 切片 | `interface`；`parameter type`；多维 packed 端口；unpacked 数组端口 |
| packed `struct`/`enum`；`pkg::name` 限定名；把 packed 字段先拷到局部向量再变址 | 头文件或模块体内 `import pkg::*`；对 struct 成员变址（如 `req.mask[i]`） |
| 连续赋值、`always_comb`、`always_ff`、同步内部存储器、有界 `for`、`generate`、带 `default` 的 `if`/`case` | `inside`；赋值模式 `'{default:'0}`（用 `'0`）；函数 `return`；类型转换 `op_t'(x)`；class、DPI、厂商 IP |
| 函数通过**给函数名赋值**返回；定宽字面量、切片、拼接、`$signed`/`$unsigned` | — |

两个易踩的坑：

- **函数不能用 `return`**：必须写 `lane_alu = ...;`。`smoke_alu.sv` 的
  `lane_alu()` 就是这种风格。
- **复位用 `'0` 而不是 `'{...}`**：`always_ff` 里 `valid_o <= 1'b0; mask_o <= '0; res_o <= '0;`。

### 3.2 `rtl/smoke_alu.sv` 逐块解剖

```systemverilog
module smoke_alu #(parameter int unsigned W = 8) (
    input  logic            clk, rst_n, valid_i,
    input  logic [W-1:0]    mask_i,
    input  logic [2:0]      op_i,
    input  logic [W*32-1:0] src_a_i, src_b_i,
    output logic            valid_o,
    output logic [W-1:0]    mask_o,
    output logic [W*32-1:0] res_o
);
    localparam logic [2:0] OP_ADD = 3'd0;  // ... OP_SRA = 3'd7

    function automatic logic [31:0] lane_alu(
        input logic [2:0] op, input logic [31:0] a, input logic [31:0] b
    );
        logic [4:0] shamt;
        begin
            shamt = b[4:0];
            case (op)
                OP_ADD: lane_alu = a + b;
                /* ... */
                OP_SRA: lane_alu = $unsigned($signed(a) >>> shamt);
                default: lane_alu = 32'd0;
            endcase
        end
    endfunction
```

- **端口**：全部是显式位宽的扁平向量，没有 unpacked 维度；lane 数据按
  `[i*32 +: 32]` 切片，符合"flatten lanes"规则。
- **组合逻辑**：`always_comb` 中用有界 `for (int unsigned i = 0; i < W; i = i + 1)`，
  先整体 `next_res = '0;` 再按 `mask_i[i]` 选择——未被掩码的 lane 恒为 0。
  这正是"active mask 决定哪些 lane 真的执行"的硬件体现。
- **时序逻辑**：`always_ff @(posedge clk or negedge rst_n)` 异步低有效复位；
  复位清 `valid_o/mask_o/res_o`，正常周期只在 `valid_i` 时更新 `mask_o`/`res_o`，
  但 `valid_o <= valid_i` 每个周期都刷新。于是**空闲周期 `valid_o` 拉低，
  而 `mask_o/res_o` 保持上一拍值**——这是下游 valid/ready 握手的常见形态，
  两个 testbench 都专门检查了这一点。
- **算术**：`$unsigned($signed(a) >>> shamt)` 是允许的写法（`$signed/$unsigned`
  在允许列，类型转换 `op'(x)` 才禁止）。

### 3.3 三个检查器分别做什么

**Verilator（lint + C++ 仿真）**，`scripts/verify_toolchain.sh`：

```bash
verilator --lint-only -Wall --top-module smoke_alu rtl/smoke_alu.sv
verilator --lint-only -Wall --top-module smoke_alu -GW=16 rtl/smoke_alu.sv
verilator --cc --exe --build -j 0 -Wall \
    --Mdir build/rtl_smoke/verilator --top-module smoke_alu \
    rtl/smoke_alu.sv tb/smoke_alu_tb.cpp -o Vsmoke_alu
build/rtl_smoke/verilator/Vsmoke_alu
```

- 两次 lint 分别覆盖 `W=8` 与 `-GW=16`；`-Wall` 下的告警视为失败。
- C++ TB（`tb/smoke_alu_tb.cpp`）用 xorshift 伪随机，对 **8 种 op × 8 轮 × 8 lane = 512**
  次 lane 结果与一份独立的 `ref_alu()` 比对；每轮 `trial==0` 固定 `mask=0xFF`，
  `trial==1` 固定 `mask=0x00`，专门覆盖"全活"和"全死"两种极端掩码，
  并在 lane 0 注入 `0x80000005 >> 3` 检查算术右移与溢出。
- 最后再走一拍空闲，断言 `valid_o==0` 且 `mask_o/res_o` 保持。

**Icarus Verilog（elaboration + vvp 仿真）**：

```bash
iverilog -g2012 -Wall -s smoke_alu -o build/rtl_smoke/smoke_alu_w8.vvp rtl/smoke_alu.sv
iverilog -g2012 -Wall -Psmoke_alu.W=16 -s smoke_alu -o build/rtl_smoke/smoke_alu_w16.vvp rtl/smoke_alu.sv
iverilog -g2012 -Wall -s smoke_alu_tb -o ... rtl/smoke_alu.sv tb/smoke_alu_tb.sv
vvp build/rtl_smoke/smoke_alu_tb.vvp
```

- `-Psmoke_alu.W=16` 是 Icarus 覆盖参数的语法。
- 日志过滤函数 `check_iverilog_log()` 是这套流程里最容易被忽略的一环：

```bash
grep -viE "constant selects in always_\* processes are not currently supported \(all bits will be included\)" "$log" \
  | grep -qiE "sorry|error|unimplemented|syntax"
```

  即：**只放行**这条已知的"always_* 里常量选择"保守告警（Icarus 会把所有位都纳入
  敏感列表，属于保守而非缺陷），其余 `sorry|error|unimplemented|syntax` 一律失败。
  "退出码为 0 不代表通过"是这份门禁的核心思想。
- SV TB 同样做 8 op × 8 lane 的比对（`$fatal(1)` 立即终止），并检查复位与空闲保持，
  通过时打印 `[icarus] smoke_alu PASS (%0d lane checks)`。

**Yosys（综合）**：

```bash
yosys -p "read_verilog -sv rtl/smoke_alu.sv; synth -top smoke_alu; stat" > yosys_w8.log 2>&1
yosys -p "read_verilog -sv rtl/smoke_alu.sv; chparam -set W 16 smoke_alu; synth -top smoke_alu; stat" \
      > yosys_w16.log 2>&1
grep -qiE "warning|error|unimplemented" <log> && FAIL
```

`chparam -set W 16` 完成参数化综合；两个日志都必须**不含任何** warning/error/unimplemented
字样。这是一条严格到"零告警"的规则——任何综合告警都意味着未来更大的 DUT 可能被
某个工具按不同方式解释。

### 3.4 三工具的能力对照

| 能力 | Verilator | Icarus | Yosys |
|---|---|---|---|
| 结构化 lint（位宽、未驱动、未使用） | 强（`-Wall`） | 弱 | 无 |
| 真正运行仿真 | 编译成 C++（快） | 解释（慢、贴近标准） | 不支持 |
| 可综合性检查 | 间接 | 间接 | 直接（`synth`） |
| 参数覆盖语法 | `-GW=16` | `-Ptop.W=16` | `chparam -set W 16` |
| 对 `always_comb` 敏感表 | 精确 | 偏保守（常量选择告警） | 精确 |

三者互补：Verilator 抓 lint 与高速回归，Icarus 提供第二个独立前端，
Yosys 回答"这是不是能变成门级电路"。任何单一工具通关都不足够。

---

## 4. CI 与本地验证

`.github/workflows/ci.yml` 的 `verify` job：

```text
ubuntu-24.04, timeout 30 min
concurrency: ${{ github.workflow }}-${{ github.ref }}, cancel-in-progress
steps:
  actions/checkout@v4
  astral-sh/setup-uv@v5   (enable-cache: true, python-version: '3.11')
  sudo apt-get update && sudo apt-get install -y \
      clang llvm-18 lld-18 verilator iverilog yosys build-essential
  ./scripts/verify_toolchain.sh
  ./scripts/verify_iss.sh
  source scripts/env.sh && uv run pytest -q tests/
```

为什么**既 apt 安装又跑 `setup_tools.sh`**：apt 提供共享库与系统级依赖，
`setup_tools.sh` 提供"用户前缀内、版本可控"的一层封装；后者幂等（stamp 命中即返回），
所以在已安装 apt 包的 runner 上几乎零成本。两者叠加保证本地与 CI 行为一致。

本地复现的最小路径：

```bash
./scripts/verify_toolchain.sh     # 工具链 + freestanding ELF 断言 + 三工具 RTL
./scripts/verify_iss.sh           # cmake -S . -B build/cmake -DCMAKE_BUILD_TYPE=Release
                                  # cmake --build build/cmake -j
                                  # ctest --test-dir build/cmake --output-on-failure
```

`verify_iss.sh` 会先 `make -C sw/kernels clean check`——注意 CTest 用例
`iss_tests` 通过编译期定义 `TINYGPU_KERNEL_DIR="<repo>/build/kernels"` 找到这 4 个 ELF，
因此**内核必须先构建**，顺序不可颠倒。

---

## 5. 小结：每条约束对应的失败模式

| 约束 | 若违反 | 谁会发现 |
|---|---|---|
| `-march` 只含实现过的扩展 | 生成 A/C/D 指令 | ISS 报 `IllegalInsn`（fault 码 2） |
| 链接脚本 `ASSERT(.data/.bss == 0)` | 内核带可写初值 | 链接器报错 |
| 固定退出桩在 `0x80000000` | `ret` 后 PC 指向垃圾 | Makefile 字节断言 / ISS 取指越界 |
| 自定义字编码正确 | ISS 执行到未定义指令 | Makefile 字节断言 / ISS fault 码 2 |
| 无未定义符号 | 运行期跳到 `0x0` | `llvm-readelf -s` 的 `UND` 检查 |
| `fmadd.s`/`fsqrt.s` 内联 | 依赖 libm | 反汇编 grep 断言 |
| 三工具子集 | 某工具报 sorry/unimplemented | `check_iverilog_log`、Yosys 零告警规则 |
| 参数化 W=8/16 都通过 | 只在一种宽度下正确 | lint/elab/chparam 双跑 |

下一份文档进入执行侧：[02-functional-iss-and-runtime.md](02-functional-iss-and-runtime.md)。
