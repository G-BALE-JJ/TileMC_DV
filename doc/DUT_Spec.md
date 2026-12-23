# TileMC 加速器 DUT 规格说明书（Spec）

- **DUT 顶层模块**：`accel_top`（[src/top/accel_top.sv](../src/top/accel_top.sv)）
- **默认参数**：`ROW_BITS = 12`（单 Bank 4096 行 × 64 B = 256 KiB）
- **目标版本**：CU16×16 · 50 MHz 基线（去除了 Alveo U50 板级壳子与开源 E203 CPU 核，保留 100% 自研控制与计算逻辑）
- **适用范围**：VCS + UVM 功能验证（RAL、Agent、Sequence、Scoreboard 与 SVA 设计基线）

---

## 1. 概述与总体架构

`accel_top` 是一个面向大模型（LLM）推理的 16×16 混合精度张量加速器，内部集成 **MMIO 控制与定序（`csr_ctrl`）**、**描述符访存桥（`icb_hbm_bridge`）**、**HBM 位宽适配器（4×`hbm_axi_pair`）** 与 **加速器核心（`system_top`）**。

```mermaid
flowchart LR
    subgraph Host_TB["UVM Testbench / Host"]
        CSR_M["CSR ICB Master<br/>(模拟 CPU 控制流)"]
        MEM_M["MEM ICB Master<br/>(描述符访问)"]
        HBM["HBM AXI4 Slaves<br/>(25 × 256-bit)"]
    end

    subgraph DUT["accel_top (50 MHz 单时钟域)"]
        CTRL["csr_ctrl<br/>MMIO CSR / 发射定序 / 计数器"]
        BRIDGE["icb_hbm_bridge<br/>32B 行缓存桥"]

        subgraph SYS["system_top (加速器核心)"]
            DMA["hbm_dma_top<br/>4 路 512b DataMover + 4-Bank SRAM"]
            GEMM["gemm_engine<br/>16×16 CU 阵列 + Bank B + 16 路权重 DMA"]
            SFU["sfu_vpu_top & 专用流水线<br/>Softmax/RMS/RoPE/SiLU/Quant/Dequant/Transpose"]
        end

        PAIR["4 × hbm_axi_pair<br/>(512-bit → 双 256-bit)"]
    end

    CSR_M <-->|"csr_cmd/rsp<br/>0x1000_0000"| CTRL
    MEM_M <-->|"mem_cmd/rsp<br/>0x4000_0000"| BRIDGE
    CTRL -->|"DMA / FEED / STORE / COPY / SFU"| SYS
    DMA <-->|"A/B/C/KV 512b AXI4"| PAIR
    PAIR <-->|"m_a0..1, m_b0..1,<br/>m_c0..1, m_kv0..1"| HBM
    GEMM -->|"m_g[15:0] (16×256b RO)"| HBM
    BRIDGE <-->|"m_cpu (256b RW)"| HBM
```

### 典型工作流（如何理解整颗芯片的运行）
1. **配参数与发命令**：外部主控通过 `csr_*` 总线配置参数寄存器（`args` / `sfu_words` / `sfu_cfg`），再写 `0x03`（Dispatch）发射命令。
2. **搬数据**：通过 `OP_DMA`（4 路 512-bit DataMover）将激活/KV 搬入片上 4-Bank SRAM；原生 W8A8 矩阵计算时，16 路权重口 `m_g[15:0]` 直接并行流式预取权重到 Bank B。
3. **做计算**：矩阵类走 `gemm_engine`（16×16 阵列），非线性与向量类走 `sfu_vpu_top` 及专用量化/反量化/转置流水线，所有中间结果均在片上 4-Bank SRAM 流转。
4. **收完成与写回**：各引擎完成后在 `events`（`0x02`）置位，主控轮询并 W1C 清除，再通过 DMA 写回 HBM。

---

## 2. 时钟、复位与顶层接口

### 2.1 时钟与复位
| 信号 | 宽度 | 说明 |
|---|---:|---|
| `clk` | 1 | 全局唯一同步时钟（标称 50 MHz，核心与 HBM 侧同频同相） |
| `rst_n` | 1 | 低有效复位。**仿真注意**：内部 Xilinx 原语依赖 `glbl.GSR`（默认前 100 ns 有效），`rst_n` 需至少拉低超过 100 ns（建议 200 ns）后再释放 |

### 2.2 控制与访存从口（ICB 协议）
ICB 为精简同步握手总线：请求通道 `cmd_valid && cmd_ready` 握手，响应通道 `rsp_valid && rsp_ready` 握手。

| 接口组 | 基址范围 | 宽度 | 功能说明 |
|---|---|---:|---|
| `csr_cmd_*` / `csr_rsp_*` | `0x1000_0000`–`0x1000_03FF` | 32-bit | 访问 `csr_ctrl` 全部寄存器；支持按字节写掩码 `wmask[3:0]`（Dispatch 要求 `4'hf`）；**单笔未完成（single-outstanding）** |
| `host_request` / `cpu_mailbox` | CSR `0x05` / `0x04` | 32-bit | 主机与控制器双向邮箱信号 |
| `mem_cmd_*` / `mem_rsp_*` | `0x4000_0000`–`0x4FFF_FFFF` | 32-bit | 经 `icb_hbm_bridge` 映射到 `m_cpu` AXI4 地址 `0x5xxx_xxxx`；越界（`addr[31:28] != 4'h4`）直接回 `mem_rsp_err=1` |

> **`icb_hbm_bridge` 缓存语义**：向 `0x4010_000C`（`JOB_BASE+12`）整字写入 `32'd2` 且 BRESP OKAY 时开启 `worker_owns_job`；此后对 `[0x4010_0448, 0x4110_0000)` 的读请求自动以 32B（`arsize=5`）整行填充 1 项直映读缓存；任何写操作立即清空缓存。

### 2.3 HBM 侧 25 路 AXI4 主口（统一 256-bit 数据宽度）
| 端口组 | 数量 | 方向 | 内部源模块 | 地址映射规则 |
|---|---:|---|---|---|
| `m_g_*[15:0]` | 16 | RO | `weight_dma` | `araddr = {pc_id[3:0], local_addr[27:0]}`（每口固定访问对应 HBM 伪通道，单拍 32B、`INCR`） |
| `m_a0`, `m_a1` | 2 | RO | `dma_reader_512` (Lane 0) | 经 `hbm_axi_pair` 将 512-bit 拆成双 256-bit，地址按 `half_address` 置换（见第 6 节） |
| `m_b0`, `m_b1` | 2 | RO | `dma_reader_512` (Lane 1) | 同上 |
| `m_c0`, `m_c1` | 2 | WO | `dma_writer_512` (Lane 2) | 同上 |
| `m_kv0`, `m_kv1` | 2 | RW | `dma_kv_512` (Lane 3) | 同上，同一通道支持读写（单次一条描述符） |
| `m_cpu_*` | 1 | RW | `icb_hbm_bridge` | `addr = {4'h5, mem_cmd_addr[27:2], 2'b00}`（缓存填充时低 5 位清零） |

---

## 3. 核心微架构规格

### 3.1 片上存储子系统（`sram_fabric` + `bank_b_sram`）
- **逻辑布局**：4 个独立 Bank（`0=A`、`1=B`、`2=C`、`3=D`），每 Bank **4096 行 × 512-bit（64 B）= 256 KiB**，总片上容量 **1 MiB**。
- **端口模型**：每 Bank 1R1W，同步读延迟 **1 拍**，支持 64-bit 字节写掩码。
- **冲突与前递**：
  - `PAIRED_HBM` 模式下 Bank 写入口打 1 拍寄存；若紧接着同 Bank 同行读命中该挂起全行写，自动触发 `bypass_full` 旁路前递；
  - `OP_COPY` 片内拷贝引擎占用源/目的 Bank 端口，并对尚未读完的源行实施写保护；源/目的同 Bank 且区间重叠、或 `byte_count==0`/越界时置 `copy_error`。
- **Bank B 双模复用（`bank_b_sram`）**：物理上为 16 个 `512 × 256-bit` BRAM。原生 GEMM/GEMV（`0x69`/`0x6a`）期间独占为 **16 路宽权重环形缓冲（512 stripes）**；空闲时作为普通 4096×512-bit 传统 Bank B 供 DMA/其他算子访问。

### 3.2 16×16 矩阵计算阵列（`gemm_engine` → `tensor_engine` → `tensor_unit` → `cu_core`）
- **物理规模**：16 列 `tensor_unit` × 每列 16 个 `cu_core` = **256 个物理 CU**，每 CU 内部维护 4 组独立累加上下文（`running[0:3]` / `committed[0:3]`）。
- **三种工作路径**：
  1. **原生 W8A8 GEMM / GEMV（`0x69` / `0x6a`）**：
     - 权重经 `weight_dma` 从 16 路 `m_g[15:0]` 并行预取至 Bank B（每口最多 384 拍在途，防环形缓冲覆盖），激活从 Bank A 读出，累加完成后写回 Bank C（16 行 × 512-bit INT32）。
     - GEMM 每拍广播 16 路权重列向量；GEMV 每拍将同一激活元素广播给全部 256 个 CU。
     - 合法条件：`k != 0`、`k <= 8192`、`k[0] == 0`（GEMM 额外要求 `k[4:0] == 0`）、`offset[4:0] == 0`、地址不越 256 MiB 伪通道边界、`repeat_m1 == 0 || (gemv && k[9:0] == 0)`。
  2. **传统 32×32 分象限计算（`OP_FEED` + `OP_STORE`）**：
     - 每次 `feed_valid` 消耗 1 行 512-bit A 和 B，拆为 4 个象限依次喂入 16×16 阵列（每 4 拍接 1 组操作数）。
     - 支持 8 种 `mode[3:0]` 精度编码：

| `mode` | 数据类型（A × B） | 累加器输出格式 | 备注 |
|---:|---|---|---|
| `0` | INT4 × INT4 | INT32 | 每 16-bit 打包 4 组点积 |
| `1` | INT8 × INT8 | INT32 | 每 16-bit 打包 2 组点积 |
| `2` | FP16 × FP16 | FP16（低 16 位） | IEEE 754 binary16 RNE |
| `3` | BF16 × BF16 | FP16（低 16 位） | 尾数规格化到 FP16 |
| `6` | **补偿 FP16 × FP16** | FP16（低 16 位） | 原子 tile（1..256 行，`first=1,last=1,acc=0`）；4 个物理 CU 协同做 FastTwoSum 误差补偿 |
| `8` | INT8 × INT4 | INT32 | B 符号扩展至 INT8 |
| `10` | FP16 × INT4 | FP16（低 16 位） | 混合精度：整数权重转浮点幅值 |
| `11` | FP16 × INT8 | FP16（低 16 位） | 混合精度：整数权重转浮点幅值 |

  3. **Decode Attention 流式路径（`0x63` PV / `0x64` QK）**：通过 `decode_panel`（16-bank XOR 转置缓存）与 `gemm_engine` 直连，采用 Mode 6 补偿浮点计算并写回 Bank C。

### 3.3 通用 DMA 子系统（`hbm_dma_top` + `dma_sram_subsys`）
- **4 条独立通道（`cmd_lane[1:0]`）**：
  - Lane 0（A）：仅 Load（HBM → SRAM），对接 `dma_reader_512`
  - Lane 1（B）：仅 Load（HBM → SRAM），对接 `dma_reader_512`
  - Lane 2（C）：仅 Store（SRAM → HBM），对接 `dma_writer_512`
  - Lane 3（KV）：支持 Load 与 Store，对接 `dma_kv_512`
- **规则与限制**：
  - 每条通道同时最多 1 条在途描述符；不同通道可并发，但**不能同时访问同一个 SRAM Bank**；
  - `cmd_addr` 必须 **64 B 对齐**（`cmd_addr[5:0] == 0`），`cmd_bytes > 0` 且 SRAM 不越 4096 行；
  - 违例请求拉高 `cmd_reject`（单拍事件，不锁死通道）；DataMover 返回非 `8'h80` 状态码或 AXI 异常时置 `dma_error[lane]` 与粘滞错误 `dma_fault[lane]`（故障通道拒绝后续命令直至复位）。

### 3.4 SFU 与 VPU 子系统
- **FP16 向量非线性引擎（`sfu_vector`）**：支持 Softmax、RoPE、RMSNorm、SiLU、SwiGLU（使用 `lookup0~2.mem` 查表），并支持 **Bank D 后台预武装模式**（`0x67` Softmax / `0x68` RoPE），在后续矩阵计算首拍物理 MAC 时自动并发启动，隐藏延迟。
- **专用数据流算子**：动态按行 W8A8 量化（`quant_write_queue`）、Tile/原生反量化（`dequant_store` / `native_dequant`）、整行向量加/乘（`vpu_line_request`）、32×32 转置与交织重排（`tile_transpose`）、带 pitch 的 2D 行搬运（`dma_store_rows`）、双缓冲线性投影定序器（`projection_seq`），以及通用向量/格式单元（`sfu_nice` / `vec_engine`）。

---

## 4. CSR 寄存器规格（`csr_ctrl`）

**基址**：`0x1000_0000`，仅接受 4 字节对齐访问（`addr[31:10] == 22'h040000 && addr[1:0] == 2'b00`），字偏移 `offset = addr[9:2]`。访问未定义偏移或权限错误返回 `csr_rsp_err = 1`。

### 4.1 寄存器映射总表
| 字节偏移 | `offset` | 名称 | 权限 | 复位值 | 说明 |
|---:|---:|---|---|---:|---|
| `0x000` | `0x00` | `VERSION_ID` | RO | `0x55353001` | 硬件版本标识（ASCII `"U50\x01"`） |
| `0x004` | `0x01` | `STATUS` | RO | `0x0000_1C00` | 各引擎忙/就绪/故障状态（复位释放空闲时 bits `[12:10]` 为 1，位段见 4.2） |
| `0x008` | `0x02` | `EVENTS` | RW1C | `0x0000_0000` | 完成与异常事件锁存，写 1 清零（同拍新事件优先保留） |
| `0x00C` | `0x03` | `DISPATCH` | WO | — | 仅支持 `wmask=4'hf`，写 `1..7` 发射命令（阻塞至接受） |
| `0x010` | `0x04` | `CPU_MAILBOX` | RW | `0x0000_0000` | 直连顶层输出 `cpu_mailbox[31:0]` |
| `0x014` | `0x05` | `HOST_REQUEST` | RO | — | 实时反映顶层输入 `host_request[31:0]` |
| `0x018` | `0x06` | `SRAM_ROWS` | RO | `4096` | 单 Bank 行数（`1 << ROW_BITS`） |
| `0x040`–`0x04C` | `0x10`–`0x13` | `ARGS[0..3]` | RW | `0` | DMA / FEED / STORE / COPY 命令参数 |
| `0x080`–`0x098` | `0x20`–`0x26` | `SFU_WORDS[0..6]` | RW | `0` | 拼装 209-bit `command`（`words[6][16:0]` 为高 17 位） |
| `0x0C0`–`0x104` | `0x30`–`0x41` | `SFU_CFG[0..17]` | RW | `0` | 18 个 16-bit 配置寄存器（低 16 位有效，见 4.4） |
| `0x108` | `0x42` | `SFU_ACC_CFG` | RW | `0` | `[0]=cfg_rms_accurate`, `[1]=cfg_lut_accurate` |
| `0x140`–`0x164` | `0x50`–`0x59` | `PROFILE_CNT[0..9]` | RO | `0` | 5 组 48-bit 周期计数（低 32 / 高 16）：总/TE/DMA/SFU/VPU |
| `0x180`–`0x1D4` | `0x60`–`0x75` | `HBM_ACCEPT[0..21]` | RO | `0` | 22 路读通道在 Profile 窗口内的 256b 握手拍数：`[0..15]=G00..15`, `[16..17]=A0..1`, `[18..19]=B0..1`, `[20..21]=KV0..1` |
| `0x1D8`–`0x1E4` | `0x76`–`0x79` | `TICK_WINDOW` | RO | `0` | 64-bit `begin_tick`（`0x76/77`）与 `end_tick`（`0x78/79`） |
| `0x1E8` | `0x7A` | `HBM_OVERFLOW` | RO | `0` | `[21:0]` 对应 22 路 HBM 计数器溢出标志 |
| `0x1EC` | `0x7B` | `HBM_MAGIC` | RO | `0x48323536` | 固定魔数（ASCII `"H256"`） |

### 4.2 `STATUS` (`0x01`) 与 `EVENTS` (`0x02`) 位定义
| 位段 | `STATUS` (`0x01`, RO) | `EVENTS` (`0x02`, RW1C) |
|---|---|---|
| `[3:0]` | `dma_busy[3:0]` | `dma_done[3:0]` |
| `[7:4]` | `dma_fault[3:0]` | `dma_error[3:0]` |
| `[8]` | `busy`（SFU/VPU 忙） | `tile_valid` 边沿事件（由 `tile_seen` 消重） |
| `[9]` | `feed_valid`（FEED 步进中） | `done`（SFU/VPU 完成） |
| `[10]` | `sfu_issue_ready` | `format_error`（SFU/VPU 格式或不支持指令错） |
| `[11]` | `store_ready` | `cmd_reject`（DMA 命令拒绝） |
| `[12]` | `copy_ready` | `store_done`（Store 及各类专用指令统一完成） |
| `[13]` | `profile_active` | `store_reject`（Store 及各类专用指令统一拒绝） |
| `[14]` | `0` | `copy_done` |
| `[15]` | `0` | `copy_error` |

### 4.3 `DISPATCH` (`0x03`) 命令编码与 `ARGS[0..3]`
写 `DISPATCH` 为 `0` 或 `>7`（或 `OP_FEED` 时参数不满足 `valid_feed`）直接返回 `csr_rsp_err=1`。合法命令会保持 `pending_op` 并拉低 `csr_cmd_ready`，直至下游接受后才回 `csr_rsp_valid=1`。

| Opcode | 名称 | `ARGS[0]` | `ARGS[1]` | `ARGS[2]` | `ARGS[3]` |
|---:|---|---|---|---|---|
| `1` | `OP_DMA` | `[1:0]` lane, `[3:2]` bank, `[4]` load(1)/store(0), `[19:8]` row | `hbm_addr[31:0]` | `hbm_addr[63:32]` | `bytes[22:0]` |
| `2` | `OP_FEED` | `[1:0]` a_bank, `[3:2]` b_bank, `[7:4]` mode, `[8]` acc, `[9]` first, `[10]` last, `[31:16]` `b_stride-1` | `a_row` | `b_row` | `steps`（行数） |
| `3` | `OP_STORE` | `[1:0]` dst_bank | `dst_row` | — | — |
| `4` | `OP_SFU` | 使用 `SFU_WORDS[0..6]` 与 `SFU_CFG[0..18]` | — | — | — |
| `5` | `OP_COPY` | `[1:0]` src_bank, `[3:2]` dst_bank | `src_row` | `dst_row` | `bytes[18:0]` |
| `6` | `OP_PROFILE_START` | 启动性能与 HBM 计数窗口（仅在未激活时清零并开始） | — | — | — |
| `7` | `OP_PROFILE_STOP` | 停止性能与 HBM 计数窗口并锁存 `end_tick` | — | — | — |

> **`OP_FEED` 合法性约束（`valid_feed`）**：`a_bank != b_bank`、`1 <= steps <= 4096`、`a_row + steps <= 4096`、`b_stride <= 4096`、`b_row + (steps-1)*b_stride < 4096`；若 `mode == 6`，额外要求 `steps <= 256` 且 `{last, first, acc} == 3'b110`。

### 4.4 `SFU_CFG[0..17]` 索引对照（`offset 0x30..0x41`）
| 索引 | 信号名 | 索引 | 信号名 | 索引 | 信号名 |
|---:|---|---:|---|---:|---|
| `0` | `cfg_gamma_line` | `6` | `cfg_vec_scale_fp16` | `12` | `cfg_vec_transpose` |
| `1` | `cfg_beta_line` | `7` | `cfg_vec_m` | `13` | `cfg_rope_rows` |
| `2` | `cfg_scale_fp16` | `8` | `cfg_vec_k` | `14` | `cfg_rope_dim` |
| `3` | `cfg_causal` | `9` | `cfg_vec_imm` | `15` | `cfg_rope_pos` |
| `4` | `cfg_vec_src1_line` | `10` | `cfg_vec_src0_offset` | `16` | `cfg_rope_sin_line` |
| `5` | `cfg_vec_opcode` | `11` | `cfg_vec_dst_offset` | `17` | `cfg_rope_cos_line` |

---

## 5. `OP_SFU` 209-bit 指令编码（`system_top`）

209-bit `command` 关键字段定义在 [src/common/accel_defs.vh](../src/common/accel_defs.vh)：
- `[31:0]` `GC_SEQ`、`[63:32]` `GC_RS1`（基址/偏移）、`[95:64]` `GC_RS2`（尺寸/形状）、`[102:96]` **`GC_OP`（7-bit 操作码）**、`[173:171]` `GC_FUNCT3`。

常用 `GC_OP` 操作码一览（以下大多数专用算子完成后触发 `EVENTS[12] store_done`，错误触发 `EVENTS[13] store_reject`；仅 `0x34` SiLU 与常规 `sfu_nice`/`vec_engine` 触发 `EVENTS[9] done` / `EVENTS[10] format_error`）：

| `GC_OP` | 功能 | 目标子模块 |
|---:|---|---|
| `0x69` / `0x6a` | 原生 W8A8 **GEMM** / **GEMV**（16 路权重口并行） | `gemm_engine` |
| `0x64` / `0x63` | Decode Attention **QK** / **PV** 流式计算（Mode 6） | `decode_panel` + `gemm_engine` |
| `0x78` / `0x6f` / `0x6e` | 线性投影定序器（单权重 / 双权重 / 4-slot 双缓冲） | `projection_seq` |
| `0x77` / `0x65` | FP16 **Softmax**（标准 / 扩展 shape） | `sfu_vector` |
| `0x75` / `0x74` | FP16 **RoPE** / **RMSNorm** | `sfu_vector` |
| `0x34` / `0x76` | FP16 **SiLU** / **SwiGLU**（门控乘） | `sfu_vector` |
| `0x67` / `0x68` | 预武装后台 **Softmax** / **RoPE**（仅限 Bank D，随下次物理 MAC 启动） | `sfu_vector` |
| `0x7c` / `0x73` | 按行动态 **W8A8 量化**（普通 / 直连操作数） | `quant_write_queue` |
| `0x7d` / `0x66` / `0x62` | **反量化**（Tile 写回 / 原生向量 / 复用上次单行 scale） | `dequant_store` / `native_dequant` |
| `0x79` / `0x6d` | 整行 FP16 **向量加** / **向量乘** | `vpu_line_request` |
| `0x7b` / `0x7a` | **32×32 面板转置** / **TE 结果按行写回** | `tile_transpose` / `dequant_store` |
| `0x71` / `0x72` | 带 HBM Pitch 的 **2D 行 Load / Store** | `dma_store_rows` |
| `0x36` / `0x37` | 通用 VEC 算子 / 传统标量 Format 引擎 | `sfu_nice` / `vec_engine` |
| `0x30`–`0x33`, `0x35` | 已废弃旧码（发射即报错 `format_error` + `store_reject`） | — |

---

## 6. 地址空间、并发规则与验证要点

### 6.1 HBM 地址空间与 `hbm_axi_pair` 映射（默认开启 `HBM_STACK0_4G`）
- **DMA 合法地址范围**：`[0x0000_0000, 0x8000_0000)` 和 `[0x8400_0000, 0x1_0000_0000)`；区间 `[0x8000_0000, 0x8400_0000)` 为保留空洞，DMA 触及即触发 `cmd_reject`。
- **512-bit → 双 256-bit 地址置换**：`hbm_axi_pair` 将内部 32-bit 逻辑地址拆成 `half=0`（低 256b）和 `half=1`（高 256b），外部 AXI 地址为：
  ```
  m_addr[half] = { addr[30], addr[31], addr[29], half, addr[28:1] }
  ```
  > **UVM 内存模型注意**：该映射本质是把 64 B 逻辑行对半拆到偶数/奇数两个 HBM 伪通道（`half` 选通道、`addr[28:1]` 将通道内字节偏移折半为 32 B 步进）。Testbench 的共享 HBM 内存模型须按此规则还原逻辑地址，或将成对端口统一映射到同一块 4 GiB 物理空间中。

### 6.2 引擎互斥与合法并发场景
默认情况下，DMA/Copy 与计算引擎（TE/SFU/VPU）互斥；以下 **4 类显式重叠并发** 是设计允许且应重点验证的场景：
1. **投影 + C 写回并发（`concurrent_save`）**：Lane 2 正在把 Bank C 某段写回 HBM 时，允许启动 `projection_command` 写入 Bank C 中**不重叠**的新区域。
2. **直连量化 + KV Scale 预取并发（`concurrent_scale`）**：Lane 3 向 Bank C 加载 Scale 时，允许并发执行 `0x73` 量化（源/目的不在 Bank C，且 gamma 行不与待加载区域重叠）。
3. **权重提前预取（`start_weights_early`）**：Lane 0 正在向 Bank A Row 0 加载激活时，允许提前发 `projection_command` 启动权重预取（硬件内部确保 `dma_busy[0]` 清零后才开始读 Bank A）。
4. **Bank D 后台 SFU 并发（`armed`）**：`0x67`/`0x68` 预武装在 Bank D，下一条单权重投影启动后自动并发运行（期间其余引擎不得访问 Bank D）。

### 6.3 关键验证检查项（供 Testplan 参考）
- **复位与 GSR**：`rst_n` 持续时间 > 100 ns，释放后各 CSR 复位值、就绪标志、计数器全零。
- **CSR 与异常边界**：非法地址、`wmask != 4'hf` 写 Dispatch、非法 `OP_FEED` 参数、W1C 同拍并发置位与清除、`csr_rsp_ready` 随机反压。
- **数据通路与精度**：16 路 `m_g[15:0]` 不同步延迟/反压/错误 `rresp`；`hbm_axi_pair` 双口不同步 `rvalid`/`wready`/`bvalid` 与错误合并；`sram_fabric` 同行写后读前递；INT4/INT8/W8A8 bit-exact 比对与 FP16/Mode 6/SFU 数值误差校验。
- **性能计数与邮箱**：`OP_PROFILE_START/STOP` 窗口内 5 组周期计数、22 路 `HBM_ACCEPT` 计数与 `HBM_OVERFLOW` 溢出、以及 `icb_hbm_bridge` 缓存命中/写失效逻辑。
