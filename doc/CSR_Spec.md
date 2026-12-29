# TileMC CSR 详细规格文档（`csr_ctrl`）

本文档完整描述 [`accel_top`](../src/top/accel_top.sv) 中 CSR 控制模块 [`csr_ctrl`](../src/top/csr_ctrl.sv)（参数 `ROW_BITS = 12`）的总线协议、地址空间、全部 75 个寄存器位段、`DISPATCH` 操作码（`1..7`）、`OP_SFU` 的 209-bit 指令与全部 `GC_OP` 操作码，以及错误与复位规则。

---

## 1. 接口与总线协议

### 1.1 顶层端口清单
| 信号名 | 位宽 | 方向（相对 DUT） | 说明 |
|---|---:|---|---|
| `clk` | 1 | Input | 核心时钟（当前 TB 周期 20 ns） |
| `rst_n` | 1 | Input | 低电平有效复位；低电平须保持 **> 100 ns**（建议 `>= 200 ns` 覆盖 `glbl.GSR`） |
| `csr_cmd_valid` | 1 | Input | ICB 请求有效；等待 `csr_cmd_ready` 期间保持高且载荷不变 |
| `csr_cmd_ready` | 1 | Output | DUT 可接收请求；`csr_cmd_valid && csr_cmd_ready` 为请求握手 |
| `csr_cmd_read` | 1 | Input | 读写方向：`1` = 读，`0` = 写 |
| `csr_cmd_addr` | 32 | Input | 32 位字节地址 |
| `csr_cmd_wdata` | 32 | Input | 32 位写数据（仅 `csr_cmd_read = 0` 时有效） |
| `csr_cmd_wmask` | 4 | Input | 字节写掩码，`wmask[b]` 控制字节 `b`（`[8b+7 : 8b]`），`1` 允许写，`0` 保持原值 |
| `csr_rsp_valid` | 1 | Output | ICB 响应有效；等待 `csr_rsp_ready` 期间保持高且载荷不变 |
| `csr_rsp_ready` | 1 | Input | 主设备可接收响应；`csr_rsp_valid && csr_rsp_ready` 为响应握手 |
| `csr_rsp_err` | 1 | Output | 响应错误标志：`0` = 成功，`1` = 非法访问 |
| `csr_rsp_rdata` | 32 | Output | 读回数据（写操作或非法读时为 `0`） |
| `host_request` | 32 | Input | 外部主机 → CPU 邮箱输入，直连 CSR `0x05`（无内部锁存） |
| `cpu_mailbox` | 32 | Output | CPU → 外部主机邮箱输出，直连 CSR `0x04` |

### 1.2 地址窗口与译码规则
| 规则项 | 定义 / 表达式 | 说明 |
|---|---|---|
| 基址（`BASE`） | `32'h1000_0000` | CSR 外设基地址 |
| 窗口范围 | `0x1000_0000`–`0x1000_03FF` | 总计 1 KB，256 个 32-bit 字槽位（75 已定义 + 181 空洞） |
| 字偏移（`offset`） | `csr_cmd_addr[9:2]` | 范围 `8'h00`–`8'hFF`；字节地址 = `0x1000_0000 + (offset << 2)` |
| 命中条件（`select_addr`） | `addr[31:10] == 22'h040000 && addr[1:0] == 2'b00` | 必须在 1 KB 窗口内且 4 字节对齐，否则报 `csr_rsp_err = 1` |

### 1.3 握手时序、响应延迟与 `wmask` 规则
| 规则类别 | 场景 / 对象 | 行为与约束 |
|---|---|---|
| Single-Outstanding | `csr_cmd_ready` | `csr_cmd_ready = !csr_rsp_valid && (pending_op == 0)`；上笔未完成前拒绝新请求 |
| 响应延迟 | 普通读写 / 全部非法访问 | 从请求握手到 `csr_rsp_valid = 1` 固定 **1 拍** |
| 响应延迟 | 合法 `DISPATCH`（下游空闲） | 握手拍锁存 `pending_op`，下拍 `dispatch_done` 置 `rsp_valid`，最小 **2 拍** |
| 响应延迟 | 合法 `DISPATCH`（下游忙） | 保持 `pending_op != 0` 与 `cmd_ready = 0` 阻塞，直到 `dispatch_done`（**`>= 3` 拍**） |
| 响应反压 | `rsp_valid && !rsp_ready` | 保持 `rsp_valid`、`rsp_err`、`rsp_rdata` 稳定且 `cmd_ready = 0`，直至 `rsp_ready = 1` |
| 字节掩码 `wmask` | 普通 `RW` 寄存器 | 按 4 位展开为 32 位 `byte_mask`：`reg <= (reg & ~byte_mask) \| (wdata & byte_mask)` |
| 字节掩码 `wmask` | `EVENTS`（`RW1C`） | `clear_events = wdata & byte_mask`，仅清除对应字节使能且写 `1` 的位 |
| 字节掩码 `wmask` | `DISPATCH`（`WO`） | **强制要求 `wmask == 4'hf`**，局部写（`4'h0`–`4'he`）直接报 `csr_rsp_err = 1` |

### 1.4 `csr_rsp_err = 1` 全部触发条件汇总
以下 **9 种**情况均在 1 拍后返回 `csr_rsp_valid = 1`、`csr_rsp_err = 1`、`csr_rsp_rdata = 32'h0`，且**不修改任何寄存器、不启动任何引擎**：

| 序号 | 触发条件 | 涉及方向 / 寄存器 | 备注 |
|---:|---|---|---|
| 1 | 地址超出 `0x1000_0000`–`0x1000_03FF` | 读 / 写 | `select_addr = 0` |
| 2 | 地址未 4 字节对齐（`addr[1:0] != 2'b00`） | 读 / 写 | `select_addr = 0` |
| 3 | 读未映射空洞偏移 | 读 | `valid_read = 0` |
| 4 | 写未映射空洞偏移 | 写 | `valid_write = 0` |
| 5 | 写只读（`RO`）寄存器 | 写 | `valid_write = 0` |
| 6 | 读只写（`WO`）寄存器 `DISPATCH`（`0x03`） | 读 | `valid_read = 0` |
| 7 | 写 `DISPATCH` 时 `wmask != 4'hf`（`4'h0`–`4'he`） | 写 `0x03` | `dispatch = 0` |
| 8 | 写 `DISPATCH` 时 `wdata[31:3] != 0` 或 `wdata[2:0] == 0` | 写 `0x03` | `valid_op = 0` |
| 9 | 写 `DISPATCH = OP_FEED (2)` 但不满足 `valid_feed` | 写 `0x03` | `valid_op = 0` |

> `OP_DMA`、`OP_STORE`、`OP_COPY`、`OP_SFU` 的参数错误不在 `csr_ctrl` 报 `csr_rsp_err`，而由下游引擎通过 `EVENTS` 对应错误位上报。

---

## 2. 寄存器地址映射总览

### 2.1 已定义寄存器总表（75 个）
| 字节地址 | 字偏移 `offset` | 名称 | 数量 | 权限 | 复位值 | 清零 / 更新方式 | 说明 |
|---|---|---|---:|---|---:|---|---|
| `0x1000_0000` | `0x00` | `VERSION_ID` | 1 | RO | `0x5535_3001` | 常量 | 硬件版本标识（ASCII `"U50\x01"`） |
| `0x1000_0004` | `0x01` | `STATUS` | 1 | RO | `0x0000_1C00` | 硬件驱动；`dma_fault` 仅复位清 | 引擎忙/就绪/故障状态 |
| `0x1000_0008` | `0x02` | `EVENTS` | 1 | RW1C | `0x0000_0000` | 写 1 清零 / 同步复位 | 完成与异常事件锁存 |
| `0x1000_000C` | `0x03` | `DISPATCH` | 1 | WO | — | 下游接受自动清 `pending_op` / 同步复位 | 命令发射口（仅 `wmask=4'hf`，值 `1..7`） |
| `0x1000_0010` | `0x04` | `CPU_MAILBOX` | 1 | RW | `0x0000_0000` | 软件写 / 同步复位 | 直连顶层输出 `cpu_mailbox[31:0]` |
| `0x1000_0014` | `0x05` | `HOST_REQUEST` | 1 | RO | 引脚值 | 直通输入引脚（无锁存） | 实时反映顶层输入 `host_request[31:0]` |
| `0x1000_0018` | `0x06` | `SRAM_ROWS` | 1 | RO | `4096` (`0x1000`) | 常量 | 单 Bank SRAM 行数（`1 << ROW_BITS`） |
| `0x1000_0040`–`0x1000_004C` | `0x10`–`0x13` | `ARGS[0..3]` | 4 | RW | `0` | 软件写 / 同步复位 | `OP_DMA`/`OP_FEED`/`OP_STORE`/`OP_COPY` 参数 |
| `0x1000_0080`–`0x1000_0098` | `0x20`–`0x26` | `SFU_WORDS[0..6]` | 7 | RW | `0` | 软件写 / 同步复位 | 拼装 209-bit `OP_SFU` 指令 `command` |
| `0x1000_00C0`–`0x1000_0104` | `0x30`–`0x41` | `SFU_CFG[0..17]` | 18 | RW | `0` | 软件写 / 同步复位 | 18 个 16-bit SFU/VPU 配置（读回 32 位） |
| `0x1000_0108` | `0x42` | `SFU_ACC_CFG` | 1 | RW | `0` | 软件写 / 同步复位 | `sfu_cfg[18]`：精度开关（读回 32 位） |
| `0x1000_0140`–`0x1000_0164` | `0x50`–`0x59` | `PROFILE_CNT[0..9]` | 10 | RO | `0` | `OP_PROFILE_START` / 同步复位 | 5 组 48-bit 周期计数（低 32 / 高 16） |
| `0x1000_0180`–`0x1000_01D4` | `0x60`–`0x75` | `HBM_ACCEPT[0..21]` | 22 | RO | `0` | `OP_PROFILE_START` / 同步复位 | 22 路 256-bit HBM 读握手拍数 |
| `0x1000_01D8`–`0x1000_01E4` | `0x76`–`0x79` | `TICK_WINDOW` | 4 | RO | `0` | `OP_PROFILE_START`/`STOP` / 异步复位 | 64-bit `begin_tick` 与 `end_tick` |
| `0x1000_01E8` | `0x7A` | `HBM_OVERFLOW` | 1 | RO | `0` | `OP_PROFILE_START` / 同步复位 | 22 路 `HBM_ACCEPT` 计数器溢出标志 |
| `0x1000_01EC` | `0x7B` | `HBM_MAGIC` | 1 | RO | `0x4832_3536` | 常量 | HBM 统计块魔数（ASCII `"H256"`） |

### 2.2 未映射空洞区间（181 个偏移，读写均返回 `csr_rsp_err = 1`）
| 字偏移区间 | 字节地址区间 | 槽位数 | 所在位置 |
|---|---|---:|---|
| `0x07`–`0x0F` | `0x1000_001C`–`0x1000_003C` | 9 | `SRAM_ROWS` 与 `ARGS` 之间 |
| `0x14`–`0x1F` | `0x1000_0050`–`0x1000_007C` | 12 | `ARGS` 与 `SFU_WORDS` 之间 |
| `0x27`–`0x2F` | `0x1000_009C`–`0x1000_00BC` | 9 | `SFU_WORDS` 与 `SFU_CFG` 之间 |
| `0x43`–`0x4F` | `0x1000_010C`–`0x1000_013C` | 13 | `SFU_ACC_CFG` 与 `PROFILE_CNT` 之间 |
| `0x5A`–`0x5F` | `0x1000_0168`–`0x1000_017C` | 6 | `PROFILE_CNT` 与 `HBM_ACCEPT` 之间 |
| `0x7C`–`0xFF` | `0x1000_01F0`–`0x1000_03FC` | 132 | `HBM_MAGIC` 至窗口末尾 |

---

## 3. 逐寄存器详细位段说明

### 3.1 `VERSION_ID`（`0x00`）与 `SRAM_ROWS`（`0x06`）
| 寄存器 | 字节地址 / `offset` | 位段 | 权限 | 固定值 | 说明 |
|---|---|---|---|---:|---|
| `VERSION_ID` | `0x1000_0000` / `0x00` | `[31:0]` | RO | `32'h5535_3001` | 硬件版本标识（ASCII `"U50\x01"`） |
| `SRAM_ROWS` | `0x1000_0018` / `0x06` | `[31:0]` | RO | `32'd4096` (`0x1000`) | 单 Bank SRAM 行数（`1 << ROW_BITS`，每行 64 B） |

### 3.2 `STATUS`（`offset = 0x01`，`0x1000_0004`，RO，复位值 `0x0000_1C00`）
| 位段 | 名称 | 复位值 | 说明 |
|---|---|---:|---|
| `[31:14]` | 保留 | `0` | 恒读为 `0` |
| `[13]` | `profile_active` | `0` | `1` 表示性能/HBM 统计窗口运行中 |
| `[12]` | `copy_ready` | `1` | `1` 表示片上 `OP_COPY` 引擎空闲 |
| `[11]` | `store_ready` | `1` | `1` 表示 `OP_STORE` 及各类专用算子通路空闲 |
| `[10]` | `sfu_issue_ready` | `1` | `1` 表示 `OP_SFU` 通路可发射新指令 |
| `[9]` | `feed_valid` | `0` | `1` 表示 `OP_FEED` 正在向 TE 步进喂数 |
| `[8]` | `busy` | `0` | `1` 表示 `0x34` SiLU 或 `vec_engine` 忙 |
| `[7:4]` | `dma_fault[3:0]` | `0` | 4 路 DMA 粘滞故障（`[4]=A, [5]=B, [6]=C, [7]=KV`），**仅复位清零** |
| `[3:0]` | `dma_busy[3:0]` | `0` | 4 路 DMA 忙标志（`[0]=A, [1]=B, [2]=C, [3]=KV`） |

### 3.3 `EVENTS`（`offset = 0x02`，`0x1000_0008`，RW1C，复位值 `0x0000_0000`）

**行为规则**：
| 机制 | 硬件公式 / 条件 | 行为说明 |
|---|---|---|
| 每拍更新 | `events <= (events & ~clear_events) \| new_events` | 新事件与 W1C 清除同拍冲突时，**新事件优先保留为 `1`** |
| RW1C 清零 | `clear_events = wdata & byte_mask` | 写 `1` 且 `wmask` 使能的位清零；写 `0` 或被 `wmask` 屏蔽的位保持；软件不可写 `1` 置位 |
| `tile_valid` 消重 | `new_events[8] = (tile_seen \|\| tile_valid) && !tile_seen` | `tile_valid` 首次拉高时置位 `EVENTS[8]` 并锁存 `tile_seen <= 1` 避免电平重复上报；直到下次启动 `first=1`（`ARGS[0][9]=1`）的 `OP_FEED` 才清零 `tile_seen` |

**位段定义**：
| 位段 | 名称 | 触发源说明 |
|---|---|---|
| `[31:16]` | 保留 | 恒读为 `0` |
| `[15]` | `copy_error` | `OP_COPY` 参数非法（`bytes == 0`、越界或同 Bank 重叠） |
| `[14]` | `copy_done` | `OP_COPY` 片上拷贝完成 |
| `[13]` | `store_reject` | `OP_STORE` 越界，或专用 `OP_SFU` 算子（GEMM/Attention/SFU/VPU/2D DMA/投影/废弃码等）拒绝或出错 |
| `[12]` | `store_done` | `OP_STORE` 及除 `0x34` / `vec_engine` 外的专用 `OP_SFU` 算子统一完成 |
| `[11]` | `cmd_reject` | `OP_DMA` 参数非法、命中 HBM 空洞、越过 4 GiB 或目标通道已 `dma_fault` |
| `[10]` | `format_error` | `sfu_vector` 参数拒绝、`vec_engine` 格式错或发射废弃 `GC_OP`（`0x30`–`0x33`, `0x35`） |
| `[9]` | `done` | `0x34` SiLU 或 `vec_engine`（`0x36`/`0x37`）完成 |
| `[8]` | `tile_valid` | Tensor Engine 矩阵块提交完成（经 `tile_seen` 消重） |
| `[7:4]` | `dma_error[3:0]` | 4 路 DMA 传输错误（DataMover 非 `8'h80` 状态或 AXI 错误/坏 `rlast`） |
| `[3:0]` | `dma_done[3:0]` | 4 路 DMA 完成（`[0]=A, [1]=B, [2]=C, [3]=KV`） |

### 3.4 `DISPATCH`（`offset = 0x03`，`0x1000_000C`，WO）
| 位段 | 权限 | 合法要求 | 说明 |
|---|---|---|---|
| `[31:3]` | WO | 必须全为 `0` | 任意位为 `1` 均报 `csr_rsp_err = 1` |
| `[2:0]` | WO | `1..7` 且 `wmask == 4'hf` | 命令 opcode（见第 4 节）；写 `0` 或局部 `wmask` 报 `csr_rsp_err = 1` |

### 3.5 双向邮箱：`CPU_MAILBOX`（`0x04`）与 `HOST_REQUEST`（`0x05`）
| 寄存器 | 字节地址 / `offset` | 方向 | 权限 | 复位值 | 锁存与时序特性 |
|---|---|---|---|---:|---|
| `CPU_MAILBOX` | `0x1000_0010` / `0x04` | CPU → Host | RW | `0` | 内部 32 位寄存器，支持字节写掩码；请求握手拍 NBA 更新，下拍同步反映到顶层输出 `cpu_mailbox[31:0]` |
| `HOST_REQUEST` | `0x1000_0014` / `0x05` | Host → CPU | RO | 引脚值 | 无内部触发器；读请求握手拍实时采样顶层输入 `host_request[31:0]` 并打入 `csr_rsp_rdata` |

### 3.6 `ARGS[0..3]`（`0x10`–`0x13`）与 `SFU_WORDS[0..6]`（`0x20`–`0x26`）
| 寄存器组 | 字节地址 / `offset` | 数量 | 权限 | 复位值 | 说明 |
|---|---|---:|---|---:|---|
| `ARGS[0..3]` | `0x1000_0040`–`0x1000_004C` / `0x10`–`0x13` | 4 | RW | `0` | 支持字节写掩码；按 `DISPATCH` opcode 复用（见第 4 节） |
| `SFU_WORDS[0..6]` | `0x1000_0080`–`0x1000_0098` / `0x20`–`0x26` | 7 | RW | `0` | 支持字节写掩码；小端拼装 209-bit `command`（`words[6][31:17]` 未接硬件但读回完整 32 位，见第 5.1 节） |

### 3.7 `SFU_CFG[0..17]` 与 `SFU_ACC_CFG`（`offset = 0x30`–`0x42`，`0x1000_00C0`–`0x1000_0108`，RW，复位 `0`）
RTL 内部均为完整 32 位寄存器（支持字节写掩码、读回完整 32 位），硬件消费各寄存器的低 16 位（`SFU_ACC_CFG` 消费低 2 位）：

| 字节地址 | `offset` | 寄存器名 | 硬件信号名 | 有效位 | 典型用途 |
|---|---|---|---|---|---|
| `0x1000_00C0` | `0x30` | `SFU_CFG[0]` | `cfg_gamma_line` | `[15:0]` | RMSNorm `gamma` 行 / GEMM Bank C 基行 / 量化与反量化 scale 或目的行 |
| `0x1000_00C4` | `0x31` | `SFU_CFG[1]` | `cfg_beta_line` | `[15:0]` | `beta` / 反量化元素数 / 投影辅助行 |
| `0x1000_00C8` | `0x32` | `SFU_CFG[2]` | `cfg_scale_fp16` | `[15:0]` | Softmax / SFU FP16 缩放因子 |
| `0x1000_00CC` | `0x33` | `SFU_CFG[3]` | `cfg_causal` | `[15:0]` | 因果 Mask 配置 |
| `0x1000_00D0` | `0x34` | `SFU_CFG[4]` | `cfg_vec_src1_line` | `[15:0]` | 向量算子 `src1` 行号 |
| `0x1000_00D4` | `0x35` | `SFU_CFG[5]` | `cfg_vec_opcode` | `[15:0]` | 通用向量算子子操作码 |
| `0x1000_00D8` | `0x36` | `SFU_CFG[6]` | `cfg_vec_scale_fp16` | `[15:0]` | 向量算子 FP16 scale |
| `0x1000_00DC` | `0x37` | `SFU_CFG[7]` | `cfg_vec_m` | `[15:0]` | 向量 M 维 / 2D DMA 行数 |
| `0x1000_00E0` | `0x38` | `SFU_CFG[8]` | `cfg_vec_k` | `[15:0]` | 向量 K 维 / 投影输出行 / 2D DMA HBM pitch |
| `0x1000_00E4` | `0x39` | `SFU_CFG[9]` | `cfg_vec_imm` | `[15:0]` | 向量立即数 |
| `0x1000_00E8` | `0x3A` | `SFU_CFG[10]` | `cfg_vec_src0_offset` | `[15:0]` | 向量 `src0` 偏移 |
| `0x1000_00EC` | `0x3B` | `SFU_CFG[11]` | `cfg_vec_dst_offset` | `[15:0]` | 向量 `dst` 偏移 |
| `0x1000_00F0` | `0x3C` | `SFU_CFG[12]` | `cfg_vec_transpose` | `[15:0]` | 向量转置配置 |
| `0x1000_00F4` | `0x3D` | `SFU_CFG[13]` | `cfg_rope_rows` | `[15:0]` | RoPE 行数 |
| `0x1000_00F8` | `0x3E` | `SFU_CFG[14]` | `cfg_rope_dim` | `[15:0]` | RoPE 维度 |
| `0x1000_00FC` | `0x3F` | `SFU_CFG[15]` | `cfg_rope_pos` | `[15:0]` | RoPE 位置索引 |
| `0x1000_0100` | `0x40` | `SFU_CFG[16]` | `cfg_rope_sin_line` | `[15:0]` | RoPE `sin` 表 SRAM 行号 |
| `0x1000_0104` | `0x41` | `SFU_CFG[17]` | `cfg_rope_cos_line` | `[15:0]` | RoPE `cos` 表 SRAM 行号 |
| `0x1000_0108` | `0x42` | `SFU_ACC_CFG` | `cfg_rms_accurate`, `cfg_lut_accurate` | `[1:0]` | `[0]=cfg_rms_accurate`，`[1]=cfg_lut_accurate` |

### 3.8 性能周期计数器 `PROFILE_CNT[0..9]`（`offset = 0x50`–`0x59`，RO，复位 `0`）
每组 48-bit 计数器占 2 个寄存器（偶数偏移 `[31:0]`，奇数偏移 `{16'b0, [47:32]}`，高 16 位恒为 `0`）：

| 字节地址（低 / 高） | `offset`（低 / 高） | 名称 | 递增条件（`profile_active == 1 && !profile_stop` 时每拍 +1） |
|---|---|---|---|
| `0x1000_0140` / `0x1000_0144` | `0x50` / `0x51` | `PROFILE_CYCLES` | 窗口内每个时钟周期（总周期） |
| `0x1000_0148` / `0x1000_014C` | `0x52` / `0x53` | `PROFILE_TE_CYCLES` | 原生 GEMM/TE 喂数有效（`g_feed`） |
| `0x1000_0150` / `0x1000_0154` | `0x54` / `0x55` | `PROFILE_DMA_CYCLES` | `(\|dma_busy) \|\| (\|g_rready) \|\| (\|g_arvalid)` |
| `0x1000_0158` / `0x1000_015C` | `0x56` / `0x57` | `PROFILE_SFU_CYCLES` | `sfu_vector` 活跃（`!unit_ready`） |
| `0x1000_0160` / `0x1000_0164` | `0x58` / `0x59` | `PROFILE_VPU_CYCLES` | 反量化/量化/转置/向量加乘/`vec_engine`/SwiGLU 任一活跃 |

### 3.9 HBM 带宽与时间戳寄存器（`offset = 0x60`–`0x7B`，RO）
| 字节地址 | `offset` | 名称 | 有效位 | 计数 / 行为说明 |
|---|---|---|---|---|
| `0x1000_0180`–`0x1000_01BC` | `0x60`–`0x6F` | `HBM_ACCEPT[0..15]` | `[31:0]` | `m_g[0]`–`m_g[15]` 权重读通道 256-bit `rvalid && rready` 拍数 |
| `0x1000_01C0` / `0x1000_01C4` | `0x70` / `0x71` | `HBM_ACCEPT[16..17]` | `[31:0]` | DMA A 双 256-bit 读通道 `m_a0` / `m_a1` 握手拍数 |
| `0x1000_01C8` / `0x1000_01CC` | `0x72` / `0x73` | `HBM_ACCEPT[18..19]` | `[31:0]` | DMA B 双 256-bit 读通道 `m_b0` / `m_b1` 握手拍数 |
| `0x1000_01D0` / `0x1000_01D4` | `0x74` / `0x75` | `HBM_ACCEPT[20..21]` | `[31:0]` | DMA KV 双 256-bit 读通道 `m_kv0` / `m_kv1` 握手拍数 |
| `0x1000_01D8` / `0x1000_01DC` | `0x76` / `0x77` | `BEGIN_TICK_LO` / `HI` | `[31:0]` | 窗口启动拍锁存 `ticks + 1`（64-bit，异步复位清零） |
| `0x1000_01E0` / `0x1000_01E4` | `0x78` / `0x79` | `END_TICK_LO` / `HI` | `[31:0]` | 窗口停止拍锁存 `ticks`（64-bit，异步复位清零） |
| `0x1000_01E8` | `0x7A` | `HBM_OVERFLOW` | `[21:0]` | 对应 22 路 `HBM_ACCEPT` 溢出标志（计满 `32'hffff_ffff` 再 +1 置位）；`[31:22]` 恒 `0` |
| `0x1000_01EC` | `0x7B` | `HBM_MAGIC` | `[31:0]` | 固定魔数 `32'h4832_3536`（ASCII `"H256"`） |

---

## 4. `DISPATCH` Opcode（`1..7`）详解与 `ARGS[0..3]` 编码

### 4.1 7 个操作码流控与事件总表
| Opcode | 名称 | 下游接受条件（`dispatch_done`） | 完成事件 | 拒绝 / 错误上报 |
|---:|---|---|---|---|
| `1` | `OP_DMA` | `cmd_valid && cmd_ready` | `EVENTS[3:0]` `dma_done[lane]` | `EVENTS[11]` `cmd_reject` / `EVENTS[7:4]` `dma_error` |
| `2` | `OP_FEED` | `!feed_valid`（发射拍先验 `valid_feed`） | `EVENTS[8]` `tile_valid`（消重） | `csr_rsp_err = 1`（发射拍直接拒绝） |
| `3` | `OP_STORE` | `store_ready && !feed_valid` | `EVENTS[12]` `store_done` | `EVENTS[13]` `store_reject` |
| `4` | `OP_SFU` | `sfu_issue_ready && !feed_valid` | `EVENTS[12]` `store_done` 或 `EVENTS[9]` `done` | `EVENTS[13]` `store_reject` / `EVENTS[10]` `format_error` |
| `5` | `OP_COPY` | `copy_valid && copy_ready` | `EVENTS[14]` `copy_done` | `EVENTS[15]` `copy_error` |
| `6` | `OP_PROFILE_START` | 立即（无阻塞） | 无（`STATUS[13]` 置 `1`） | 无 |
| `7` | `OP_PROFILE_STOP` | 立即（无阻塞） | 无（`STATUS[13]` 清 `0`） | 无 |

### 4.2 `OP_DMA`（`opcode = 1`）

**参数编码**：
| 寄存器 | 位段 | 字段 | 说明 |
|---|---|---|---|
| `ARGS[0]` | `[1:0]` | `cmd_lane` | `0`=A（仅 Load）、`1`=B（仅 Load）、`2`=C（仅 Store）、`3`=KV（Load/Store） |
| `ARGS[0]` | `[3:2]` | `cmd_bank` | SRAM Bank（`0=A, 1=B, 2=C, 3=D`） |
| `ARGS[0]` | `[4]` | `cmd_load` | `1` = HBM → SRAM（Load）；`0` = SRAM → HBM（Store） |
| `ARGS[0]` | `[19:8]` | `cmd_row` | SRAM 起始行号（`0..4095`） |
| `ARGS[1]` | `[31:0]` | `cmd_addr[31:0]` | 64-bit HBM 起始地址低 32 位（须 64 B 对齐，`[5:0] == 0`） |
| `ARGS[2]` | `[31:0]` | `cmd_addr[63:32]` | 64-bit HBM 起始地址高 32 位 |
| `ARGS[3]` | `[22:0]` | `cmd_bytes` | 传输字节数（`> 0`，支持非 64 B 整行尾部） |

**触发 `cmd_reject`（`EVENTS[11]`，不发 AXI）的条件**：
| 序号 | 违例类型 | 判定条件 |
|---:|---|---|
| 1 | 零长度 | `cmd_bytes == 0` |
| 2 | HBM 地址未对齐 | `cmd_addr[5:0] != 0`（未 64 B 对齐） |
| 3 | HBM 地址越界或命中空洞 | `cmd_addr + cmd_bytes > 0x1_0000_0000` 或触及保留空洞 `[0x8000_0000, 0x8400_0000)` |
| 4 | SRAM 越界 | `cmd_row + ceil(cmd_bytes / 64) > 4096` |
| 5 | 通道方向非法 | `(cmd_lane < 2 && !cmd_load) \|\| (cmd_lane == 2 && cmd_load)` |
| 6 | 通道已故障 | `dma_fault[cmd_lane] == 1` |

### 4.3 `OP_FEED`（`opcode = 2`）

**参数编码**：
| 寄存器 | 位段 | 字段 | 说明 |
|---|---|---|---|
| `ARGS[0]` | `[1:0]` | `a_bank` | 操作数 A 所在 Bank（不能等于 `b_bank`） |
| `ARGS[0]` | `[3:2]` | `b_bank` | 操作数 B 所在 Bank |
| `ARGS[0]` | `[7:4]` | `mode` | 精度模式（见下表） |
| `ARGS[0]` | `[8]` | `accumulate` | `1` = 累加到已有结果；`0` = 清零累加 |
| `ARGS[0]` | `[9]` | `first` | 首拍标志；`1` 时清零 `tile_seen` 以允许新 tile 上报 `EVENTS[8]` |
| `ARGS[0]` | `[10]` | `last` | 末拍标志；步进至最后 1 行时拉高触发矩阵提交 |
| `ARGS[0]` | `[31:16]` | `b_stride - 1` | B 行步进减 1，实际 `b_stride = ARGS[0][31:16] + 1` |
| `ARGS[1]` | `[11:0]` | `a_row` | A 起始行号（每步固定 `+1`） |
| `ARGS[2]` | `[11:0]` | `b_row` | B 起始行号（每步 `+ b_stride`） |
| `ARGS[3]` | `[12:0]` | `steps` | 喂数总步数（行数） |

**8 种 `mode[3:0]` 精度编码**：
| `mode` | A × B 数据类型 | 累加输出格式 | 说明 |
|---:|---|---|---|
| `0` | INT4 × INT4 | INT32 | 每 16-bit 打包 4 组点积 |
| `1` | INT8 × INT8 | INT32 | 每 16-bit 打包 2 组点积 |
| `2` | FP16 × FP16 | FP16（低 16 位） | IEEE 754 binary16 RNE |
| `3` | BF16 × BF16 | FP16（低 16 位） | 尾数规格化到 FP16 |
| `6` | 补偿 FP16 × FP16 | FP16（低 16 位） | FastTwoSum 原子 tile，要求 `steps <= 256` 且 `{last,first,acc}=3'b110` |
| `8` | INT8 × INT4 | INT32 | B 符号扩展至 INT8 |
| `10` | FP16 × INT4 | FP16（低 16 位） | 混合精度 |
| `11` | FP16 × INT8 | FP16（低 16 位） | 混合精度 |

**`valid_feed` 全部约束（任一不满足即在 `DISPATCH` 拍报 `csr_rsp_err = 1`）**：
| 序号 | 约束条件 | 说明 |
|---:|---|---|
| 1 | `a_bank != b_bank` | A/B 操作数不能位于同一 Bank |
| 2 | `1 <= steps <= 4096` | 步数非零且不超单 Bank 行数 |
| 3 | `a_row + steps <= 4096` | Bank A 末行不越界 |
| 4 | `b_stride <= 4096` | 即 `ARGS[0][31:16] <= 4095` |
| 5 | `b_row + (steps - 1) * b_stride < 4096` | Bank B 末行不越界（RTL 中 `b_span` 寄存 1 拍，因写 `ARGS` 后至少隔 1 拍 `rsp_valid`，后续 `DISPATCH` 必见最新值） |
| 6 | 若 `mode == 6`：`steps <= 256 && {last,first,acc} == 3'b110` | Mode 6 仅允许 1..256 行非累加原子 tile |

### 4.4 `OP_STORE`（`opcode = 3`）
| 寄存器 | 位段 | 字段 | 合法范围 | 越界 / 完成行为 |
|---|---|---|---|---|
| `ARGS[0]` | `[1:0]` | `dst_bank` | `0..3` | 连续写回 64 行，完成后置 `EVENTS[12]` `store_done` |
| `ARGS[1]` | `[11:0]` | `dst_row` | `0..4032` | `dst_row > 4032`（`4095 - 63`）立即拒绝并置 `EVENTS[13]` `store_reject` |

### 4.5 `OP_COPY`（`opcode = 5`）

**参数编码**：
| 寄存器 | 位段 | 字段 | 说明 |
|---|---|---|---|
| `ARGS[0]` | `[1:0]` | `copy_src_bank` | 源 SRAM Bank |
| `ARGS[0]` | `[3:2]` | `copy_dst_bank` | 目的 SRAM Bank |
| `ARGS[1]` | `[11:0]` | `copy_src_row` | 源起始行号 |
| `ARGS[2]` | `[11:0]` | `copy_dst_row` | 目的起始行号 |
| `ARGS[3]` | `[18:0]` | `copy_bytes` | 拷贝字节数（行数 `lines = ceil(copy_bytes / 64)`，支持尾掩码） |

**触发 `copy_error`（`EVENTS[15]`）的条件**：
| 序号 | 违例类型 | 判定条件 |
|---:|---|---|
| 1 | 零长度 | `copy_bytes == 0` |
| 2 | 源 / 目的越界 | `copy_src_row + lines > 4096` 或 `copy_dst_row + lines > 4096` |
| 3 | 同 Bank 重叠 | `src_bank == dst_bank && src_row < dst_end && dst_row < src_end` |

### 4.6 `OP_PROFILE_START`（`6`）与 `OP_PROFILE_STOP`（`7`）
| Opcode | 命令 | 当前 `profile_active` | 硬件动作 |
|---:|---|---:|---|
| `6` | `OP_PROFILE_START` | `0`（未激活） | 清零 `PROFILE_CNT[0..9]`、`HBM_ACCEPT[0..21]`、`HBM_OVERFLOW`；锁存 `begin_tick <= ticks + 1`；置 `profile_active <= 1` |
| `6` | `OP_PROFILE_START` | `1`（已激活） | 无动作（不清零，不重锁存 `begin_tick`） |
| `7` | `OP_PROFILE_STOP` | `1`（已激活） | 锁存 `end_tick <= ticks`；清 `profile_active <= 0`（计数器保持当前值供读取） |
| `7` | `OP_PROFILE_STOP` | `0`（未激活） | 无动作（不改写 `end_tick`） |

---

## 5. `OP_SFU`（`opcode = 4`）209-bit 指令与全部 `GC_OP` 操作码

### 5.1 209-bit `command` 与 `SFU_WORDS[0..6]` 位段映射
定义见 [`src/common/accel_defs.vh`](../src/common/accel_defs.vh)：

| `SFU_WORDS` | 字节地址 / `offset` | `command` 位段 | 内部字段映射 |
|---|---|---|---|
| `SFU_WORDS[0]` | `0x1000_0080` / `0x20` | `[31:0]` | `[31:0]` = `GC_SEQ`（序号） |
| `SFU_WORDS[1]` | `0x1000_0084` / `0x21` | `[63:32]` | `[31:0]` = `GC_RS1`（基址/偏移，常用 `{dst[15:0], src[15:0]}`） |
| `SFU_WORDS[2]` | `0x1000_0088` / `0x22` | `[95:64]` | `[31:0]` = `GC_RS2`（形状/尺寸，常用 `{heads/rows[15:0], width/k[15:0]}`） |
| `SFU_WORDS[3]` | `0x1000_008C` / `0x23` | `[127:96]` | `[6:0]` = **`GC_OP`**，`[7]` = `GC_RD`，`[8]` = `GC_WR`，`[24:9]` = `GC_RBASE`，`[31:25]` = `GC_REND[6:0]` |
| `SFU_WORDS[4]` | `0x1000_0090` / `0x24` | `[159:128]` | `[9:0]` = `GC_REND[16:7]`，`[25:10]` = `GC_WBASE`，`[31:26]` = `GC_WEND[5:0]` |
| `SFU_WORDS[5]` | `0x1000_0094` / `0x25` | `[191:160]` | `[10:0]` = `GC_WEND[16:6]`，`[13:11]` = `GC_FUNCT3`，`[15:14]` 保留，`[31:16]` = `GC_R2BASE` |
| `SFU_WORDS[6]` | `0x1000_0098` / `0x26` | `[208:192]` | `[16:0]` = `GC_R2END`（`[31:17]` 未接硬件，读回保持 32 位写入值） |

### 5.2 全部 `GC_OP` 操作码总表（`SFU_WORDS[3][6:0]`）
依据 [`src/top/system_top.sv`](../src/top/system_top.sv) 完整整理：

| `GC_OP` | 分类 | 功能说明 | 目标子模块 | 完成事件 | 拒绝 / 错误事件 |
|---:|---|---|---|---|---|
| `0x69` | 原生矩阵 | W8A8 **GEMM**（16 路权重口并行） | `gemm_engine` | `store_done` (`[12]`) | `store_reject` (`[13]`) |
| `0x6a` | 原生矩阵 | W8A8 **GEMV**（激活广播、支持 `repeat_m1`） | `gemm_engine` | `store_done` (`[12]`) | `store_reject` (`[13]`) |
| `0x64` | Attention | Decode Attention **QK** 流式计算（Mode 6） | `decode_panel` + `gemm_engine` | `store_done` (`[12]`) | `store_reject` (`[13]`) |
| `0x63` | Attention | Decode Attention **PV** 流式计算（Mode 6） | `decode_panel` + `gemm_engine` | `store_done` (`[12]`) | `store_reject` (`[13]`) |
| `0x78` | 投影定序 | 线性投影定序器（单权重） | `projection_seq` | `store_done` (`[12]`) | `store_reject` (`[13]`) |
| `0x6f` | 投影定序 | 线性投影定序器（双权重） | `projection_seq` | `store_done` (`[12]`) | `store_reject` (`[13]`) |
| `0x6e` | 投影定序 | 线性投影定序器（4-slot 双缓冲） | `projection_seq` | `store_done` (`[12]`) | `store_reject` (`[13]`) |
| `0x77` | SFU 非线性 | FP16 **Softmax**（默认 32×32 shape） | `sfu_vector` (`mode=0`) | `store_done` (`[12]`) | `format_error` (`[10]`) + `store_reject` (`[13]`) |
| `0x65` | SFU 非线性 | FP16 **Softmax**（扩展自定义 shape） | `sfu_vector` (`mode=0`) | `store_done` (`[12]`) | `format_error` (`[10]`) + `store_reject` (`[13]`) |
| `0x75` | SFU 非线性 | FP16 **RoPE** | `sfu_vector` (`mode=1`) | `store_done` (`[12]`) | `format_error` (`[10]`) + `store_reject` (`[13]`) |
| `0x74` | SFU 非线性 | FP16 **RMSNorm** | `sfu_vector` (`mode=2`) | `store_done` (`[12]`) | `format_error` (`[10]`) + `store_reject` (`[13]`) |
| `0x76` | SFU 非线性 | FP16 **SwiGLU**（门控乘） | `sfu_vector` (`mode=3`) | `store_done` (`[12]`) | `format_error` (`[10]`) + `store_reject` (`[13]`) |
| `0x34` | SFU 非线性 | FP16 **SiLU**（独立单算子，置 `STATUS.busy`） | `sfu_vector` (`mode=4`) | **`done` (`[9]`)** | `format_error` (`[10]`) + `store_reject` (`[13]`) |
| `0x67` | 后台并发 | 预武装后台 **Softmax**（仅 Bank D，随下次物理 MAC 启动） | `sfu_vector` (`armed`) | 预武装即 `store_done` (`[12]`) | `store_reject` (`[13]`) |
| `0x68` | 后台并发 | 预武装后台 **RoPE**（仅 Bank D，随下次物理 MAC 启动） | `sfu_vector` (`armed`) | 预武装即 `store_done` (`[12]`) | `store_reject` (`[13]`) |
| `0x7c` | VPU 量化 | 按行动态 **W8A8 量化**（普通） | `quant_write_queue` | `store_done` (`[12]`) | `store_reject` (`[13]`) |
| `0x73` | VPU 量化 | 按行动态 **W8A8 量化**（直连操作数，支持 `concurrent_scale`） | `quant_write_queue` | `store_done` (`[12]`) | `store_reject` (`[13]`) |
| `0x7d` | VPU 反量化 | Tile 结果反量化写回 | `dequant_store` | `store_done` (`[12]`) | `store_reject` (`[13]`) |
| `0x66` | VPU 反量化 | 原生向量反量化 | `native_dequant` | `store_done` (`[12]`) | `store_reject` (`[13]`) |
| `0x62` | VPU 反量化 | 复用上次单行 token scale 的原生反量化 | `native_dequant` | `store_done` (`[12]`) | `store_reject` (`[13]`) |
| `0x79` | VPU 向量 | 整行 FP16 向量 **加** | `vpu_line_request` | `store_done` (`[12]`) | `store_reject` (`[13]`) |
| `0x6d` | VPU 向量 | 整行 FP16 向量 **乘** | `vpu_line_request` | `store_done` (`[12]`) | `store_reject` (`[13]`) |
| `0x7b` | VPU 重排 | 32×32 面板转置 / 打包 / 解包 | `tile_transpose` | `store_done` (`[12]`) | `store_reject` (`[13]`) |
| `0x7a` | TE 写回 | TE 结果按行写回（自定义行数与 stride） | `dequant_store` | `store_done` (`[12]`) | `store_reject` (`[13]`) |
| `0x71` | 2D DMA | 带 HBM Pitch 的 2D 行 **Load**（经 Lane 0） | `dma_store_rows` | `store_done` (`[12]`) | `store_reject` (`[13]`) |
| `0x72` | 2D DMA | 带 HBM Pitch 的 2D 行 **Store**（经 Lane 2） | `dma_store_rows` | `store_done` (`[12]`) | `store_reject` (`[13]`) |
| `0x36` | 兼容通道 | 通用 VEC 算子（置 `STATUS.busy`） | `sfu_nice` / `vec_engine` | **`done` (`[9]`)** | `format_error` (`[10]`) |
| `0x37` | 兼容通道 | 传统标量 Format 引擎（置 `STATUS.busy`） | `sfu_nice` / `vec_engine` | **`done` (`[9]`)** | `format_error` (`[10]`) |
| `0x30`–`0x33`, `0x35` | 废弃码 | 已废弃旧编码（发射即拒绝，不执行） | — | 无 | `format_error` (`[10]`) + `store_reject` (`[13]`) |

---

## 6. 复位与清零规则速查

| 寄存器类别 | 运行期清零方式 | 复位（`rst_n = 0`）行为 |
|---|---|---|
| 普通 `RW`（`CPU_MAILBOX`、`ARGS`、`SFU_WORDS`、`SFU_CFG`、`SFU_ACC_CFG`） | 软件直接写 `0` 或覆盖 | 同步复位清零 |
| `EVENTS`（`RW1C`） | 软件写 `1`（配合 `wmask`）清零 | 同步复位清零 |
| `DISPATCH`（`WO`）内部 `pending_op` | 下游引擎接受（`dispatch_done`）后硬件自动清零 | 同步复位清零 |
| `PROFILE_CNT`、`HBM_ACCEPT`、`HBM_OVERFLOW` | 空闲态发射 `OP_PROFILE_START (6)` 由硬件清零 | 同步复位清零 |
| `TICK_WINDOW`（`begin_tick` / `end_tick`） | 下次 `OP_PROFILE_START`/`STOP` 覆盖 | 异步复位清零 |
| `STATUS` | 忙/就绪位随硬件实时恢复；`dma_fault[3:0]` 仅复位清零 | 复位后回到 `0x0000_1C00` |
| `HOST_REQUEST` | 无内部寄存器，随外部引脚变化 | 依赖外部引脚（TB 初始化为 `0`） |
| `VERSION_ID`、`SRAM_ROWS`、`HBM_MAGIC` | 常量不可清 | 固定值不变 |

---

## 7. 参考文件

| 类别 | 文件路径 | 说明 |
|---|---|---|
| RTL 实现 | [`src/top/csr_ctrl.sv`](../src/top/csr_ctrl.sv) | CSR 寄存器译码、`DISPATCH` 流控与 HBM 计数器 |
| RTL 实现 | [`src/top/accel_top.sv`](../src/top/accel_top.sv) | 顶层连接、`ROW_BITS=12`、`hbm_accept[21:0]` 与 `SFU_CFG` 接线 |
| RTL 实现 | [`src/top/system_top.sv`](../src/top/system_top.sv) | `OP_SFU` 各 `GC_OP` 译码、事件路由与 5 组 `PROFILE_CNT` 计数 |
| RTL 定义 | [`src/common/accel_defs.vh`](../src/common/accel_defs.vh) | 209-bit `command` 字段位宽宏定义 |
| 验证定义 | [`sv/pkg/tilemc_csr_defs.sv`](../sv/pkg/tilemc_csr_defs.sv) | 验证平台 CSR 偏移、位掩码与 opcode 常量 |
| 接口清单 | [`doc/csr_if_signals.csv`](csr_if_signals.csv) | CSR 接口信号逐根定义表 |
