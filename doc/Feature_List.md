# TileMC 加速器验证特性清单（Feature List）

- **目标 DUT**：`accel_top`（规格基线见 [DUT_Spec.md](DUT_Spec.md)）
- **优先级定义**：
  - **P0**：核心数据通路、主控协议、基础算子与致命异常（Smoke / 必过基线）
  - **P1**：边界条件、全部算子模式、4 类显式并发、错误注入与性能统计（完整签核必需）
  - **P2**：极端压力、旧兼容通路与罕见边界组合（回归补充）
- **特性总计**：12 大模块，**50 项**可追踪原子特性（全部映射到 [Testplan.md](Testplan.md)）。

---

## 1. 复位、时钟与顶层接口（`F_RST`）

| Feature ID | 模块 | 特性描述 | 关键规格与边界条件 | 优先级 |
|---|---|---|---|---|
| `F_RST_01` | `accel_top` / `glbl` | 上电复位与 `glbl.GSR` 安全释放 | `rst_n` 低电平保持 >100 ns；释放后全部状态机归 IDLE、`STATUS=0x0000_1C00`、`EVENTS=0`、计数器与邮箱清零、输出无 X 态 | P0 |
| `F_RST_02` | `accel_top` | 运行中动态复位与故障恢复 | DMA/TE/SFU/VPU 活跃中途拉低 `rst_n`；复位后清除 `dma_fault` 粘滞锁存，各通道可重新发起正常传输 | P1 |
| `F_RST_03` | `csr_ctrl` | 顶层双向邮箱通路 | `host_request[31:0]` 实时透传至 CSR `0x05`；写 CSR `0x04`（含字节掩码）正确驱动输出 `cpu_mailbox[31:0]` | P0 |

---

## 2. CSR 控制与指令发射（`F_CSR`）

| Feature ID | 模块 | 特性描述 | 关键规格与边界条件 | 优先级 |
|---|---|---|---|---|
| `F_CSR_01` | `csr_ctrl` | 全寄存器地址映射、默认值与权限 | 覆盖 `0x00`–`0x7B` 所有 RO/RW/WO/RW1C 寄存器；`VERSION_ID=0x55353001`、`SRAM_ROWS=4096`、`HBM_MAGIC=0x48323536` | P0 |
| `F_CSR_02` | `csr_ctrl` | 字节写掩码 `csr_cmd_wmask` 语义 | `ARGS`/`SFU_WORDS`/`SFU_CFG`/`CPU_MAILBOX` 支持任意 4-bit 局部写；`DISPATCH`（`0x03`）非 `4'hf` 写掩码必须拒绝并置 `csr_rsp_err=1` | P1 |
| `F_CSR_03` | `csr_ctrl` | `EVENTS`（`0x02`）RW1C 与同拍竞争 | 写 1 清零、写 0 保持、支持 `wmask` 字节筛选；**同拍新事件置位优先于写 1 清零**；`tile_valid` 经 `tile_seen` 边沿消重（仅新 `first=1` 的 FEED 复位 `tile_seen`） | P0 |
| `F_CSR_04` | `csr_ctrl` | `DISPATCH` 阻塞定序与单笔流控 | 写合法 `OP 1..7` 后保持 `pending_op` 并拉低 `csr_cmd_ready` 直至下游接受；`csr_rsp_ready=0` 反压时响应数据/错误保持不变且不接新请求 | P0 |
| `F_CSR_05` | `csr_ctrl` | 非法 CSR 访问与指令参数拒绝 | 越界基址、非 4B 对齐、未定义偏移、写 RO / 读 WO、非法 `DISPATCH`（`0` 或 `>7`）、非法 `OP_FEED`（`valid_feed=0`：同 Bank / `steps=0` / 越 4096 行 / Mode 6 `steps>256` 或 `{last,first,acc}!=3'b110`）均返回 `csr_rsp_err=1` | P1 |

---

## 3. ICB-HBM 描述符访存桥（`F_ICB`）

| Feature ID | 模块 | 特性描述 | 关键规格与边界条件 | 优先级 |
|---|---|---|---|---|
| `F_ICB_01` | `icb_hbm_bridge` | 地址空间翻译与字节泳道对齐 | `0x4xxx_xxxx` 映射到 `0x5xxx_xxxx`（低 2 位清零）；写数据 8 份复制，`m_cpu_wstrb` 按 `addr[4:2]` 移位到 256-bit 对应 32-bit 泳道；`addr[31:28] != 4'h4` 直接回 `mem_rsp_err=1` 且不发 AXI | P0 |
| `F_ICB_02` | `icb_hbm_bridge` | Job 所有权与 32B 描述符读缓存 | 写 `0x4010_000C` 为 `32'd2`（`wmask=4'hf` 且 `BRESP` OKAY）置 `worker_owns_job=1`；此后读 `[0x4010_0448, 0x4110_0000)` 以 `arsize=5` 填充 32B 缓存，同 32B 行命中零 AXI 拍返回；任意写操作立即清缓存；写非 `2` 或部分 `wmask` 至 `0x4010_000C` 关闭所有权 | P1 |
| `F_ICB_03` | `icb_hbm_bridge` | AXI4 异常响应隔离与上报 | `m_cpu_bresp[1]=1`、`m_cpu_rresp[1]=1` 或 `!m_cpu_rlast` 时回 `mem_rsp_err=1`，且不污染 `cache_valid`、不修改 `worker_owns_job` | P1 |

---

## 4. 通用 DMA 子系统与 `hbm_axi_pair`（`F_DMA`）

| Feature ID | 模块 | 特性描述 | 关键规格与边界条件 | 优先级 |
|---|---|---|---|---|
| `F_DMA_01` | `hbm_dma_top` / `dma_channel` | 4 通道基本搬运与非对齐尾行 | Lane 0/1（Load）、Lane 2（Store）、Lane 3（KV 双向 Load/Store）数据 bit-exact；支持 64 B 整数倍及非 64 B 整数倍（如 1 B / 33 B / 63 B / 65 B）尾部 `keep`/`wstrb` 掩码 | P0 |
| `F_DMA_02` | `dma_sram_subsys` | 多通道并发与同 Bank 仲裁阻塞 | 最多 4 通道同时访问互异 Bank 并发完成；同一通道忙或目标 Bank 已被其他通道占用时 `cmd_ready` 阻塞直至释放 | P0 |
| `F_DMA_03` | `hbm_axi_pair` | 512b↔双 256b 拆分与地址置换 | `HBM_STACK0_4G` 下 `m_addr[half]={addr[30],addr[31],addr[29],half,addr[28:1]}`；覆盖 2 GiB 以下与 `[0x8400_0000, 4 GiB)` 高区；`axi_pair_fork`/`axi_pair_join` 吸收双口 `arready`/`awready`/`wready`/`rvalid`/`bvalid` 异步偏斜与背压 | P0 |
| `F_DMA_04` | `dma_sram_subsys` | DMA 参数校验与 HBM 空洞拦截 | `cmd_bytes==0`、非 64 B 对齐、SRAM 越 4096 行、通道方向违例（Lane 0/1 Store、Lane 2 Load）、触及或跨越 `[0x8000_0000, 0x8400_0000)` 空洞或超 4 GiB 均触发单拍 `cmd_reject`，且通道可立即继续接合法命令 | P1 |
| `F_DMA_05` | `hbm_axi_pair` / `dma_channel` | AXI 错误合并与粘滞故障锁存 | 双口响应合并优先级 `DECERR(11) > SLVERR(10) > OKAY(00)`，双口 `rlast` 不一致强制 `SLVERR`；DataMover 返回非 `8'h80` 状态码置 `dma_error[lane]` 与粘滞 `dma_fault[lane]`，故障通道拒绝后续命令而其余 3 通道不受影响 | P1 |
| `F_DMA_06` | `dma_store_rows` | 带 HBM Pitch 的 2D 行搬运 | `0x71`（经 Lane 0 Load）与 `0x72`（经 Lane 2 Store）支持 `hbm_pitch >= row_bytes` 多行跨步搬运；拦截对齐/零值/越界/空洞违例，底层 DMA 错误透传为 `store_reject` | P1 |

---

## 5. 片上 4-Bank SRAM 与片内拷贝（`F_SRAM`）

| Feature ID | 模块 | 特性描述 | 关键规格与边界条件 | 优先级 |
|---|---|---|---|---|
| `F_SRAM_01` | `sram_fabric` | 4-Bank 独立存储与边界行完整性 | Bank 0–3 各 4096 行 × 64 B 互不串扰，行号边界 `0` 与 `4095` 及局部 64-bit 写掩码保持未写字节不变 | P0 |
| `F_SRAM_02` | `sram_fabric` | 寄存写冒险与 `bypass_full` 前递 | `PAIRED_HBM` 写入口打 1 拍寄存：计算客户端全行写（`&mask`）后紧邻同行读命中 `bypass_full` 旁路前递；部分掩码挂起写或同拍读写同行正确停顿 1 拍不丢数 | P1 |
| `F_SRAM_03` | `sram_fabric` | `OP_COPY` 片内拷贝与源保护 | 支持跨 Bank 及同 Bank 非重叠拷贝（含非 64 B 尾行掩码）；拷贝期间对未读源行实施写保护 `protect_src`；`bytes==0`/越界/同 Bank 区间重叠触发 `copy_error` | P1 |
| `F_SRAM_04` | `bank_b_sram` | Bank B 宽权重与传统模式切换 | 原生 GEMM/GEMV（16×512×256b 宽模式）与 DMA/传统算子（4096×512b 模式）交替使用 Bank B 无数据错位或残留冲突 | P1 |

---

## 6. 原生 W8A8 GEMM / GEMV 与 16 路权重 DMA（`F_GEMM`）

| Feature ID | 模块 | 特性描述 | 关键规格与边界条件 | 优先级 |
|---|---|---|---|---|
| `F_GEMM_01` | `gemm_engine` | 原生 W8A8 GEMM（`0x69`） | 16 路 `m_g[15:0]` 并行流式预取权重至 Bank B，读 Bank A 激活，累加输出 16 行 INT32 至 Bank C；覆盖 `k=32..8192`（32 倍数）与任意合法 `a_base`/`c_base`/`offset` | P0 |
| `F_GEMM_02` | `gemm_engine` | 原生 W8A8 GEMV（`0x6a`）与批重复 | 单激活元素广播至全部 256 CU；支持 `k=2..8192`（偶数）及 `repeat_m1 > 0`（要求 `k[9:0]==0`）连续输出 `(repeat_m1+1)×16` 行结果至递增 `c_base` | P0 |
| `F_GEMM_03` | `weight_dma` | 16 路并行预取、4 KiB 切分与流控 | 跨 4 KiB 边界自动拆突发（`boundary = 128 - word_addr[6:0]`）；每口预约上限 384 拍防 512-stripe 环形缓冲覆盖；16 路不同步延迟与背压下精确同步 | P1 |
| `F_GEMM_04` | `gemm_engine` / `weight_dma` | 参数校验与 16 路权重口容错 | 拦截 `k=0`/`>8192`/对齐违例、`offset[4:0]!=0`、256 MiB 伪通道越界、`a_base`/`c_base` 越界、非 GEMV `repeat_m1!=0` 及 `g_bad`；任意一路 `m_g[i]` 返回非 OKAY `rresp` 或错误 `rlast` 时安全排空在途请求并上报 `store_reject` | P1 |

---

## 7. 传统 32×32 Tensor Engine 与写回（`F_TE`）

| Feature ID | 模块 | 特性描述 | 关键规格与边界条件 | 优先级 |
|---|---|---|---|---|
| `F_TE_01` | `operand_issue` / `gemm_engine` | `OP_FEED` 4 象限调度与多步累加 | 每 4 拍发射 1 组操作数（`cooldown` 机制）；覆盖 `b_stride >= 1` 跨步、`first`/`last`/`accumulate` 多段分批累加与 `tile_valid` 事件 | P0 |
| `F_TE_02` | `tensor_engine` / `cu_core` | 整数与整数混合精度模式 | Mode `0`（INT4×INT4）、Mode `1`（INT8×INT8）、Mode `8`（INT8×INT4）INT32 输出 bit-exact，覆盖有符号极值（`-8/+7`, `-128/+127`） | P0 |
| `F_TE_03` | `tensor_engine` / `cu_core` | 浮点与浮点混合精度模式 | Mode `2`（FP16×FP16）、Mode `3`（BF16×BF16）、Mode `10`（FP16×INT4）、Mode `11`（FP16×INT8），覆盖 ±0、次正规、饱和、NaN/Inf 与 RNE 舍入 | P1 |
| `F_TE_04` | `gemm_engine` / `cu_core` | Mode `6` 补偿 FP16 原子 Tile | 1..256 行输入快照并分 16 slice 重放，4 CU 协同 FastTwoSum 误差补偿，大数吞小数抵消场景精度显著优于普通 Mode 2 | P1 |
| `F_TE_05` | `tile_store` / `attention_store` | TE 结果写回（`OP_STORE` / `0x7a`） | `OP_STORE` 写回 64 行（`dst_row <= 4032`，否则 reject）；`0x7a` 按 `row_count=1..32` 与 `row_stride` 聚合成行主序 FP16（非法值/越界置 `store_reject`） | P0 |

---

## 8. Decode Attention 流式计算（`F_ATTN`）

| Feature ID | 模块 | 特性描述 | 关键规格与边界条件 | 优先级 |
|---|---|---|---|---|
| `F_ATTN_01` | `decode_panel` | Decode QK（`0x64`）与 PV（`0x63`） | 16-bank XOR 转置缓存 + Mode 6 补偿浮点 + 32 B 半行写掩码写回 Bank C；覆盖 `heads=1..4`、`head_width=32/64`（`width_in=1/2`）及非 16/32 对齐 `count=1..768` 的零填充行为 | P0 |
| `F_ATTN_02` | `decode_panel` | Decode Attention 参数越界拒绝 | `count=0` 或 `>768`、`heads=0` 或 `>4`、`width_in∉{1,2}`、高位非零、Bank B/C 行越界均立返 `store_reject` | P1 |

---

## 9. SFU 非线性向量引擎（`F_SFU`）

| Feature ID | 模块 | 特性描述 | 关键规格与边界条件 | 优先级 |
|---|---|---|---|---|
| `F_SFU_01` | `sfu_vector` | FP16 Softmax（`0x77` / `0x65`） | `0x77` 固定 32×32、`0x65` 扩展形状 `cols=1..768, rows=1..32`；覆盖 `shape[31]` 因果掩码（要求 `cols>=rows`）、`cfg_scale_fp16` 缩放、原地写回（`src==dst`）与极大/极小值数值稳定性 | P0 |
| `F_SFU_02` | `sfu_vector` | FP16 RoPE（`0x75`）与 RMSNorm（`0x74`） | RoPE：split-half 旋转、`sin/cos` 表基址不与输入重叠；RMSNorm：`width>=32` 且为 2 的幂、`gamma` 缩放、`dst` Bank 与 `src`/`gamma` 互异 | P0 |
| `F_SFU_03` | `sfu_vector` | FP16 SiLU（`0x34`）与 SwiGLU（`0x76`） | `0x34` 单独 SiLU（走 `EVENTS[9] done`、`heads<=4`、可原地）；`0x76` 门控乘（走 `EVENTS[12] store_done`、`src/dst` 同 Bank 且与 `up` 异 Bank） | P1 |
| `F_SFU_04` | `system_top` / `sfu_vector` | Bank D 预武装后台 SFU（`0x67` / `0x68`） | 仅允许操作数/查表均位于 Bank D（否则 `store_reject`）；发射立即回 `arm_ack` 置 `armed=1`，随下一条合法投影首拍物理 MAC 自动并发启动并完成后清 `armed` | P1 |
| `F_SFU_05` | `sfu_vector` / `sfu_top` | 精度开关、LUT 加载与异常参数拦截 | `SFU_ACC_CFG` 控制 `cfg_rms_accurate`/`cfg_lut_accurate` 生效；`lookup0~2.mem` 查表正确；各类非 2 幂宽度、越界、非法重叠与因果约束违例均置 `format_error + store_reject` | P1 |

---

## 10. VPU 数据流算子与兼容通道（`F_VPU`）

| Feature ID | 模块 | 特性描述 | 关键规格与边界条件 | 优先级 |
|---|---|---|---|---|
| `F_VPU_01` | `quant_write_queue` / `quant_rows` | 动态按行 W8A8 量化（`0x7c` / `0x73`） | `0x7c` 行主序（`rows=1..32`）与 `0x73` 直连操作数（`rows=1` 或 `32`，32-bank XOR 打包）；`QUANT_PIPE` max 归约、FP32 scale 写回、INT8 输出；非法尺寸/Bank 冲突/NaN 置 `store_reject` | P0 |
| `F_VPU_02` | `dequant_store` / `native_dequant` | 反量化（`0x7d` / `0x66` / `0x62`）与 `token_scale` 前递 | `0x7d` 32×32 Tile 反量化；`0x66` 显式 scale 向量反量化（含非 16/32 对齐 `elements` 尾部写掩码）；`0x62` 自动复用同 Profile 内单行 `0x7c` 锁存的 `token_scale`（Profile 启停或 `quant_reject` 清 `token_valid`）；拦截非法 scale（负数/0/NaN/Inf）与源/目的重叠 | P0 |
| `F_VPU_03` | `vpu_line_request` | 整行 FP16 向量加/乘（`0x79` / `0x6d`） | 32×FP16 整行并行 Add / Mul；校验 `src_a`/`src_b`/`dst` 三 Bank 互异与越界保护；输出 FIFO 满时自动反压读请求 | P1 |
| `F_VPU_04` | `tile_transpose` | 32×32 转置与 SFU 交织打包（`0x7b`） | 支持 `layout=0` 单/批量（`pitch[15]=1`）32×32 转置、`layout=1/2`（`PACK_SFU`/`UNPACK_SFU`，2 行及 `pitch[15]` 4 行流水模式）；校验异 Bank 与越界 | P1 |
| `F_VPU_05` | `projection_seq` | 流水线线性投影定序器（`0x78` / `0x6f` / `0x6e`） | `0x78` 单权重（含 `compact_b` 仅占 Bank B）、`0x6f` 双权重（Lane 1+3）、`0x6e` 4-slot 双缓冲；全自动驱动权重 DMA → TE → `dequant_store`；中途权重 DMA 错或 Scale 错安全排空并置 `store_reject` | P0 |
| `F_VPU_06` | `sfu_nice` / `vec_engine` | 通用 VEC/Format 通道与废弃码拦截 | `0x36` VEC（ADD/MUL/SCALE/CLAMP/COPY2D）与 `0x37` Format 触发 `EVENTS[9] done`；废弃码 `0x30..0x33, 0x35` 发射即置 `format_error + store_reject` | P2 |

---

## 11. 引擎互斥与 4 类显式并发（`F_CONC`）

| Feature ID | 模块 | 特性描述 | 关键规格与边界条件 | 优先级 |
|---|---|---|---|---|
| `F_CONC_01` | `system_top` | 默认引擎互斥仲裁与无死锁流控 | 非白名单场景下 DMA/Copy 与 TE/SFU/VPU 严格互斥，`cmd_ready`/`copy_ready`/`sfu_issue_ready`/`feed_ready`/`store_ready` 正确阻塞并最终全部完成 | P0 |
| `F_CONC_02` | `system_top` | 并发 1：`concurrent_save` | Lane 2 正在写回 Bank C 某段时，允许并发发射写入 Bank C **不重叠区间**的投影指令；若目标区间与 `saving_first..saving_end` 重叠则正确阻塞 | P1 |
| `F_CONC_03` | `system_top` | 并发 2：`concurrent_scale` | Lane 3 正在向 Bank C 加载 Scale 时，允许并发执行 `0x73` 量化（源/目的非 Bank C 且 `gamma+2 <= scale_first`）；违例条件正确阻塞 | P1 |
| `F_CONC_04` | `system_top` | 并发 3：`start_weights_early` | Lane 0 向 Bank A Row 0 加载激活期间允许提前发射投影启动权重预取，但严格延迟读 Bank A 直至 `dma_busy[0]==0`；若 Lane 0 出错，投影中止并报 `store_reject` | P1 |
| `F_CONC_05` | `system_top` | 并发 4：`armed` Bank D 后台 SFU | `0x67`/`0x68` 预武装在 Bank D 后，仅允许单权重且 `width<=4096` 的 `compact_b` 投影发射并触发并发运行（零 Bank D 端口冲突）；双权重或超宽投影被阻塞 | P1 |

---

## 12. 性能与带宽统计（`F_PROF`）

| Feature ID | 模块 | 特性描述 | 关键规格与边界条件 | 优先级 |
|---|---|---|---|---|
| `F_PROF_01` | `csr_ctrl` / `system_top` | Profile 窗口与 5 组 48-bit 周期计数 | `OP_PROFILE_START` 在未激活时清零并置 `STATUS[13]=1`（激活期重复 Start 不清零）；`OP_PROFILE_STOP` 冻结窗口并锁存 `begin_tick`/`end_tick`；精确校验 `total/te/dma/sfu/vpu` 5 组计数与 `end_tick - begin_tick` 关系 | P1 |
| `F_PROF_02` | `csr_ctrl` / `accel_top` | 22 路 HBM 读带宽计数与溢出标志 | `HBM_ACCEPT[0..21]` 精确统计窗口内 `G00..15`/`A0..1`/`B0..1`/`KV0..1` 的 256b 读握手拍数；32-bit 计数器满翻转时置 `HBM_OVERFLOW[i]=1`，下次重新 Start 时清零 | P1 |
