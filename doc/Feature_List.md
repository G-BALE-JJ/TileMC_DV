# TileMC 加速器功能清单

目标 DUT 是 [`accel_top`](../src/top/accel_top.sv)，详细接口和寄存器定义见 [`DUT_Spec.md`](DUT_Spec.md)。本文件把设计功能拆成 50 个可验证条目，测试用例见 [`Testplan.md`](Testplan.md)。

优先级含义：

- **P0**：基本功能和主数据通路，Smoke 必须通过。
- **P1**：边界、错误、完整模式和并发场景，签核必须通过。
- **P2**：兼容功能和低概率压力场景。

## 1. 复位和顶层接口（`F_RST`）

| ID | 功能 | 验证重点 | 优先级 |
|---|---|---|---|
| `F_RST_01` | 上电复位 | `rst_n` 保持低电平超过 100 ns；释放后状态机空闲，`STATUS=0x1C00`，事件、计数器和邮箱清零，无 X | P0 |
| `F_RST_02` | 运行中复位 | DMA、TE、SFU 或 VPU 运行时复位，所有 busy/fault 清零，复位后可重新执行命令 | P1 |
| `F_RST_03` | 主机邮箱 | `host_request` 可读，CSR `0x04` 写入正确驱动 `cpu_mailbox`，字节掩码有效 | P0 |

## 2. CSR 控制和指令发射（`F_CSR`）

| ID | 功能 | 验证重点 | 优先级 |
|---|---|---|---|
| `F_CSR_01` | 寄存器映射和权限 | 检查全部 CSR 的地址、复位值、RO/RW/WO/RW1C 权限和固定 ID | P0 |
| `F_CSR_02` | 字节写掩码 | `ARGS`、`SFU_WORDS`、`SFU_CFG` 和邮箱支持局部写；`DISPATCH` 必须使用全字写 | P1 |
| `F_CSR_03` | EVENTS W1C | 写 1 清除、写 0 保持、字节掩码有效；同拍新事件优先保留；`tile_valid` 不重复上报 | P0 |
| `F_CSR_04` | DISPATCH 流控 | 合法命令保持 pending，直到下游接受；response 反压时响应内容稳定 | P0 |
| `F_CSR_05` | 非法访问拒绝 | 非法地址、权限、opcode 和 `OP_FEED` 参数返回 `csr_rsp_err`，且不启动引擎 | P1 |

## 3. ICB-HBM 描述符桥（`F_ICB`）

| ID | 功能 | 验证重点 | 优先级 |
|---|---|---|---|
| `F_ICB_01` | 地址翻译和字节 lane | `0x4xxx_xxxx` 正确映射到 AXI 地址，8 个 32-bit lane 和写掩码正确；非法地址不发 AXI | P0 |
| `F_ICB_02` | Job 所有权和描述符 cache | 写入所有权值后启用 32B cache；命中不发 AXI，跨行替换，写操作失效 | P1 |
| `F_ICB_03` | AXI 错误上报 | `SLVERR`、`DECERR` 和错误 `rlast` 返回 `mem_rsp_err`，坏数据不进入 cache | P1 |

## 4. DMA 和 `hbm_axi_pair`（`F_DMA`）

| ID | 功能 | 验证重点 | 优先级 |
|---|---|---|---|
| `F_DMA_01` | 四通道数据搬运 | Lane 0/1 Load、Lane 2 Store、Lane 3 KV 读写，支持整行和尾行 mask，数据 bit-exact | P0 |
| `F_DMA_02` | 并发和 Bank 仲裁 | 不同 Bank 可并发，相同 Bank 或忙通道正确阻塞 | P0 |
| `F_DMA_03` | 512b/256b 拆分 | 检查 half 地址置换、4 GiB 地址范围、双口不同步延迟和 AXI 反压 | P0 |
| `F_DMA_04` | 参数和地址空洞检查 | 零长度、错误对齐、方向错误、SRAM 越界、HBM 空洞和 4 GiB 越界报 `cmd_reject` | P1 |
| `F_DMA_05` | 错误合并和 fault | 合并双口 response，处理错误 `rlast`，故障通道锁存 fault，其他通道继续工作 | P1 |
| `F_DMA_06` | 2D 行搬运 | `0x71`/`0x72` 支持 pitch 和多行传输，非法参数及底层错误报 `store_reject` | P1 |

## 5. SRAM 和 `OP_COPY`（`F_SRAM`）

| ID | 功能 | 验证重点 | 优先级 |
|---|---|---|---|
| `F_SRAM_01` | 四 Bank 存储 | 4 个 Bank 的首行、末行、随机行和局部写掩码互不影响 | P0 |
| `F_SRAM_02` | 写后读前递 | 全行写命中 `bypass_full`；部分写和同行读正确停顿，不读到旧数据 | P1 |
| `F_SRAM_03` | 片内拷贝 | 支持跨 Bank 和同 Bank 非重叠拷贝；零长度、越界和重叠拷贝报 `copy_error` | P1 |
| `F_SRAM_04` | Bank B 双模式 | 原生 GEMM/GEMV 宽模式与传统 DMA/TE 模式切换无地址错位和残留冲突 | P1 |

## 6. 原生 GEMM/GEMV（`F_GEMM`）

| ID | 功能 | 验证重点 | 优先级 |
|---|---|---|---|
| `F_GEMM_01` | W8A8 GEMM `0x69` | 16 路权重、Bank A 激活和 Bank C INT32 输出正确，覆盖 K 边界和合法地址 | P0 |
| `F_GEMM_02` | W8A8 GEMV `0x6a` | 激活广播、偶数 K、`repeat_m1` 连续输出正确 | P0 |
| `F_GEMM_03` | 权重预取流控 | 16 路权重 DMA 正确拆分 4 KiB burst，预约水位不溢出，异步延迟下结果一致 | P1 |
| `F_GEMM_04` | 参数和权重错误 | 非法 K、地址、offset、repeat 和任意权重口错误被拒绝，故障后可恢复 | P1 |

## 7. Tensor Engine 和写回（`F_TE`）

| ID | 功能 | 验证重点 | 优先级 |
|---|---|---|---|
| `F_TE_01` | FEED 调度和累加 | 检查四象限发射、`first/last/accumulate`、`b_stride` 和 `tile_valid` | P0 |
| `F_TE_02` | 整数模式 | Mode 0、1、8 的 INT32 结果 bit-exact，覆盖有符号极值 | P0 |
| `F_TE_03` | 浮点混合模式 | Mode 2、3、10、11，覆盖特殊值和 RNE 舍入 | P1 |
| `F_TE_04` | Mode 6 补偿累加 | 1 至 256 行原子 Tile，检查 FastTwoSum 结果和大数抵消精度 | P1 |
| `F_TE_05` | 结果写回 | `OP_STORE` 和 `0x7a` 的行数、stride、边界和非法参数处理正确 | P0 |

## 8. Decode Attention（`F_ATTN`）

| ID | 功能 | 验证重点 | 优先级 |
|---|---|---|---|
| `F_ATTN_01` | QK/PV 流式计算 | `0x64`/`0x63` 覆盖 head、宽度、count、非对齐尾部和 Bank C 半行写 | P0 |
| `F_ATTN_02` | Attention 参数检查 | 非法 count、head、width、保留位和 Bank 行号被拒绝，不能写 SRAM | P1 |

## 9. SFU 非线性算子（`F_SFU`）

| ID | 功能 | 验证重点 | 优先级 |
|---|---|---|---|
| `F_SFU_01` | Softmax | `0x77`/`0x65` 的形状、因果 mask、scale、原地写回和极值输入正确 | P0 |
| `F_SFU_02` | RoPE/RMSNorm | RoPE 表地址、RMSNorm 2 的幂宽度、gamma 和 Bank 约束正确 | P0 |
| `F_SFU_03` | SiLU/SwiGLU | `0x34` 和 `0x76` 的数值结果、原地限制和完成事件正确 | P1 |
| `F_SFU_04` | Bank D 后台 SFU | `0x67`/`0x68` 正确预武装，并在合法投影首拍并发运行 | P1 |
| `F_SFU_05` | 精度配置和错误检查 | LUT、精度开关、特殊值、非法宽度、越界和地址重叠处理正确 | P1 |

## 10. VPU 和投影流水（`F_VPU`）

| ID | 功能 | 验证重点 | 优先级 |
|---|---|---|---|
| `F_VPU_01` | 动态量化 | `0x7c`/`0x73` 的行数、宽度、scale、INT8 打包、零行和非法输入正确 | P0 |
| `F_VPU_02` | 反量化和 token scale | `0x7d`/`0x66`/`0x62` 的 scale、尾部 mask、token 前递和非法 scale 正确 | P0 |
| `F_VPU_03` | 向量加乘 | `0x79`/`0x6d` 的三 Bank 约束、FIFO 反压和 FP16 结果正确 | P1 |
| `F_VPU_04` | 转置和打包 | `0x7b` 的转置、PACK/UNPACK layout、pitch 和边界处理正确 | P1 |
| `F_VPU_05` | 投影定序器 | `0x78`/`0x6f`/`0x6e` 的单权重、双权重、双缓冲、DMA 错误恢复正确 | P0 |
| `F_VPU_06` | VEC/Format 兼容通道 | `0x36`/`0x37` 正常完成，废弃 opcode 报 `format_error` 和 `store_reject` | P2 |

## 11. 引擎互斥和显式并发（`F_CONC`）

| ID | 功能 | 验证重点 | 优先级 |
|---|---|---|---|
| `F_CONC_01` | 默认互斥 | DMA/Copy 与计算引擎冲突时正确阻塞，最终完成且无死锁 | P0 |
| `F_CONC_02` | 并发写回 | `concurrent_save` 只允许投影写入不重叠的 Bank C 区域 | P1 |
| `F_CONC_03` | 并发量化 | `concurrent_scale` 允许合法 Scale 预取和 `0x73` 量化重叠 | P1 |
| `F_CONC_04` | 权重提前预取 | `start_weights_early` 预取权重，但 DMA 未完成前禁止读取 Bank A | P1 |
| `F_CONC_05` | Bank D 后台并发 | armed 状态只允许合法单权重投影和后台 SFU 访问 Bank D | P1 |

## 12. 性能统计（`F_PROF`）

| ID | 功能 | 验证重点 | 优先级 |
|---|---|---|---|
| `F_PROF_01` | Profile 周期计数 | Start/Stop、重复 Start、5 组周期计数和时间窗口关系正确 | P1 |
| `F_PROF_02` | HBM 带宽计数 | 22 路读握手计数、溢出标志和重新 Start 清零正确 | P1 |

## 13. 追踪要求

- 每个 Feature ID 至少对应一个 `Testplan.md` testcase。
- 每个 testcase 至少检查一个明确结果，不能只检查 `done` 事件。
- P0/P1 功能需要同时覆盖正常路径和主要错误路径。
- 未覆盖条目必须在回归报告中说明原因和处理方式。
