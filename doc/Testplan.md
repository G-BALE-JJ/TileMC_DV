# TileMC 加速器验证计划

## 1. 验证目标

验证对象是 [`accel_top`](../src/top/accel_top.sv)，功能定义参考 [`DUT_Spec.md`](DUT_Spec.md) 和 [`Feature_List.md`](Feature_List.md)。测试从外部接口发送 CSR、MEM 和 AXI 事务，检查加速器是否正确完成配置、数据搬运、计算、写回和错误处理。

验证重点包括：

- CSR 和 ICB 访问是否符合寄存器定义和握手协议。
- HBM、DMA、SRAM 之间的数据是否正确传输。
- GEMM、GEMV、Tensor Engine、Attention、SFU 和 VPU 的结果是否正确。
- 多引擎并发时是否发生资源冲突、数据损坏或死锁。
- 错误响应、复位、事件寄存器和性能计数器是否符合规格。

## 2. 验证环境

| 组件 | 作用 |
|---|---|
| CSR agent | 读写 CSR，发射 `DISPATCH`，随机化字节掩码和 response 反压 |
| MEM agent | 访问 ICB-HBM 描述符空间，检查普通访问和缓存命中 |
| AXI/HBM agent | 为 `m_g`、`m_a`、`m_b`、`m_c`、`m_kv`、`m_cpu` 提供统一内存模型 |
| HBM memory model | 保存共享逻辑地址空间，处理 `hbm_axi_pair` 地址映射、延迟、反压和错误注入 |
| Internal monitor | 通过 monitor 或 `bind` 观察 DMA、SRAM、TE、SFU、VPU 内部事务 |
| Scoreboard | 比较 CSR、AXI、SRAM 和最终结果 |
| Reference model | 计算整数、FP16/BF16、量化和反量化的期望结果 |
| SVA | 检查 ICB/AXI 协议、复位、仲裁、FIFO 和并发不变量 |

复位保持低电平至少 200 ns，以覆盖 `glbl.GSR` 的 100 ns 释放窗口。`lookup0~2.mem` 必须位于仿真运行目录，或通过编译宏指定路径。

## 3. 通用检查规则

### 3.1 数据结果

- CSR、ICB、DMA、SRAM、INT4、INT8、W8A8 和转置结果使用 bit-exact 比较。
- FP16/BF16、SFU 和 VPU 结果使用 reference model，并按测试项定义 ULP、绝对误差或相对误差。
- 尾部字节、未写入区域和未使能的 mask 位必须保持原值。

### 3.2 协议和状态

- `valid` 等待 `ready` 时，地址、数据和控制字段保持稳定。
- response 被反压时，response 内容保持稳定。
- 非法命令不发起 AXI 或 SRAM 写操作。
- DMA、计算引擎和 copy 操作最终完成或明确报错，不能永久等待。
- 复位后 busy、fault、事件、计数器和内部状态回到规定值。

## 4. 测试用例

每个测试用例都明确四件事：发送什么事务、覆盖什么功能、检查什么结果、使用什么优先级。

### 4.1 复位、CSR 和 ICB

| Test ID | 验证功能 | 主要激励 | 检查结果 | 优先级 |
|---|---|---|---|---|
| `TC_SANITY_SMOKE` | 上电、CSR、MEM、基础 DMA | 复位后读取 ID/STATUS，执行邮箱访问、MEM 访问和一次 DMA Load/Store 回环 | 复位值正确，回环数据正确，无 X 和断言错误 | P0 |
| `TC_CSR_ACCESS` | CSR 地址、权限和字节写 | 遍历寄存器读写、16 种 `wmask`、RO/WO/RW/RW1C 访问 | 读写权限和局部字节更新正确 | P0 |
| `TC_CSR_EVENTS` | EVENTS W1C 和事件竞争 | 产生 DMA、TE、SFU、Copy 事件，同时执行 W1C 清除 | 同拍新事件不丢失，`tile_valid` 不重复上报 | P0 |
| `TC_DISPATCH_ERROR` | 指令发射流控和非法参数 | 忙状态发射、response 反压、非法 opcode、非法 `OP_FEED` 参数 | 合法请求阻塞到可接受，非法请求报错且不启动引擎 | P1 |
| `TC_ICB_CACHE` | 描述符地址翻译和缓存 | 访问 32B 缓存窗口，重复读、跨行读、写失效、越界读写 | 地址、字节 lane、`arsize` 和 cache hit 行为正确 | P1 |
| `TC_ICB_ERROR` | ICB-HBM 错误传递 | 注入 `SLVERR`、`DECERR` 和错误 `rlast` | 返回 `mem_rsp_err`，坏数据不进入 cache，所有权状态不误更新 | P1 |

覆盖特性：`F_RST_*`、`F_CSR_*`、`F_ICB_*`。

### 4.2 DMA、HBM 和 SRAM

| Test ID | 验证功能 | 主要激励 | 检查结果 | 优先级 |
|---|---|---|---|---|
| `TC_DMA_BASIC` | 四通道 DMA 和地址映射 | Lane 0/1 Load、Lane 2 Store、Lane 3 KV 读写，测试对齐和尾部长度 | HBM 与 SRAM 数据 bit-exact，地址映射正确 | P0 |
| `TC_DMA_CONFLICT` | DMA 并发和 Bank 仲裁 | 四通道访问不同 Bank 和相同 Bank | 不同 Bank 并发完成，相同 Bank 正确阻塞且无数据损坏 | P0 |
| `TC_DMA_BACKPRESSURE` | 双 256b AXI 端口拼接 | 两个 half 使用不同延迟、ready、valid 和 response | 长 burst 不错位、不死锁、数据正确 | P1 |
| `TC_DMA_REJECT` | DMA 参数检查和地址空洞 | 零长度、错误对齐、越界、方向错误、HBM 保留空洞和超过 4 GiB | 置 `cmd_reject`，不发 AXI，下一条合法 DMA 正常工作 | P1 |
| `TC_DMA_FAULT` | DMA 错误隔离 | 对一个通道注入 AXI 错误和错误 `rlast` | 该通道锁存 fault，其他通道继续工作 | P1 |
| `TC_DMA_2D` | 2D Load/Store | 测试不同 pitch、行数、尾部和非法参数 | 矩阵数据正确，非法或底层错误报 `store_reject` | P1 |
| `TC_SRAM_ACCESS` | 四 Bank 边界和 mask | 访问 Row 0、Row 4095、局部 mask 和随机行 | Bank 不串扰，未写字节保持不变 | P0 |
| `TC_SRAM_HAZARD` | 写后读前递 | 构造全行写、部分写和同拍同行读 | 读到最新数据，停顿周期符合设计 | P1 |
| `TC_COPY` | `OP_COPY` | 跨 Bank、同 Bank 非重叠、尾部拷贝和重叠错误 | 合法拷贝正确，非法拷贝报 `copy_error` 且保护源数据 | P1 |

覆盖特性：`F_DMA_*`、`F_SRAM_*`。

### 4.3 GEMM、TE 和 Attention

| Test ID | 验证功能 | 主要激励 | 检查结果 | 优先级 |
|---|---|---|---|---|
| `TC_GEMM_NATIVE` | W8A8 GEMM/GEMV | `0x69`、`0x6a`，覆盖 K 边界、重复输出、4 KiB 拆 burst 和 16 路权重延迟 | INT32 输出与 reference model bit-exact | P0 |
| `TC_GEMM_ERROR` | GEMM 参数和权重错误 | 非法 K、地址、offset、repeat 和随机权重口 AXI 错误 | 报错并排空在途请求，之后可接收新命令 | P1 |
| `TC_TE_INTEGER` | TE 整数模式 | Mode 0、1、8，测试 first/last/accumulate、stride 和符号极值 | tile 和写回结果 bit-exact | P0 |
| `TC_TE_FLOAT` | TE 浮点和混合模式 | Mode 2、3、6、10、11，测试特殊值和大数抵消 | 输出符合 reference model，Mode 6 达到补偿精度要求 | P1 |
| `TC_TE_STORE` | TE 结果写回 | `OP_STORE` 和 `0x7a`，覆盖行数、stride 和越界 | 写回正确，非法参数报 `store_reject` | P0 |
| `TC_ATTENTION` | Decode QK/PV | `0x64`、`0x63`，覆盖 head、宽度、count 和非对齐尾部 | Bank C 结果正确，mask 和零填充正确 | P0 |
| `TC_ATTENTION_ERROR` | Attention 形状检查 | 非法 count、head、width、保留位和 Bank 行号 | 不写 SRAM，报 `store_reject` | P1 |

覆盖特性：`F_GEMM_*`、`F_TE_*`、`F_ATTN_*`。

### 4.4 SFU、VPU 和投影流水

| Test ID | 验证功能 | 主要激励 | 检查结果 | 优先级 |
|---|---|---|---|---|
| `TC_SFU_NONLINEAR` | Softmax、RoPE、RMSNorm、SiLU、SwiGLU | 运行全部对应 opcode，覆盖原地/异地、形状、scale、特殊值和精度配置 | 数值误差在容限内，完成事件正确 | P0 |
| `TC_SFU_ERROR` | SFU 参数和 Bank 约束 | 非法宽度、重叠地址、因果约束和 Bank D 错误使用 | 报 `format_error` 或 `store_reject`，不破坏 SRAM | P1 |
| `TC_VPU_QUANT` | 动态量化 | `0x7c`、`0x73`，测试零行、极值、NaN 和不同 rows/width | INT8、scale 和尾部 mask 正确 | P0 |
| `TC_VPU_DEQUANT` | 反量化和 token scale | `0x7d`、`0x66`、`0x62`，测试合法/非法 scale 和 token 前递 | FP16 结果正确，非法 scale 被拒绝 | P0 |
| `TC_VPU_VECTOR` | 向量加乘和兼容通道 | `0x79`、`0x6d`、`0x36`、`0x37` 及废弃 opcode | 输出正确，废弃指令报格式错误 | P1 |
| `TC_VPU_TRANSPOSE` | 转置、打包和解包 | `0x7b` 的不同 layout、pitch 和行数 | 环回结果 bit-exact，越界请求被拒绝 | P1 |
| `TC_PROJECTION` | 投影定序器 | `0x78`、`0x6f`、`0x6e`，覆盖单权重、双权重、双缓冲和中途 DMA 错误 | 输出与 Golden 结果一致，错误后定序器可恢复 | P0 |

覆盖特性：`F_SFU_*`、`F_VPU_*`。

### 4.5 并发、性能和随机回归

| Test ID | 验证功能 | 主要激励 | 检查结果 | 优先级 |
|---|---|---|---|---|
| `TC_ENGINE_MUTEX` | 默认互斥 | DMA/Copy 与计算引擎同时发射 | 正确阻塞，无仲裁冲突和死锁 | P0 |
| `TC_ALLOWED_OVERLAP` | 四类允许并发 | `concurrent_save`、`concurrent_scale`、`start_weights_early`、Bank D armed | 合法并发真正重叠，非法重叠被阻塞 | P1 |
| `TC_PROFILE` | 性能计数器 | Profile Start/Stop、重复 Start、DMA/GEMM/SFU/VPU 活动和溢出 | 周期计数、HBM handshake 计数和 overflow 正确 | P1 |
| `TC_E2E_DECODE` | 完整 Decode 链 | RMSNorm → Quant → GEMV → RoPE → QK → Softmax → PV → 投影 → Store | 最终 tensor 与 Golden 结果一致 | P0 |
| `TC_E2E_PREFILL` | Prefill 流水 | 多 tile 投影、转置、并发写回和随机 HBM 延迟 | 结果与串行 reference 一致，无死锁 | P1 |
| `TC_RANDOM_STRESS` | 长时间随机压力 | 混合 CSR、DMA、Copy、TE、GEMM、SFU、VPU、错误和反压 | 零 scoreboard 错误、零 SVA 错误、无 watchdog 超时 | P1 |

覆盖特性：`F_CONC_*`、`F_PROF_*`，以及端到端涉及的全部算子特性。

## 5. 回归等级

| 回归 | 内容 |
|---|---|
| Smoke | `TC_SANITY_SMOKE`、`TC_CSR_ACCESS`、`TC_DMA_BASIC`、`TC_GEMM_NATIVE` 简化版、`TC_TE_INTEGER` |
| Nightly | 全部 P0/P1、两个端到端测试和多个随机 seed |
| Signoff | 全部计划用例、长时间随机、多 seed、覆盖率和断言结果 |

## 6. 通过标准

- P0/P1 用例全部通过，未关闭 P0/P1 缺陷为零。
- Scoreboard、SVA 和 watchdog 无错误。
- 50 个功能条目都映射到至少一个 testcase。
- 代码覆盖率和功能覆盖率达到项目定义的目标，未覆盖项必须有明确说明。
