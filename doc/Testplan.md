# TileMC 加速器验证测试计划（Testplan）

- **目标 DUT**：`accel_top`（[DUT_Spec.md](DUT_Spec.md) · [Feature_List.md](Feature_List.md)）
- **仿真平台**：Synopsys VCS + UVM 1.2（编译文件列表：[src/rtl.f](../src/rtl.f)，含 3 个 DataMover funcsim 网表、17 个 unisim 原语与 `glbl`）
- **核心目标**：对全部 **50 项特性**实现 100% 用例映射，通过定向 + 约束随机 + 错误注入 + 端到端 LLM 算子链回归，确保功能正确、并发无竞态、异常可拦截。

---

## 1. 验证策略与环境要点

### 1.1 UVM 验证环境边界（高层视图）
| 接口 / 组件 | 挂载 DUT 端口 | 职责与建模要求 |
|---|---|---|
| **CSR ICB Agent + UVM RAL** | `csr_cmd_*` / `csr_rsp_*`, `host_request`, `cpu_mailbox` | 模拟主控 CPU 配置与指令发射；支持随机 `csr_rsp_ready` 反压与字节写掩码；RAL 覆盖全部 `0x00`–`0x7B` 寄存器 |
| **MEM ICB Agent** | `mem_cmd_*` / `mem_rsp_*` | 模拟 CPU 描述符访存与 Job 状态切换；检查缓存命中周期（0 AXI 拍）与越界响应 |
| **统一 HBM 内存与 25 路 AXI4 Slave Agent** | `m_g[15:0]`, `m_a0/1`, `m_b0/1`, `m_c0/1`, `m_kv0/1`, `m_cpu` | 底层共享统一稀疏 4 GiB 内存模型；内置 `hbm_axi_pair` 地址反置换与 16 路伪通道地址映射；支持逐端口独立随机延迟、反压偏斜、以及 `SLVERR`/`DECERR`/错误 `rlast` 注入 |
| **Scoreboard + Reference Model** | 旁路监测 CSR/AXI/MEM 与片上 SRAM（含后门比对） | 通过 DPI-C/SV Golden Model 预测 DMA、SRAM、矩阵、SFU、VPU 与计数器结果 |
| **SVA Bind 模块** | 绑定 `accel_top` 及内部关键节点 | 实时监控 ICB/AXI 协议、复位时序、Bank 独占与微架构不变量 |

### 1.2 结果比对准则与仿真前置要求
- **Bit-exact 比对**：CSR/邮箱、ICB 桥、DMA/2D-DMA、`OP_COPY`、SRAM 读写前递、原生 W8A8 GEMM/GEMV、传统 TE 整数模式（Mode 0/1/8）、`OP_STORE`/`0x7a`、`tile_transpose`、Profile/HBM 计数器。
- **浮点与近似算子比对**：
  - TE FP16/BF16/混合精度（Mode 2/3/10/11）与 Mode 6 补偿浮点：与 IEEE-754 RNE / FastTwoSum 参考模型按 ULP 容限比对（Mode 6 需专项验证大数抵消误差显著小于 Mode 2）；
  - SFU（Softmax/RoPE/RMSNorm/SiLU/SwiGLU）与 VPU 量化/反量化：加载同一套 `lookup0~2.mem` 模型做逐元素 ULP/绝对相对误差容限检查，并覆盖 `±0`、次正规、极值饱和与 `NaN/Inf`。
- **仿真启动约束**：`rst_n` 必须至少保持低电平 **>100 ns**（建议 200 ns，覆盖 `glbl.GSR` 释放窗口）；通过 `+define+SFU_LUT0_FILE=...` 指定 `src/sfu/lookup0~2.mem` 路径（或将 `.mem` 置于仿真运行目录）。

---

## 2. 测试用例矩阵（Testcase Matrix）

### 2.1 冒烟、复位与 CSR / RAL（`TC_SANITY` / `TC_CSR`）
| Test ID | 覆盖 Feature | 测试场景与激励要点 | 预期结果与检查方式 | 优先级 |
|---|---|---|---|---|
| `TC_SANITY_SMOKE` | `F_RST_01`, `F_RST_03`, `F_CSR_01`, `F_ICB_01`, `F_DMA_01`, `F_SRAM_01` | 上电复位（200 ns）后读固定 ID/Magic/STATUS；邮箱读写；MEM 桥单字读写；Lane 0 Load 128 B → Bank A → Lane 2 Store 回 HBM | `STATUS=0x1C00`，环回数据 bit-exact，无 X 态与 SVA 报错 | P0 |
| `TC_RST_MID_RUN` | `F_RST_02` | 在多路 DMA、原生 GEMM、SFU 活跃中途及触发 `dma_fault` 后注入动态低复位（≥200 ns），释放后重跑完整 DMA + GEMM | 状态机/计数器/`dma_fault` 全部清零，后续任务正常 bit-exact 完成 | P1 |
| `TC_CSR_RAL_ACCESS` | `F_CSR_01`, `F_CSR_02`, `F_RST_03` | 运行 UVM RAL 复位值、读写、Walking-1/0 扫描；遍历 `csr_cmd_wmask` 16 种掩码写 RW 寄存器；用非 `4'hf` 掩码写 `DISPATCH` | 所有 RO/RW/WO 权限正确；局部字节写不影响未选字节；非 `4'hf` 写 Dispatch 回 `csr_rsp_err=1` | P0 |
| `TC_CSR_EVENTS_W1C_RACE` | `F_CSR_03` | 构造 DMA/SFU/Copy/TE 完成事件置位；验证 W1C 清零、写 0 保持、部分 `wmask` 清零；精确构造**同拍事件置位 + 软件 W1C 清零**竞争；测试多轮 `OP_FEED` 下 `tile_seen` 边沿消重 | 同拍新事件不丢失（置位优先于清零）；`tile_valid` 仅在每次 `first=1` 后触发一次事件 | P0 |
| `TC_CSR_DISPATCH_FLOW` | `F_CSR_04`, `F_CSR_05` | 下游忙时发 `DISPATCH` 观测 `csr_cmd_ready` 阻塞至接受；随机拉低 `csr_rsp_ready` 反压；遍历越界地址、非 4B 对齐、未定义偏移、opcode `0`/`>7`、以及 `valid_feed` 全部违例分支 | 阻塞握手与响应稳定性由 SVA 校验；所有非法访问返回 `csr_rsp_err=1` 且不触发下游动作 | P1 |

### 2.2 ICB-HBM 描述符桥（`TC_ICB`）
| Test ID | 覆盖 Feature | 测试场景与激励要点 | 预期结果与检查方式 | 优先级 |
|---|---|---|---|---|
| `TC_ICB_BASIC_ADDR` | `F_ICB_01` | 在 `0x4000_0000`–`0x4FFF_FFFF` 内遍历 8 个 32-bit 字泳道（`addr[4:2]=0..7`）及不同 `wmask` 读写；发起 `addr[31:28]!=4'h4` 非法读写 | AXI 地址为 `0x5xxx_xxxx`，`m_cpu_wstrb` 移位准确，数据 bit-exact；越界直接回 `mem_rsp_err=1` 且无 AXI 发出 | P0 |
| `TC_ICB_CACHE_LIFECYCLE` | `F_ICB_02` | ① 写 `0x4010_000C=2`（`wmask=4'hf`）开启 `worker_owns_job`；② 读 `[0x4010_0448, 0x4110_0000)` 触发 32B `arsize=5` 填充；③ 连读同 32B 行内其余 7 个字验证 0 AXI 命中；④ 跨行替换；⑤ 任意写清缓存；⑥ 写非 `2` 或部分 `wmask` 至 `0x4010_000C` 关闭所有权；⑦ 验证区外读（`<0x4010_0448` / `>=0x4110_0000`）始终 `arsize=2` | Monitor 校验 `arsize`、缓存命中时 `m_cpu_arvalid` 零脉冲、写失效后重新发起 AXI 读 | P1 |
| `TC_ICB_AXI_ERR` | `F_ICB_03` | 在普通读写、缓存填充读、以及写 `0x4010_000C=2` 时分别注入 `m_cpu_rresp=SLVERR/DECERR`、`m_cpu_rlast=0`、`m_cpu_bresp=SLVERR/DECERR` | 全部返回 `mem_rsp_err=1`；缓存不被坏数据置有效；`bresp` 错时不翻转 `worker_owns_job` | P1 |

### 2.3 通用 DMA、2D-DMA 与 `hbm_axi_pair`（`TC_DMA`）
| Test ID | 覆盖 Feature | 测试场景与激励要点 | 预期结果与检查方式 | 优先级 |
|---|---|---|---|---|
| `TC_DMA_4LANES_BASIC` | `F_DMA_01`, `F_DMA_03` | 覆盖 Lane 0/1 Load、Lane 2 Store、Lane 3 KV 双向 Load/Store；测试 64 B 整数倍及非对齐长度（`1, 17, 32, 63, 65, 191, 4096 B`）；地址覆盖低 2 GiB 与 `[0x8400_0000, 4 GiB)` 高区 | HBM↔SRAM 双向数据 bit-exact，尾行未覆盖字节保持原值，高/低 256b 地址置换完全吻合公式 | P0 |
| `TC_DMA_CONC_AND_BANK_CONFLICT` | `F_DMA_02` | ① 4 条通道同时向 Bank 0/1/2/3 并发传输；② 两通道请求同一 Bank 或同通道连发两条命令 | 异 Bank 4 通道并发提速完成；同 Bank / 同通道忙时 `cmd_ready` 自动阻塞，等待释放后顺序完成无数据损坏 | P0 |
| `TC_DMA_PAIR_SKEW_STRESS` | `F_DMA_03` | 在 `hbm_axi_pair` 的 `half=0` 与 `half=1` 两端口注入极端不对称延迟（如口 0 延迟 0 拍、口 1 延迟 20 拍及反向交替）与随机 `arready`/`awready`/`wready`/`rvalid`/`bvalid` 反压 | 长突发（跨多 16-beat DataMover burst）无死锁、无错位，数据 100% bit-exact | P1 |
| `TC_DMA_REJECT_AND_HOLE` | `F_DMA_04` | 逐项注入：`cmd_bytes=0`、`cmd_addr[5:0]!=0`、SRAM 越 4096 行、Lane 0/1 Store、Lane 2 Load、地址落入/起于/跨越 `[0x8000_0000, 0x8400_0000)` 空洞、以及 `hbm_end > 4 GiB`；每条违例后紧跟合法 DMA | 每次违例均置 `EVENTS[11] cmd_reject`，无外部 AXI 发出，且后续合法 DMA 正常完成 | P1 |
| `TC_DMA_FAULT_ISOLATION` | `F_DMA_05` | 对单个通道注入 `half=0/1` `SLVERR`/`DECERR` 混合响应及双口 `rlast` 不一致；验证该通道故障后重发命令与其他 3 条通道并发搬运 | 故障通道置 `dma_error[i]` + 粘滞 `dma_fault[i]` 且后续请求均被 `cmd_reject`；其余 3 通道仍可正常收发 | P1 |
| `TC_DMA_2D_ROWS` | `F_DMA_06` | 执行 `0x71`（2D Load）与 `0x72`（2D Store），覆盖 `hbm_pitch == row_bytes` 与 `hbm_pitch > row_bytes` 多行搬运；注入非法对齐/零行/空洞与底层 AXI 错误 | HBM 二维子矩阵与 SRAM 打包行 bit-exact；非法/错误均报 `EVENTS[13] store_reject` | P1 |

### 2.4 片上 SRAM 与 `OP_COPY`（`TC_SRAM`）
| Test ID | 覆盖 Feature | 测试场景与激励要点 | 预期结果与检查方式 | 优先级 |
|---|---|---|---|---|
| `TC_SRAM_BOUNDARY_MASK` | `F_SRAM_01` | 对 4 个 Bank 的首行（Row 0）、末行（Row 4095）及随机行执行局部字节掩码写入与回读（经 DMA 尾行 + `OP_COPY` + `decode_panel` 半行掩码） | 四 Bank 互不串扰，边界行无回卷，未使能字节保持原值 | P0 |
| `TC_SRAM_BYPASS_HAZARD` | `F_SRAM_02` | 利用计算引擎（如 `vpu_line_request` / `sfu_vector` 原地读写与背靠背命令）构造 `PAIRED_HBM` 寄存写后下一拍同 Bank 同行读：① 全行写命中 `bypass_full`；② 部分掩码写停顿 1 拍；③ 同拍读写同行停顿 | 读回数据 100% 反映最新写入值；Coverage 确认 `bypass_full` 与 `same_row` 均命中 | P1 |
| `TC_SRAM_COPY_ALL` | `F_SRAM_03` | ① 跨 Bank 拷贝（含非 64 B 对齐尾行）；② 同 Bank 前向/后向非重叠拷贝；③ 拷贝期间校验源行写保护与合法性边界；④ 注入 `bytes=0`、源/目的越 4096 行、同 Bank 区间重叠（部分/完全/同起点） | 合法拷贝 bit-exact 且置 `EVENTS[14] copy_done`；非法拷贝置 `EVENTS[15] copy_error` 且不破坏源数据 | P1 |
| `TC_SRAM_BANKB_DUALMODE` | `F_SRAM_04` | 交替运行：`DMA Load → Bank B` → `OP_FEED`（传统模式读 Bank B）→ `0x69` 原生 GEMM（宽模式占用 Bank B）→ `DMA Load/Store Bank B`（恢复传统模式） | 两种模式切换无地址映射错位，Bank B 数据完整无残留冲突 | P1 |

### 2.5 原生 W8A8 GEMM / GEMV 与 16 路权重 DMA（`TC_GEMM`）
| Test ID | 覆盖 Feature | 测试场景与激励要点 | 预期结果与检查方式 | 优先级 |
|---|---|---|---|---|
| `TC_GEMM_NATIVE_SWEEP` | `F_GEMM_01`, `F_GEMM_03` | 扫描 `0x69` GEMM：`k ∈ {32, 64, 256, 1024, 4096, 8192}`、随机 `a_base`/`c_base`/`offset`（含跨 4 KiB 边界）及有符号极值激活/权重 | 16 行 × 512b INT32 输出与 Reference Model 100% bit-exact | P0 |
| `TC_GEMV_BATCH_REPEAT` | `F_GEMM_02`, `F_GEMM_03` | 扫描 `0x6a` GEMV：`k ∈ {2, 32, 1024, 2048, 8192}`；测试 `repeat_m1 ∈ {0, 1, 3, 15}`（`k=1024`）连续输出多组 16 行至 Bank C 递增行 | 全部 `(repeat_m1+1)×16` 行 INT32 输出 bit-exact | P0 |
| `TC_GEMM_WEIGHT_STRESS` | `F_GEMM_03` | `k=8192` + `repeat_m1=3` 触发大量 4 KiB 拆突发与 512-stripe 环形缓冲回绕；对 16 路 `m_g[15:0]` 施加高度不均衡延迟与随机 `arready`/`rvalid` 抖动 | SVA 校验任意通道在途 `used <= 384`；计算结果 bit-exact 无死锁 | P1 |
| `TC_GEMM_ILLEGAL_AND_FAULT` | `F_GEMM_04` | ① 遍历全部非法参数（`k=0`/`>8192`/奇数/GEMM 非 32 倍数/`offset[4:0]!=0`/超 256 MiB/`a_base` 或 `c_base` 越界/GEMM `repeat_m1!=0`/`g_bad`）；② 运行中向随机一路 `m_g[i]` 注入 `rresp=SLVERR/DECERR` 或提前/缺失 `rlast` | 非法参数立返 `store_reject`；权重口故障安全排空所有 16 路未决请求后置 `store_reject`，引擎回到 ready 可继续下条指令 | P1 |

### 2.6 传统 32×32 Tensor Engine 与写回（`TC_TE`）
| Test ID | 覆盖 Feature | 测试场景与激励要点 | 预期结果与检查方式 | 优先级 |
|---|---|---|---|---|
| `TC_TE_INT_MODES` | `F_TE_01`, `F_TE_02`, `F_TE_05` | 分别运行 Mode `0`（INT4×INT4）、Mode `1`（INT8×INT8）、Mode `8`（INT8×INT4）；覆盖单步/多步分批 `accumulate=1`、`b_stride ∈ {1, 2, 16}`、极值符号饱和边界；用 `OP_STORE` 写回 64 行 | `tile_valid` 准时触发，64 行 INT32 经 Scoreboard 100% bit-exact | P0 |
| `TC_TE_FP_MIXED_MODES` | `F_TE_01`, `F_TE_03`, `F_TE_05` | 分别运行 Mode `2`（FP16）、Mode `3`（BF16）、Mode `10`（FP16×INT4）、Mode `11`（FP16×INT8）；激励覆盖 ±0、次正规、大数饱和、NaN/Inf；分别用 `OP_STORE` 与 `0x7a`（`row_count=1,16,32`, `row_stride=1,4`）写回 | 输出与 IEEE-754 参考模型匹配（符合 RNE / 特殊值规则）；`0x7a` 越界与 `OP_STORE dst_row>4032` 触发 reject | P1 |
| `TC_TE_MODE6_COMPENSATED` | `F_TE_04`, `F_TE_05` | 运行 Mode `6` 原子 Tile（`steps ∈ {1, 16, 64, 256}`, `first=1,last=1,acc=0`）；专门构造大数+多小数累加后大数抵消样本，对比 Mode 2 与 Mode 6 输出 | Mode 6 结果匹配 FastTwoSum 参考模型，抵消精度显著优于普通 Mode 2 | P1 |

### 2.7 Decode Attention 流式计算（`TC_ATTN`）
| Test ID | 覆盖 Feature | 测试场景与激励要点 | 预期结果与检查方式 | 优先级 |
|---|---|---|---|---|
| `TC_ATTN_QK_PV_SWEEP` | `F_ATTN_01` | 联合测试 `0x64`（QK）与 `0x63`（PV）：覆盖 `heads ∈ {1, 2, 4}`、`width_in ∈ {1, 2}`（32/64 维）、以及边界与非对齐 `count ∈ {1, 15, 16, 17, 31, 33, 128, 768}` | 校验 Bank C 结果匹配 Mode 6 参考模型，非对齐尾列严格零填充，半行写掩码不破坏同 64 B 行相邻半区 | P0 |
| `TC_ATTN_ILLEGAL_SHAPE` | `F_ATTN_02` | 注入 `count=0`/`769`、`heads=0`/`5`、`width_in=0`/`3`、保留位非零、Bank B/C 行越 4096 | 立返 `EVENTS[13] store_reject` 且不发起任何 SRAM 写 | P1 |

### 2.8 SFU 非线性算子（`TC_SFU`）
| Test ID | 覆盖 Feature | 测试场景与激励要点 | 预期结果与检查方式 | 优先级 |
|---|---|---|---|---|
| `TC_SFU_SOFTMAX` | `F_SFU_01`, `F_SFU_05` | 覆盖 `0x77`（固定 32×32）与 `0x65`（`cols ∈ {1, 17, 32, 64, 768}`, `rows ∈ {1, 8, 32}`）；测试 `causal=0/1`、`scale` 缩放、原地（`src==dst`）与异地写回、极端全负/全极大值防溢出、以及 `cfg_lut_accurate=0/1` | 每行概率和≈1.0，因果掩码上三角严格为 0，逐元素误差在 ULP 容限内 | P0 |
| `TC_SFU_ROPE_RMS` | `F_SFU_02`, `F_SFU_05` | ① `0x75` RoPE：覆盖多 `heads`/多 `width`、自定义 `sin/cos` 表与 `cfg_lut_accurate`；② `0x74` RMSNorm：覆盖 `width ∈ {32, 64, 128, 256, 1024}`、不同 `gamma` 与 `cfg_rms_accurate=0/1` | 与参考模型逐元素误差在容限内；验证精确模式误差不劣于默认模式 | P0 |
| `TC_SFU_SILU_SWIGLU` | `F_SFU_03`, `F_SFU_05` | ① `0x34` SiLU（`heads=1..4`，原地/异地），校验完成触发 `EVENTS[9] done`；② `0x76` SwiGLU（`src/dst` 同 Bank、`up` 异 Bank），校验完成触发 `EVENTS[12] store_done` | 事件位归属正确，数值与参考模型一致 | P1 |
| `TC_SFU_NEGATIVE` | `F_SFU_05`, `F_SFU_04` | 注入各算子非法参数：Softmax `cols=0/769` 或 `causal && cols<rows`、部分重叠；RMSNorm 非 2 的幂宽度或 Bank 冲突；RoPE `sin/cos` 与源重叠；`0x67`/`0x68` 操作数不在 Bank D | 全部立返 `format_error` / `store_reject`，不破坏 SRAM 内容 | P1 |

### 2.9 VPU 数据流算子与兼容通道（`TC_VPU`）
| Test ID | 覆盖 Feature | 测试场景与激励要点 | 预期结果与检查方式 | 优先级 |
|---|---|---|---|---|
| `TC_VPU_QUANT_DYNAMIC` | `F_VPU_01` | 运行 `0x7c`（`rows ∈ {1, 4, 32}`, `width ∈ {64, 256, 1024}`）与 `0x73`（`rows=1` 与 `32` 直连操作数打包）；包含全零行、极值行与 NaN 行注入 | INT8 输出与 FP32 per-row scale 与参考模型一致；全零行安全量化；非法参数/NaN 置 `store_reject` | P0 |
| `TC_VPU_DEQUANT_AND_FWD` | `F_VPU_02` | ① `0x7d` Tile 反量化（含 gamma/beta 末行越界拒绝）；② `0x66` 原生向量反量化（覆盖非 16/32 对齐 `elements ∈ {1, 15, 16, 17, 33, 128}` 尾行写掩码）；③ `0x62` 复用刚完成的单行 `0x7c` `token_scale`；④ 验证 `OP_PROFILE_START/STOP` 或 `quant_reject` 后 `0x62` 因 `token_valid=0` 使用 0 scale 被拒；⑤ 注入负/0/NaN/Inf scale 与 `src/dst` 重叠 | FP16 输出在容限内；尾部未选字节不被覆盖；`token_scale` 前递与清除语义精确无误；非法 scale 报 `store_reject` | P0 |
| `TC_VPU_LINE_ADD_MUL` | `F_VPU_03` | 运行 `0x79`（整行加）与 `0x6d`（整行乘），覆盖 `lines ∈ {1, 4, 64, 512}` 与 3 Bank 组合；注入同 Bank 冲突与越界 | 输出匹配 FP16 RNE 参考模型；同 Bank / 越界触发 `store_reject` | P1 |
| `TC_VPU_TRANSPOSE_PACK` | `F_VPU_04` | 运行 `0x7b` 覆盖：`layout=0` 单面板与批量（`pitch[15]=1`）32×32 转置；`layout=1/2`（`PACK_SFU`/`UNPACK_SFU`）2 行与 `pitch[15]=1` 4 行流水打包/解包环回；注入同 Bank/越界 | 环回与转置结果 100% bit-exact；非法配置报 `store_reject` | P1 |
| `TC_VPU_PROJECTION_SEQ` | `F_VPU_05` | 覆盖 `0x78`（单权重 `compact_b` 与大 `width` 跨 B/D 模式）、`0x6f`（双权重 Lane 1+3）、`0x6e`（4-slot 双缓冲），涵盖多 tile `columns ∈ {32, 64, 128, 256}`；注入非法参数与中途权重口 AXI 错误 / 非法 Scale | 全自动流水输出与 Golden 矩阵乘+反量化一致；中途故障排空所有在途 DMA 后置 `store_reject` 且不锁死定序器 | P0 |
| `TC_VPU_LEGACY_AND_UNSUP` | `F_VPU_06` | 运行 `0x36` VEC（ADD/MUL/SCALE/CLAMP/COPY2D）与 `0x37` Format；逐一发射废弃操作码 `0x30, 0x31, 0x32, 0x33, 0x35` | `0x36`/`0x37` 正确完成并置 `EVENTS[9] done`；5 个废弃码均立返 `EVENTS[10] format_error` + `EVENTS[13] store_reject` | P2 |

### 2.10 多引擎互斥与 4 类显式并发（`TC_CONC`）
| Test ID | 覆盖 Feature | 测试场景与激励要点 | 预期结果与检查方式 | 优先级 |
|---|---|---|---|---|
| `TC_CONC_DEFAULT_MUTEX` | `F_CONC_01` | 在任意 DMA / Copy 活跃期间尝试发射非白名单 SFU/FEED/STORE，以及在计算活跃期间尝试发射 DMA/Copy | `ready` 信号正确阻塞 `DISPATCH` 直至前序引擎完成，无仲裁冲突与死锁，结果全部正确 | P0 |
| `TC_CONC_SAVE_OVERLAP` | `F_CONC_02` | ① Lane 2 正将 Bank C `[0..63]` 写回 HBM 时，立即并发发射目标为 Bank C `[128..191]` 的投影指令（验证真正并发重叠）；② 构造目标区间与 `[0..63]` 重叠的负例 | 正例在 Lane 2 未结束前即启动投影且两份结果均正确；负例阻塞等待 Lane 2 完成后才发射 | P1 |
| `TC_CONC_SCALE_QUANT` | `F_CONC_03` | ① Lane 3 正向 Bank C `[64..95]` 加载 Scale 时，立即并发发射 `0x73`（源 Bank A、目的 Bank B、`gamma=C[0..1]`）；② 构造 `gamma` 重叠或源/目的在 Bank C 的负例 | 正例并发执行且 Scale 与量化输出均 bit-exact；负例正确阻塞 | P1 |
| `TC_CONC_EARLY_WEIGHTS` | `F_CONC_04` | ① Lane 0 正向 Bank A Row 0 加载激活（给 Lane 0 施加延迟）时提前发射投影指令；② 在同一并发窗口下向 Lane 0 注入 AXI `SLVERR` | 正例权重提前开始预取，SVA 确认 `dma_busy[0]==1` 期间零 Bank A 读；Lane 0 出错时投影安全中止报 `store_reject` | P1 |
| `TC_CONC_ARMED_BANKD_SFU` | `F_CONC_05`, `F_SFU_04` | ① 先发 `0x67`（Softmax）或 `0x68`（RoPE）预武装 Bank D；② 紧发单权重 `compact_b` 投影（`width<=4096`），观测首拍物理 MAC 自动触发 Bank D 后台 SFU 并发运行；③ 负例：预武装后发双权重 `0x6f` 或 `width>4096` 投影 | 后台 SFU 与投影结果均正确，SVA 确认全程零 Bank D 端口冲突；负例被 `sfu_issue_ready` 阻塞 | P1 |

### 2.11 性能统计、端到端场景与随机压力（`TC_PROF` / `TC_E2E` / `TC_RAND`）
| Test ID | 覆盖 Feature | 测试场景与激励要点 | 预期结果与检查方式 | 优先级 |
|---|---|---|---|---|
| `TC_PROF_COUNTERS_ACCURACY` | `F_PROF_01`, `F_PROF_02` | 开启 `OP_PROFILE_START`，连续执行 DMA Load（Lane 0/1/3）、原生 GEMM（16 路 `m_g`）、SFU、VPU，期间再发一次冗余 `OP_PROFILE_START`（不应清零），最后 `OP_PROFILE_STOP`；核对所有计数；另用后门预置 `accepted[i]=32'hFFFF_FFFE` 验证溢出标志 | `profile_cycles == end_tick - begin_tick`；5 组周期计数与 Monitor 统计零误差；22 路 `HBM_ACCEPT` 精确等于各口 `rvalid && rready` 拍数；溢出置 `HBM_OVERFLOW[i]=1` 且重新 Start 清零 | P1 |
| `TC_E2E_LLM_DECODE_STEP` | `F_GEMM_01..02`, `F_ATTN_01`, `F_SFU_01..03`, `F_VPU_01..03`, `F_DMA_01`, `F_PROF_01..02` | 模拟单层 LLM Decode 完整算子链：`RMSNorm(0x74) → Quant(0x7c) → QKV GEMV(0x6a) → Native Dequant(0x62/0x66) → RoPE(0x75) → KV DMA → QK(0x64) → Softmax(0x65) → PV(0x63) → O-Proj → Residual Add(0x79) → SwiGLU(0x76) → Down-Proj → DMA Store` | 整层最终输出 Tensor 与 Python/DPI-C Golden 误差在端到端容限内，全程无事件丢失与超时 | P0 |
| `TC_E2E_LLM_PREFILL_PIPE` | `F_VPU_04..05`, `F_CONC_02..05`, `F_DMA_02`, `F_DMA_06`, `F_TE_04` | 模拟 Prefill 流水调度：组合使用 4-slot 投影（`0x6e`）、`concurrent_save`、`start_weights_early`、`armed` Bank D RoPE/Softmax、32×32 转置（`0x7b`）与 2D 写回（`0x72`），叠加随机 HBM 延迟 | 所有重叠阶段输出与顺序参考模型一致，总耗时显著低于串行基线 | P1 |
| `TC_RAND_MIXED_STRESS` | 全量 P0/P1 特性随机组合 | 约束随机 Sequence：长跑混合发射合法/非法 CSR、MEM 缓存读写、4 通道随机长度 DMA、Copy、8 模式 TE、原生 GEMM/GEMV、全部 SFU/VPU 算子与 4 类并发，叠加随机 AXI/ICB 反压（跑多种子） | 零 Scoreboard 错、零 SVA 错、零死锁/Watchdog 超时，快速拉升代码与功能覆盖率 | P1 |

---

## 3. 功能覆盖率计划（Functional Coverage）

| Covergroup | 采样点 | 关键 Coverpoints 与 Cross Bins |
|---|---|---|
| `CG_CSR` | `csr_cmd/rsp` 握手 | 所有有效/无效偏移、`wmask`（`4'hf`/单字节/半字/非连续）、`DISPATCH` opcode `0..7`、`EVENTS` 单 bit 清除 × 同拍并发置位、`csr_rsp_ready` 反压 |
| `CG_ICB_CACHE` | `icb_hbm_bridge` | 窗口内外地址、`worker_owns_job` 0↔1 转换、缓存状态（miss fill / hit / write-invalidate / tag replace）、`addr[4:2]` 8 泳道、AXI `rresp`/`bresp`/`rlast` 异常 |
| `CG_DMA_PAIR` | `dma_sram_subsys` & `hbm_axi_pair` | `lane(0..3)` × `load/store` × `bank(0..3)` × 长度桶（非对齐/64B/多 burst）、HBM 地址段（`<2G` / 空洞 / `>=0x8400_0000`）、双口 `rresp`/`bresp` 组合、`rlast` 不一致、活跃并发通道数（1..4） |
| `CG_SRAM_HAZARD` | `sram_fabric` & `bank_b_sram` | 4 Bank × 首/中/末行、`bypass_full` 命中、`older_write` 停顿、`same_row` 停顿、`OP_COPY`（跨 Bank / 同 Bank 非重叠 / 重叠错 / `protect_src` 触发）、Bank B 宽/传统模式切换 |
| `CG_GEMM_WEIGHT` | `gemm_engine` & `weight_dma` | `0x69` vs `0x6a`、`k` 边界桶、`repeat_m1`（0 / >0）、4 KiB 突发拆分、预约水位达到 384 满额、16 路任意口 `rresp`/`rlast` 注入 |
| `CG_TE_MODES` | `gemm_engine` / `operand_issue` | 8 种 `mode`（0,1,2,3,6,8,10,11） × `{first,last,accumulate}` × `b_stride`（1 / >1）、Mode 6 `steps`（1/中/256）、`OP_STORE` vs `0x7a` |
| `CG_ATTN_SHAPE` | `decode_panel` | QK vs PV × `heads(1..4)` × `width_in(1,2)` × `count`（1 / 非16对齐 / 16对齐 / 非32对齐 / 768） |
| `CG_SFU_VPU` | `system_top` / `sfu_vector` | 全部 `GC_OP` 操作码、Softmax `causal` × 原地/异地、RMSNorm 宽度 2 的幂、`SFU_ACC_CFG` 组合、`0x7c`/`0x73` rows、`0x62` `token_valid` 命中/失效、`0x7b` 4 种 layout、`0x78`/`0x6f`/`0x6e`（含 `compact_b`） |
| `CG_CONC_OVERLAP` | `system_top` | 4 类白名单并发（`concurrent_save`, `concurrent_scale`, `start_weights_early`, `armed`）分别采样 **合法并发放行** 与 **违例条件拦截** 两类交叉 |
| `CG_PROF_ERR` | `csr_ctrl` | 全部 `EVENTS[0..15]` 置位覆盖、`dma_fault[3:0]` 逐位触发、`HBM_OVERFLOW` 触发、Profile 窗口重叠重复 Start/Stop |

---

## 4. 关键 SVA 断言清单（Assertions）

| SVA ID | 绑定位置 | 断言规则（Invariant） | 类别 |
|---|---|---|---|
| `SVA_01` | `accel_top` | 仿真启动及每次复位期间，`rst_n` 低电平脉宽满足 `>100 ns`（避开 `glbl.GSR` 干扰）；释放后关键输出控制信号无 X/Z | 复位/X 态 |
| `SVA_02` | `csr_*` / `mem_*` | ICB 协议稳定性：`cmd_valid && !cmd_ready` 时 `addr/read/wdata/wmask` 保持不变；`rsp_valid && !rsp_ready` 时 `rdata/err` 保持不变 | 协议 |
| `SVA_03` | 25 路 AXI4 端口 | 标准 AXI4 握手稳定性（AR/AW/W 有效未就绪时 payload 恒定、R/B 合法响应、W 拍数与 `awlen+1` 及 `wlast` 精确匹配） | 协议 |
| `SVA_04` | `hbm_axi_pair` | 内部 `s_araddr`/`s_awaddr` 满足 64 B 对齐、高 32 位为 0、`size=6`、`burst=INCR`；且双口外部地址严格等于 `half_address` | 数据通路 |
| `SVA_05` | `dma_sram_subsys` | 任意时刻不允许两条活跃 DMA 通道占用同一个 SRAM Bank；一旦 `dma_fault[i]` 置位，在下次复位前保持粘滞且该通道不再启动新传输 | 仲裁/容错 |
| `SVA_06` | `sram_fabric` | 4-Bank 读写 `rd_owner`/`wr_owner` 选择器无多热冲突；`OP_COPY` 激活期间禁止写入尚未读完的源行区间 | 存储安全 |
| `SVA_07` | `bank_b_sram` | 原生 GEMM/GEMV 置 `wide=1` 期间，传统口 `legacy_re`/`legacy_we` 必须全为 0（双模严格互斥） | 存储安全 |
| `SVA_08` | `weight_dma` | 16 路每口未回收预约数 `reserved - consumer` 绝不超过 512（且发新 AR 时满足 `used <= 384`），防止环形缓冲覆写未读权重 | 流控安全 |
| `SVA_09` | `system_top` | `start_weights_early` 场景下，当 `projecting && dma_busy[0]` 时，`compute_rd_valid` 绝不允许读 Bank A（禁止提前消费未搬完激活） | 并发安全 |
| `SVA_10` | `system_top` | `armed == 1` 期间，Bank D 仅允许后台 SFU 访问，禁止其他计算/DMA/投影权重写入 Bank D（零 Bank D 冲突） | 并发安全 |
| `SVA_11` | `csr_ctrl` | `EVENTS` 任意一位在同拍同时发生 `new_events[k]==1` 与 `clear_events[k]==1` 时，下一拍 `events[k]` 必须保持为 1 | 控制安全 |
| `SVA_12` | `csr_ctrl` / `system_top` | `profile_active == 0` 时 5 组周期计数与 22 路 `HBM_ACCEPT` 冻结不变；每次 `DISPATCH` 合法操作最终必在 Watchdog 门限内返回响应（无永久挂死） | 活性/统计 |

---

## 5. 回归策略与签核准出标准（Signoff Criteria）

| 回归级别 | 运行频率 | 包含用例集 | 目标时长 |
|---|---|---|---|
| **Smoke** | 每次 RTL / 环境提交 | `TC_SANITY_SMOKE`, `TC_CSR_RAL_ACCESS`, `TC_DMA_4LANES_BASIC`, `TC_GEMM_NATIVE_SWEEP`（小 K）, `TC_TE_INT_MODES`（简版） | < 5 min |
| **Nightly** | 每日构建 | 全部 **P0 + P1** 定向用例 + `TC_E2E_LLM_DECODE_STEP` + `TC_E2E_LLM_PREFILL_PIPE` + `TC_RAND_MIXED_STRESS`（10 seeds） | 1–2 h |
| **Weekly / Signoff** | 每周 / 里程碑冻结 | 全量 **P0 + P1 + P2** + 多种子长跑压力（≥50 seeds）+ 全量代码/功能覆盖率合并与审阅 | 4–8 h |

### 签核准出（Signoff Exit Criteria）
1. **用例通过率**：全部 P0 / P1 / P2 测试用例 **100% PASS**，无未关闭 P0/P1 级别 Bug。
2. **断言与洁净度**：所有 12 项 SVA **0 失败**，无未知态（X-prop）传播、无内存泄漏或 Watchdog 超时。
3. **功能覆盖率**：`Feature_List.md` 50 项特性 **100% 映射且验证通过**；P0/P1 Covergroups 达成 **100%**（所有合法 bin 命中，exclusion 须有评审记录）。
4. **代码覆盖率**（排除 Xilinx `src/ip/` 与 `src/simlib/` 第三方网表，统计 `src/` 自研 RTL）：Line ≥ 95%、Branch ≥ 92%、FSM State/Transition ≥ 95%、Toggle ≥ 90%（剩余未覆盖项逐条给出 Waiver 说明）。
