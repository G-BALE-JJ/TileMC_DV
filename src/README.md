# TileMC_DV RTL Source Package (VCS / UVM Ready)

本目录是从原 50MHz CU16×16 工程整理出的 **VCS 可直接单步编译版 DUT 源码**：
- **已剔除**：Alveo U50 板级壳子（`u50_board_top.sv`）、开源 RISC-V 核 `u50_e203_cpu`（`e203/core/`、`e203/general/`）、上板脚本和旧测试台。
- **已保留**：100% 自研加速器硬件（`csr_ctrl` + `icb_hbm_bridge` + `4×hbm_axi_pair` + `system_top`），统一封装在新顶层 **`accel_top`**（`top/accel_top.sv`）。
- **已解决 FPGA IP**：通过 Vivado 2024.2 对 3 个 AXI DataMover IP 导出官方纯 Verilog 功能仿真网表（`ip/dma_*_512.v`，无 VHDL、无加密），并抽取了精确闭合的 17 个 Xilinx `unisims` 原语与 `glbl.v`（位于 `simlib/`）。目标 VCS 环境**无需安装 Vivado，也无需 VCS-MX 混仿许可**。

---

## 目录结构

```text
src/
├── rtl.f                  # 总 filelist（推荐 VCS 用 -F 引用）
├── rtl_only.f             # 仅自研 RTL 列表
├── ip_simlib.f            # 仅 Xilinx DataMover 网表 + unisims + glbl.v
├── top/                   # accel_top (DUT 顶层), system_top, sfu_vpu_top, csr_ctrl, icb_hbm_bridge
├── engine/                # gemm_engine (16×16 矩阵主引擎)
├── te/                    # tensor_engine, tensor_unit, cu_core, fp16_arith, decode_panel 等
├── memory/                # sram_fabric, bank_b_sram, line_bridge, row_select
├── dma/                   # weight_dma, dma_channel, dma_sram_subsys, hbm_dma_top, hbm_axi_pair 等
├── sfu/                   # sfu_vector, sfu_top, sfu_nice, lookup0~2.mem 等
├── vpu/                   # vec_engine, format_engine, format_lane, quant_rows, tile_transpose 等
├── common/                # accel_defs.vh, fp16_utils.sv, fp16_converter.v
├── ip/                    # dma_reader_512.v, dma_writer_512.v, dma_kv_512.v (Vivado funcsim)
└── simlib/                # glbl.v + unisims/ (17 个纯 Verilog 原语，含 DSP48E2)
```

---

## VCS 编译与仿真说明

### 1. 推荐 VCS 单步编译命令
在任意仿真工作目录执行（使用 **`-F`** 使 `rtl.f` 内相对路径自动按 `rtl.f` 所在目录解析）：

```bash
# 先将 SFU 查表文件软链接到当前仿真运行目录（或通过 +define+SFU_LUT0_FILE=... 指定）
ln -sf /path/to/TileMC_DV/src/sfu/lookup*.mem .

# 编译 DUT + UVM TB（注意同时指定 -top <tb_top> 和 -top glbl）
vcs -full64 -sverilog -ntb_opts uvm-1.2 -timescale=1ns/1ps -debug_access+all \
    -F /path/to/TileMC_DV/src/rtl.f \
    <your_uvm_tb_files.sv> \
    -top <your_tb_top> -top glbl \
    -l compile.log
```

> **重要提示（关于 `glbl.GSR` 复位时序）**：
> Xilinx `unisims` 原语（`FDRE`/`RAMB36E2`/`DSP48E2`）会在仿真前 **100 ns**（`glbl.ROC_WIDTH = 100000 ps`）拉高全局置复位信号 `glbl.GSR`。UVM Testbench 的复位序列应确保 **`rst_n` 至少持续拉低超过 100 ns（建议 200 ns）后再释放**，避免在 GSR 尚未释放时提前发激励。

---

## 顶层 DUT (`accel_top`) 接口概览

| 接口组 | 方向/说明 | 对应模块 |
|---|---|---|
| `clk`, `rst_n` | 50 MHz 同步时钟、低有效复位 | 全局 |
| `csr_cmd_*`, `csr_rsp_*` | 32-bit ICB 从口（基址 `0x1000_0000`），驱动全部 CSR 与调度发射 | `csr_ctrl` |
| `host_request[31:0]`, `cpu_mailbox[31:0]` | 主机请求 / 邮箱寄存器（CSR `0x05` / `0x04`） | `csr_ctrl` |
| `mem_cmd_*`, `mem_rsp_*` | 32-bit ICB 从口（基址 `0x4000_0000`），带 32B 描述符行缓存 | `icb_hbm_bridge` |
| `m_g_*` (`[15:0]`) | 16 路 256-bit AXI4 只读权重口（高 4 位地址自动拼通道号 `0..15`） | `weight_dma` |
| `m_a0/a1`, `m_b0/b1` | 成对 256-bit AXI4 只读口（由 512-bit DMA A/B 拆分） | `hbm_axi_pair` |
| `m_c0/c1` | 成对 256-bit AXI4 只写口（由 512-bit DMA C 拆分） | `hbm_axi_pair` |
| `m_kv0/kv1` | 成对 256-bit AXI4 读写口（由 512-bit DMA KV 拆分） | `hbm_axi_pair` |
| `m_cpu_*` | 1 路 256-bit AXI4 读写口 | `icb_hbm_bridge` |

---

## 模块与宏名称精简对照表

| 原模块/文件名 | 新模块名 | 新文件路径 |
|---|---|---|
| `u50_board_accel`（去 E203 核） | `accel_top` | `top/accel_top.sv` |
| `u50_system_top` (`system_4g.sv`) | `system_top` | `top/system_top.sv` |
| `param_top` (`u50_compute_dma_top.sv`) | `sfu_vpu_top` | `top/sfu_vpu_top.sv` |
| `u50_e203_control` | `csr_ctrl` | `top/csr_ctrl.sv` |
| `u50_icb_hbm` | `icb_hbm_bridge` | `top/icb_hbm_bridge.sv` |
| `g256_engine` | `gemm_engine` | `engine/gemm_engine.sv` |
| `g256_te` / `g256_tu` / `CU` | `tensor_engine` / `tensor_unit` / `cu_core` | `te/tensor_engine.sv`, `tensor_unit.sv`, `cu_core.v` |
| `compact.v` / `u50_product_half_pipe` | `fp16_arith.v` / `product_half_pipe` | `te/fp16_arith.v`, `product_half_pipe.v` |
| `g256_decode_panel` / `g256_panel_banks` | `decode_panel` / `panel_banks` | `te/decode_panel.sv` |
| `u50_operand_issue` / `u50_tile_store` | `operand_issue` / `tile_store` | `te/operand_issue.sv`, `tile_store.sv` |
| `u50_sram_fabric` / `g256_bank_b` | `sram_fabric` / `bank_b_sram` | `memory/sram_fabric.sv`, `bank_b_sram.sv` |
| `u50_line_bridge` / `u50_row_select` | `line_bridge` / `row_select` | `memory/line_bridge.sv`, `row_select.sv` |
| `g256_weight_dma` / `u50_dma_lane` | `weight_dma` / `dma_channel` | `dma/weight_dma.sv`, `dma_channel.sv` |
| `u50_dma_sram_subsystem` / `u50_hbm_dma_top` | `dma_sram_subsys` / `hbm_dma_top` | `dma/dma_sram_subsys.sv`, `hbm_dma_top.sv` |
| `u50_hbm_axi_pair` / `u50_dma_store_rows` / `u50_projection_seq` | `hbm_axi_pair` / `dma_store_rows` / `projection_seq` | `dma/hbm_axi_pair.sv`, `dma_store_rows.sv`, `projection_seq.sv` |
| `param_nice` (`golem_fp16_sfu_nice.sv`) | `sfu_nice` | `sfu/sfu_nice.sv` |
| `g256_native_dq` / `u50_transpose_tile` | `native_dequant` / `tile_transpose` | `vpu/native_dequant.sv`, `tile_transpose.sv` |
| `golem_quant_math` / `golem_format_mul_pipe` | `quant_math_pkg` / `format_mul_pipe` | `vpu/quant_math_pkg.sv`, `format_mul_pipe.sv` |
| `sfu_format_engine` / `sfu_format_lane` / `v2_batch_ram` | `format_engine` / `format_lane` / `batch_ram` | `vpu/format_engine.sv`, `format_lane.sv` |
| `u50_vpu_format` / `u50_attention_store` / `u50_dequant_store` | `vpu_format` / `attention_store` / `dequant_store` | `vpu/*.sv` |
| `u50_quant_rows*` / `u50_output_buffer` / `u50_xor32` | `quant_rows*` / `output_buffer` / `xor32_ram` | `vpu/*.sv` |
| `golem_defs.vh` / `golem_fp16_converter` | `accel_defs.vh` / `fp16_converter` | `common/accel_defs.vh`, `fp16_converter.v` |
| `golem_hbm_{reader,writer,kv}_512` | `dma_{reader,writer,kv}_512` | `ip/dma_{reader,writer,kv}_512.v` |
