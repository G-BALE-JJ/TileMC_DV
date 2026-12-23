// Master VCS/UVM filelist for TileMC_DV DUT (accel_top + Xilinx IP funcsim + unisims).
// Usage from any directory (use -F so paths resolve relative to this file):
//   vcs -full64 -sverilog -ntb_opts uvm-1.2 -timescale=1ns/1ps \
//       -F /data/jjgong/TileMC_DV/src/rtl.f \
//       <your_tb_files> -top <your_tb_top> -top glbl

+define+DMA_512
+define+PAIRED_HBM
+define+HBM_STACK0_4G
+define+SRAM_URAM
+define+QUANT_PIPE
+define+VPU_W4_BANKED_C
+define+VPU_REGISTER_FORMAT_PAGES
+define+VPU_BOUNDED_DEQUANT

+incdir+common
+incdir+sfu

// 1. Xilinx global & minimal unisims primitives (pure Verilog)
simlib/glbl.v
simlib/unisims/CARRY8.v
simlib/unisims/DSP48E2.v
simlib/unisims/FDRE.v
simlib/unisims/FDSE.v
simlib/unisims/GND.v
simlib/unisims/LUT1.v
simlib/unisims/LUT2.v
simlib/unisims/LUT3.v
simlib/unisims/LUT4.v
simlib/unisims/LUT5.v
simlib/unisims/LUT6.v
simlib/unisims/RAM32M.v
simlib/unisims/RAM32M16.v
simlib/unisims/RAMB18E2.v
simlib/unisims/RAMB36E2.v
simlib/unisims/SRL16E.v
simlib/unisims/VCC.v

// 2. Xilinx AXI DataMover functional netlists (pure Verilog, Vivado 2024.2 funcsim)
ip/dma_reader_512.v
ip/dma_writer_512.v
ip/dma_kv_512.v

// 3. Packages & common utilities
common/fp16_utils.sv
vpu/quant_math_pkg.sv
common/fp16_converter.v

// 4. Tensor Engine (16x16 CU array)
te/fp16_arith.v
te/product_half_pipe.v
te/cu_core.v
te/tensor_unit.sv
te/tensor_engine.sv
te/decode_panel.sv
te/operand_issue.sv
te/tile_store.sv

// 5. On-chip SRAM fabric & Bank B
memory/bank_b_sram.sv
memory/row_select.sv
memory/line_bridge.sv
memory/sram_fabric.sv

// 6. DMA & HBM AXI pair splitters
dma/weight_dma.sv
dma/dma_channel.sv
dma/dma_sram_subsys.sv
dma/dma_store_rows.sv
dma/hbm_axi_pair.sv
dma/hbm_dma_top.sv
dma/projection_seq.sv

// 7. SFU (Softmax / RMSNorm / RoPE / SiLU)
sfu/sfu_params.sv
sfu/pv_lines.sv
sfu/sfu_exp_lut_fp16.sv
sfu/sfu_rsqrt_lut_fp16.sv
sfu/sfu_rsqrt_refine_pipe.sv
sfu/silu_lut.sv
sfu/sfu_vector.sv
sfu/sfu_top.sv
sfu/sfu_nice.sv

// 8. VPU (Vector / Format / Quant / Dequant / Transpose)
vpu/output_buffer.sv
vpu/format_mul_pipe.sv
vpu/format_lane.sv
vpu/format_engine.sv
vpu/vpu_format.sv
vpu/vec_engine.sv
vpu/vpu_line_request.sv
vpu/native_dequant.sv
vpu/attention_store.sv
vpu/dequant_store.sv
vpu/quant_rows.sv
vpu/quant_rows_buffered.sv
vpu/quant_write_queue.sv
vpu/tile_transpose.sv

// 9. GEMM engine, CSR controller, ICB bridge & DUT top
engine/gemm_engine.sv
top/sfu_vpu_top.sv
top/system_top.sv
top/csr_ctrl.sv
top/icb_hbm_bridge.sv
top/accel_top.sv
