// Self-contained RTL filelist (without Xilinx IP netlists or unisims simlib).
// Recommended usage with VCS from any working directory:
//   vcs -sverilog -F <path_to_src>/rtl_only.f ...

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

// 1. Packages & common utilities (compile first)
common/fp16_utils.sv
vpu/quant_math_pkg.sv
common/fp16_converter.v

// 2. Tensor Engine (16x16 CU array)
te/fp16_arith.v
te/product_half_pipe.v
te/cu_core.v
te/tensor_unit.sv
te/tensor_engine.sv
te/decode_panel.sv
te/operand_issue.sv
te/tile_store.sv

// 3. Memory fabric & Bank B
memory/bank_b_sram.sv
memory/row_select.sv
memory/line_bridge.sv
memory/sram_fabric.sv

// 4. DMA & AXI pair splitters
dma/weight_dma.sv
dma/dma_channel.sv
dma/dma_sram_subsys.sv
dma/dma_store_rows.sv
dma/hbm_axi_pair.sv
dma/hbm_dma_top.sv
dma/projection_seq.sv

// 5. SFU (Softmax / RMSNorm / RoPE / SiLU)
sfu/sfu_params.sv
sfu/pv_lines.sv
sfu/sfu_exp_lut_fp16.sv
sfu/sfu_rsqrt_lut_fp16.sv
sfu/sfu_rsqrt_refine_pipe.sv
sfu/silu_lut.sv
sfu/sfu_vector.sv
sfu/sfu_top.sv
sfu/sfu_nice.sv

// 6. VPU (Vector / Format / Quant / Dequant / Transpose)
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

// 7. GEMM engine, CSR controller, ICB bridge & top wrappers
engine/gemm_engine.sv
top/sfu_vpu_top.sv
top/system_top.sv
top/csr_ctrl.sv
top/icb_hbm_bridge.sv
top/accel_top.sv
