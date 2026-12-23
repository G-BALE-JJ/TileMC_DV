// One independently observable VPU slice. Four slices accept one SRAM
// line together. The smaller INT32 tile uses four lanes in each slice.
module vpu_format (
    input wire [100:0] scalar_req,output wire [18:0] scalar_rsp,
    input wire [31:0] add_left,add_right, input wire add_enable,
    output wire [31:0] add_return,
    input wire line_fire,output wire [127:0] line_sum,
    input wire clk,rst_n,dequantize,
    input wire in_valid,
    input wire mul_valid,
    input wire [127:0] mul_a,mul_b,
    output logic [127:0] products,
    output wire in_ready,
    input wire [127:0] quant_data,
    input wire [127:0] accumulators,row_scales,channel_scales,
    input wire [31:0] quant_scale,
    output wire out_valid,error,
    input wire out_ready,
    output wire [63:0] quant_result,dequant_result
);
    // One set of eight adders per physical VPU. 0x79 keeps gradual
    // underflow, 0x36 retains its original flush-to-zero arithmetic.
    import fp16_utils_pkg::*;
    reg gradual;
    always @(posedge clk) if(line_fire || add_enable)gradual<=line_fire;
    assign add_return=line_sum[31:0];
    for(genvar j=0;j<8;j++)begin: shared_add
        wire [15:0] lhs,rhs;
        if(j<2)begin
            assign lhs=line_fire ? mul_a[16*j+:16] : add_left[16*j+:16];
            assign rhs=line_fire ? mul_b[16*j+:16] : add_right[16*j+:16];
        end else begin
            assign lhs=mul_a[16*j+:16];assign rhs=mul_b[16*j+:16];
        end
        fp16_add_parts_t partial;
        always @(posedge clk) if(line_fire || (j<2 && add_enable))
            partial<=fp16_add_prepare_mode(lhs,rhs,line_fire);
        assign line_sum[16*j+:16]=fp16_add_finish_mode(partial,gradual);
    end
    // synthesis translate_off
    always @(posedge clk) if(rst_n && line_fire && add_enable)$fatal(1,"VPU addition collision");
    // synthesis translate_on
    wire [7:0] lane_ready,lane_valid,lane_error;
    assign in_ready=dequantize ? (&lane_ready[3:0]) : (&lane_ready);
    assign out_valid=dequantize ? (&lane_valid[3:0]) : (&lane_valid);
    wire [7:0] active_lanes=dequantize ? 8'h0f : 8'hff;
    assign error=|(lane_error & lane_valid & active_lanes);
    for(genvar lane=0;lane<8;lane++) begin: format_lanes
        // Each VPU consumes eight contiguous FP16 pairs when the line port is granted.
        always @(posedge clk) if(mul_valid)
            products[16*lane+:16] <= fp16_utils_pkg::fp16_mul(mul_a[16*lane+:16],mul_b[16*lane+:16]);
        wire [31:0] fp16_value={16'b0,quant_data[16*lane+:16]};
        wire [31:0] operand,row_scale,channel_scale;
        wire [15:0] result;
        if(lane<4) begin: both_modes
            assign operand=dequantize ? accumulators[32*lane+:32] : fp16_value;
            assign row_scale=dequantize ? row_scales[32*lane+:32] : quant_scale;
            assign channel_scale=dequantize ? channel_scales[32*lane+:32] : 32'h3f800000;
            assign dequant_result[16*lane+:16]=result;
        end else begin: quant_only
            assign operand=fp16_value;
            assign row_scale=quant_scale;
            assign channel_scale=32'h3f800000;
        end
        // The upper four converters never accept dequantization. Tie the mode
        // here so synthesis can drop both scaling multipliers on those lanes.
        // Keep the independent FP16 product and the shared stall protocol.
        wire [1:0] conversion_mode = (lane < 4 && dequantize) ? 2'd2 : 2'd1;
        wire single=lane==0 && scalar_req[100];
        wire accepted,returned,fault;
        if(lane==0)assign scalar_rsp={accepted,returned,fault,result};
        assign lane_ready[lane]=!single && accepted;
        assign lane_valid[lane]=!single && returned;
        assign lane_error[lane]=!single && fault;
        format_lane converter(.clk,.rst_n,
            .in_valid(single ? scalar_req[99] : in_valid && active_lanes[lane]),
            .in_ready(accepted),.in_mode(single ? scalar_req[97:96] : conversion_mode),
            .in_data(single ? scalar_req[95:64] : operand),
            .row_scale(single ? scalar_req[63:32] : row_scale),
            .channel_scale(single ? scalar_req[31:0] : channel_scale),
            .out_valid(returned),.out_ready(single ? scalar_req[98] : out_ready),
            .out_error(fault),.out_data(result));
        // synthesis translate_off
        always @(posedge clk) if(rst_n && single && in_valid)$fatal(1,"VPU conversion collision");
        // synthesis translate_on
        assign quant_result[8*lane+:8]=result[7:0];
    end
endmodule
