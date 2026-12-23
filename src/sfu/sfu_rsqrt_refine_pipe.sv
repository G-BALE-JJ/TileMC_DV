`default_nettype none
import fp16_utils_pkg::*;

// Bit-exact Newton refinement. Each rounded FP16 operation has its own
// register boundary; x and estimate travel with the corresponding valid.
module sfu_rsqrt_refine_pipe (
    input wire clk,
    input wire rst_n,
    input wire valid_in,
    input wire [15:0] x,
    input wire [15:0] estimate,
    output wire valid_out,
    output wire [15:0] result
);
    reg [4:0] valid_q;
    reg [15:0] product0, product1, half_product, correction, result_q;
    reg [15:0] estimate0, estimate1, estimate2, estimate3;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) valid_q <= 5'b00000;
        else valid_q <= {valid_q[3:0], valid_in};
    end
    // Payload need not reset: only valid data is consumed.
    always @(posedge clk) begin
        product0 <= fp16_mul(x, estimate);
        estimate0 <= estimate;
        product1 <= fp16_mul(product0, estimate0);
        estimate1 <= estimate0;
        half_product <= fp16_mul(16'h3800, product1);
        estimate2 <= estimate1;
        correction <= fp16_sub(16'h3e00, half_product);
        estimate3 <= estimate2;
        result_q <= fp16_mul(estimate3, correction);
    end
    assign valid_out = valid_q[4];
    assign result = result_q;
endmodule
`default_nettype wire
