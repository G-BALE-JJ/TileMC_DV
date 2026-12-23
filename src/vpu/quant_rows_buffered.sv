// Per-token dynamic W8A8 quantization. Each row has its own FP32 scale;
// two 512-bit FP16 input lines produce one 512-bit INT8 output line.
module quant_rows_buffered #(parameter integer ROW_BITS=10) (
    input wire clk,rst_n,start,direct_operand,
    input wire [15:0] source,destination,scale_line,width,rows,
    output wire ready,rd_valid,wr_valid,
    output wire done,reject,
    output wire [1:0] rd_bank,wr_bank,
    output wire [ROW_BITS-1:0] rd_row,wr_row,
    input wire rd_ready,rsp_valid,wr_ready,
    input wire [511:0] rsp_data,
    output wire [511:0] wr_data,
    output wire format_valid, format_out_ready,
    output wire [511:0] format_data,
    output wire [31:0] format_scale,
    input wire format_ready, format_result_valid, format_error,
    input wire [255:0] format_result
);
    // Cut the SRAM grant -> converter enable path. Keep error and payload
    // together. Only the registered occupancy feeds upstream backpressure.
    logic [256:0] head, tail;
    logic [1:0] used;
    wire result_ready;
    wire accept = format_result_valid && format_out_ready;
    wire consume = used != 0 && result_ready;
    assign format_out_ready = used != 2;
    always_ff @(posedge clk) begin
        if (!rst_n || ready) used <= 0;
        else begin
            case ({accept,consume})
                2'b10: used <= used+1'b1;
                2'b01: used <= used-1'b1;
                default: used <= used;
            endcase
            if (consume && used==2) head <= tail;
            if (accept) begin
                if (used==0 || consume) head <= {format_error,format_result};
                else tail <= {format_error,format_result};
            end
        end
    end
    quant_rows #(.ROW_BITS(ROW_BITS)) core(
        .format_result_valid(used!=0), .format_out_ready(result_ready),
        .format_error(head[256]), .format_result(head[255:0]), .*
    );
endmodule
