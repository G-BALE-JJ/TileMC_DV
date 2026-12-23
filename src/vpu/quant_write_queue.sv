// Per-token dynamic W8A8 quantization. Each row has its own FP32 scale;
// two 512-bit FP16 input lines produce one 512-bit INT8 output line.
module quant_write_queue #(parameter integer ROW_BITS=10) (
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
    // A full queue never asserts upstream ready combinationally on grant.
    // This cuts the bank-address -> arbiter -> quantizer feedback path.
    localparam integer WIDTH=512+ROW_BITS+2;
    wire core_valid,core_ready,core_done,core_reject;
    wire [1:0] core_bank;
    wire [ROW_BITS-1:0] core_row;
    wire [511:0] core_data;
    wire [WIDTH-1:0] request={core_bank,core_row,core_data};
    logic [WIDTH-1:0] head,tail;
    logic [1:0] used;
    logic pending_done,pending_reject;
    wire available=used!=2;
    wire push=core_valid && available;
    wire pop=wr_valid && wr_ready;
    assign wr_valid=rst_n && (used!=0);
    assign {wr_bank,wr_row,wr_data}=head;
    assign ready=core_ready && (used==0);
    // Completion is visible only after acceptance of every buffered write.
    assign done=rst_n && (used==0) && (core_done || pending_done);
    assign reject=rst_n && (used==0) && (core_reject || pending_reject);
    always_ff @(posedge clk) begin
        if (!rst_n) begin
            used<=0;
            pending_done<=0;
            pending_reject<=0;
        end else begin
            pending_done<=(used!=0) && (core_done || pending_done);
            pending_reject<=(used!=0) && (core_reject || pending_reject);
            case ({push,pop})
                2'b10: used<=used+1'b1;
                2'b01: used<=used-1'b1;
                default: used<=used;
            endcase
            if (pop && used==2) head<=tail;
            if (push) begin
                if (used==0 || pop) head<=request;
                else tail<=request;
            end
        end
    end
    quant_rows_buffered #(.ROW_BITS(ROW_BITS)) core(
        .start(start && ready),.ready(core_ready),
        .wr_valid(core_valid),.wr_ready(available),
        .wr_bank(core_bank),.wr_row(core_row),.wr_data(core_data),
        .done(core_done),.reject(core_reject),.*
    );
endmodule
