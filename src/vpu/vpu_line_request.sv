// Whole-line VPU read and write scheduler. A read reserves an output slot before either
// operand bank is issued, so a stalled writer cannot overwrite an in-flight sum.
module vpu_line_request #(parameter integer ROW_BITS=10) (
    input wire clk,rst_n,start,swiglu,multiply,
    input wire [511:0] mul_data,sum,
    input wire [15:0] source_a,source_b,destination,lines,
    output wire ready,rd_valid,wr_valid,mul_active,
    output reg done,reject,
    output wire [1:0] a_bank,b_bank,wr_bank,
    output wire [ROW_BITS-1:0] a_row,b_row,wr_row,
    input wire both_ready,both_valid,wr_ready,
    input wire [511:0] a_data,b_data,
    output wire [511:0] wr_data
);
    import fp16_utils_pkg::*;
    reg active,prepared,mul_q;
    reg [15:0] a_addr,b_addr,w_addr,requested,remaining;
    reg [2:0] issue_index,written,produced;
    function automatic fits(input [15:0] address,input [15:0] count);
        fits=(address>>(ROW_BITS+2))==0 && {1'b0,address[ROW_BITS-1:0]}+count<=(17'd1<<ROW_BITS);
    endfunction
    wire legal=!swiglu && lines!=0 && fits(source_a,lines) && fits(source_b,lines) && fits(destination,lines) &&
        source_a[ROW_BITS+:2]!=source_b[ROW_BITS+:2] && source_a[ROW_BITS+:2]!=destination[ROW_BITS+:2] &&
        source_b[ROW_BITS+:2]!=destination[ROW_BITS+:2];
    assign ready=rst_n && !active;
    assign mul_active=active && mul_q;
    // Both SRAMs have fixed one-cycle responses. Retry the same pair on
    // a partial grant. Only a simultaneous grant reserves a FIFO slot,
    // and only both_valid is consumed. A single response is ignored.
    assign rd_valid=active && requested!=0 && issue_index!={~written[2],written[1:0]};
    assign wr_valid=active && produced!=written;
    assign a_bank=a_addr[ROW_BITS+:2]; assign a_row=a_addr[ROW_BITS-1:0];
    assign b_bank=b_addr[ROW_BITS+:2]; assign b_row=b_addr[ROW_BITS-1:0];
    assign wr_bank=w_addr[ROW_BITS+:2]; assign wr_row=w_addr[ROW_BITS-1:0];
    output_buffer #(.AW(2),.WIDTH(512)) hold(
        .clk,.push(prepared),.pop(wr_valid && wr_ready),.payload(mul_q ? mul_data : sum),
        .wptr(produced[1:0]),.rptr(written[1:0]),.data(wr_data));
    always @(posedge clk) begin
        done<=0; reject<=0;
        if(!rst_n) begin active<=0; prepared<=0; mul_q<=0; end
        else begin
            prepared<=active && both_valid;
            if(ready && start) begin
                if(!legal) reject<=1;
                else begin
                    active<=1; mul_q<=multiply; a_addr<=source_a; b_addr<=source_b; w_addr<=destination;
                    requested<=lines; remaining<=lines; issue_index<=0; written<=0; produced<=0;
                end
            end
            if(rd_valid && both_ready) begin
                a_addr<=a_addr+1'b1; b_addr<=b_addr+1'b1;
                issue_index<=issue_index+1'b1; requested<=requested-1'b1;
            end
            if(prepared) begin produced<=produced+1'b1; end
            if(wr_valid && wr_ready) begin
                written<=written+1'b1; w_addr<=w_addr+1'b1; remaining<=remaining-1'b1;
                if(remaining==1) begin active<=0; done<=1; end
            end
        end
    end
endmodule
