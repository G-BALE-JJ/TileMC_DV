// Move strided rows over the load or store DataMover. Scratchpad rows
// are packed, and HBM keeps the enclosing matrix's row pitch.
module dma_store_rows #(parameter ROW_BITS=10)(
    input wire clk,rst_n,start,load,
    input wire [31:0] destination,
    input wire [15:0] source,rows,row_bytes,hbm_pitch,
    output wire ready,dma_valid,
    output reg dma_load,
    output reg done,reject,
    output wire [1:0] dma_bank,
    output wire [ROW_BITS-1:0] dma_row,
    output reg [31:0] dma_address,
    output wire [22:0] dma_bytes,
    input wire dma_ready,dma_done,dma_error
);
    reg active,waiting;
    reg [15:0] line,left,length,pitch;
    wire [31:0] source_lines=rows*(row_bytes>>6);
    wire [32:0] end_hbm={1'b0,destination}+((rows-32'd1)*hbm_pitch)+row_bytes;
`ifdef HBM_STACK0_4G
    wire span_ok=end_hbm<=33'h100000000 && (end_hbm<=33'h080000000 || destination>=32'h84000000);
`else
    wire span_ok=end_hbm<=33'h080000000;
`endif
    wire legal=rows!=0 && row_bytes!=0 && row_bytes[5:0]==0 && destination[5:0]==0 &&
               hbm_pitch[5:0]==0 && hbm_pitch>=row_bytes &&
               (source>>(ROW_BITS+2))==0 && {1'b0,source[ROW_BITS-1:0]}+source_lines<=(32'd1<<ROW_BITS) &&
               span_ok;
    assign ready=rst_n && !active;
    assign dma_valid=active && !waiting;
    assign dma_bank=line[ROW_BITS+:2];
    assign dma_row=line[ROW_BITS-1:0];
    assign dma_bytes={7'b0,length};
    always @(posedge clk) begin
        done<=0;
        reject<=0;
        if(!rst_n) begin active<=0;waiting<=0;end
        else if(ready && start) begin
            if(!legal) reject<=1;
            else begin
                active<=1;waiting<=0;line<=source;left<=rows;dma_load<=load;
                length<=row_bytes;pitch<=hbm_pitch;dma_address<=destination;
            end
        end else if(active) begin
            if(dma_valid && dma_ready) waiting<=1;
            if(waiting && (dma_done || dma_error)) begin
                waiting<=0;
                if(dma_error) begin active<=0;reject<=1;end
                else if(left==1) begin active<=0;done<=1;end
                else begin
                    line<=line+(length>>6);
                    dma_address<=dma_address+pitch;
                    left<=left-1'b1;
                end
            end
        end
    end
endmodule
