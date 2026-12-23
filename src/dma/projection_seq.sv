// A and the scales are already resident. Prefetch weights alternately to B/D
// and dequantize the committed result in C while the next tile accumulates.
module projection_seq #(parameter integer ROW_BITS=10) (
    input wire clk,rst_n,start,dual_weight,four_slots,
    input wire [31:0] weights,
    input wire [15:0] width,columns,gamma_line,beta_line,output_line,
    output wire ready,dma_valid,feed_valid,first,last,
    output reg done,reject,
    output wire [1:0] dma_bank,dma_lane,b_bank,
    output wire [31:0] dma_address,
    output wire [22:0] dma_bytes,
    input wire dma_ready,dma_reject,feed_ready,
    input wire [1:0] dma_done,dma_error,
    output wire [ROW_BITS-1:0] operand_row,weight_row,dma_row,
    input wire tile_valid,
    output wire scale_start,
    output wire [15:0] row_scales,col_scales,destination,stride,
    input wire scale_ready,scale_done,scale_reject
);
    reg active,dual,await_commit,scale_pending,scaling,fault;
    reg [1:0] loading;
    reg [3:0] slot_ready;
    reg expanded;
    reg [1:0] lane_slot[0:1];
    reg last_mover;
    reg [15:0] tiles,issued,consumed,committed,scaled,beats,beat;
    reg [31:0] next_address;
    reg [22:0] panel_bytes;
    
    reg [15:0] gamma,beta,output_base;
    wire [32:0] end_address={1'b0,weights}+width*columns;
    localparam integer C_BASE=2<<ROW_BITS, D_BASE=3<<ROW_BITS;
`ifdef HBM_STACK0_4G
    wire span_ok=end_address<=33'h100000000 && (end_address<=33'h080000000 || weights>=32'h84000000);
`else
    wire span_ok=end_address<=33'h080000000;
`endif
    wire legal=(!four_slots || (dual_weight && width<=(1<<ROW_BITS))) && width!=0 && width[5:0]==0 && (width>>1)<=(1<<ROW_BITS) &&
               columns!=0 && columns[4:0]==0 && weights[5:0]==0 && span_ok &&
               gamma_line>=C_BASE && beta_line>=gamma_line+17'd2 &&
               output_line>={1'b0,beta_line}+(columns>>4) && {1'b0,output_line}+columns<=D_BASE;
    assign ready=rst_n && !active;
    wire next_mover=dual && issued[0];
    wire [1:0] read_slot={expanded && consumed[1],consumed[0]};
    wire [1:0] load_slot={expanded && issued[1],issued[0]};
    wire compact_b=!dual && beats<=(1<<(ROW_BITS-1));
    assign dma_row=(compact_b ? issued[0] : load_slot[1]) ? beats[ROW_BITS-1:0] : 0;
    assign weight_row=operand_row+((compact_b ? consumed[0] : read_slot[1]) ? beats[ROW_BITS-1:0] : 0);
    assign dma_valid=active && !fault && !loading[next_mover] && issued<tiles && issued<consumed+(expanded ? 4 : 2);
    assign dma_bank=!compact_b && issued[0] ? 2'd3 : 2'd1;
    assign dma_lane=next_mover ? 2'd3 : 2'd1;
    assign dma_address=next_address;
    assign dma_bytes=panel_bytes;
    assign first=beat==0;
    assign last=beat+1'b1==beats;
    assign operand_row=beat[ROW_BITS-1:0];
    assign b_bank=!compact_b && consumed[0] ? 2'd3 : 2'd1;
    // An in-flight accumulator does not change the committed tile registers
    // until its last beat. Keep the previous result stable until drained.
    assign feed_valid=active && !fault && !await_commit && slot_ready[read_slot] &&
                      (!last || (!scale_pending && !scaling));
    assign scale_start=active && scale_pending && scale_ready;
    assign row_scales=gamma;
    assign col_scales=beta+((committed-1'b1)<<1);
    assign destination=output_base+committed-1'b1;
    assign stride=tiles;
    always @(posedge clk) begin
        done<=0; reject<=0;
        if(!rst_n) active<=0;
        else if(!active) begin
            if(start && !legal) reject<=1;
            if(start && legal) begin
                active<=1;dual<=dual_weight;expanded<=four_slots;loading<=0;slot_ready<=0;
                await_commit<=0;scale_pending<=0;scaling<=0;fault<=0;
                tiles<=columns>>5; beats<=width>>1; beat<=0; panel_bytes<={2'b00,width,5'b00000};
                issued<=0;consumed<=0;committed<=0;scaled<=0;
                gamma<=gamma_line; beta<=beta_line; output_base<=output_line; next_address<=weights;
            end
        end else begin
            if(dma_valid && dma_ready) begin
                issued<=issued+1'b1;next_address<=next_address+panel_bytes;loading[next_mover]<=1;
                last_mover<=next_mover;
                lane_slot[next_mover]<=load_slot;
            end
            if(loading[0] && (dma_done[0] || dma_error[0])) begin
                loading[0]<=0;
                if(dma_error[0]) fault<=1;
                else slot_ready[lane_slot[0]]<=1;
            end
            if(loading[1] && (dma_done[1] || dma_error[1])) begin
                loading[1]<=0;
                if(dma_error[1]) fault<=1;
                else slot_ready[lane_slot[1]]<=1;
            end
            if(dma_reject) begin loading[last_mover]<=0;fault<=1;end
            if(feed_valid && feed_ready) begin
                if(last) begin
                    slot_ready[read_slot]<=0;
                    consumed<=consumed+1'b1;await_commit<=1;beat<=0;
                end
                else beat<=beat+1'b1;
            end
            if(await_commit) begin
                
                if(tile_valid) begin
                    await_commit<=0; scale_pending<=1; committed<=committed+1'b1;
                end
            end
            if(scale_start) begin scale_pending<=0; scaling<=1; end
            if(scaling && (scale_done || scale_reject)) begin
                scaling<=0;
                if(scale_reject) fault<=1;
                else begin
                    scaled<=scaled+1'b1;
                    if(scaled+1'b1==tiles) begin active<=0; done<=1; end
                end
            end
            if(fault && loading==0 && !await_commit && !scale_pending && !scaling) begin
                reject<=1; active<=0;
            end
        end
    end
endmodule
