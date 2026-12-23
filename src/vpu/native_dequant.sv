// Read one INT32 vector and one FP32 per-channel scale vector from C,D.
// Stream them through the shared VPU. Combine two 256-bit outputs in order.
// Source and destination in C must be disjoint. One SRAM request may be
// outstanding. Keep a full input pair stable while the formatter stalls.
module native_dequant #(parameter integer ROW_BITS=12)(
 input wire clk,rst_n,start,
 input wire [15:0] src,scales,dest,elements,
 input wire [31:0] row_scale,
 output wire ready,rd,wr,
 output reg done,reject,
 output reg [ROW_BITS-1:0] src_row,scale_row,dst_row,
 input wire both_ready,both_valid,wr_ready,
 input wire [511:0] data,scale_data,
 output wire [511:0] wr_data,output wire [63:0] mask,
 output reg format_valid,
 output reg [511:0] accumulators,channel_scales,
 output reg [31:0] activation_scale,
 input wire format_ready,result_valid,result_error,
 input wire [255:0] result,output wire result_ready);
 localparam integer DEPTH=1<<ROW_BITS;
 reg active,pending,upper,fault;
 reg [15:0] to_request,to_receive;
 reg [255:0] low;
 wire [15:0] lines=({1'b0,elements}+17'd15)>>4;
 reg [4:0] tail;
 wire legal=elements!=0 && !row_scale[31] &&
      row_scale[30:23]!=0 && row_scale[30:23]!=255 &&
      {1'b0,src}+lines<=DEPTH && {1'b0,scales}+lines<=DEPTH &&
      {1'b0,dest}+((lines+1'b1)>>1)<=DEPTH &&
      ({1'b0,src}+lines<=dest || {1'b0,dest}+((lines+1'b1)>>1)<=src);
 assign ready=rst_n && !active;
 assign rd=active && to_request!=0 && !pending && (!format_valid || format_ready);
 wire final_group=to_receive==1;
 wire flush_pair=upper || final_group;
 assign mask=(final_group && tail!=0) ? ((64'd1<<{tail,1'b0})-64'd1) : {64{1'b1}};
 assign wr=active && result_valid && flush_pair && !result_error && !fault;
 assign wr_data=upper ? {result,low} : {256'b0,result};
 assign result_ready=!flush_pair || fault || result_error || wr_ready;
 always @(posedge clk) begin
    done<=0;reject<=0;
    if(!rst_n) begin
       active<=0;pending<=0;upper<=0;format_valid<=0;fault<=0;
    end else if(ready) begin
       if(start && !legal) reject<=1;
       if(start && legal) begin
          active<=1;pending<=0;upper<=0;fault<=0;
          src_row<=src[ROW_BITS-1:0];scale_row<=scales[ROW_BITS-1:0];
          dst_row<=dest[ROW_BITS-1:0];activation_scale<=row_scale;
          to_request<=lines;to_receive<=lines;tail<=elements[4:0];
       end
    end else begin
       if(rd && both_ready) begin
          pending<=1;src_row<=src_row+1'b1;scale_row<=scale_row+1'b1;
          to_request<=to_request-1'b1;
       end
       if(format_valid && format_ready) format_valid<=0;
       if(pending && both_valid) begin
          pending<=0;format_valid<=1;
          accumulators<=data;
          for(integer i=0;i<16;i=i+1)
             channel_scales[i*32+:32]<=(to_request==0 && tail[3:0]!=0 && i>=tail[3:0]) ?
                 32'h3f800000 : scale_data[i*32+:32];
       end
       if(result_valid && result_ready) begin
          if(!upper) low<=result;
          else dst_row<=dst_row+1'b1;
          upper<=!upper;
          fault<=fault || result_error;
          to_receive<=to_receive-1'b1;
          if(to_receive==1) begin
              active<=0;done<=!(fault || result_error);reject<=fault || result_error;
          end
       end
    end
 end
endmodule
