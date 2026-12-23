// One synchronous RAM read per cycle with a bypass for an empty queue
// or a concurrent pop of its last word. The caller reserves all slots.
module output_buffer #(parameter AW=3,WIDTH=512)(
 input wire clk,push,pop,input wire [WIDTH-1:0] payload,
 input wire [AW-1:0] wptr,rptr,output wire [WIDTH-1:0] data);
 (* ram_style="block" *) reg [WIDTH-1:0] words[0:(1<<AW)-1];
 reg [WIDTH-1:0] ram_q,forward_q;
 reg bypass;
 wire [AW-1:0] next_addr=rptr+pop;
 always @(posedge clk) begin
     if(push)words[wptr]<=payload;
     ram_q<=words[next_addr];
     bypass<=push && wptr==next_addr;
     if(push)forward_q<=payload;
 end
 assign data=bypass ? forward_q : ram_q;
endmodule
