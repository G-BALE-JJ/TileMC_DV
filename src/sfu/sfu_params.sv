// 8 KiB logical FP16 parameter page. Two identical true dual-port
// copies allow four independent 32-bit lookups. The loader owns both
// copies only between commands. A complete, ordered page makes it valid.
module sfu_params(
    input wire clk,rst_n,issue_valid,busy,
    input wire load_valid,input wire [31:0] load_data,input wire [6:0] load_page,
    output wire load_ready,output reg loaded,
    input wire use_params,input wire [3:0] read_en,
    input wire [79:0] byte_addr,
    output wire [3:0] hit,output reg [3:0] response_hit,
    output wire [127:0] response
);
    reg [10:0] cursor;
    reg [6:0] page;
    wire writing=load_ready && load_valid;
    assign load_ready=rst_n && !issue_valid && !busy && !(|read_en) &&
                      (!cursor || page==load_page);
    always @(posedge clk) begin
       if(!rst_n) begin cursor<=0;loaded<=0;page<=0;end
       else if(writing) begin
          cursor<=cursor+1'b1;
          page<=load_page;
          loaded<=&cursor;
       end
    end
    reg [3:0] pending;
    always @(posedge clk) begin
       pending<=rst_n ? hit : 0;
       response_hit<=rst_n ? pending : 0;
    end
    for(genvar i=0;i<4;i++) begin: lookup
        assign hit[i]=loaded && use_params && read_en[i] && byte_addr[20*i+13+:7]==page;
    end
    for(genvar p=0;p<2;p++) begin: copies
       (* ram_style="block" *) reg [31:0] mem[0:2047];
       reg [10:0] a,b;
       reg [31:0] qa,qb;
       always @(posedge clk) begin
          a<=byte_addr[40*p+2+:11];
          b<=byte_addr[40*p+22+:11];
          if(writing) mem[cursor]<=load_data;
          else qa<=mem[a];
       end
       always @(posedge clk) if(!writing) qb<=mem[b];
       assign response[64*p+:64]={qb,qa};
    end
endmodule
