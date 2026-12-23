// A physical 512-bit line is expanded only at its destination.
// The requester presents one row and one direction per SRAM.
module line_bridge (
    input wire clk,rst_n,
    input wire [24:0] sfu_valid,sfu_write,vec_valid,vec_write,
    input wire [47:0] sfu_row,vec_row,
    input wire [27:0] sfu_slot,vec_slot,
    input wire [49:0] sfu_writer,vec_writer,
    input wire [127:0] sfu_words,vec_words,
    input wire [15:0] sfu_wmask,vec_wmask,
    output wire [24:0] sfu_ready,vec_ready,
    output reg [24:0] sfu_rvalid,vec_rvalid,
    output wire [799:0] sfu_rdata,
    input wire [3:0] rd_ready,wr_ready,
    input wire [3:0][511:0] line,
    output wire [3:0] gr,gw,
    output wire [3:0][11:0] grow,
    output wire [3:0][511:0] gd,
    output wire [3:0][63:0] gm
);
    for(genvar g=0;g<4;g++) begin: bank
        localparam integer B=g*8,N=(g==3)?1:8,W=(g==3)?4:1;
        wire scalar=|sfu_valid[B+:N];
        wire [N-1:0] active=scalar?sfu_valid[B+:N]:vec_valid[B+:N];
        wire [N-1:0] writing=scalar?sfu_write[B+:N]:vec_write[B+:N];
        assign gw[g]=|(active & writing);
        assign gr[g]=(|active) && !gw[g];
        assign grow[g]=scalar?sfu_row[12*g+:12]:vec_row[12*g+:12];
        wire ready=gw[g]?wr_ready[g]:rd_ready[g];
        assign sfu_ready[B+:N]=scalar && ready ? active:'0;
        assign vec_ready[B+:N]=!scalar && ready ? active:'0;
        always @(posedge clk) begin
            sfu_rvalid[B+:N]<=rst_n && gr[g] ? sfu_ready[B+:N]:'0;
            vec_rvalid[B+:N]<=rst_n && gr[g] ? vec_ready[B+:N]:'0;
        end
        for(genvar i=0;i<N;i++) begin: lane
            localparam integer L=B+i;
            wire [W-1:0] slot=scalar?sfu_slot[L+:W]:vec_slot[L+:W];
            wire [3:0] mask=scalar?sfu_wmask[4*sfu_writer[2*L+:2]+:4]:
                                     vec_wmask[4*vec_writer[2*L+:2]+:4];
            wire [31:0] data=scalar?sfu_words[32*sfu_writer[2*L+:2]+:32]:
                                     vec_words[32*vec_writer[2*L+:2]+:32];
            reg [W-1:0] tag;
            always @(posedge clk)
                if(gr[g] && ready && active[i]) tag<=slot;
            wire [16/N-1:0][31:0] choices;
            for(genvar j=0;j<16/N;j++) begin: positions
                localparam integer P=N*j+i;
                assign choices[j]=line[g][P*32+:32];
                assign gd[g][P*32+:32]=data;
                assign gm[g][P*4+:4]=active[i] && writing[i] && slot==W'(j) ? mask:4'b0;
            end
            assign sfu_rdata[L*32+:32]=choices[tag];
        end
    end
endmodule
