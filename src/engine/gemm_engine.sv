// Exclusive B reservation for a W8A8 tile. A is served by the shared 1-cycle SRAM.
// Byte offset is PC-local. C writes use the same 512-bit shared SRAM interface.
module gemm_engine (
    input wire stream,svld,sfirst,slast,
    input wire [255:0] sa,sb,
    output wire [15:0][511:0] stream_sums,
    output wire stream_commit,
    input wire old_valid,old_first,old_last,old_acc,old_read,
    input wire [3:0] old_mode,
    input wire [511:0] old_a,old_b,
    input wire [5:0] old_tile,
    output wire old_done,physical_valid,
    output reg old_result_valid,
    output reg [511:0] old_result,
    input wire clk,rst_n,start,gemv,
    input wire [13:0] k,
    input wire [7:0] repeat_m1,
    input wire [27:0] offset,
    input wire [11:0] a_base,c_base,
    output wire ready,
    output reg done,error,
    output reg [31:0] feed_cycles,wait_b_cycles,
    output wire a_valid,
    input wire a_ready,
    output wire [11:0] a_addr,
    input wire [511:0] a_q,
    output wire c_valid,
    input wire c_ready,
    output wire [11:0] c_addr,
    output wire [511:0] c_data,
    input wire legacy_re,legacy_we,
    input wire [11:0] legacy_ra,legacy_wa,
    input wire [511:0] legacy_data,
    input wire [63:0] legacy_mask,
    output wire [511:0] legacy_q,
    output wire [15:0] arvalid,
    input wire [15:0] arready,
    output wire [15:0][27:0] araddr,
    output wire [15:0][7:0] arlen,
    input wire [15:0] rvalid,rlast,
    output wire [15:0] rready,
    input wire [15:0][1:0] rresp,
    input wire [15:0][255:0] rdata
);
    reg active,mv,drain,store;

    reg [12:0] pairs,beat;

    reg [7:0] additional;
    reg [11:0] src,dst;

    reg [3:0] packet;
    wire [12:0] stripes_in=gemv ? k[13:1] : {4'b0,k[13:5]};
    wire [13:0] lines_in=gemv ? (k+14'd63)>>6 : k>>2;
    // Contiguous tiles can share the ping-pong cursor at a slot boundary.
    wire [20:0] total_stripes=stripes_in*({1'b0,repeat_m1}+9'd1);
    wire [28:0] end_offset={1'b0,offset}+{3'b0,total_stripes,5'b0};
    wire batch_ok=repeat_m1==0 || (gemv && k[9:0]==0);
    wire legal=batch_ok && k!=0 && k<=8192 && k[0]==0 && (gemv || k[4:0]==0) &&
           offset[4:0]==0 && end_offset<=29'h10000000 &&
           {2'd0,a_base}+lines_in<=4096 && {1'b0,c_base}+{1'b0,repeat_m1,4'b0}<=4080;
    wire dma_ready,dma_done,dma_error;
    wire available,retire;
    wire [15:0] fill_valid;
    wire [15:0][8:0] fill_addr;
    wire [15:0][255:0] fill_data,weight_q;
    weight_dma dma(.clk,.rst_n,.start(start && ready && legal),.retire,
        .offset,.stripes(total_stripes),.ready(dma_ready),.available,
        .done(dma_done),.error(dma_error),.arvalid,.arready,.araddr,.arlen,
        .rvalid,.rlast,.rready,.rresp,.rdata,.fill_valid,.fill_addr,.fill_data);
    wire [8:0] stripe=mv ? beat[8:0] : beat[12:4];
    assign ready=!active && dma_ready && !done;
    assign a_valid=active && !drain && available && !(dma_done && dma_error);
    assign a_addr=src+(mv ? (beat>>5) : (beat>>1));
    wire consume=a_valid && a_ready;
    assign retire=consume && (mv || &beat[3:0]);
    wire final_pair=beat==pairs-1;
    bank_b_sram memory(.clk,.rst_n,.wide(active),.legacy_re,.legacy_we,.legacy_ra,
        .legacy_wa,.legacy_data,.legacy_mask,.legacy_q,.fill_valid,.fill_addr,
        .fill_data,.consume,.stripe,.weight_q);
    reg v_q,f_q,l_q;
    reg [4:0] sel_q;
    wire [15:0][511:0] sums;
    wire te_done;
    wire [255:0] activation=mv ? {240'd0,a_q[sel_q*16+:16]} : a_q[sel_q[0]*256+:256];
    // Reuse the same physical CUs for a legacy 32x32 tile, four quadrants.
    // Mode 6 snapshots the two shared SRAM operands and reuses the
    // existing 4x16 compensated decode datapath. No external weight port.
    wire capture=old_valid && old_mode==6;
    reg [7:0] wr_idx,last_idx,rd_idx;
    reg [3:0] slice;
    reg running,emitting,issued,first_q,last_q,read_comp;
    wire [7:0] wa=old_first ? 8'd0 : wr_idx;
    (* ram_style="block" *) reg [1023:0] operands[0:255];
    reg [1023:0] operand_q;
    always @(posedge clk) begin
        if(capture) operands[wa]<={old_b,old_a};
        if(emitting) operand_q<=operands[rd_idx];
    end
    wire final_slice=running && te_done && &slice;
    always @(posedge clk or negedge rst_n) begin
        if(!rst_n) begin
            wr_idx<=0;last_idx<=0;rd_idx<=0;slice<=0;running<=0;emitting<=0;
            issued<=0;first_q<=0;last_q<=0;read_comp<=0;
        end else begin
            issued<=emitting;
            first_q<=rd_idx==0;
            last_q<=rd_idx==last_idx;
            if(old_valid && old_first) read_comp<=capture;
            if(capture) begin
                wr_idx<=wa+1'b1;
                if(old_last) begin
                    last_idx<=wa;rd_idx<=0;slice<=0;running<=1;emitting<=1;
                end
            end
            if(emitting) begin
                rd_idx<=rd_idx+1'b1;
                if(rd_idx==last_idx) emitting<=0;
            end
            if(running && te_done) begin
                slice<=slice+1'b1;rd_idx<=0;
                running<=!final_slice;emitting<=!final_slice;
            end
        end
    end
    wire [255:0] replay_a={192'd0,operand_q[64*slice[3:1]+:64]};
    wire [255:0] replay_b=operand_q[512+256*slice[0]+:256];
    reg [15:0][63:0] out_q;
    for(genvar j=0;j<16;j++) begin: replay_output
        (* ram_style="block" *) reg [63:0] tile[0:15];
        always @(posedge clk) begin
            if(running && te_done) tile[slice]<={sums[j][111:96],sums[j][79:64],sums[j][47:32],sums[j][15:0]};
            if(old_read && read_comp) out_q[j]<=tile[old_tile[5:2]];
        end
    end
    reg [1:0] quad;
    reg [511:0] saved_a,saved_b;
    reg saved_first,saved_last,saved_acc;
    reg [3:0] saved_mode;
    always @(posedge clk or negedge rst_n)
        if(!rst_n) quad<=0;
        else if((old_valid && !capture) || quad!=0) quad<=quad+1'b1;
    always @(posedge clk) if(old_valid) begin
        saved_a<=old_a;saved_b<=old_b;
        saved_first<=old_first;saved_last<=old_last;
        saved_acc<=old_acc;saved_mode<=old_mode;
    end
    wire old_step=(old_valid && !capture) || quad!=0 || issued;
    assign physical_valid=svld || v_q || old_step;
    assign stream_sums=sums;
    assign stream_commit=stream && te_done;
    wire [255:0] row_vec=quad==0 ? old_a[255:0] : saved_a[256*quad[1]+:256];
    wire [255:0] col_vec=quad==0 ? old_b[255:0] : saved_b[256*quad[0]+:256];
    wire [1:0] rd_ctx=(active || stream || running) ? 2'd0 : {old_tile[5],old_tile[2]};
    tensor_engine te(.clk,.rst_n,.valid(physical_valid),
        .first(running ? first_q : stream ? sfirst : active ? f_q : (quad==0 ? old_first : saved_first)),
        .last(running ? last_q : stream ? slast : active ? l_q : (quad==0 ? old_last : saved_last)),
        .accumulate(!running && !stream && !active && (quad==0 ? old_acc : saved_acc)),
        .gemv(active && mv),.mode((running || stream) ? 4'd6 : active ? 4'd1 : (quad==0 ? old_mode : saved_mode)),
        .a(running ? replay_a : stream ? sa : active ? activation : row_vec),.b(running ? replay_b : stream ? sb : active ? weight_q[sel_q[3:0]] : col_vec),
        .bank_q(weight_q),.quadrant(quad),.read_ctx(rd_ctx),.sums,.done(te_done));
    reg [1:0] finish_count;
    always @(posedge clk or negedge rst_n)
        if(!rst_n) finish_count<=0;
        else if(te_done && !active && !stream && !running) finish_count<=finish_count+1'b1;
    assign old_done=final_slice || (te_done && !active && !stream && !running && finish_count==3);
    reg [15:0][127:0] segment;
    reg [1:0] col_group;
    reg rd_q;
    for(genvar t=0;t<16;t++) begin: readout
        always @(posedge clk) if(old_read) segment[t]<=sums[t][128*old_tile[4:3]+:128];
    end
    always @(posedge clk) begin
        rd_q<=rst_n && old_read;
        old_result_valid<=rst_n && rd_q;
        col_group<=old_tile[1:0];
    end
    for(genvar row=0;row<4;row++) for(genvar col=0;col<4;col++) begin: legacy_packet
        always @(posedge clk) if(rd_q)
            old_result[32*(4*row+col)+:32]<=read_comp ?
                {16'd0,out_q[{col_group,col[1:0]}][16*row+:16]} :
                segment[{col_group,col[1:0]}][32*row+:32];
    end
    assign c_valid=store && !dma_error;
    assign c_addr=dst+packet;
    assign c_data=sums[packet];
    always @(posedge clk or negedge rst_n) begin
        if(!rst_n) begin
            active<=0;mv<=0;drain<=0;store<=0;
            pairs<=0;beat<=0;additional<=0;src<=0;dst<=0;packet<=0;
            done<=0;error<=0;feed_cycles<=0;wait_b_cycles<=0;
            v_q<=0;f_q<=0;l_q<=0;sel_q<=0;
        end else begin
            done<=0;
            v_q<=consume;
            if(consume) begin
                f_q<=beat==0;l_q<=final_pair;sel_q<=beat[4:0];
            end
            if(start && ready) begin
                active<=legal;error<=!legal;done<=!legal;
                mv<=gemv;src<=a_base;dst<=c_base;
                additional<=repeat_m1;pairs<=k[13:1];beat<=0;
                drain<=0;packet<=0;store<=0;
                feed_cycles<=0;wait_b_cycles<=0;
            end else if(active) begin
                if(dma_done && dma_error) begin active<=0;done<=1;error<=1;store<=0;end
                else begin
                if(!drain && !available) wait_b_cycles<=wait_b_cycles+1;
                if(consume) begin
                    beat<=beat+1;
                    feed_cycles<=feed_cycles+1;
                    if(final_pair) drain<=1;
                end
                if(te_done && drain && !dma_error) store<=1;
                if(c_valid && c_ready) begin
                    packet<=packet+1;
                    if(&packet) begin
                        store<=0;
                        if(additional==0) begin done<=1;active<=0;end
                        else begin
                            beat<=0;
                            drain<=0;
                            dst<=dst+16;
                            additional<=additional-1'b1;
                        end
                    end
                end
                end
            end
        end
    end
endmodule
