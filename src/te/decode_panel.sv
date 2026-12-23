// Decode only. Shared SRAM holds row-major Q or P, and K or V.
// One bank per column mod 16 XOR row mod 16. Both halves are packed
// into the same BRAM word, allowing one row write or one column read.
module panel_banks #(parameter AW=9)(
    input wire clk, we,
    input wire [AW-1:0] wa,
    input wire [3:0] rotate,
    input wire [511:0] data,
    input wire [15:0][AW-1:0] ra,
    input wire [3:0] select,
    input wire high,
    output wire [255:0] result
);
    wire [15:0][31:0] perm[0:4];
    wire [15:0][15:0] out[0:4];
    reg [3:0] shift;
    reg upper;
    always @(posedge clk) begin shift<=select;upper<=high;end
    for(genvar i=0;i<16;i++) begin: bank
        assign perm[0][i]={data[256+16*i+:16],data[16*i+:16]};
        for(genvar b=0;b<4;b++) begin: butterfly
            localparam integer J=i^(1<<b);
            assign perm[b+1][i]=rotate[b] ? perm[b][J] : perm[b][i];
            assign out[b+1][i]=shift[b] ? out[b][J] : out[b][i];
        end
        (* ram_style="block" *) reg [31:0] words[0:(1<<AW)-1];
        reg [31:0] q;
        always @(posedge clk) begin
            if(we) words[wa]<=perm[4][i];
            q<=words[ra[i]];
        end
        assign out[0][i]=upper ? q[31:16] : q[15:0];
        assign result[i*16+:16]=out[4][i];
    end
endmodule

// Shape: [16] context MSB, [8:0] context low bits, [13:9] query rows, [15:14] head width / 32.
// Base: [11:0] K/V row in B, [27:16] destination row in C.
// Q is in A row 0, P in D row 0. Partial tiles have deterministic zero padding.
module decode_panel(
    input wire clk,rst_n,start,pv,
    input wire [31:0] base,shape,
    output wire ready,rd,wr,
    output reg done,reject,
    output wire [1:0] bank,
    output wire [11:0] address,destination,
    input wire rd_ready,rsp_valid,wr_ready,
    input wire [511:0] data,
    output wire [511:0] store_data,
    output wire [63:0] mask,
    output reg valid,first,last,
    output reg [255:0] a,b,
    input wire commit,
    input wire [15:0][511:0] sums
);
    localparam IDLE=0,FETCH_A=1,ISSUE=3,DRAIN=4,SAVE=5;
    reg [2:0] state;
    reg value_mode;
    reg [9:0] keys;
    reg [4:0] rows;
    reg [1:0] width_lines;
    reg [4:0] pitch_in,pitch_out;
    reg [11:0] offset,dst;
    reg [10:0] received,issued,needed;
    reg [3:0] head;
    reg [5:0] tile;
    reg [4:0] line;
    reg [9:0] step;
    reg [11:0] write_row;
    wire [9:0] count={shape[16],shape[8:0]};
    wire [4:0] heads=shape[13:9];
    wire [1:0] width_in=shape[15:14];
    wire [4:0] chunks=({1'b0,count}+11'd31)>>5;
    wire [4:0] inputs=pv ? chunks : {3'b0,width_in};
    wire [4:0] outputs=pv ? {3'b0,width_in} : chunks;
    wire [10:0] b_lines=count*width_in;
    wire [8:0] c_lines=heads*outputs;
    wire legal=count!=0 && count<=768 && heads!=0 && heads<=4 &&
        (width_in==1 || width_in==2) && shape[31:17]==0 &&
        base[31:28]==0 && base[15:12]==0 &&
        {1'b0,base[11:0]}+b_lines<=4096 && {1'b0,base[27:16]}+c_lines<=4096;
    assign ready=state==IDLE;
    // The B response counter advances independently of TE and C writes.
    // A tile can only use BRAM words committed on earlier edges.
    wire fetching_b=state!=IDLE && state!=FETCH_A;
    wire loading=state==FETCH_A || (fetching_b && received<needed);
    wire [9:0] tile_end=({4'd0,tile}+10'd1)<<4;
    wire [9:0] required_rows=value_mode ? step+10'd1 :
        (tile_end<keys ? tile_end : keys);
    wire [10:0] required_lines=width_lines==2 ? {required_rows,1'b0} : {1'b0,required_rows};
    wire fire=state==ISSUE && received>=required_lines;
    assign rd=loading && issued<needed;
    assign bank=fetching_b ? 2'd1 : value_mode ? 2'd3 : 2'd0;
    assign address=(fetching_b ? offset : 12'd0)+issued;
    wire fetch=loading && rsp_valid;
    wire [9:0] reduction=value_mode ? keys : {3'd0,width_lines,5'd0};
    wire [15:0][8:0] ra;
    wire [15:0][10:0] rb;
    wire [255:0] qa,qb;
    for(genvar i=0;i<16;i++) begin: address_map
        wire [3:0] lane=i[3:0]^step[3:0];
        wire [9:0] token={tile,lane};
        assign ra[i]={lane,step[9:5]};
        assign rb[i]=value_mode ? (width_lines==2 ? {step[9:0],tile[1]} : {1'b0,step[9:0]}) :
                                  (width_lines==2 ? {token,step[5]} : {1'b0,token});
    end
    panel_banks #(.AW(9)) queries(.clk,.we(fetch && state==FETCH_A),.wa({head,line}),
        .rotate(head),.data,.ra,.select(step[3:0]),.high(step[4]),.result(qa));
    panel_banks #(.AW(11)) history(.clk,.we(fetch && fetching_b),.wa(received[10:0]),
        .rotate(value_mode ? 4'd0 : (width_lines==2 ? received[4:1] : received[3:0])),.data,.ra(rb),.select(value_mode ? 4'd0 : step[3:0]),
        .high(value_mode ? tile[0] : step[4]),.result(qb));
    reg issue_q,first_q,last_q;
    reg [15:0] active_cols;
    always @(posedge clk) begin
        issue_q<=rst_n && fire;
        first_q<=step==0;
        last_q<=step+1==reduction;
        valid<=rst_n && issue_q;
        first<=first_q;last<=last_q;
    end
    wire [255:0] packet;
    for(genvar n=0;n<16;n++) begin: lane_enable
        always @(posedge clk) begin
            active_cols[n]<=value_mode || {tile,n[3:0]}<keys;
            a[16*n+:16]<=n<rows ? qa[16*n+:16] : 16'd0;
            b[16*n+:16]<=active_cols[n] ? qb[16*n+:16] : 16'd0;
        end
        assign packet[16*n+:16]=active_cols[n] ? sums[n][head*32+:16] : 16'd0;
    end
    assign wr=state==SAVE;
    assign destination=write_row;
    assign store_data={packet,packet};
    assign mask=tile[0] ? 64'hffffffff00000000 : 64'h00000000ffffffff;
    always @(posedge clk or negedge rst_n) begin
        if(!rst_n) begin
            state<=IDLE;done<=0;reject<=0;head<=0;line<=0;tile<=0;step<=0;
            received<=0;issued<=0;needed<=0;write_row<=0;offset<=0;dst<=0;
            keys<=0;rows<=0;pitch_in<=0;pitch_out<=0;value_mode<=0;width_lines<=0;
        end else begin
            done<=0;reject<=0;
            if(fetching_b) begin
                if(rd && rd_ready) issued<=issued+1'b1;
                if(fetch) received<=received+1'b1;
            end
            if(start && ready) begin
                reject<=!legal;
                if(legal) begin
                    state<=FETCH_A;keys<=count;rows<=heads;width_lines<=width_in;
                    pitch_in<=inputs;pitch_out<=outputs;value_mode<=pv;
                    offset<=base[11:0];dst<=base[27:16];
                    needed<=heads*inputs;issued<=0;received<=0;head<=0;line<=0;tile<=0;step<=0;
                end
            end else if(state==FETCH_A) begin
                if(rd && rd_ready) issued<=issued+1'b1;
                if(fetch) begin
                    received<=received+1'b1;
                    if(line+1==pitch_in) begin
                        line<=0;head<=head+1'b1;
                    end else line<=line+1'b1;
                    if(received+1==needed) begin
                        head<=0;line<=0;issued<=0;received<=0;
                        needed<=keys*width_lines;
                        state<=ISSUE;
                    end
                end
            end else if(fire) begin
                step<=step+1'b1;
                if(step+1==reduction) begin state<=DRAIN;step<=0;end
            end else if(state==DRAIN && commit) begin
                state<=SAVE;head<=0;write_row<=dst+tile[5:1];
            end else if(wr && wr_ready) begin
                write_row<=write_row+pitch_out;
                if({1'b0,head}+5'd1==rows) begin
                    head<=0;
                    if(tile+6'd1=={pitch_out,1'b0}) begin
                        done<=1;state<=IDLE;
                    end else begin
                        tile<=tile+1'b1;state<=ISSUE;
                    end
                end else head<=head+1'b1;
            end
        end
    end
endmodule
