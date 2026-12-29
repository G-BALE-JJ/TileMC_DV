`default_nettype none
// FP16 vector SFU. One instruction register, read issuer, coefficient
// store, product bus and write port. Mode 0/1/2/3/4: probability,
// split-half rotation, RMS normalization, SiLU with/without multiply.
module sfu_vector #(parameter ROW_BITS=12,LANES=8)(
 input wire clk,rst_n,start,input wire [2:0] mode,
 input wire [15:0] source,destination,scale,gamma,sin_base,cos_base,
 input wire [31:0] shape,
 output wire ready,rd_valid,wr_valid,output reg done,reject,
 output wire [1:0] src_bank,dst_bank,output wire [ROW_BITS-1:0] src_row,dst_row,
 input wire rd_ready,rsp_valid,wr_ready,input wire [511:0] rsp_data,
 output wire [511:0] wr_data, output reg [2:0] op);
 import fp16_utils_pkg::*;
 localparam LOAD0=12,LOAD1=13,STREAM=14,ROTATE=15,ACT=16;
 reg [4:0] state;
 localparam DEPTH=1<<ROW_BITS;
 reg [15:0] requested,received,written,total,aux0,aux1,head_count,row_count,token,head;
 reg [15:0] last_line,sample_col,out_col,out_requested,out_row,row_inv_ready;
 reg [3:0] shift,reserved,produced,drained;
 reg [3:0] valid_scale;
 reg [511:0] out_x,out_gamma1,out_gamma2,out_gamma3;
 reg [31:0] out_inv;
 (* ram_style="ultra" *) reg [511:0] inputs[0:DEPTH-1],gains[0:DEPTH-1];
 (* ram_style="block" *) reg [31:0] row_inverses[0:DEPTH-1];

 reg [1:0] valid_q,high_q;
 reg [511:0] input_q;
 wire [511:0] s=out_gamma1,c=out_x;
 wire [511:0] rotation_result;
 // Each rotation consumes two input responses and retires low before high.
 // A new pair cannot complete on the cycle reserved for the previous high.
 wire pair_complete=valid_q[1] && high_q[1];
 reg high_pending;
 reg [2:0] high_slot;
 always @(posedge clk) begin
    high_pending<=rst_n && pair_complete;
    if(pair_complete) high_slot<=produced[2:0];
 end
 wire [511:0] product_bus;
 wire [511:0] scaled_bus;
 wire [LANES*16-1:0] scores_bus;
 wire [15:0] width=shape[15:0], heads=shape[31:16];
 wire [31:0] rms_lines=heads*(width>>5), head_lines=width*heads;
 wire [31:0] elements=width*{12'b0,shape[19:16]};
 wire [31:0] act_lines=mode==3 ? heads : elements>>5;
 function automatic fits(input [15:0] first,input [32:0] n);
   fits=(first>>(ROW_BITS+2))==0 && {1'b0,first[ROW_BITS-1:0]}+n<=(33'd1<<ROW_BITS);
 endfunction
 wire rms_ok=width>=32 && (width&(width-1'b1))==0 && heads!=0 &&
    fits(source,rms_lines) && fits(destination,rms_lines) && fits(gamma,width>>5) &&
    destination[ROW_BITS+:2]!=gamma[ROW_BITS+:2] && destination[ROW_BITS+:2]!=source[ROW_BITS+:2];
 wire rope_ok=width!=0 && heads!=0 && fits(source,{head_lines,1'b0}) &&
    fits(sin_base,width) && fits(cos_base,width) &&
    (source+2*head_lines<=sin_base || sin_base+{1'b0,width}<=source) &&
    (source+2*head_lines<=cos_base || cos_base+{1'b0,width}<=source);
 wire act_ok=act_lines!=0 && fits(source,act_lines) &&
    (mode==3 ? fits(destination,act_lines) && fits(width,act_lines) &&
    source[ROW_BITS+:2]==destination[ROW_BITS+:2] && source[ROW_BITS+:2]!=width[ROW_BITS+:2] :
    mode==4 && shape[31:20]==0 && heads<=4 && elements[4:0]==0 && fits(destination,act_lines) &&
    (source==destination || source+act_lines<=destination || destination+act_lines<=source));
 reg request_up,response_up,second_half,mul_valid;
 reg [255:0] gate_high,up_high,first_product;
 wire solo=op==4;
 wire [255:0] operand=(solo ? mul_valid : response_up) ? gate_high : rsp_data[255:0];
 wire [255:0] act_factor=second_half ? up_high : rsp_data[255:0];
 wire [255:0] silu;
 wire upper_fire=state==ACT && rsp_valid && response_up && !solo;
 wire lower_fire=state==ACT && rsp_valid && (solo || !response_up);
 wire full=reserved=={~drained[3],drained[2:0]};
 wire issue_scale=state==STREAM && out_requested<total && out_row<row_inv_ready && !full;
 reg wait_high;
    localparam IDLE=0,FETCH=1,CAPTURE=2,MAXIMUM=3,EXPONENT=4,DRAIN=5,
        DIV_INIT=6,DIVIDE=7,PRIME=8,WRITE=9,FLUSH=10,NORMALIZE=11;

    reg [15:0] src,dst,factor;
    reg [9:0] keys;
    reg [5:0] rows,base;
    reg [4:0] lane_id;
    reg [4:0] beats;
    reg [4:0] beat;
    reg [9:0] col;
    reg [5:0] iter;
    reg causal;
    wire [15:0] cols=shape==0 ? 16'd32:shape[15:0];
    wire [15:0] count=shape==0 ? 16'd32:{1'b0,shape[30:16]};
    wire [15:0] stride=(cols+31)>>5;
    wire [31:0] size=stride*count;
    wire soft_ok=cols!=0 && cols<=768 && (!shape[31] || cols>=count) && count!=0 && count<=32 &&
        source>>(ROW_BITS+2)==0 && destination>>(ROW_BITS+2)==0 &&
        source[ROW_BITS-1:0]+size<=(1<<ROW_BITS) && destination[ROW_BITS-1:0]+size<=(1<<ROW_BITS) &&
        (source==destination || source+size<=destination || destination+size<=source);
    wire [9:0] offset=(base+lane_id)*beats+beat;
    wire end_lane=lane_id==LANES-1 || base+lane_id+1>=rows;
    wire end_word=beat+5'd1==beats;
    wire [511:0] packed_out[0:LANES-1];

 wire legal=mode==0 ? soft_ok : mode==1 ? rope_ok : mode==2 ? rms_ok : act_ok;
 wire [15:0] read_addr=op==0 ? src+offset :
     (state==LOAD0 || (state==ACT && request_up) ? aux0 : state==LOAD1 ? aux1 : src)+requested;
 wire [15:0] write_addr=dst+(op==0 ? offset : written);
 assign ready=rst_n && state==IDLE;
 assign rd_valid=state==FETCH || ((state==LOAD0 || state==LOAD1) && requested<row_count) ||
   (requested<total && (state==STREAM || (state==ROTATE && (requested[0] || !full)) ||
   (state==ACT && (request_up || (!full && !wait_high)))));
 assign wr_valid=state==WRITE || ((state==STREAM || state==ROTATE || state==ACT) && produced!=drained);
 assign src_bank=read_addr[ROW_BITS+:2];
 assign src_row=read_addr[ROW_BITS-1:0];
 assign dst_bank=write_addr[ROW_BITS+:2];
 assign dst_row=write_addr[ROW_BITS-1:0];
 wire [1023:0] fifo_q;
 assign wr_data=op==0 ? packed_out[lane_id] :
      op==1 && written[0] ? fifo_q[1023:512] : fifo_q[511:0];
 for(genvar p=0;p<8;p++) begin : pair
    (* rom_style="block" *) reg [14:0] pos[0:16383];
    (* rom_style="block" *) reg [13:0] neg[0:16383];
    initial begin
       `ifndef SFU_LUT0_FILE
`define SFU_LUT0_FILE "lookup0.mem"
`endif
       $readmemh(`SFU_LUT0_FILE,pos);
       `ifndef SFU_LUT1_FILE
`define SFU_LUT1_FILE "lookup1.mem"
`endif
       $readmemh(`SFU_LUT1_FILE,neg);
    end
    for(genvar j=0;j<2;j++) begin : port
        localparam integer I=16*(2*p+j);
        wire [15:0] index;
        reg sign_q;
        reg [14:0] pq;
        reg [13:0] nq;
        sfu_accurate_lookup lut(.clk,.exponential(1'b0),.operand(operand[I+:16]),
           .address(index),.lookup(sign_q ? {2'b10,nq} : {1'b0,pq}),.value(silu[I+:16]));
        always @(posedge clk) begin
           sign_q<=index[14]; pq<=pos[index[13:0]]; nq<=neg[index[13:0]];
        end
    end
 end
 // Hold the low table result on a gap between the gate and up response.
 reg [255:0] low;
 wire [255:0] first=mul_valid ? silu : low;

 wire [255:0] products=solo ? silu : product_bus[255:0];
 for(genvar m=0;m<32;m++) begin: arithmetic
   wire [15:0] score_word,act_x,act_y;
   if(m<LANES) assign score_word=scores_bus[m*16+:16];
   else assign score_word=0;
   if(m<16) begin
      assign act_x=second_half ? silu[m*16+:16] : first[m*16+:16];
      assign act_y=act_factor[m*16+:16];
   end else begin assign act_x=0;assign act_y=0;end
   wire [15:0] x=op==0 ? score_word : op==1 ? input_q[m*16+:16] :
       op==2 ? scaled_bus[m*16+:16] : act_x;
   wire [15:0] y=op==0 ? factor : op==1 ? c[m*16+:16] :
       op==2 ? out_gamma3[m*16+:16] : act_y;
   assign product_bus[m*16+:16]=fp16_mul_ieee(x,y);
 end
    for(genvar lane=0;lane<32;lane++) begin: rotation
        localparam OFFSET=lane*16;
        reg [15:0] cos_product,sin_product,low_cos,low_sin;
        // The input supplies one half per cycle. Reuse these multipliers for
        // both halves and retain the low products until the matching high half.
        always @(posedge clk) begin
            if(valid_q[0]) begin
                cos_product<=product_bus[OFFSET+:16];
                sin_product<=fp16_mul_ieee(input_q[OFFSET+:16],s[OFFSET+:16]);
            end
            if(valid_q[1] && !high_q[1]) begin
                low_cos<=cos_product;
                low_sin<=sin_product;
            end
        end
        // Preserve both operands before the next low response can replace them.
        reg [15:0] held_sin,held_cos;
        always @(posedge clk) if(pair_complete) begin
            held_sin<=low_sin;
            held_cos<=cos_product;
        end
        wire [15:0] add_x=high_pending ? held_sin : low_cos;
        wire [15:0] add_y=high_pending ? held_cos : {~sin_product[15],sin_product[14:0]};
        assign rotation_result[OFFSET+:16]=fp16_add_finish_mode(fp16_add_prepare_mode(add_x,add_y,1'b1),1'b1);
    end
    // RMS scaling only. The caller immediately converts this result to half.
    // A normalized half has 13 zero low bits in binary32. Its exact 11x24
    // product therefore needs only two possible rounding positions. Keep
    // both rounding steps, including carry into a new binary32 exponent.
    function automatic [31:0] rms_product(input logic [15:0] h,input logic [31:0] inv);
        logic [31:0] x;
        logic [34:0] p;
        logic [24:0] rounded;
        logic [9:0] exp_sum,ex;
        logic sign_bit;
        begin
            x=quant_math_pkg::half_to_float(h);
            sign_bit=x[31]^inv[31];
            p={1'b1,x[22:13]}*{1'b1,inv[22:0]};
            exp_sum={2'b0,x[30:23]}+{2'b0,inv[30:23]};
            if(p[34])
                rounded={1'b0,p[34:11]}+(p[10] && (p[11] || |p[9:0]));
            else
                rounded={1'b0,p[33:10]}+(p[9] && (p[10] || |p[8:0]));
            ex=exp_sum-10'd127+p[34]+rounded[24];
            if((h[14:10]==31 && |h[9:0]) || (inv[30:23]==255 && |inv[22:0]) ||
               (h[14:10]==31 && inv[30:0]==0) || (inv[30:23]==255 && h[14:0]==0))
                rms_product=32'h7fc00000;
            else if(h[14:10]==31 || inv[30:23]==255)
                rms_product={sign_bit,8'hff,23'd0};
            // A binary32 subnormal times any finite half rounds to signed
            // half zero. exp_sum < 127 also lies below the half range.
            else if(h[14:0]==0 || inv[30:23]==0 || exp_sum<127)
                rms_product={sign_bit,31'd0};
            else if(ex>=255) rms_product={sign_bit,8'hff,23'd0};
            else rms_product={sign_bit,ex[7:0],rounded[22:0]};
        end
    endfunction
    reg [95:0] row_sum;
    reg [95:0] mean;
    reg [2:0] row_valid;
    wire [511:0] result;
    wire sample=state==STREAM && rsp_valid;
    wire [81:0] terms[0:31];
    reg [83:0] sum4[0:7];
    reg [85:0] sum16[0:1];
    reg [1:0] reduce_valid,reduce_first,reduce_last;
    wire [86:0] line_sum={1'b0,sum16[0]}+{1'b0,sum16[1]};
    for(genvar lane=0;lane<32;lane++) begin: lanes
        wire [15:0] elem=rsp_data[16*lane+:16];
        wire [10:0] mantissa={elem[14:10]!=0,elem[9:0]};
        wire [21:0] square=mantissa*mantissa;
        wire [5:0] align=elem[14:10]==0 ? 0 : {elem[14:10],1'b0}-6'd2;
        // A 22-bit square shifts by at most 60 even for exponent 31.
        assign terms[lane]={60'd0,square}<<align;
        reg [31:0] unit;
        wire [15:0] rounded;
        reg [15:0] scaled,product;
        fp16_converter to_half(.din(unit),.mode_int(1'b0),.dout(rounded));
        always @(posedge clk) begin
            if(valid_scale[0]) unit<=rms_product(out_x[16*lane+:16],out_inv);
            if(valid_scale[1]) scaled<=rounded;
            if(valid_scale[2]) product<=product_bus[16*lane+:16];
        end
        assign scaled_bus[16*lane+:16]=scaled;
        assign result[16*lane+:16]=product;
    end
    // One reduction per input beat and one accumulator for the entire row.
    // Group widths include all carries, preserving the original 96-bit sum.
    for(genvar i=0;i<8;i++) begin: groups_of_four
        always @(posedge clk) if(sample)
            sum4[i]<=({2'b0,terms[4*i]}+{2'b0,terms[4*i+1]})+
                     ({2'b0,terms[4*i+2]}+{2'b0,terms[4*i+3]});
    end
    for(genvar i=0;i<2;i++) begin: groups_of_sixteen
        always @(posedge clk) if(reduce_valid[0])
            sum16[i]<=({2'b0,sum4[4*i]}+{2'b0,sum4[4*i+1]})+
                      ({2'b0,sum4[4*i+2]}+{2'b0,sum4[4*i+3]});
    end
    // Same power-of-four normalization and nearest-even rounding as
    // rmsnorm_exact_mean; the positive epsilon guarantees msb >= 31.
    reg [6:0] msb;
    reg [95:0] aligned;
    always_comb begin
        msb=0;
        for(int i=0;i<96;i++) if(mean[i]) msb=i;
        aligned=mean<<(95-msb);
    end
    // Use Q2.30 for X in [1,4), Y in [0.5,1]. One row accepted per cycle.
    // Six refinements from 1/2 cover the slowest input at X=1.
    wire [31:0] ax[0:6],ay[0:6];
    wire [5:0] ae[0:6];
    wire [6:0] av;
    assign ax[0]=msb[0] ? aligned[95:64] : {1'b0,aligned[95:65]};
    assign ae[0]=msb[6:1]+6'd6;
    assign ay[0]=32'h20000000;
    assign av[0]=row_valid[0];
    for(genvar j=0;j<6;j++) begin: refine
        reg [31:0] x0,x1,x2,x3,y0,y1,y2;
        reg [5:0] e0,e1,e2,e3;
        reg [3:0] valid;
        (* use_dsp="yes" *) reg [63:0] square,weighted,corrected;
        reg [31:0] correction;
        always @(posedge clk) begin
            valid<=!rst_n || state!=STREAM ? 4'b0 : {valid[2:0],av[j]};
            x0<=ax[j];x1<=x0;x2<=x1;x3<=x2;
            e0<=ae[j];e1<=e0;e2<=e1;e3<=e2;
            y0<=ay[j];y1<=y0;y2<=y1;
            square<=ay[j]*ay[j];
            weighted<=x0*square[61:30];
            correction<=32'hc0000000-weighted[61:30];
            corrected<=y2*correction;
        end
        assign ax[j+1]=x3;
        assign ae[j+1]=e3;
        assign ay[j+1]=corrected[62:31];
        assign av[j+1]=valid[3];
    end
    wire [31:0] raw_inv=quant_math_pkg::int_to_float(ay[6]);
    wire [7:0] adjusted_exp=raw_inv[30:23]-{2'b0,ae[6]};
    wire [31:0] full_inv={1'b0,adjusted_exp,raw_inv[22:0]};

    // The two operations never read different coefficient rows in the same cycle.
    wire coeff_read=state==ROTATE && rsp_valid && !received[0];
    always @(posedge clk) if(issue_scale || coeff_read) begin
        out_x<=inputs[coeff_read ? token[ROW_BITS-1:0] : out_requested[ROW_BITS-1:0]];
        out_gamma1<=gains[coeff_read ? token[ROW_BITS-1:0] : out_col[ROW_BITS-1:0]];
    end
    wire pop=wr_valid && wr_ready && (state!=ROTATE || written[0]);
    wire push=valid_scale[3] || (valid_q[1] && high_q[1]) || second_half;
    wire [511:0] payload=op==1 ? rotation_result :
                         op==2 ? result : {products,first_product};
    // Both banks retire together. On an immediately accepted low word the
    // existing synchronous FIFO bypass supplies the high word next cycle.
    output_buffer #(.AW(3),.WIDTH(512)) queue_low(
       .clk,.push,.pop,.payload,.wptr(produced[2:0]),.rptr(drained[2:0]),.data(fifo_q[511:0]));
    output_buffer #(.AW(3),.WIDTH(512)) queue_high(
       .clk,.push(high_pending),.pop,.payload(rotation_result),.wptr(high_slot),.rptr(drained[2:0]),.data(fifo_q[1023:512]));
    reg last_q;
    // Signed exact half in units of 2^-24.
    function automatic signed [41:0] fixed24(input [15:0] h);
        reg [41:0] m;
        begin
            m={31'd0,|h[14:10],h[9:0]}<<(h[14:10]==0 ? 0 : h[14:10]-1'b1);
            fixed24=h[15] ? -m:m;
        end
    endfunction
    // Convert a positive Q1.69 probability to binary16, ties to even.
    function automatic [15:0] halfprob(input [70:0] x);
        integer j;
        reg [6:0] top,dist_r;
        reg [70:0] z;
        reg [4:0] exponent;
        begin
            top=54;
            for(j=55;j<=69;j=j+1) if(x[j]) top=j;
            dist_r=top<55 ? 45:top-10;
            exponent=top<55 ? 0:top-54;
            z=x<<(69-top);
            halfprob={1'b0,exponent,z[68:59]}+{15'd0,z[58] && (z[59] || |z[57:0])};
            if(top<55)halfprob={6'd0,x[54:45]}+{15'd0,x[44] && (x[45] || |x[43:0])};
        end
    endfunction
    function automatic [31:0] exp_a(input [7:0] x);
        case(x)
        8'd0:exp_a=32'd2147483648;
        8'd1:exp_a=32'd1895147668;
        8'd2:exp_a=32'd1672461947;
        8'd3:exp_a=32'd1475942488;
        8'd4:exp_a=32'd1302514674;
        8'd5:exp_a=32'd1149465165;
        8'd6:exp_a=32'd1014399448;
        8'd7:exp_a=32'd895204371;
        8'd8:exp_a=32'd790015084;
        8'd9:exp_a=32'd697185865;
        8'd10:exp_a=32'd615264366;
        8'd11:exp_a=32'd542968898;
        8'd12:exp_a=32'd479168370;
        8'd13:exp_a=32'd422864603;
        8'd14:exp_a=32'd373176702;
        8'd15:exp_a=32'd329327284;
        8'd16:exp_a=32'd290630308;
        8'd17:exp_a=32'd256480346;
        8'd18:exp_a=32'd226343111;
        8'd19:exp_a=32'd199747095;
        8'd20:exp_a=32'd176276192;
        8'd21:exp_a=32'd155563194;
        8'd22:exp_a=32'd137284037;
        8'd23:exp_a=32'd121152737;
        8'd24:exp_a=32'd106916915;
        8'd25:exp_a=32'd94353846;
        8'd26:exp_a=32'd83266977;
        8'd27:exp_a=32'd73482850;
        8'd28:exp_a=32'd64848387;
        8'd29:exp_a=32'd57228501;
        8'd30:exp_a=32'd50503975;
        8'd31:exp_a=32'd44569601;
        8'd32:exp_a=32'd39332535;
        8'd33:exp_a=32'd34710840;
        8'd34:exp_a=32'd30632209;
        8'd35:exp_a=32'd27032830;
        8'd36:exp_a=32'd23856388;
        8'd37:exp_a=32'd21053189;
        8'd38:exp_a=32'd18579374;
        8'd39:exp_a=32'd16396240;
        8'd40:exp_a=32'd14469631;
        8'd41:exp_a=32'd12769405;
        8'd42:exp_a=32'd11268960;
        8'd43:exp_a=32'd9944822;
        8'd44:exp_a=32'd8776275;
        8'd45:exp_a=32'd7745035;
        8'd46:exp_a=32'd6834970;
        8'd47:exp_a=32'd6031840;
        8'd48:exp_a=32'd5323080;
        8'd49:exp_a=32'd4697601;
        8'd50:exp_a=32'd4145619;
        8'd51:exp_a=32'd3658496;
        8'd52:exp_a=32'd3228611;
        8'd53:exp_a=32'd2849239;
        8'd54:exp_a=32'd2514445;
        8'd55:exp_a=32'd2218990;
        8'd56:exp_a=32'd1958252;
        8'd57:exp_a=32'd1728151;
        8'd58:exp_a=32'd1525088;
        8'd59:exp_a=32'd1345885;
        8'd60:exp_a=32'd1187740;
        8'd61:exp_a=32'd1048177;
        8'd62:exp_a=32'd925013;
        8'd63:exp_a=32'd816321;
        8'd64:exp_a=32'd720401;
        8'd65:exp_a=32'd635751;
        8'd66:exp_a=32'd561048;
        8'd67:exp_a=32'd495124;
        8'd68:exp_a=32'd436945;
        8'd69:exp_a=32'd385603;
        8'd70:exp_a=32'd340293;
        8'd71:exp_a=32'd300308;
        8'd72:exp_a=32'd265021;
        8'd73:exp_a=32'd233880;
        8'd74:exp_a=32'd206398;
        8'd75:exp_a=32'd182146;
        8'd76:exp_a=32'd160743;
        8'd77:exp_a=32'd141855;
        8'd78:exp_a=32'd125187;
        8'd79:exp_a=32'd110477;
        8'd80:exp_a=32'd97496;
        8'd81:exp_a=32'd86040;
        8'd82:exp_a=32'd75930;
        8'd83:exp_a=32'd67008;
        8'd84:exp_a=32'd59134;
        8'd85:exp_a=32'd52186;
        8'd86:exp_a=32'd46054;
        8'd87:exp_a=32'd40642;
        8'd88:exp_a=32'd35867;
        8'd89:exp_a=32'd31652;
        8'd90:exp_a=32'd27933;
        8'd91:exp_a=32'd24651;
        8'd92:exp_a=32'd21754;
        8'd93:exp_a=32'd19198;
        8'd94:exp_a=32'd16942;
        8'd95:exp_a=32'd14951;
        8'd96:exp_a=32'd13195;
        8'd97:exp_a=32'd11644;
        8'd98:exp_a=32'd10276;
        8'd99:exp_a=32'd9069;
        8'd100:exp_a=32'd8003;
        8'd101:exp_a=32'd7063;
        8'd102:exp_a=32'd6233;
        8'd103:exp_a=32'd5500;
        8'd104:exp_a=32'd4854;
        8'd105:exp_a=32'd4284;
        8'd106:exp_a=32'd3780;
        8'd107:exp_a=32'd3336;
        8'd108:exp_a=32'd2944;
        8'd109:exp_a=32'd2598;
        8'd110:exp_a=32'd2293;
        8'd111:exp_a=32'd2023;
        8'd112:exp_a=32'd1786;
        8'd113:exp_a=32'd1576;
        8'd114:exp_a=32'd1391;
        8'd115:exp_a=32'd1227;
        8'd116:exp_a=32'd1083;
        8'd117:exp_a=32'd956;
        8'd118:exp_a=32'd844;
        8'd119:exp_a=32'd744;
        8'd120:exp_a=32'd657;
        8'd121:exp_a=32'd580;
        8'd122:exp_a=32'd512;
        8'd123:exp_a=32'd451;
        8'd124:exp_a=32'd398;
        8'd125:exp_a=32'd352;
        8'd126:exp_a=32'd310;
        8'd127:exp_a=32'd274;
        8'd128:exp_a=32'd242;
        8'd129:exp_a=32'd213;
        8'd130:exp_a=32'd188;
        8'd131:exp_a=32'd166;
        8'd132:exp_a=32'd147;
        8'd133:exp_a=32'd129;
        8'd134:exp_a=32'd114;
        8'd135:exp_a=32'd101;
        8'd136:exp_a=32'd89;
        8'd137:exp_a=32'd78;
        8'd138:exp_a=32'd69;
        8'd139:exp_a=32'd61;
        8'd140:exp_a=32'd54;
        8'd141:exp_a=32'd48;
        8'd142:exp_a=32'd42;
        8'd143:exp_a=32'd37;
        8'd144:exp_a=32'd33;
        8'd145:exp_a=32'd29;
        8'd146:exp_a=32'd25;
        8'd147:exp_a=32'd22;
        8'd148:exp_a=32'd20;
        8'd149:exp_a=32'd18;
        8'd150:exp_a=32'd15;
        8'd151:exp_a=32'd14;
        8'd152:exp_a=32'd12;
        8'd153:exp_a=32'd11;
        8'd154:exp_a=32'd9;
        8'd155:exp_a=32'd8;
        8'd156:exp_a=32'd7;
        8'd157:exp_a=32'd6;
        8'd158:exp_a=32'd6;
        8'd159:exp_a=32'd5;
        8'd160:exp_a=32'd4;
        8'd161:exp_a=32'd4;
        8'd162:exp_a=32'd3;
        8'd163:exp_a=32'd3;
        8'd164:exp_a=32'd3;
        8'd165:exp_a=32'd2;
        8'd166:exp_a=32'd2;
        8'd167:exp_a=32'd2;
        8'd168:exp_a=32'd2;
        8'd169:exp_a=32'd1;
        8'd170:exp_a=32'd1;
        8'd171:exp_a=32'd1;
        8'd172:exp_a=32'd1;
        8'd173:exp_a=32'd1;
        8'd174:exp_a=32'd1;
        8'd175:exp_a=32'd1;
        8'd176:exp_a=32'd1;
        8'd177:exp_a=32'd1;
        8'd178:exp_a=32'd0;
        8'd179:exp_a=32'd0;
        8'd180:exp_a=32'd0;
        8'd181:exp_a=32'd0;
        8'd182:exp_a=32'd0;
        8'd183:exp_a=32'd0;
        8'd184:exp_a=32'd0;
        8'd185:exp_a=32'd0;
        8'd186:exp_a=32'd0;
        8'd187:exp_a=32'd0;
        8'd188:exp_a=32'd0;
        8'd189:exp_a=32'd0;
        8'd190:exp_a=32'd0;
        8'd191:exp_a=32'd0;
        8'd192:exp_a=32'd0;
        8'd193:exp_a=32'd0;
        8'd194:exp_a=32'd0;
        8'd195:exp_a=32'd0;
        8'd196:exp_a=32'd0;
        8'd197:exp_a=32'd0;
        8'd198:exp_a=32'd0;
        8'd199:exp_a=32'd0;
        8'd200:exp_a=32'd0;
        8'd201:exp_a=32'd0;
        8'd202:exp_a=32'd0;
        8'd203:exp_a=32'd0;
        8'd204:exp_a=32'd0;
        8'd205:exp_a=32'd0;
        8'd206:exp_a=32'd0;
        8'd207:exp_a=32'd0;
        8'd208:exp_a=32'd0;
        8'd209:exp_a=32'd0;
        8'd210:exp_a=32'd0;
        8'd211:exp_a=32'd0;
        8'd212:exp_a=32'd0;
        8'd213:exp_a=32'd0;
        8'd214:exp_a=32'd0;
        8'd215:exp_a=32'd0;
        8'd216:exp_a=32'd0;
        8'd217:exp_a=32'd0;
        8'd218:exp_a=32'd0;
        8'd219:exp_a=32'd0;
        8'd220:exp_a=32'd0;
        8'd221:exp_a=32'd0;
        8'd222:exp_a=32'd0;
        8'd223:exp_a=32'd0;
        8'd224:exp_a=32'd0;
        8'd225:exp_a=32'd0;
        8'd226:exp_a=32'd0;
        8'd227:exp_a=32'd0;
        8'd228:exp_a=32'd0;
        8'd229:exp_a=32'd0;
        8'd230:exp_a=32'd0;
        8'd231:exp_a=32'd0;
        8'd232:exp_a=32'd0;
        8'd233:exp_a=32'd0;
        8'd234:exp_a=32'd0;
        8'd235:exp_a=32'd0;
        8'd236:exp_a=32'd0;
        8'd237:exp_a=32'd0;
        8'd238:exp_a=32'd0;
        8'd239:exp_a=32'd0;
        8'd240:exp_a=32'd0;
        8'd241:exp_a=32'd0;
        8'd242:exp_a=32'd0;
        8'd243:exp_a=32'd0;
        8'd244:exp_a=32'd0;
        8'd245:exp_a=32'd0;
        8'd246:exp_a=32'd0;
        8'd247:exp_a=32'd0;
        8'd248:exp_a=32'd0;
        8'd249:exp_a=32'd0;
        8'd250:exp_a=32'd0;
        8'd251:exp_a=32'd0;
        8'd252:exp_a=32'd0;
        8'd253:exp_a=32'd0;
        8'd254:exp_a=32'd0;
        8'd255:exp_a=32'd0;
        endcase
    endfunction
    function automatic [31:0] exp_b(input [7:0] x);
        case(x)
        8'd0:exp_b=32'd2147483648;
        8'd1:exp_b=32'd2146435328;
        8'd2:exp_b=32'd2145387520;
        8'd3:exp_b=32'd2144340223;
        8'd4:exp_b=32'd2143293437;
        8'd5:exp_b=32'd2142247163;
        8'd6:exp_b=32'd2141201399;
        8'd7:exp_b=32'd2140156146;
        8'd8:exp_b=32'd2139111403;
        8'd9:exp_b=32'd2138067170;
        8'd10:exp_b=32'd2137023446;
        8'd11:exp_b=32'd2135980233;
        8'd12:exp_b=32'd2134937528;
        8'd13:exp_b=32'd2133895333;
        8'd14:exp_b=32'd2132853646;
        8'd15:exp_b=32'd2131812468;
        8'd16:exp_b=32'd2130771798;
        8'd17:exp_b=32'd2129731636;
        8'd18:exp_b=32'd2128691982;
        8'd19:exp_b=32'd2127652835;
        8'd20:exp_b=32'd2126614195;
        8'd21:exp_b=32'd2125576063;
        8'd22:exp_b=32'd2124538438;
        8'd23:exp_b=32'd2123501318;
        8'd24:exp_b=32'd2122464706;
        8'd25:exp_b=32'd2121428599;
        8'd26:exp_b=32'd2120392998;
        8'd27:exp_b=32'd2119357903;
        8'd28:exp_b=32'd2118323312;
        8'd29:exp_b=32'd2117289227;
        8'd30:exp_b=32'd2116255647;
        8'd31:exp_b=32'd2115222571;
        8'd32:exp_b=32'd2114190000;
        8'd33:exp_b=32'd2113157933;
        8'd34:exp_b=32'd2112126369;
        8'd35:exp_b=32'd2111095309;
        8'd36:exp_b=32'd2110064753;
        8'd37:exp_b=32'd2109034699;
        8'd38:exp_b=32'd2108005148;
        8'd39:exp_b=32'd2106976100;
        8'd40:exp_b=32'd2105947554;
        8'd41:exp_b=32'd2104919511;
        8'd42:exp_b=32'd2103891969;
        8'd43:exp_b=32'd2102864929;
        8'd44:exp_b=32'd2101838390;
        8'd45:exp_b=32'd2100812352;
        8'd46:exp_b=32'd2099786815;
        8'd47:exp_b=32'd2098761779;
        8'd48:exp_b=32'd2097737243;
        8'd49:exp_b=32'd2096713207;
        8'd50:exp_b=32'd2095689671;
        8'd51:exp_b=32'd2094666635;
        8'd52:exp_b=32'd2093644098;
        8'd53:exp_b=32'd2092622061;
        8'd54:exp_b=32'd2091600522;
        8'd55:exp_b=32'd2090579482;
        8'd56:exp_b=32'd2089558940;
        8'd57:exp_b=32'd2088538897;
        8'd58:exp_b=32'd2087519352;
        8'd59:exp_b=32'd2086500304;
        8'd60:exp_b=32'd2085481754;
        8'd61:exp_b=32'd2084463700;
        8'd62:exp_b=32'd2083446144;
        8'd63:exp_b=32'd2082429085;
        8'd64:exp_b=32'd2081412522;
        8'd65:exp_b=32'd2080396456;
        8'd66:exp_b=32'd2079380885;
        8'd67:exp_b=32'd2078365810;
        8'd68:exp_b=32'd2077351231;
        8'd69:exp_b=32'd2076337147;
        8'd70:exp_b=32'd2075323558;
        8'd71:exp_b=32'd2074310463;
        8'd72:exp_b=32'd2073297864;
        8'd73:exp_b=32'd2072285758;
        8'd74:exp_b=32'd2071274147;
        8'd75:exp_b=32'd2070263030;
        8'd76:exp_b=32'd2069252406;
        8'd77:exp_b=32'd2068242275;
        8'd78:exp_b=32'd2067232638;
        8'd79:exp_b=32'd2066223493;
        8'd80:exp_b=32'd2065214841;
        8'd81:exp_b=32'd2064206682;
        8'd82:exp_b=32'd2063199014;
        8'd83:exp_b=32'd2062191839;
        8'd84:exp_b=32'd2061185155;
        8'd85:exp_b=32'd2060178963;
        8'd86:exp_b=32'd2059173262;
        8'd87:exp_b=32'd2058168051;
        8'd88:exp_b=32'd2057163332;
        8'd89:exp_b=32'd2056159103;
        8'd90:exp_b=32'd2055155364;
        8'd91:exp_b=32'd2054152115;
        8'd92:exp_b=32'd2053149356;
        8'd93:exp_b=32'd2052147086;
        8'd94:exp_b=32'd2051145306;
        8'd95:exp_b=32'd2050144015;
        8'd96:exp_b=32'd2049143212;
        8'd97:exp_b=32'd2048142898;
        8'd98:exp_b=32'd2047143072;
        8'd99:exp_b=32'd2046143735;
        8'd100:exp_b=32'd2045144885;
        8'd101:exp_b=32'd2044146523;
        8'd102:exp_b=32'd2043148648;
        8'd103:exp_b=32'd2042151260;
        8'd104:exp_b=32'd2041154360;
        8'd105:exp_b=32'd2040157946;
        8'd106:exp_b=32'd2039162018;
        8'd107:exp_b=32'd2038166576;
        8'd108:exp_b=32'd2037171621;
        8'd109:exp_b=32'd2036177151;
        8'd110:exp_b=32'd2035183166;
        8'd111:exp_b=32'd2034189667;
        8'd112:exp_b=32'd2033196653;
        8'd113:exp_b=32'd2032204124;
        8'd114:exp_b=32'd2031212079;
        8'd115:exp_b=32'd2030220518;
        8'd116:exp_b=32'd2029229441;
        8'd117:exp_b=32'd2028238848;
        8'd118:exp_b=32'd2027248739;
        8'd119:exp_b=32'd2026259113;
        8'd120:exp_b=32'd2025269970;
        8'd121:exp_b=32'd2024281310;
        8'd122:exp_b=32'd2023293133;
        8'd123:exp_b=32'd2022305438;
        8'd124:exp_b=32'd2021318225;
        8'd125:exp_b=32'd2020331495;
        8'd126:exp_b=32'd2019345245;
        8'd127:exp_b=32'd2018359478;
        8'd128:exp_b=32'd2017374191;
        8'd129:exp_b=32'd2016389386;
        8'd130:exp_b=32'd2015405061;
        8'd131:exp_b=32'd2014421216;
        8'd132:exp_b=32'd2013437852;
        8'd133:exp_b=32'd2012454969;
        8'd134:exp_b=32'd2011472564;
        8'd135:exp_b=32'd2010490640;
        8'd136:exp_b=32'd2009509194;
        8'd137:exp_b=32'd2008528228;
        8'd138:exp_b=32'd2007547741;
        8'd139:exp_b=32'd2006567732;
        8'd140:exp_b=32'd2005588202;
        8'd141:exp_b=32'd2004609150;
        8'd142:exp_b=32'd2003630576;
        8'd143:exp_b=32'd2002652480;
        8'd144:exp_b=32'd2001674861;
        8'd145:exp_b=32'd2000697719;
        8'd146:exp_b=32'd1999721054;
        8'd147:exp_b=32'd1998744866;
        8'd148:exp_b=32'd1997769155;
        8'd149:exp_b=32'd1996793920;
        8'd150:exp_b=32'd1995819161;
        8'd151:exp_b=32'd1994844877;
        8'd152:exp_b=32'd1993871070;
        8'd153:exp_b=32'd1992897738;
        8'd154:exp_b=32'd1991924881;
        8'd155:exp_b=32'd1990952498;
        8'd156:exp_b=32'd1989980591;
        8'd157:exp_b=32'd1989009158;
        8'd158:exp_b=32'd1988038199;
        8'd159:exp_b=32'd1987067714;
        8'd160:exp_b=32'd1986097703;
        8'd161:exp_b=32'd1985128166;
        8'd162:exp_b=32'd1984159101;
        8'd163:exp_b=32'd1983190510;
        8'd164:exp_b=32'd1982222392;
        8'd165:exp_b=32'd1981254746;
        8'd166:exp_b=32'd1980287573;
        8'd167:exp_b=32'd1979320871;
        8'd168:exp_b=32'd1978354642;
        8'd169:exp_b=32'd1977388884;
        8'd170:exp_b=32'd1976423598;
        8'd171:exp_b=32'd1975458783;
        8'd172:exp_b=32'd1974494439;
        8'd173:exp_b=32'd1973530566;
        8'd174:exp_b=32'd1972567163;
        8'd175:exp_b=32'd1971604231;
        8'd176:exp_b=32'd1970641768;
        8'd177:exp_b=32'd1969679776;
        8'd178:exp_b=32'd1968718253;
        8'd179:exp_b=32'd1967757199;
        8'd180:exp_b=32'd1966796615;
        8'd181:exp_b=32'd1965836499;
        8'd182:exp_b=32'd1964876853;
        8'd183:exp_b=32'd1963917674;
        8'd184:exp_b=32'd1962958964;
        8'd185:exp_b=32'd1962000722;
        8'd186:exp_b=32'd1961042948;
        8'd187:exp_b=32'd1960085641;
        8'd188:exp_b=32'd1959128802;
        8'd189:exp_b=32'd1958172429;
        8'd190:exp_b=32'd1957216524;
        8'd191:exp_b=32'd1956261085;
        8'd192:exp_b=32'd1955306112;
        8'd193:exp_b=32'd1954351606;
        8'd194:exp_b=32'd1953397566;
        8'd195:exp_b=32'd1952443991;
        8'd196:exp_b=32'd1951490882;
        8'd197:exp_b=32'd1950538238;
        8'd198:exp_b=32'd1949586060;
        8'd199:exp_b=32'd1948634346;
        8'd200:exp_b=32'd1947683096;
        8'd201:exp_b=32'd1946732311;
        8'd202:exp_b=32'd1945781990;
        8'd203:exp_b=32'd1944832133;
        8'd204:exp_b=32'd1943882740;
        8'd205:exp_b=32'd1942933810;
        8'd206:exp_b=32'd1941985344;
        8'd207:exp_b=32'd1941037340;
        8'd208:exp_b=32'd1940089800;
        8'd209:exp_b=32'd1939142721;
        8'd210:exp_b=32'd1938196105;
        8'd211:exp_b=32'd1937249952;
        8'd212:exp_b=32'd1936304260;
        8'd213:exp_b=32'd1935359029;
        8'd214:exp_b=32'd1934414261;
        8'd215:exp_b=32'd1933469953;
        8'd216:exp_b=32'd1932526106;
        8'd217:exp_b=32'd1931582720;
        8'd218:exp_b=32'd1930639795;
        8'd219:exp_b=32'd1929697330;
        8'd220:exp_b=32'd1928755325;
        8'd221:exp_b=32'd1927813780;
        8'd222:exp_b=32'd1926872694;
        8'd223:exp_b=32'd1925932068;
        8'd224:exp_b=32'd1924991901;
        8'd225:exp_b=32'd1924052193;
        8'd226:exp_b=32'd1923112944;
        8'd227:exp_b=32'd1922174153;
        8'd228:exp_b=32'd1921235820;
        8'd229:exp_b=32'd1920297946;
        8'd230:exp_b=32'd1919360529;
        8'd231:exp_b=32'd1918423570;
        8'd232:exp_b=32'd1917487069;
        8'd233:exp_b=32'd1916551024;
        8'd234:exp_b=32'd1915615437;
        8'd235:exp_b=32'd1914680306;
        8'd236:exp_b=32'd1913745632;
        8'd237:exp_b=32'd1912811414;
        8'd238:exp_b=32'd1911877652;
        8'd239:exp_b=32'd1910944346;
        8'd240:exp_b=32'd1910011495;
        8'd241:exp_b=32'd1909079100;
        8'd242:exp_b=32'd1908147160;
        8'd243:exp_b=32'd1907215675;
        8'd244:exp_b=32'd1906284645;
        8'd245:exp_b=32'd1905354069;
        8'd246:exp_b=32'd1904423947;
        8'd247:exp_b=32'd1903494280;
        8'd248:exp_b=32'd1902565066;
        8'd249:exp_b=32'd1901636306;
        8'd250:exp_b=32'd1900707999;
        8'd251:exp_b=32'd1899780146;
        8'd252:exp_b=32'd1898852745;
        8'd253:exp_b=32'd1897925797;
        8'd254:exp_b=32'd1896999302;
        8'd255:exp_b=32'd1896073259;
        endcase
    endfunction
    function automatic [31:0] exp_c(input [7:0] x);
        case(x)
        8'd0:exp_c=32'd2147483648;
        8'd1:exp_c=32'd2147479552;
        8'd2:exp_c=32'd2147475456;
        8'd3:exp_c=32'd2147471360;
        8'd4:exp_c=32'd2147467264;
        8'd5:exp_c=32'd2147463168;
        8'd6:exp_c=32'd2147459072;
        8'd7:exp_c=32'd2147454976;
        8'd8:exp_c=32'd2147450880;
        8'd9:exp_c=32'd2147446784;
        8'd10:exp_c=32'd2147442688;
        8'd11:exp_c=32'd2147438592;
        8'd12:exp_c=32'd2147434497;
        8'd13:exp_c=32'd2147430401;
        8'd14:exp_c=32'd2147426305;
        8'd15:exp_c=32'd2147422209;
        8'd16:exp_c=32'd2147418113;
        8'd17:exp_c=32'd2147414017;
        8'd18:exp_c=32'd2147409921;
        8'd19:exp_c=32'd2147405825;
        8'd20:exp_c=32'd2147401730;
        8'd21:exp_c=32'd2147397634;
        8'd22:exp_c=32'd2147393538;
        8'd23:exp_c=32'd2147389442;
        8'd24:exp_c=32'd2147385346;
        8'd25:exp_c=32'd2147381250;
        8'd26:exp_c=32'd2147377155;
        8'd27:exp_c=32'd2147373059;
        8'd28:exp_c=32'd2147368963;
        8'd29:exp_c=32'd2147364867;
        8'd30:exp_c=32'd2147360772;
        8'd31:exp_c=32'd2147356676;
        8'd32:exp_c=32'd2147352580;
        8'd33:exp_c=32'd2147348484;
        8'd34:exp_c=32'd2147344389;
        8'd35:exp_c=32'd2147340293;
        8'd36:exp_c=32'd2147336197;
        8'd37:exp_c=32'd2147332101;
        8'd38:exp_c=32'd2147328006;
        8'd39:exp_c=32'd2147323910;
        8'd40:exp_c=32'd2147319814;
        8'd41:exp_c=32'd2147315719;
        8'd42:exp_c=32'd2147311623;
        8'd43:exp_c=32'd2147307527;
        8'd44:exp_c=32'd2147303432;
        8'd45:exp_c=32'd2147299336;
        8'd46:exp_c=32'd2147295240;
        8'd47:exp_c=32'd2147291145;
        8'd48:exp_c=32'd2147287049;
        8'd49:exp_c=32'd2147282953;
        8'd50:exp_c=32'd2147278858;
        8'd51:exp_c=32'd2147274762;
        8'd52:exp_c=32'd2147270667;
        8'd53:exp_c=32'd2147266571;
        8'd54:exp_c=32'd2147262475;
        8'd55:exp_c=32'd2147258380;
        8'd56:exp_c=32'd2147254284;
        8'd57:exp_c=32'd2147250189;
        8'd58:exp_c=32'd2147246093;
        8'd59:exp_c=32'd2147241998;
        8'd60:exp_c=32'd2147237902;
        8'd61:exp_c=32'd2147233807;
        8'd62:exp_c=32'd2147229711;
        8'd63:exp_c=32'd2147225616;
        8'd64:exp_c=32'd2147221520;
        8'd65:exp_c=32'd2147217425;
        8'd66:exp_c=32'd2147213329;
        8'd67:exp_c=32'd2147209234;
        8'd68:exp_c=32'd2147205138;
        8'd69:exp_c=32'd2147201043;
        8'd70:exp_c=32'd2147196947;
        8'd71:exp_c=32'd2147192852;
        8'd72:exp_c=32'd2147188756;
        8'd73:exp_c=32'd2147184661;
        8'd74:exp_c=32'd2147180565;
        8'd75:exp_c=32'd2147176470;
        8'd76:exp_c=32'd2147172375;
        8'd77:exp_c=32'd2147168279;
        8'd78:exp_c=32'd2147164184;
        8'd79:exp_c=32'd2147160088;
        8'd80:exp_c=32'd2147155993;
        8'd81:exp_c=32'd2147151898;
        8'd82:exp_c=32'd2147147802;
        8'd83:exp_c=32'd2147143707;
        8'd84:exp_c=32'd2147139612;
        8'd85:exp_c=32'd2147135516;
        8'd86:exp_c=32'd2147131421;
        8'd87:exp_c=32'd2147127326;
        8'd88:exp_c=32'd2147123230;
        8'd89:exp_c=32'd2147119135;
        8'd90:exp_c=32'd2147115040;
        8'd91:exp_c=32'd2147110944;
        8'd92:exp_c=32'd2147106849;
        8'd93:exp_c=32'd2147102754;
        8'd94:exp_c=32'd2147098659;
        8'd95:exp_c=32'd2147094563;
        8'd96:exp_c=32'd2147090468;
        8'd97:exp_c=32'd2147086373;
        8'd98:exp_c=32'd2147082278;
        8'd99:exp_c=32'd2147078182;
        8'd100:exp_c=32'd2147074087;
        8'd101:exp_c=32'd2147069992;
        8'd102:exp_c=32'd2147065897;
        8'd103:exp_c=32'd2147061801;
        8'd104:exp_c=32'd2147057706;
        8'd105:exp_c=32'd2147053611;
        8'd106:exp_c=32'd2147049516;
        8'd107:exp_c=32'd2147045421;
        8'd108:exp_c=32'd2147041326;
        8'd109:exp_c=32'd2147037230;
        8'd110:exp_c=32'd2147033135;
        8'd111:exp_c=32'd2147029040;
        8'd112:exp_c=32'd2147024945;
        8'd113:exp_c=32'd2147020850;
        8'd114:exp_c=32'd2147016755;
        8'd115:exp_c=32'd2147012660;
        8'd116:exp_c=32'd2147008565;
        8'd117:exp_c=32'd2147004469;
        8'd118:exp_c=32'd2147000374;
        8'd119:exp_c=32'd2146996279;
        8'd120:exp_c=32'd2146992184;
        8'd121:exp_c=32'd2146988089;
        8'd122:exp_c=32'd2146983994;
        8'd123:exp_c=32'd2146979899;
        8'd124:exp_c=32'd2146975804;
        8'd125:exp_c=32'd2146971709;
        8'd126:exp_c=32'd2146967614;
        8'd127:exp_c=32'd2146963519;
        8'd128:exp_c=32'd2146959424;
        8'd129:exp_c=32'd2146955329;
        8'd130:exp_c=32'd2146951234;
        8'd131:exp_c=32'd2146947139;
        8'd132:exp_c=32'd2146943044;
        8'd133:exp_c=32'd2146938949;
        8'd134:exp_c=32'd2146934854;
        8'd135:exp_c=32'd2146930759;
        8'd136:exp_c=32'd2146926664;
        8'd137:exp_c=32'd2146922569;
        8'd138:exp_c=32'd2146918474;
        8'd139:exp_c=32'd2146914379;
        8'd140:exp_c=32'd2146910285;
        8'd141:exp_c=32'd2146906190;
        8'd142:exp_c=32'd2146902095;
        8'd143:exp_c=32'd2146898000;
        8'd144:exp_c=32'd2146893905;
        8'd145:exp_c=32'd2146889810;
        8'd146:exp_c=32'd2146885715;
        8'd147:exp_c=32'd2146881620;
        8'd148:exp_c=32'd2146877526;
        8'd149:exp_c=32'd2146873431;
        8'd150:exp_c=32'd2146869336;
        8'd151:exp_c=32'd2146865241;
        8'd152:exp_c=32'd2146861146;
        8'd153:exp_c=32'd2146857051;
        8'd154:exp_c=32'd2146852957;
        8'd155:exp_c=32'd2146848862;
        8'd156:exp_c=32'd2146844767;
        8'd157:exp_c=32'd2146840672;
        8'd158:exp_c=32'd2146836578;
        8'd159:exp_c=32'd2146832483;
        8'd160:exp_c=32'd2146828388;
        8'd161:exp_c=32'd2146824293;
        8'd162:exp_c=32'd2146820199;
        8'd163:exp_c=32'd2146816104;
        8'd164:exp_c=32'd2146812009;
        8'd165:exp_c=32'd2146807914;
        8'd166:exp_c=32'd2146803820;
        8'd167:exp_c=32'd2146799725;
        8'd168:exp_c=32'd2146795630;
        8'd169:exp_c=32'd2146791536;
        8'd170:exp_c=32'd2146787441;
        8'd171:exp_c=32'd2146783346;
        8'd172:exp_c=32'd2146779252;
        8'd173:exp_c=32'd2146775157;
        8'd174:exp_c=32'd2146771062;
        8'd175:exp_c=32'd2146766968;
        8'd176:exp_c=32'd2146762873;
        8'd177:exp_c=32'd2146758778;
        8'd178:exp_c=32'd2146754684;
        8'd179:exp_c=32'd2146750589;
        8'd180:exp_c=32'd2146746495;
        8'd181:exp_c=32'd2146742400;
        8'd182:exp_c=32'd2146738305;
        8'd183:exp_c=32'd2146734211;
        8'd184:exp_c=32'd2146730116;
        8'd185:exp_c=32'd2146726022;
        8'd186:exp_c=32'd2146721927;
        8'd187:exp_c=32'd2146717833;
        8'd188:exp_c=32'd2146713738;
        8'd189:exp_c=32'd2146709644;
        8'd190:exp_c=32'd2146705549;
        8'd191:exp_c=32'd2146701454;
        8'd192:exp_c=32'd2146697360;
        8'd193:exp_c=32'd2146693265;
        8'd194:exp_c=32'd2146689171;
        8'd195:exp_c=32'd2146685077;
        8'd196:exp_c=32'd2146680982;
        8'd197:exp_c=32'd2146676888;
        8'd198:exp_c=32'd2146672793;
        8'd199:exp_c=32'd2146668699;
        8'd200:exp_c=32'd2146664604;
        8'd201:exp_c=32'd2146660510;
        8'd202:exp_c=32'd2146656415;
        8'd203:exp_c=32'd2146652321;
        8'd204:exp_c=32'd2146648227;
        8'd205:exp_c=32'd2146644132;
        8'd206:exp_c=32'd2146640038;
        8'd207:exp_c=32'd2146635943;
        8'd208:exp_c=32'd2146631849;
        8'd209:exp_c=32'd2146627755;
        8'd210:exp_c=32'd2146623660;
        8'd211:exp_c=32'd2146619566;
        8'd212:exp_c=32'd2146615472;
        8'd213:exp_c=32'd2146611377;
        8'd214:exp_c=32'd2146607283;
        8'd215:exp_c=32'd2146603189;
        8'd216:exp_c=32'd2146599094;
        8'd217:exp_c=32'd2146595000;
        8'd218:exp_c=32'd2146590906;
        8'd219:exp_c=32'd2146586811;
        8'd220:exp_c=32'd2146582717;
        8'd221:exp_c=32'd2146578623;
        8'd222:exp_c=32'd2146574528;
        8'd223:exp_c=32'd2146570434;
        8'd224:exp_c=32'd2146566340;
        8'd225:exp_c=32'd2146562246;
        8'd226:exp_c=32'd2146558151;
        8'd227:exp_c=32'd2146554057;
        8'd228:exp_c=32'd2146549963;
        8'd229:exp_c=32'd2146545869;
        8'd230:exp_c=32'd2146541775;
        8'd231:exp_c=32'd2146537680;
        8'd232:exp_c=32'd2146533586;
        8'd233:exp_c=32'd2146529492;
        8'd234:exp_c=32'd2146525398;
        8'd235:exp_c=32'd2146521304;
        8'd236:exp_c=32'd2146517210;
        8'd237:exp_c=32'd2146513115;
        8'd238:exp_c=32'd2146509021;
        8'd239:exp_c=32'd2146504927;
        8'd240:exp_c=32'd2146500833;
        8'd241:exp_c=32'd2146496739;
        8'd242:exp_c=32'd2146492645;
        8'd243:exp_c=32'd2146488551;
        8'd244:exp_c=32'd2146484457;
        8'd245:exp_c=32'd2146480362;
        8'd246:exp_c=32'd2146476268;
        8'd247:exp_c=32'd2146472174;
        8'd248:exp_c=32'd2146468080;
        8'd249:exp_c=32'd2146463986;
        8'd250:exp_c=32'd2146459892;
        8'd251:exp_c=32'd2146455798;
        8'd252:exp_c=32'd2146451704;
        8'd253:exp_c=32'd2146447610;
        8'd254:exp_c=32'd2146443516;
        8'd255:exp_c=32'd2146439422;
        endcase
    endfunction

    reg [4:0] valid;
    reg [9:0] addr_pipe[0:4];
    reg [1:0] norm_valid;
    wire issue=state==MAXIMUM || state==EXPONENT;
    wire final_col=col=={beats,5'd0}-10'd1;
    wire [9:0] addr_next=final_col ? 0:col+1'b1;
    for(genvar i=0;i<LANES;i++)begin: softmax_lane
        (* ram_style="block" *) reg [511:0] scores[0:23];
        reg [511:0] rd_data;
        wire [4:0] row_addr=issue ? addr_next[9:5]:5'd0;
        reg signed [41:0] maximum;
        wire [15:0] score=rd_data[col[4:0]*16+:16];
        assign scores_bus[i*16+:16]=score;
        wire signed [41:0] value=fixed24(product_bus[i*16+:16]);
        wire use_key=base+i<rows && col<keys && (!causal || col<=keys-rows+base+i);
        wire [41:0] diff=maximum-value;
        reg [41:0] delta;
        reg [31:0] a,b,c,d;
        (* use_dsp="yes" *) reg [63:0] ab,cd,prod;
        reg [31:0] weight;
        (* ram_style="block" *) reg [31:0] exps[0:767];
        // 768 equal scores sum to 768 * 2^31; retain the carry.
        reg [40:0] sum;
        reg [41:0] rem;
        reg [38:0] reciprocal;
        wire take=rem>={1'b0,sum};
        reg [31:0] exp_q;
        (* use_dsp="yes" *) reg [70:0] probability;
        reg [511:0] pack;
        always @(posedge clk)begin
            if(state==CAPTURE && rsp_valid && lane_id==i)scores[beat]<=rsp_data;
            rd_data<=scores[row_addr];
            if(state==MAXIMUM && use_key && (col==0 || value>maximum))maximum<=value;
            if(state==MAXIMUM)sum<=0;
            if(state==EXPONENT)delta<=use_key ? diff : {42{1'b1}};
            if(valid[0]) begin
                a<=|delta[41:29] ? 0:exp_a(delta[28:21]);
                b<=exp_b(delta[20:13]);
                c<=exp_c(delta[12:5]);
                d<=32'h80000000-{20'd0,delta[4:0],7'd0};
            end
            if(valid[1])begin ab<=a*b;cd<=c*d;end
            if(valid[2])prod<=ab[62:31]*cd[62:31];
            if(valid[3])weight<=prod[62:31]+prod[30];
            if(valid[4])begin
                exps[addr_pipe[4]]<=weight;
                sum<=sum+weight;
            end
            if(state==DIV_INIT) begin rem<=42'd2147483648;reciprocal<=0;end
            if(state==DIVIDE)begin
                rem<=(take ? rem-sum:rem)<<1;
                reciprocal<={reciprocal[37:0],take};
            end
            if(state==NORMALIZE)exp_q<=exps[col];
            if(norm_valid[0]) probability<=exp_q*reciprocal;
            if(norm_valid[1]) pack<={halfprob(probability),pack[511:16]};
        end
        assign packed_out[i]=pack;
    end
    always @(posedge clk) begin
        reduce_valid<={reduce_valid[0],sample};
        reduce_first<={reduce_first[0],sample_col==0};
        reduce_last<={reduce_last[0],sample_col==last_line};
        if(reduce_valid[1])
            row_sum<=(reduce_first[1] ? 96'd0 : row_sum)+{9'd0,line_sum};
        last_q<=reduce_valid[1] && reduce_last[1];
        if(last_q) mean<=(row_sum>>shift)+96'd2814749767;
        row_valid<={row_valid[1:0],last_q};
        if(av[6] && state==STREAM) begin
            row_inverses[row_inv_ready[ROW_BITS-1:0]]<=full_inv;
            row_inv_ready<=row_inv_ready+1'b1;
        end
        valid_scale<={valid_scale[2:0],issue_scale};
        if(issue_scale) begin

            out_inv<=row_inverses[out_row[ROW_BITS-1:0]];
            out_requested<=out_requested+1'b1;
            reserved<=reserved+1'b1;
            if(out_col==last_line) begin out_col<=0;out_row<=out_row+1'b1;end
            else out_col<=out_col+1'b1;
        end
        if(valid_scale[0]) out_gamma2<=out_gamma1;
        if(valid_scale[1]) out_gamma3<=out_gamma2;
        if(valid_scale[3]) begin produced<=produced+1'b1;end

        done<=0;reject<=0;
        valid<={valid[3:0],state==EXPONENT};
        norm_valid<={norm_valid[0],state==NORMALIZE};
        addr_pipe[0]<=col;
        for(integer j=1;j<5;j=j+1)addr_pipe[j]<=addr_pipe[j-1];

        valid_q<={valid_q[0],state==ROTATE && rsp_valid};
        high_q<={high_q[0],received[0]};
        if(valid_q[1] && high_q[1]) begin

           produced<=produced+1'b1;
        end
        mul_valid<=lower_fire;
        if(mul_valid) low<=silu;
        if(lower_fire) gate_high<=rsp_data[511:256];
        second_half<=upper_fire || (solo && mul_valid);
        if(upper_fire || (solo && mul_valid)) begin
            first_product<=products;up_high<=rsp_data[511:256];
            wait_high<=0;
        end
        if(second_half) begin
            produced<=produced+1'b1;
        end
        if(!rst_n)begin
            state<=IDLE;op<=0;valid<=0;norm_valid<=0;valid_q<=0;
            reduce_valid<=0;last_q<=0;row_valid<=0;valid_scale<=0;
            second_half<=0;mul_valid<=0;response_up<=0;wait_high<=0;
        end else case(state)
        IDLE:if(start)begin
            if(!legal)reject<=1;
            else begin
                op<=mode;src<=source;dst<=mode==1 ? source : mode==3 ? width : destination;
                aux0<=mode==1 ? sin_base : mode==2 ? gamma : destination;
                aux1<=cos_base;
                total<=mode==1 ? head_lines<<1 : mode==2 ? rms_lines : act_lines;
                requested<=0;received<=0;written<=0;reserved<=0;produced<=0;drained<=0;
                token<=0;head<=0;head_count<=heads;row_count<=mode==1 ? width : width>>5;
                last_line<=(width>>5)-1'b1;
                for(int i=0;i<16;i++) if(width[i]) shift<=i;
                sample_col<=0;out_col<=0;out_row<=0;out_requested<=0;row_inv_ready<=0;
                request_up<=0;response_up<=0;wait_high<=0;
                factor<=scale;causal<=shape==0 || shape[31];
                keys<=cols[9:0];rows<=count[5:0];beats<=stride[4:0];
                beat<=0;lane_id<=0;base<=0;col<=0;
                state<=mode==0 ? FETCH : mode<=2 ? LOAD0 : ACT;
            end
        end
        LOAD0,LOAD1,STREAM,ROTATE,ACT:begin
            if(rd_valid && rd_ready) begin
                if(state!=ACT || solo || request_up)requested<=requested+1'b1;
                if(state==ACT && !solo)request_up<=!request_up;
                if(state==ACT && solo)wait_high<=1;
                if((state==ACT && !request_up) || (state==ROTATE && !requested[0]))
                    reserved<=reserved+1'b1;
            end
            if(rsp_valid)begin
                received<=received+1'b1;
                if(state==LOAD0 || state==LOAD1)begin
                    if(state==LOAD0)gains[received[ROW_BITS-1:0]]<=rsp_data;
                    if(received+1'b1==row_count)begin
                        requested<=0;received<=0;state<=op==2 ? STREAM : state==LOAD0 ? LOAD1 : ROTATE;
                    end
                end
                if(state==LOAD1 || state==STREAM)inputs[received[ROW_BITS-1:0]]<=rsp_data;
                if(state==STREAM)sample_col<=sample_col==last_line ? 0 : sample_col+1'b1;
                if(state==ACT && !solo)response_up<=!response_up;
                if(state==ROTATE)begin
                    input_q<=rsp_data;
                    if(received[0] && head+1'b1==head_count)begin
                        token<=token+1'b1;head<=0;
                    end else if(received[0]) head<=head+1'b1;
                end
            end
            if(wr_valid && wr_ready)begin
                written<=written+1'b1;
                if(state!=ROTATE || written[0])drained<=drained+1'b1;
                if(written+1'b1==total)begin done<=1;state<=IDLE;end
            end
        end
        FETCH:if(rd_ready)state<=CAPTURE;
        CAPTURE:if(rsp_valid)begin
            state<=FETCH;
            if(!end_word)beat<=beat+1'b1;
            else begin
                beat<=0;
                if(end_lane)begin lane_id<=0;state<=PRIME;end
                else lane_id<=lane_id+1'b1;
            end
        end
        PRIME:begin col<=0;state<=MAXIMUM;end
        MAXIMUM:begin col<=addr_next;if(final_col)state<=EXPONENT;end
        EXPONENT:begin col<=addr_next;if(final_col)state<=DRAIN;end
        DRAIN:if(valid==0)state<=DIV_INIT;
        DIV_INIT:begin iter<=0;state<=DIVIDE;end
        DIVIDE:begin iter<=iter+1'b1;if(iter==38)state<=NORMALIZE;end
        NORMALIZE:begin col<=addr_next;if(col[4:0]==31)state<=FLUSH;end
        FLUSH:if(norm_valid==0)state<=WRITE;
        WRITE:if(wr_ready)begin
            if(end_lane)begin
                lane_id<=0;
                if(!end_word)begin beat<=beat+1'b1;state<=NORMALIZE;end
                else begin
                    beat<=0;
                    if(base+LANES>=rows)begin state<=IDLE;done<=1;end
                    else begin base<=base+LANES;state<=FETCH;end
                end
            end else lane_id<=lane_id+1'b1;
        end
        default:state<=IDLE;
        endcase
    end
endmodule
`default_nettype wire
