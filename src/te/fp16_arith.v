module cu_product_to_half(input [21:0] mag, input signed [9:0] power,
    input [2:0] flags, output reg [15:0] result);
    reg [4:0] top;
    integer i;
    always @* begin
        top=0;
        for(i=0;i<22;i=i+1) if(mag[i]) top=i;
    end
    wire signed [9:0] exponent = power + $signed({1'b0,top});
    wire normal = exponent >= -14;
    wire signed [9:0] distance = normal ? $signed({1'b0,top})-10 : -24-power;
    wire [3:0] fine = -distance[3:0];
    wire [15:0] factor = 16'd1 << fine;
    (* use_dsp="yes" *) wire [37:0] shifted = mag * factor;
    wire [10:0] kept = distance<=0 ? shifted[10:0] :
                       distance<=16 ? shifted[26:16] : {5'd0,shifted[37:32]};
    wire up = distance<=0 ? 1'b0 : distance<=16 ?
              shifted[15] && (kept[0] || |shifted[14:0]) :
              shifted[31] && (kept[0] || |shifted[30:0]);
    wire [4:0] biased = normal ? exponent+15 : 0;
    always @* begin
        if(flags[1]) result=16'h7e00;
        else if(flags[0] || (mag!=0 && exponent>15)) result={flags[2],5'h1f,10'd0};
        else if(mag==0 || exponent < -25) result={flags[2],15'd0};
        else result={flags[2],({biased,kept[9:0]}+{14'd0,up})};
    end
endmodule

module half_to_single(input [15:0] h, output [31:0] f);
    reg [3:0] top;
    integer i;
    always @* begin
        top=0;
        for(i=0;i<10;i=i+1) if(h[i]) top=i;
    end
    wire [7:0] exp32 = h[14:10]==31 ? 255 : |h[14:10] ? h[14:10]+8'd112 :
                         |h[9:0] ? 8'd103+top : 0;
    wire [9:0] frac = |h[14:10] ? h[9:0] : h[9:0] << (4'd10-top);
    assign f={h[15],exp32,frac,13'd0};
endmodule
// IEEE binary16 addition. Three guard/round/sticky bits survive alignment.
module sum_half(input [15:0] a,b,output reg [15:0] result);
    wire [15:0] hi=a[14:0]>=b[14:0]?a:b;
    wire [15:0] lo=a[14:0]>=b[14:0]?b:a;
    wire [4:0] eh=|hi[14:10]?hi[14:10]:5'd1;
    // Evaluate the two exponent differences alongside magnitude ordering.
    wire [4:0] ea = (|a[14:10]) ? a[14:10] : 5'd1;
    wire [4:0] eb = (|b[14:10]) ? b[14:10] : 5'd1;
    wire [4:0] distance = a[14:0]>=b[14:0] ? ea-eb : eb-ea;

    wire sub=a[15]^b[15];
    wire [10:0] ma={|a[14:10],a[9:0]};
    wire [10:0] mb={|b[14:10],b[9:0]};
    // Only subtraction within one exponent can lose two or more leading bits.
    // Speculate on the larger operand while comparing the input magnitudes.
    wire same=ea==eb;
    wire [11:0] ab={ma,1'b0}-(same ? {mb,1'b0} : {1'b0,mb});
    wire [11:0] ba={mb,1'b0}-(same ? {ma,1'b0} : {1'b0,ma});
    wire [11:0] diff=a[14:0]>=b[14:0] ? ab : ba;
    wire cancel=sub && distance<=1 && !diff[11];
    wire [10:0] priority_in=diff[11:1] | (11'd1 << (5'd11-eh));
    reg [3:0] shift;
    always @* begin
        casez (priority_in)
            11'b1??????????: shift=4'd0;
            11'b01?????????: shift=4'd1;
            11'b001????????: shift=4'd2;
            11'b0001???????: shift=4'd3;
            11'b00001??????: shift=4'd4;
            11'b000001?????: shift=4'd5;
            11'b0000001????: shift=4'd6;
            11'b00000001???: shift=4'd7;
            11'b000000001??: shift=4'd8;
            11'b0000000001?: shift=4'd9;
            11'b00000000001: shift=4'd10;
            default: shift=4'd11;
        endcase
    end

    wire [11:0] norm=diff<<shift;
    wire [4:0] reduced=norm[11] ? eh-{1'b0,shift} : 5'd0;
    wire [14:0] exact={reduced,norm[10:1]};
    wire [13:0] large_m={|hi[14:10],hi[9:0],3'd0};
    wire [13:0] small_m={|lo[14:10],lo[9:0],3'd0};
    // Three trailing zero bits make shifts 0..3 lossless. Only the
    // coarse selector needs to form a sticky bit. A gap of 13 or
    // more leaves at most a sticky bit, even for the largest mantissa.
    wire [13:0] fine = small_m >> distance[1:0];
    reg [13:0] aligned;
    always @* begin
        case (distance[4:2])
            0: aligned=fine;
            1: aligned={4'b0,fine[13:5],|fine[4:0]};
            2: aligned={8'b0,fine[13:9],|fine[8:0]};
            3: aligned={12'b0,fine[13],|fine[12:0]};
            default: aligned={13'b0,|small_m};
        endcase
    end

    // The far path can normalize by at most one bit in either direction.
`ifdef CU_DSP_HALF_ADD
    (* use_dsp = "yes" *)
`endif
    wire [14:0] m={1'b0,large_m}+({1'b0,aligned}^{15{sub}})+sub;
    wire [4:0] right_exp=eh+1'b1;
    wire [4:0] left_exp=eh-1'b1;
    wire [14:0] right_m={right_exp,m[13:4]};
    wire [14:0] center_m={eh,m[12:3]};
    wire [14:0] left_m={left_exp,m[11:2]};

    wire [14:0] right_sum=right_m+{14'b0,m[3] && (m[4] || |m[2:0])};
    wire [14:0] center_sum=center_m+{14'b0,m[2] && (m[3] || |m[1:0])};
    wire [14:0] left_sum=left_m+{14'b0,m[1] && (m[2] || m[0])};
    wire [14:0] overflow=15'h7c00;

    wire nan=(&a[14:10] && |a[9:0]) || (&b[14:10] && |b[9:0]) ||
             (&a[14:10] && &b[14:10] && sub);
    always @* begin
        if(nan) result=16'h7e00;
        else if(&hi[14:10]) result={hi[15],15'h7c00};
        else if(cancel) result=diff==0 ? 16'd0 : {hi[15],exact};
        else if(m[14]) result={hi[15],eh==30 ? overflow : right_sum};
        else if(m[13]) result={hi[15],center_sum};
        else if(eh==1) result={hi[15],5'd0,m[12:3]};
        else result={hi[15],left_sum};
    end
endmodule
