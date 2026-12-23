// Same binary16 product rounding as the U50 cu_core, spread over two
// pre-existing product delay cycles. No change to the feedback latency.
module product_half_pipe(
    input wire clk,
    input wire [21:0] mag2,
    input wire signed [9:0] power2,
    input wire [2:0] flags2,
    output reg [15:0] result,
    output wire [15:0] residue_mag,
    output wire signed [9:0] residue_power,
    output wire residue_sign
);
    integer i;
    reg [4:0] top;
    always @* begin
        top=0;
        for (i=0;i<22;i=i+1) if (mag2[i]) top=i;
    end
    wire signed [9:0] exponent=power2+$signed({1'b0,top});
    wire normal=exponent>=-14;
    // A normal product keeps bit top at position 10. A subnormal
    // product uses a fixed binary point. Only the low four shift bits
    // enter the one-hot multiply. The upper bits select the result slice.
    wire [3:0] fine=normal ? 4'd10-top[3:0] : power2[3:0]+4'd8;
    reg [21:0] mag3;
    reg [15:0] factor3;
    // Classify the shift before the DSP. A normal product can shift
    // right by at most 21-10=11. Subnormal distance is -24-power2.
    reg signed [9:0] exp3;
    reg low3,mid3;
    reg [2:0] flags3;
    always @(posedge clk) begin
        mag3<=mag2;
        factor3<=16'd1 << fine;
        exp3<=exponent;
        low3<=normal ? top<=5'd10 : power2>=-10'sd24;
        mid3<=normal || power2>=-10'sd40;
        flags3<=flags2;
    end

    // Stage 4 ends at the DSP product register. Do not put the round
    // increment or sticky reduction on the multiplier's output path.
    (* use_dsp="yes" *) reg [37:0] shifted4;
    reg [4:0] biased4;
    reg [2:0] flags4;
    reg zero4,low4,mid4;
    always @(posedge clk) begin
        shifted4<=mag3*factor3;
        biased4<=exp3>=-14 ? exp3+15 : 0;
        flags4<={flags3[2:1], flags3[0] || (mag3!=0 && exp3>15)};
        zero4<=mag3==0 || exp3< -25;
        low4 <= low3;
        mid4 <= mid3;
    end
    wire [10:0] kept=low4 ? shifted4[10:0] :
                     mid4 ? shifted4[26:16] : {5'd0,shifted4[37:32]};
    wire round_up=!low4 && (mid4 ?
        shifted4[15] && (shifted4[16] || |shifted4[14:0]) :
        shifted4[31] && (shifted4[32] || |shifted4[30:0]));
    // Exact signed discarded fraction of a finite rounded product.
    // For a subnormal product the rounding error cannot exceed half a min subnormal.
    assign residue_mag=(low4 || !mid4 || biased4<=1 || |flags4[1:0]) ? 16'd0 :
                       (round_up ? (~shifted4[15:0]+16'd1) : shifted4[15:0]);
    assign residue_sign=flags4[2]^round_up;
    assign residue_power=$signed({5'b0,biased4})-10'sd41;
    always @* begin
        if (flags4[1]) result=16'h7e00;
        else if (flags4[0]) result={flags4[2],5'h1f,10'd0};
        else if (zero4) result={flags4[2],15'd0};
        else result={flags4[2],({biased4,kept[9:0]}+{14'd0,round_up})};
    end
endmodule
