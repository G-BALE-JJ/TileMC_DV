`default_nettype none
// Eight globally stalled stages. Two-stage exact FP32 multipliers.
// Modes: FP16 copy, FP16/scale -> INT8, INT32 * two scales -> FP16,
// INT8 * scale -> FP16. All paths share enable, validity and reset.
module format_lane #(parameter integer NATIVE_ONLY=0) (
`ifdef VPU_TILE_SCALE
    input wire tile_grant, tile_advance, tile_fp32,
    input wire [31:0] tile_sum, tile_row, tile_column,
    output wire [15:0] tile_half,
    output wire tile_lane_empty,
    input wire vector_scale_capture,
    input wire [9:0] vector_fraction, vector_factor_fraction,
    output wire [21:0] vector_product,
`endif
    input wire clk,input wire rst_n,
    input wire in_valid,output wire in_ready,
    input wire [1:0] in_mode,input wire [31:0] in_data,
    input wire [31:0] row_scale,input wire [31:0] channel_scale,
    output wire out_valid,input wire out_ready,
    output wire [15:0] out_data,output wire out_error
);
    import quant_math_pkg::*;
    reg [7:0] valid_q,error_q;
    reg [1:0] modes [0:6];
    reg [15:0] copies [0:6];
    reg [31:0] value0,scale0,channel0,channel1,channel2;
    wire [31:0] value1,value2;
    reg [15:0] half5,half6,result;
    reg [7:0] quant5,quant6;
    wire [30:0] remainder_q [0:4];
    reg [23:0] denominator_q [0:4];
    reg [7:0] quotient_q [0:4];
    reg [4:0] sign_q,bypass_q;
    wire native_ready=!valid_q[7]||out_ready;
`ifdef VPU_TILE_SCALE
    wire advance=tile_grant ? tile_advance : native_ready;
    wire accept_native=in_valid && !tile_grant;
    assign tile_lane_empty=!(|valid_q);
    assign in_ready=!tile_grant && native_ready;
`else
    wire advance=native_ready;
    wire accept_native=in_valid;
    assign in_ready=native_ready;
`endif
    wire [15:0] half_result;
    wire row_bad=row_scale[31]||row_scale[30:23]==8'd0||row_scale[30:23]==8'd255;
    wire channel_bad=channel_scale[31]||channel_scale[30:23]==8'd0||channel_scale[30:23]==8'd255;
    localparam integer BOUNDED_SCALE=
`ifdef VPU_BOUNDED_DEQUANT
        1;
`else
        0;
`endif
    // INT32 converts to zero or a normal with biased exponent 127..158.
    // Each admitted scale has exponent 64..173. After both products and
    // both IEEE rounding steps the nonzero result has exponent 1..254.
    wire bad_dequant_scale=BOUNDED_SCALE && in_mode[1] &&
        (row_scale[30:23]<8'd64 || row_scale[30:23]>8'd173 ||
         (in_mode==2'd2 && (channel_scale[30:23]<8'd64 || channel_scale[30:23]>8'd173)));
    wire [10:0] input_mantissa = {in_data[14:10]!=5'd0,in_data[9:0]};
    wire signed [8:0] input_shift = 9'sd125+
        $signed({4'b0,(in_data[14:10]==5'd0 ? 5'd1 : in_data[14:10])})-
        $signed({1'b0,row_scale[30:23]});
    wire [23:0] input_denominator = {1'b1,row_scale[22:0]};
    wire input_special = in_data[14:10]==5'd31;
    wire input_nan = in_data[9:0]!=10'd0;
`ifdef VPU_PIPE_QUANT_SETUP
    // Use the existing quantization alignment slot for the exponent setup.
    reg [10:0] mantissa;
    reg signed [8:0] shift;
    reg [23:0] setup_denominator;
    reg setup_special, setup_nan, setup_sign;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            mantissa<=0;shift<=0;setup_denominator<=0;
            setup_special<=0;setup_nan<=0;setup_sign<=0;
        end else if (advance) begin
            mantissa<=input_mantissa;
            shift<=input_shift;
            setup_denominator<=input_denominator;
            setup_special<=input_special;
            setup_nan<=input_nan;
            setup_sign<=in_data[15];
        end
    end
`else
    wire [10:0] mantissa = input_mantissa;
    wire signed [8:0] shift = input_shift;
    wire [23:0] setup_denominator = input_denominator;
    wire setup_special = input_special, setup_nan = input_nan, setup_sign = in_data[15];
`endif
    reg [41:0] numerator;
    reg [30:0] initial_remainder,initial_rem_q;
    reg [7:0] initial_quotient;
    reg initial_bypass;
    integer stage;
    genvar g;
    // Saturate at 128 before division, then clamp quotient 127 before rounding.
    // The admissible numerator is below denominator*128 and fits in 31 bits.
    always @(*) begin
        numerator=42'd0;
        initial_remainder=31'd0;initial_quotient=8'd0;initial_bypass=1'b1;
        if(setup_special)begin
            initial_quotient=setup_nan ? 8'd0:8'd127;
        end else if(mantissa!=11'd0 && shift>=0)begin
            if(shift>=9'sd32)initial_quotient=8'd127;
            else begin
                numerator={31'd0,mantissa}<<shift[4:0];
                if(numerator[41:7]>={11'd0,setup_denominator})initial_quotient=8'd127;
                else begin initial_remainder=numerator[30:0];initial_bypass=1'b0;end
            end
        end
    end
    function automatic [7:0] round_quant(input [31:0] rem_in,input [23:0] den,
                                        input [7:0] quo,input bypass,input sign_bit);
        reg [24:0] doubled,bound;
        reg [6:0] tolerance;
        reg [7:0] rounded;
        integer j;
        begin
            // Restoring division leaves rem < den. A tie increments only
            // odd quotients. Fold that rule into a single comparison.
            doubled={rem_in[23:0],1'b0};
            tolerance=0;
            for(j=0;j<7;j=j+1)if(quo[j])tolerance=den[23:17]>>(6-j);
            bound=quo[0] ? {1'b0,den}-tolerance : {1'b0,den}+tolerance+1'b1;
            rounded=quo+(!bypass && quo!=8'd127 && doubled>=bound);
            round_quant=sign_bit ? (~rounded+8'd1):rounded;
        end
    endfunction
    assign remainder_q[0]=initial_rem_q;
    generate for(g=1;g<5;g=g+1)begin: restoring
        localparam integer HIGH_BIT=g==1 ? 6 : 9-2*g;
        localparam integer LOW_BIT=8-2*g;
        localparam integer REM_W=24+LOW_BIT;
        wire [23:0] den=denominator_q[g-1];
        wire [24+HIGH_BIT:0] high_trial={1'b0,den,{HIGH_BIT{1'b0}}};
        wire [25+HIGH_BIT:0] high_difference={1'b0,remainder_q[g-1][24+HIGH_BIT:0]}-{1'b0,high_trial};
        wire take_high=!high_difference[25+HIGH_BIT];
        wire [24+HIGH_BIT-1:0] after_high=take_high ? high_difference[24+HIGH_BIT-1:0] : remainder_q[g-1][24+HIGH_BIT-1:0];
        wire [REM_W:0] low_difference;
        wire take_low;
        reg [REM_W-1:0] rem;
        assign remainder_q[g]={{(31-REM_W){1'b0}},rem};
        if(HIGH_BIT==LOW_BIT)begin: one_bit
            assign take_low=take_high;
            assign low_difference={1'b0,after_high};
        end else begin: two_bits
            assign low_difference={1'b0,after_high}-{1'b0,den,{LOW_BIT{1'b0}}};
            assign take_low=!low_difference[REM_W];
        end
        always @(posedge clk or negedge rst_n)begin
            if(!rst_n)begin
                rem<='0;denominator_q[g]<='0;quotient_q[g]<='0;
            end else if(advance)begin
                rem<=take_low ? low_difference[REM_W-1:0] : after_high[REM_W-1:0];
                denominator_q[g]<=den;
                quotient_q[g]<=bypass_q[g-1] ? quotient_q[g-1] :
                    (quotient_q[g-1] | (8'(take_high)<<HIGH_BIT) | (8'(take_low)<<LOW_BIT));
            end
        end
    end endgenerate
    assign out_valid=valid_q[7];
    assign out_data=result;assign out_error=error_q[7];
    fp16_converter converter(.din(value2),.mode_int(1'b0),.dout(half_result));
`ifdef VPU_TILE_SCALE
    // The tile input has the full FP32 range, including subnormals.
    localparam integer MUL_BOUNDED=0;
    reg [31:0] bypass1,bypass2;
    always @(posedge clk) if(advance) begin
        bypass1<=value0;
        bypass2<=bypass1;
    end
    wire [31:0] row_a=vector_scale_capture ? {1'b0,8'd127,vector_fraction,13'd0} : value0;
    wire [31:0] row_b=vector_scale_capture ? {1'b0,8'd127,vector_factor_fraction,13'd0} : scale0;
    wire [31:0] channel_operand=tile_grant && tile_fp32 ? bypass2 : value1;
    assign tile_half=half_result;
`else
    localparam integer MUL_BOUNDED=BOUNDED_SCALE;
    wire [31:0] row_a=value0, row_b=scale0;
    wire [31:0] channel_operand=value1;
`endif
    format_mul_pipe #(.NORMAL_OR_ZERO(MUL_BOUNDED)) mul_row(
`ifdef VPU_TILE_SCALE
        .fp16_mantissa_product(vector_product),
`endif
        .clk(clk),.rst_n(rst_n),.advance(advance),.a(row_a),.b(row_b),.result(value1));
    format_mul_pipe #(.NORMAL_OR_ZERO(MUL_BOUNDED)) mul_channel(
        .clk(clk),.rst_n(rst_n),.advance(advance),.a(channel_operand),.b(channel2),.result(value2));
    wire [31:0] native_integer=(!NATIVE_ONLY && in_mode==2'd3) ?
                               {{24{in_data[7]}},in_data[7:0]} : in_data;
`ifdef VPU_TILE_SCALE
    wire [31:0] integer_input=tile_grant ? tile_sum : native_integer;
`else
    wire [31:0] integer_input=native_integer;
`endif
    always @(posedge clk or negedge rst_n) begin
        if(!rst_n)begin
            valid_q<=8'd0;error_q<=8'd0;sign_q<=5'd0;bypass_q<=5'd0;
            value0<=32'd0;scale0<=32'd0;channel0<=32'd0;channel1<=32'd0;channel2<=32'd0;
            half5<=16'd0;half6<=16'd0;quant5<=0;quant6<=0;result<=16'd0;
            for(stage=0;stage<7;stage=stage+1)begin modes[stage]<=0;copies[stage]<=0;end
            initial_rem_q<=31'd0;denominator_q[0]<=24'd0;quotient_q[0]<=8'd0;
        end else if(advance)begin
            valid_q<={valid_q[6:0],accept_native};
            error_q<={error_q[6:0],in_valid&&(bad_dequant_scale || (in_mode!=2'd0&&row_bad) ||
                (in_mode==2'd2&&channel_bad)||(in_mode==2'd1&&in_data[14:10]==5'd31))};
            modes[0]<=in_mode;copies[0]<=in_data[15:0];
`ifdef VPU_TILE_SCALE
            value0<=tile_grant && tile_fp32 ? tile_sum : int_to_float(integer_input);
            scale0<=tile_grant ? tile_row : row_scale;
            channel0<=tile_grant ? tile_column :
                      ((!NATIVE_ONLY && in_mode==2'd3) ? 32'h3f800000 : channel_scale);
`else
            value0<=int_to_float(integer_input);
            scale0<=row_scale;channel0<=(!NATIVE_ONLY && in_mode==2'd3) ? 32'h3f800000:channel_scale;
`endif
            channel1<=channel0;channel2<=channel1;
            half5<=half_result;half6<=half5;
`ifdef VPU_PIPE_QUANT_SETUP
            quant6<=round_quant({1'b0,remainder_q[4]},denominator_q[4],quotient_q[4],bypass_q[4],sign_q[4]);
`else
            quant5<=round_quant({1'b0,remainder_q[4]},denominator_q[4],quotient_q[4],bypass_q[4],sign_q[4]);quant6<=quant5;
`endif
            initial_rem_q<=initial_remainder;quotient_q[0]<=initial_quotient;
            denominator_q[0]<=setup_denominator;
            sign_q<={sign_q[3:0],setup_sign};bypass_q<={bypass_q[3:0],initial_bypass};
            for(stage=1;stage<7;stage=stage+1)begin modes[stage]<=modes[stage-1];copies[stage]<=copies[stage-1];end
            if(modes[6]==2'd1)result<={8'd0,quant6};
            else result<=(NATIVE_ONLY || modes[6][1]) ? half6:copies[6];
        end
    end
endmodule
`default_nettype wire

