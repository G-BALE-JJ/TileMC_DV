// Native TE lane. Keep the last committed value inside this cu_core.
(* use_dsp = "no" *) module cu_core #(parameter integer ROLE=0)(
    input wire assist,
    input wire [15:0] lhs,rhs,
    output wire [15:0] prior,term,total,product_error,
    input wire clk, rst_n,
    input wire [3:0] cfg_data_type,
    input wire [15:0] a,b,
    input wire preload, seed, advance, commit, fp_commit,
    input wire [1:0] quadrant,read_ctx, output wire [31:0] psum_out
);
    reg [15:0] a_operand, b_operand;
    localparam [3:0] FP16_INT4 = 4'd10, FP16_INT8 = 4'd11;
    wire convert_b = cfg_data_type == FP16_INT4 || cfg_data_type == FP16_INT8;
    wire [7:0] signed_b = cfg_data_type == FP16_INT4 ? {{4{b[3]}},b[3:0]} : b[7:0];

    // A mixed integer weight is magnitude * 2^0. Bias 25 cancels
    // the FP16 bias and ten fractional bits in the product exponent.
    reg mixed_weight0;
    wire [7:0] weight_mag = signed_b[7] ? -signed_b : signed_b;
    reg [1:0] mode0;
    // Invalid packets are masked by advance at commit.
    always @(posedge clk) begin
        a_operand <= a;
        mixed_weight0 <= convert_b;
        b_operand <= convert_b ? {signed_b[7],5'd25,2'b0,weight_mag} :
                     cfg_data_type == 4'd8 ?
                     {{4{b[7]}},b[7:4],{4{b[3]}},b[3:0]} : b;
        mode0 <= convert_b ? 2'd2 : cfg_data_type == 4'd8 ? 2'd1 : cfg_data_type[1:0];
    end
    wire bf = mode0 == 3;
    wire [7:0] ea = bf ? a_operand[14:7] : {3'b0,a_operand[14:10]};
    wire [7:0] eb = bf ? b_operand[14:7] : {3'b0,b_operand[14:10]};
    wire [10:0] ma = bf ? {3'b0,|ea,a_operand[6:0]} : {|ea,a_operand[9:0]};
    wire [10:0] mb = bf ? {3'b0,|eb,b_operand[6:0]} : {(|eb && !mixed_weight0),b_operand[9:0]};

    reg signed [9:0] power1, power2;
    reg [2:0] flags1, flags2; // sign, NaN, infinity
    wire special_a = ea == (bf ? 8'hff : 8'd31);
    wire special_b = eb == (bf ? 8'hff : 8'd31);
    wire nan_a = special_a && (bf ? |a_operand[6:0] : |a_operand[9:0]);
    wire nan_b = special_b && (bf ? |b_operand[6:0] : |b_operand[9:0]);
    always @(posedge clk) begin



        power1 <= (ea == 0 ? 10'd1 : ea) + (eb == 0 ? 10'd1 : eb)
                  - (bf ? 10'd268 : 10'd50);
        flags1 <= {a_operand[15]^b_operand[15], nan_a || nan_b ||
                   (special_a && mb==0) || (special_b && ma==0),special_a || special_b};
        {flags2, power2} <= {flags1, power1};
    end

    wire [21:0] product4, early;
    cu_shared_dsp_product multiply(clk, mode0, a_operand, b_operand, ma, mb, product4, early);
    wire [15:0] half_product;
    wire [15:0] residue;
    wire signed [9:0] exponent;
    wire sign;
    product_half_pipe normalize(clk,early,power2,flags2,half_product,residue,exponent,sign);
    if(ROLE==0) begin: error_term
        product_half_pipe convert(.clk,.mag2({6'd0,residue}),.power2(exponent),
            .flags2({sign,2'b0}),.result(product_error));
    end else assign product_error=16'd0;
    // Array-internal floating sums use binary16 in bits [15:0].
    // Integer sums always retain all 32 bits.
    reg [15:0] term5_half;
    reg [16:0] term5_int;
    always @(posedge clk) begin
        term5_half <= half_product;
        term5_int <= product4[16:0];
    end
    // Four partial sums are arithmetic contexts, not SRAM storage.
    (* ram_style="registers" *) reg [31:0] running [0:3],committed [0:3];
    reg [1:0] tag[0:5];
    always @(posedge clk) begin
        tag[0]<=quadrant;
        for(int n=1;n<6;n++) tag[n]<=tag[n-1];
    end
    wire [31:0] acc_now=running[tag[5]];
    assign psum_out=committed[read_ctx];
    wire [15:0] half_sum;
    assign prior=acc_now[15:0];
    assign term=term5_half;
    assign total=half_sum;
    sum_half add_float(assist ? lhs : prior,assist ? rhs : term,half_sum);
    (* use_dsp="yes" *) wire [31:0] int_sum=acc_now+{{15{term5_int[16]}},term5_int};
    wire [31:0] next_sum=fp_commit ? {16'd0,half_sum} : int_sum;
    always @(posedge clk or negedge rst_n) begin
        if(!rst_n) begin
            for(int n=0;n<4;n++) begin running[n]<=0;committed[n]<=0;end
        end else begin
            if(advance) running[tag[5]]<=next_sum;
            if(preload) running[tag[4]]<=seed ? committed[tag[4]] : 32'd0;
            if(commit) committed[tag[5]]<=next_sum;
        end
    end
endmodule

module cu_shared_dsp_product(
    input wire clk,
    input wire [1:0] mode,
    input wire [15:0] a, b,
    input wire [10:0] mantissa_a, mantissa_b,
    output reg [21:0] product,
    output wire [21:0] early
);
    wire floating = mode[1];
    wire int4 = mode == 2'd0;
    wire signed [11:0] a0 = floating ? {1'b0, mantissa_a} :
                            int4 ? {{8{a[3]}}, a[3:0]} : {{4{a[7]}}, a[7:0]};
    wire signed [11:0] b0 = floating ? {1'b0, mantissa_b} :
                            int4 ? {{8{b[3]}}, b[3:0]} : {{4{b[7]}}, b[7:0]};
    wire signed [7:0] a1 = int4 ? {{4{a[7]}}, a[7:4]} : a[15:8];
    wire signed [7:0] b1 = int4 ? {{4{b[7]}}, b[7:4]} : b[15:8];
`ifdef CU_DSP_GATE_LANES
    // Clamp one input of each unused DSP lane to suppress multiplier activity.
    wire signed [7:0] multiplier_b1 = floating ? 8'sd0 : b1;
    wire signed [3:0] multiplier_b2 = int4 ? b[11:8] : 4'sd0;
    wire signed [3:0] multiplier_b3 = int4 ? b[15:12] : 4'sd0;
`else
    wire signed [7:0] multiplier_b1 = b1;
    wire signed [3:0] multiplier_b2 = b[11:8];
    wire signed [3:0] multiplier_b3 = b[15:12];
`endif
    (* use_dsp = "yes" *) reg [21:0] product0;
    (* use_dsp = "yes" *) reg signed [15:0] product1;
`ifdef CU_LUT_INT4_LANE
    (* use_dsp = "no" *) reg signed [7:0] product2;
`else
    (* use_dsp = "yes" *) reg signed [7:0] product2;
`endif
    (* use_dsp = "yes" *) reg signed [7:0] product3;
    reg floating1, floating2, int4_1;

    reg [21:0] partial2, combined3;
    reg signed [8:0] extra2;
    wire signed [16:0] first_pair = $signed(product0[15:0]) + product1;
`ifdef CU_PACK_INT4
    // Opposite lane ordering puts the two desired products together in bits 18:10.
    wire signed [14:0] x2 = $signed(a[11:8]);
    wire signed [14:0] x3 = $signed(a[15:12]);
    wire signed [14:0] y2 = multiplier_b2;
    wire signed [14:0] y3 = multiplier_b3;
    wire signed [14:0] packed_x = (x3 <<< 10) + x2;
    wire signed [14:0] packed_y = (y2 <<< 10) + y3;
    (* use_dsp = "yes" *) reg signed [29:0] packed_product;
    always @(posedge clk) packed_product <= packed_x * packed_y;
    wire signed [8:0] second_pair = packed_product[18:10] + packed_product[9];
`else
    wire signed [8:0] second_pair = product2 + product3;
`endif
    wire signed [16:0] dot_product = $signed(partial2[16:0]) + extra2;

    assign early = floating2 ? partial2 : {5'b0, dot_product};
    always @(posedge clk) begin
        product0 <= a0 * b0;
        product1 <= a1 * multiplier_b1;
        product2 <= $signed(a[11:8]) * multiplier_b2;
        product3 <= $signed(a[15:12]) * multiplier_b3;
        floating1 <= floating;
        floating2 <= floating1;
        int4_1 <= int4;

        partial2 <= floating1 ? product0 : {5'b0, first_pair};
        extra2 <= int4_1 ? second_pair : 9'sd0;
        combined3 <= early;
        product <= combined3;
    end
endmodule
