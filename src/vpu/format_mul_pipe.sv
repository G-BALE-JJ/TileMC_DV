`default_nettype none
// Two enabled stages: exact 24x24 product, then FP32 normalization/rounding.
// The caller advances data and valid together; disabling advance freezes both.
module format_mul_pipe #(parameter integer NORMAL_OR_ZERO=0) (
`ifdef VPU_TILE_SCALE
 output wire [21:0] fp16_mantissa_product,
`endif
 input wire clk,input wire rst_n,input wire advance,
 input wire [31:0] a,input wire [31:0] b,output reg [31:0] result
);
 import quant_math_pkg::*;
 reg [47:0] product_q;
`ifdef VPU_DSP_PRODUCT
 reg product_seen;
 wire [47:0] product_data=product_seen ? product_q : 48'd0;
`else
 wire [47:0] product_data=product_q;
`endif
`ifdef VPU_TILE_SCALE
 // For two normalized 11-bit significands, the low 26 bits are zero.
 assign fp16_mantissa_product=product_data[47:26];
`endif
 reg [9:0] exponent_q;
 reg sign_q,special_q;
 reg [31:0] special_value_q;
 wire [23:0] am={a[30:23]!=8'd0,a[22:0]};
 wire [23:0] bm={b[30:23]!=8'd0,b[22:0]};
`ifdef VPU_DSP_PRODUCT
 // Reset validity separately so the product can use a DSP register.
 (* use_dsp="yes" *) wire [47:0] next_product=am*bm;
 always @(posedge clk) begin
  if (advance) product_q<=next_product;
 end
 always @(posedge clk or negedge rst_n) begin
  if (!rst_n) product_seen<=1'b0;
  else if (advance) product_seen<=1'b1;
 end
`endif
 wire [7:0] ae=a[30:23]==8'd0 ? 8'd1:a[30:23];
 wire [7:0] be=b[30:23]==8'd0 ? 8'd1:b[30:23];
 wire nan_result=(a[30:23]==8'hff && a[22:0]!=0)||
                 (b[30:23]==8'hff && b[22:0]!=0)||
                 (a[30:23]==8'hff && b[30:0]==0)||
                 (b[30:23]==8'hff && a[30:0]==0);
`ifdef VPU_COMPACT_ROUND
 // Shift the product with guard and sticky information in the same network.
 function automatic [63:0] round_mantissa(input [47:0] value,input signed [9:0] shift);
  reg [49:0] shifted;
  reg [5:0] amount;
  integer stage;
  begin
   if (shift <= 0) begin
    amount=-shift;
    round_mantissa=shift <= -10'sd64 ? 64'd0 : ({16'd0,value} << amount);
   end else if (shift > 10'sd48) begin
    round_mantissa=64'd0;
   end else begin
    amount=shift[5:0];
    shifted={value,2'b00};
    for(stage=0;stage<6;stage=stage+1) begin
     if (amount[stage])
      shifted=(shifted >> (1<<stage)) | {49'd0,|(shifted << (50-(1<<stage)))};
    end
    round_mantissa={16'd0,shifted[49:2]} + {63'd0,shifted[1] && (shifted[0] || shifted[2])};
   end
  end
 endfunction
`else
 function automatic [63:0] round_mantissa(input [47:0] value,input signed [9:0] shift);
  return mul_rshift_rne(value,shift);
 endfunction
`endif
 function automatic [31:0] pack_product(input [47:0] product,
                                      input [9:0] exponent_sum,input sign_bit);
  reg [5:0] leading;
  reg signed [9:0] exponent_value,shift;
  reg [63:0] significand;
  integer i;
  begin
   leading=0;exponent_value=0;shift=0;significand=0;
   for(i=0;i<48;i=i+1)if(product[i])leading=i;
   if(product==0)pack_product={sign_bit,31'd0};
   else begin
    exponent_value=$signed({4'd0,leading})+$signed(exponent_sum)-10'sd173;
    if(exponent_value<=0)begin
     shift=10'sd151-$signed(exponent_sum);
     significand=round_mantissa(product,shift);
     pack_product={sign_bit,7'd0,significand[23:0]};
    end else begin
     shift=$signed({4'd0,leading})-10'sd23;
     significand=round_mantissa(product,shift);
     if(significand[24])begin significand=significand>>1;exponent_value=exponent_value+10'sd1;end
     pack_product=exponent_value>=10'sd255 ? {sign_bit,8'hff,23'd0}:
                  {sign_bit,exponent_value[7:0],significand[22:0]};
    end
   end
  end
 endfunction
 generate if (NORMAL_OR_ZERO) begin : g_bounded_normal
  // The checked dequantization operands are normal or zero, and a nonzero
  // product rounds to a normal FP32 value. Only shifts 23 and 24 are possible.
  reg zero_q;
  wire upper=product_q[47];
  wire [23:0] kept=upper ? product_q[47:24] : product_q[46:23];
  wire guard=upper ? product_q[23] : product_q[22];
  wire sticky=(|product_q[21:0]) || (upper && product_q[22]);
  wire [24:0] rounded={1'b0,kept}+25'(guard && (sticky || kept[0]));
  wire [7:0] biased=exponent_q[7:0]-8'd127+8'(upper)+8'(rounded[24]);
  always @(posedge clk or negedge rst_n)begin
   if(!rst_n)begin
`ifndef VPU_DSP_PRODUCT
    product_q<=0;
`endif
    exponent_q<=0;sign_q<=0;zero_q<=1'b1;result<=0;
   end else if(advance)begin
`ifndef VPU_DSP_PRODUCT
    product_q<=am*bm;
`endif
    exponent_q<={2'd0,a[30:23]}+{2'd0,b[30:23]};
    sign_q<=a[31]^b[31];
    zero_q<=a[30:23]==0 || b[30:23]==0;
    result<=zero_q ? {sign_q,31'd0} : {sign_q,biased,rounded[22:0]};
   end
  end
 end else begin : g_general
 always @(posedge clk or negedge rst_n)begin
  if(!rst_n)begin
`ifndef VPU_DSP_PRODUCT
   product_q<=0;
`endif
   exponent_q<=0;sign_q<=0;special_q<=0;special_value_q<=0;result<=0;
  end else if(advance)begin
`ifndef VPU_DSP_PRODUCT
   product_q<=am*bm;
`endif
   exponent_q<={2'd0,ae}+{2'd0,be};
   sign_q<=a[31]^b[31];
   special_q<=a[30:23]==8'hff || b[30:23]==8'hff;
   special_value_q<=nan_result ? 32'h7fc00000:{a[31]^b[31],8'hff,23'd0};
   result<=special_q ? special_value_q:pack_product(product_data,exponent_q,sign_q);
  end
 end
 end endgenerate
endmodule
`default_nettype wire
