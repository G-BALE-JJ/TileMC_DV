`default_nettype none
// Exact scalar arithmetic for format conversion. No CPU numerical fallback.
package quant_math_pkg;
    function automatic [63:0] rshift_rne(input logic [63:0] x,input integer n);
        logic [63:0] q,mask,rem,halfway;
        begin
            q=64'd0;mask=64'd0;rem=64'd0;halfway=64'd0;
            if(n<=0)rshift_rne=x<<(-n);
            else if(n>=64)rshift_rne=64'd0;
            else begin
                q=x>>n;mask=64'hffffffffffffffff>>(64-n);
                rem=x&mask;halfway=64'd1<<(n-1);
                rshift_rne=q+((rem>halfway)||((rem==halfway)&&q[0]));
            end
        end
    endfunction
    // Signed INT32 magnitude is at most 2^31. Discard at most eight
    // low bits, with an explicit guard/sticky/tie-even increment.
    function automatic [31:0] int_to_float(input logic [31:0] x);
        logic [31:0] magnitude;
        logic [24:0] sig;
        logic [7:0] exponent;
        logic [4:0] leading;
        integer i;
        begin
            magnitude=x[31]?(~x+32'd1):x;
            leading=5'd0;sig=25'd0;exponent=8'd0;
            for(i=0;i<32;i=i+1)if(magnitude[i])leading=i;
            case(leading)
                5'd24:sig={1'b0,{1{1'b0}},magnitude[31:1]}+{24'd0,(magnitude[0]&&(1'b0||magnitude[1]))};
                5'd25:sig={1'b0,{2{1'b0}},magnitude[31:2]}+{24'd0,(magnitude[1]&&((|magnitude[0:0])||magnitude[2]))};
                5'd26:sig={1'b0,{3{1'b0}},magnitude[31:3]}+{24'd0,(magnitude[2]&&((|magnitude[1:0])||magnitude[3]))};
                5'd27:sig={1'b0,{4{1'b0}},magnitude[31:4]}+{24'd0,(magnitude[3]&&((|magnitude[2:0])||magnitude[4]))};
                5'd28:sig={1'b0,{5{1'b0}},magnitude[31:5]}+{24'd0,(magnitude[4]&&((|magnitude[3:0])||magnitude[5]))};
                5'd29:sig={1'b0,{6{1'b0}},magnitude[31:6]}+{24'd0,(magnitude[5]&&((|magnitude[4:0])||magnitude[6]))};
                5'd30:sig={1'b0,{7{1'b0}},magnitude[31:7]}+{24'd0,(magnitude[6]&&((|magnitude[5:0])||magnitude[7]))};
                5'd31:sig={1'b0,{8{1'b0}},magnitude[31:8]}+{24'd0,(magnitude[7]&&((|magnitude[6:0])||magnitude[8]))};
                default:sig={1'b0,magnitude[23:0]}<<(5'd23-leading);
            endcase
            exponent={3'd0,leading}+8'd127;
            if(sig[24])begin sig=sig>>1;exponent=exponent+8'd1;end
            int_to_float=magnitude==0?32'd0:{x[31],exponent,sig[22:0]};
        end
    endfunction
    function automatic [31:0] half_to_float(input logic [15:0] x);
        logic [10:0] mantissa;logic [7:0] exponent;integer i,leading;
        begin
            mantissa={1'b0,x[9:0]};leading=0;exponent=8'd0;
            for(i=0;i<10;i=i+1)if(mantissa[i])leading=i;
            if(x[14:10]==5'd31)half_to_float={x[15],8'hff,x[9:0],13'd0};
            else if(x[14:10]!=0)begin
                exponent={3'd0,x[14:10]}+8'd112;
                half_to_float={x[15],exponent,x[9:0],13'd0};
            end else if(mantissa==0)half_to_float={x[15],31'd0};
            else begin
                exponent=leading+103;mantissa=mantissa<<(10-leading);
                half_to_float={x[15],exponent,mantissa[9:0],13'd0};
            end
        end
    endfunction
    // FP32 multiplication only needs bounded exponent and shift domains.
    // Keep the public generic shift helper unchanged for other operations.
    function automatic [63:0] mul_rshift_rne(input logic [47:0] x,input logic signed [9:0] n);
        logic [63:0] extended,q,mask,rem,halfway;
        logic [5:0] amount;
        begin
            extended={16'd0,x};q=0;mask=0;rem=0;halfway=0;amount=0;
            if(n<=10'sd0)begin
                amount=-n;
                mul_rshift_rne=n<=-10'sd64 ? 64'd0 : extended<<amount;
            end else if(n>=10'sd64)mul_rshift_rne=64'd0;
            else begin
                amount=n[5:0];q=extended>>amount;
                mask=64'hffffffffffffffff>>(7'd64-{1'b0,amount});
                rem=extended&mask;halfway=64'd1<<(amount-6'd1);
                mul_rshift_rne=q+((rem>halfway)||((rem==halfway)&&q[0]));
            end
        end
    endfunction
    function automatic [31:0] float_mul(input logic [31:0] a,input logic [31:0] b);
        logic sign;logic [23:0] am,bm;logic [47:0] product;
        logic [63:0] sig;logic [7:0] field,ae,be;
        logic [9:0] exponent_sum;
        logic signed [9:0] e,shift;
        logic [5:0] leading;
        integer i;
        begin
            sign=a[31]^b[31];ae=a[30:23]==0?1:a[30:23];be=b[30:23]==0?1:b[30:23];
            am={a[30:23]!=0,a[22:0]};bm={b[30:23]!=0,b[22:0]};
            product=am*bm;leading=0;sig=64'd0;field=8'd0;e=0;shift=0;
            exponent_sum={2'd0,ae}+{2'd0,be};
            for(i=0;i<48;i=i+1)if(product[i])leading=i;
            if((a[30:23]==255 && a[22:0]!=0)||(b[30:23]==255 && b[22:0]!=0)||
               ((a[30:23]==255 && b[30:0]==0)||(b[30:23]==255 && a[30:0]==0)))float_mul=32'h7fc00000;
            else if(a[30:23]==255 || b[30:23]==255)float_mul={sign,8'hff,23'd0};
            else if(product==0)float_mul={sign,31'd0};
            else begin
                e=$signed({4'd0,leading})+$signed(exponent_sum)-10'sd173;
                if(e<=0)begin
                    shift=10'sd151-$signed(exponent_sum);
                    sig=mul_rshift_rne(product,shift);
                    float_mul={sign,7'd0,sig[23:0]};
                end else begin
                    shift=$signed({4'd0,leading})-10'sd23;
                    sig=mul_rshift_rne(product,shift);
                    if(sig[24])begin sig=sig>>1;e=e+10'sd1;end
                    field=e[7:0];
                    float_mul=e>=255?{sign,8'hff,23'd0}:{sign,field,sig[22:0]};
                end
            end
        end
    endfunction
    function automatic [31:0] amax_scale(input logic [15:0] maximum);
        logic [31:0] f,numerator,quotient;logic [7:0] remainder,exponent;
        logic [24:0] rounded;integer i;
        begin
            f=half_to_float({1'b0,maximum[14:0]});remainder=8'd0;quotient=32'd0;
            if({1'b1,f[22:0]}>=24'hfe0000)begin
                numerator={8'd0,1'b1,f[22:0]}<<6;exponent=f[30:23]-8'd6;
            end else begin
                numerator={8'd0,1'b1,f[22:0]}<<7;exponent=f[30:23]-8'd7;
            end
            for(i=31;i>=0;i=i-1)begin
                remainder={remainder[6:0],numerator[i]};
                if(remainder>=8'd127)begin remainder=remainder-8'd127;quotient[i]=1'b1;end
            end
            rounded={1'b0,quotient[23:0]}+(remainder>8'd63);
            if(rounded[24])begin rounded=rounded>>1;exponent=exponent+8'd1;end
            amax_scale=maximum[14:0]==0?32'h3f800000:{1'b0,exponent,rounded[22:0]};
        end
    endfunction
    function automatic [7:0] quant_half(input logic [15:0] x,input logic [31:0] scale);
        logic [10:0] mantissa;logic [23:0] denominator;
        logic [63:0] numerator,remainder,trial,distance;
        logic [7:0] base,result;integer shift,i,exponent,dshift;
        begin
            mantissa={x[14:10]!=0,x[9:0]};denominator={1'b1,scale[22:0]};
            shift=(x[14:10]==0?1:x[14:10])-scale[30:23]+125;
            numerator=64'd0;remainder=64'd0;trial=64'd0;distance=64'd0;base=8'd0;result=8'd0;
            exponent=0;dshift=24;
            if(x[14:10]==31)result=x[9:0]!=0?8'd0:8'd127;
            else if(mantissa!=0 && shift>=0)begin
                if(shift>=32)result=8'd127;
                else begin
                    numerator={53'd0,mantissa}<<shift;
                    if(numerator>=({40'd0,denominator}*64'd127))result=8'd127;
                    else begin
                        remainder=numerator;
                        // Eight bounded restoring steps; synthesizes subtractors,
                        // never a variable '/' operator or CPU division.
                        for(i=7;i>=0;i=i-1)begin
                            trial={40'd0,denominator}<<i;
                            if(remainder>=trial)begin remainder=remainder-trial;base[i]=1'b1;end
                        end
                        for(i=0;i<8;i=i+1)if(base[i])exponent=i;
                        dshift=base!=0?23-exponent:24;
                        distance=(remainder<<1)>{40'd0,denominator}?
                            (remainder<<1)-{40'd0,denominator}:{40'd0,denominator}-(remainder<<1);
                        if((distance<<dshift)<={40'd0,denominator})result=base+{7'd0,base[0]};
                        else result=base+((remainder<<1)>{40'd0,denominator});
                    end
                end
            end
            quant_half=x[15]?(~result+8'd1):result;
        end
    endfunction
endpackage
`default_nettype wire
