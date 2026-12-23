`default_nettype none

package fp16_utils_pkg;

    // Convert an unsigned 16-bit integer to normalized FP16. This is used
    // for vector lengths before the shared FP16 rsqrt LUT computes 1/N.
    function automatic logic [15:0] fp16_from_u16(input logic [15:0] value);
        integer msb_pos;
        logic [10:0] significand;
        logic [4:0] exponent;
        integer shift_amount;
        integer i;
        begin
            if (value == 16'd0) begin
                fp16_from_u16 = 16'h0000;
            end else begin
                msb_pos = 0;
                for (i = 0; i < 16; i = i + 1)
                    if (value[i]) msb_pos = i;
                shift_amount = msb_pos - 10;
                if (shift_amount >= 0)
                    significand = value >> shift_amount;
                else
                    significand = value << (-shift_amount);
                exponent = msb_pos + 15;
                fp16_from_u16 = {1'b0, exponent, significand[9:0]};
            end
        end
    endfunction

    // ----------------------------------------------------------------
    // FP16 add: a + b
    // IEEE 754 half-precision addition, combinational.
    // Uses 14-bit working mantissa (11 significant + 3 guard/round/sticky).
    // ----------------------------------------------------------------
    typedef struct packed {
        logic bypass;
        logic [15:0] bypass_result;
        logic sign;
        logic [4:0] exponent;
        logic [14:0] mantissa;
    } fp16_add_parts_t;

    function automatic fp16_add_parts_t fp16_add_prepare_mode(input logic [15:0] a, input logic [15:0] b, input logic gradual);
        logic        a_sign, b_sign;
        logic [4:0]  a_exp,  b_exp;
        logic [9:0]  a_mant, b_mant;
        logic        a_is_nan, b_is_nan;
        logic        a_is_inf, b_is_inf;
        logic        a_is_zero, b_is_zero;

        // Working variables
        logic        lg_sign, sm_sign;       // larger / smaller operand signs
        logic [4:0]  lg_exp,  sm_exp;        // larger / smaller exponents
        logic [13:0] lg_mant, sm_mant;       // 14-bit working mantissa: {1, mant[9:0], 3'b000}
        logic [4:0]  exp_diff;
        logic        swap;

        logic [14:0] sum_mant;               // 15-bit to capture carry
        logic [15:0] result;

        logic        do_sub;
        logic        sticky;

        // Extract fields
        a_sign = a[15];
        a_exp  = a[14:10];
        a_mant = a[9:0];
        b_sign = b[15];
        b_exp  = b[14:10];
        b_mant = b[9:0];

        // Special value detection
        a_is_nan  = (a_exp == 5'h1F) && (a_mant != 10'h0);
        b_is_nan  = (b_exp == 5'h1F) && (b_mant != 10'h0);
        a_is_inf  = (a_exp == 5'h1F) && (a_mant == 10'h0);
        b_is_inf  = (b_exp == 5'h1F) && (b_mant == 10'h0);
        a_is_zero = (a_exp == 5'h00) && (a_mant == 10'h0);
        b_is_zero = (b_exp == 5'h00) && (b_mant == 10'h0);

        // NaN propagation
        if (a_is_nan || b_is_nan) begin
            result = 16'h7FFF; // canonical NaN
            return {1'b1, result, 21'd0};
        end

        // Infinity handling
        if (a_is_inf && b_is_inf) begin
            if (a_sign != b_sign) begin
                result = 16'h7FFF; // inf - inf = NaN
            end else begin
                result = {a_sign, 5'h1F, 10'h0}; // inf + inf = inf (same sign)
            end
            return {1'b1, result, 21'd0};
        end
        if (a_is_inf) begin
            result = a;
            return {1'b1, result, 21'd0};
        end
        if (b_is_inf) begin
            result = b;
            return {1'b1, result, 21'd0};
        end

        // Zero handling
        if (a_is_zero && b_is_zero) begin
            // +0 + -0 = +0 (IEEE rule)
            result = {a_sign & b_sign, 15'h0};
            return {1'b1, result, 21'd0};
        end
        if (a_is_zero) begin
            result = b;
            return {1'b1, result, 21'd0};
        end
        if (b_is_zero) begin
            result = a;
            return {1'b1, result, 21'd0};
        end

        // Preserve the legacy format for callers that request FTZ.
        if (!gradual && a_exp == 5'h00) begin
            result = b;
            return {1'b1, result, 21'd0};
        end
        if (!gradual && b_exp == 5'h00) begin
            result = a;
            return {1'b1, result, 21'd0};
        end

        // Determine which operand is larger (by exponent, then mantissa)
        if (a_exp > b_exp || (a_exp == b_exp && a_mant >= b_mant)) begin
            swap = 1'b0;
        end else begin
            swap = 1'b1;
        end

        if (swap) begin
            lg_sign = b_sign; lg_exp = b_exp; lg_mant = {(|b_exp), b_mant, 3'b000};
            sm_sign = a_sign; sm_exp = a_exp; sm_mant = {(|a_exp), a_mant, 3'b000};
        end else begin
            lg_sign = a_sign; lg_exp = a_exp; lg_mant = {(|a_exp), a_mant, 3'b000};
            sm_sign = b_sign; sm_exp = b_exp; sm_mant = {(|b_exp), b_mant, 3'b000};
        end

        // Subnormals have effective exponent one and no implicit leading bit.
        if (lg_exp==0) lg_exp=1;
        if (sm_exp==0) sm_exp=1;
        exp_diff = lg_exp - sm_exp;

        // Shift smaller mantissa right, collect sticky bits
        // Preserve the OR of every discarded bit in bit zero at each
        // stage. Each barrel stage shifts a fixed distance.
        if(exp_diff[0]) sm_mant={1'b0,sm_mant[13:2],|sm_mant[1:0]};
        if(exp_diff[1]) sm_mant={2'b0,sm_mant[13:3],|sm_mant[2:0]};
        if(exp_diff[2]) sm_mant={4'b0,sm_mant[13:5],|sm_mant[4:0]};
        if(exp_diff[3]) sm_mant={8'b0,sm_mant[13:9],|sm_mant[8:0]};
        if(exp_diff[4]) sm_mant={13'd0,|sm_mant};
        // Effective operation
        do_sub = (lg_sign != sm_sign);

        if (do_sub) begin
            sum_mant = {1'b0, lg_mant} - {1'b0, sm_mant};
        end else begin
            sum_mant = {1'b0, lg_mant} + {1'b0, sm_mant};
        end

        return {1'b0, 16'd0, lg_sign, lg_exp, sum_mant};
    endfunction

    function automatic fp16_add_parts_t fp16_add_prepare(input logic [15:0] a, input logic [15:0] b);
        return fp16_add_prepare_mode(a,b,1'b0);
    endfunction

    function automatic logic [15:0] fp16_add_finish_mode(input fp16_add_parts_t parts, input logic gradual);
        logic [14:0] sum_mant;
        logic res_sign;
        logic signed [6:0] res_exp;
        logic [13:0] norm_mant;
        logic [9:0] final_mant;
        logic [4:0] final_exp;
        logic [15:0] result;
        logic sticky;
        logic [3:0] normalize_shift;
        integer i;
        if (parts.bypass) return parts.bypass_result;
        sum_mant=parts.mantissa;
        res_sign=parts.sign;
        res_exp={2'b00,parts.exponent};

        // Result is zero
        if (sum_mant == 15'h0) begin
            result = 16'h0000; // +0
            return result;
        end

        // Normalize
        if (sum_mant[14]) begin
            // Overflow: shift right by 1
            sticky = sum_mant[0];
            sum_mant = {1'b0, sum_mant[14:1]};
            sum_mant[0] = sum_mant[0] | sticky;
            res_exp = res_exp + 7'sd1;
        end else begin
            // Priority encode the leading one, then shift once. Cap at the
            // minimum normal exponent, exactly as the old iterative loop did.
            casez(sum_mant[13:0])
                14'b1?????????????:normalize_shift=4'd0;
                14'b01????????????:normalize_shift=4'd1;
                14'b001???????????:normalize_shift=4'd2;
                14'b0001??????????:normalize_shift=4'd3;
                14'b00001?????????:normalize_shift=4'd4;
                14'b000001????????:normalize_shift=4'd5;
                14'b0000001???????:normalize_shift=4'd6;
                14'b00000001??????:normalize_shift=4'd7;
                14'b000000001?????:normalize_shift=4'd8;
                14'b0000000001????:normalize_shift=4'd9;
                14'b00000000001???:normalize_shift=4'd10;
                14'b000000000001??:normalize_shift=4'd11;
                14'b0000000000001?:normalize_shift=4'd12;
                14'b00000000000001:normalize_shift=4'd13;
                default:normalize_shift=4'd0;
            endcase
            // A capped shift cannot reach bit 13, and the original
            // function flushes that result. Decide FTZ directly instead of
            // feeding an exponent-dependent cap into the mantissa shifter.
            if ({3'd0,normalize_shift} >= res_exp) begin
                if (!gradual) return {res_sign,15'd0};
                // The exact difference of two binary16 operands is an integer
                // multiple of 2^-24. A subnormal result has no rounding tail.
                sum_mant=sum_mant << (res_exp[3:0]-4'd1);
                return {res_sign,5'd0,sum_mant[12:3]};
            end
            sum_mant = sum_mant << normalize_shift;
            res_exp = res_exp - $signed({3'd0, normalize_shift});
        end

        // This datapath flushes subnormal results to zero.
        if (!sum_mant[13]) begin
            result = {res_sign, 15'h0};
            return result;
        end
        norm_mant = sum_mant[13:0];

        // Rounding (round-to-nearest-even)
        // GRS bits are norm_mant[2:0]
        // Guard = norm_mant[2], Round = norm_mant[1], Sticky = norm_mant[0]
        begin
            logic guard, round_bit, sticky_bit;
            logic round_up;
            logic [10:0] rounded_fraction;
            guard     = norm_mant[2];
            round_bit = norm_mant[1];
            sticky_bit = norm_mant[0];

            // Round to nearest even
            round_up = guard & (round_bit | sticky_bit | norm_mant[3]);

            rounded_fraction={1'b0,norm_mant[12:3]}+{10'd0,round_up};
            final_mant=rounded_fraction[9:0];
            res_exp=res_exp+$signed({6'd0,rounded_fraction[10]});
        end

        // Overflow to infinity
        if (res_exp >= 7'sd31) begin
            result = {res_sign, 5'h1F, 10'h0};
            return result;
        end

        // Underflow to zero
        if (res_exp <= 7'sd0) begin
            result = {res_sign, 15'h0};
            return result;
        end

        final_exp = res_exp[4:0];
        result = {res_sign, final_exp, final_mant};
        return result;
    endfunction

    function automatic logic [15:0] fp16_add_finish(input fp16_add_parts_t parts);
        return fp16_add_finish_mode(parts,1'b0);
    endfunction

    function automatic logic [15:0] fp16_add(input logic [15:0] a, input logic [15:0] b);
        return fp16_add_finish(fp16_add_prepare(a,b));
    endfunction


    // ----------------------------------------------------------------
    // FP16 subtract: a - b (flip sign of b and add)
    // ----------------------------------------------------------------
    function automatic logic [15:0] fp16_sub(input logic [15:0] a, input logic [15:0] b);
        return fp16_add(a, {~b[15], b[14:0]});
    endfunction


    // ----------------------------------------------------------------
    // FP16 multiply: a * b
    // IEEE 754 half-precision multiplication, combinational.
    // ----------------------------------------------------------------
    function automatic logic [15:0] fp16_mul(input logic [15:0] a, input logic [15:0] b);
        logic        a_sign, b_sign, res_sign;
        logic [4:0]  a_exp,  b_exp;
        logic [9:0]  a_mant, b_mant;
        logic        a_is_nan, b_is_nan;
        logic        a_is_inf, b_is_inf;
        logic        a_is_zero, b_is_zero;

        logic [10:0] a_full, b_full;        // 11-bit mantissa with implicit 1
        logic [21:0] product;               // 22-bit product
        logic signed [6:0] res_exp;
        logic [9:0]  final_mant;
        logic [4:0]  final_exp;
        logic [15:0] result;

        // Extract fields
        a_sign = a[15];
        a_exp  = a[14:10];
        a_mant = a[9:0];
        b_sign = b[15];
        b_exp  = b[14:10];
        b_mant = b[9:0];

        res_sign = a_sign ^ b_sign;

        // Special value detection
        a_is_nan  = (a_exp == 5'h1F) && (a_mant != 10'h0);
        b_is_nan  = (b_exp == 5'h1F) && (b_mant != 10'h0);
        a_is_inf  = (a_exp == 5'h1F) && (a_mant == 10'h0);
        b_is_inf  = (b_exp == 5'h1F) && (b_mant == 10'h0);
        a_is_zero = (a_exp == 5'h00);  // includes denormals flushed to zero
        b_is_zero = (b_exp == 5'h00);

        // NaN propagation
        if (a_is_nan || b_is_nan) begin
            result = 16'h7FFF;
            return result;
        end

        // inf * 0 = NaN
        if ((a_is_inf && b_is_zero) || (b_is_inf && a_is_zero)) begin
            result = 16'h7FFF;
            return result;
        end

        // Infinity
        if (a_is_inf || b_is_inf) begin
            result = {res_sign, 5'h1F, 10'h0};
            return result;
        end

        // Zero
        if (a_is_zero || b_is_zero) begin
            result = {res_sign, 15'h0};
            return result;
        end

        // Normal multiplication
        a_full = {1'b1, a_mant};
        b_full = {1'b1, b_mant};
        product = a_full * b_full; // 22-bit result: range [1.0, ~4.0) in Q1.21 or Q2.20

        // Compute raw exponent: ea + eb - bias
        res_exp = {2'b00, a_exp} + {2'b00, b_exp} - 7'sd15;

        // Select normalized mantissa/GRS before rounding, sharing one
        // incrementer between products in [1,2) and [2,4).
        begin
            logic [9:0] fraction;
            logic guard, round_bit, sticky_bit, round_up;
            logic [10:0] rounded;
            fraction = product[21] ? product[20:11] : product[19:10];
            guard = product[21] ? product[10] : product[9];
            round_bit = product[21] ? product[9] : product[8];
            sticky_bit = product[21] ? (|product[8:0]) : (|product[7:0]);
            round_up = guard & (round_bit | sticky_bit | fraction[0]);
            rounded = {1'b0, fraction} + {10'd0, round_up};
            final_mant = rounded[9:0];
            res_exp = res_exp + $signed({6'd0, product[21]}) +
                                $signed({6'd0, (guard && (&fraction))});
        end

        // Overflow
        if (res_exp >= 7'sd31) begin
            result = {res_sign, 5'h1F, 10'h0};
            return result;
        end

        // Underflow
        if (res_exp <= 7'sd0) begin
            result = {res_sign, 15'h0};
            return result;
        end

        final_exp = res_exp[4:0];
        result = {res_sign, final_exp, final_mant};
        return result;
    endfunction


    // ----------------------------------------------------------------
    // Finite/subnormal-aware multiply for the explicitly selected accurate
    // RMS mode. Keep fp16_mul's legacy flush-to-zero contract unchanged.
    // Fixed ranges: normalized exponents -9..30, product exponent -33..46,
    // final right shift 10..44. Keep the legacy IEEE rounding/special values.
    function automatic logic [3:0] fp16_mul_lzc11(input logic [10:0] value);
        casez(value)
            11'b1??????????: return 4'd0;
            11'b01?????????: return 4'd1;
            11'b001????????: return 4'd2;
            11'b0001???????: return 4'd3;
            11'b00001??????: return 4'd4;
            11'b000001?????: return 4'd5;
            11'b0000001????: return 4'd6;
            11'b00000001???: return 4'd7;
            11'b000000001??: return 4'd8;
            11'b0000000001?: return 4'd9;
            11'b00000000001: return 4'd10;
            default: return 4'd0;
        endcase
    endfunction

    function automatic logic [15:0] fp16_mul_ieee(input logic [15:0] a,input logic [15:0] b);
        logic sign_bit;
        logic [10:0] am,bm;
        logic [21:0] product;
        logic [11:0] rounded;
        logic guard_bit,sticky;
        logic [3:0] ashift,bshift;
        logic signed [6:0] ae,be,exponent;
        logic [5:0] shift;
        sign_bit=a[15]^b[15];
        if ((a[14:10]==31 && a[9:0]!=0) || (b[14:10]==31 && b[9:0]!=0))
            return 16'h7e00;
        if ((a[14:0]==0 && b[14:10]==31) || (b[14:0]==0 && a[14:10]==31))
            return 16'h7e00;
        if (a[14:10]==31 || b[14:10]==31) return {sign_bit,5'd31,10'd0};
        if (a[14:0]==0 || b[14:0]==0) return {sign_bit,15'd0};
        am={(a[14:10]!=0),a[9:0]};
        bm={(b[14:10]!=0),b[9:0]};
        ashift=fp16_mul_lzc11(am); bshift=fp16_mul_lzc11(bm);
        ae=(a[14:10]==0) ? 7'sd1-$signed({3'd0,ashift}) : $signed({2'd0,a[14:10]});
        be=(b[14:10]==0) ? 7'sd1-$signed({3'd0,bshift}) : $signed({2'd0,b[14:10]});
        am=am << ashift; bm=bm << bshift;
        product=am*bm;
        exponent=ae+be-7'sd15;
        shift=6'd10;
        if(product[21]) begin exponent=exponent+7'sd1; shift=6'd11; end
        if(exponent<=0) shift=shift+6'd1-6'(exponent);
        rounded=12'd0; guard_bit=1'b0; sticky=1'b0;
        if(shift<=6'd22) begin
            rounded=12'(product >> shift);
            guard_bit=product[shift-6'd1];
            sticky=|(product & ~(22'h3fffff << (shift-6'd1)));
        end
        if(guard_bit && (sticky || rounded[0])) rounded=rounded+12'd1;
        if(exponent<=0) return {sign_bit,4'd0,rounded[10:0]};
        if(rounded[11]) begin rounded=rounded >> 1; exponent=exponent+7'sd1; end
        if(exponent>=7'sd31) return {sign_bit,5'd31,10'd0};
        return {sign_bit,exponent[4:0],rounded[9:0]};
    endfunction

    // FP16 compare greater than (signed magnitude)
    // Returns 1 if a > b, 0 otherwise. NaN is not greater than anything.
    // ----------------------------------------------------------------
    // Refine the inverse-square-root LUT estimate for the full FP16 input.
    function automatic logic [15:0] fp16_rsqrt_refine(input logic [15:0] x, input logic [15:0] estimate);
        logic [15:0] correction;
        begin
            correction = fp16_sub(16'h3e00, fp16_mul(16'h3800, fp16_mul(fp16_mul(x, estimate), estimate)));
            fp16_rsqrt_refine = fp16_mul(estimate, correction);
        end
    endfunction

    function automatic logic fp16_cmp_gt(input logic [15:0] a, input logic [15:0] b);
        logic        a_sign, b_sign;
        logic [4:0]  a_exp,  b_exp;
        logic [9:0]  a_mant, b_mant;
        logic        a_is_nan, b_is_nan;
        logic        result;

        a_sign = a[15];
        a_exp  = a[14:10];
        a_mant = a[9:0];
        b_sign = b[15];
        b_exp  = b[14:10];
        b_mant = b[9:0];

        a_is_nan = (a_exp == 5'h1F) && (a_mant != 10'h0);
        b_is_nan = (b_exp == 5'h1F) && (b_mant != 10'h0);

        // NaN is unordered
        if (a_is_nan || b_is_nan) begin
            result = 1'b0;
            return result;
        end

        // Both zeros (regardless of sign)
        if ((a_exp == 5'h00 && a_mant == 10'h0) && (b_exp == 5'h00 && b_mant == 10'h0)) begin
            result = 1'b0;
            return result;
        end

        // Different signs: positive > negative
        if (a_sign != b_sign) begin
            result = b_sign; // a > b iff b is negative (b_sign == 1)
            return result;
        end

        // Same sign: compare magnitude
        if (a_sign == 1'b0) begin
            // Both positive: larger magnitude is greater
            if (a_exp != b_exp)
                result = (a_exp > b_exp);
            else
                result = (a_mant > b_mant);
        end else begin
            // Both negative: smaller magnitude is greater
            if (a_exp != b_exp)
                result = (a_exp < b_exp);
            else
                result = (a_mant < b_mant);
        end
        return result;
    endfunction





endpackage

`default_nettype wire
