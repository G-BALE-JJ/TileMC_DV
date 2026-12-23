`timescale 1ns/1ps
// IEEE binary32 or signed INT32 -> binary16, round to nearest, ties to even.
// Keep exponent, rounding and shift arithmetic at their actual bounded widths.
module fp16_converter (
    input wire [31:0] din,
    input wire mode_int,
    output reg [15:0] dout
);
    reg sign;
    reg [15:0] magnitude;
    reg [15:0] scan;
    reg [3:0] leading;
    reg [4:0] shift;
    reg [5:0] half_exponent;
    reg [23:0] significand, shifted;
    reg [11:0] rounded;
    reg round_up;

    wire [7:0] exponent = din[30:23];
    wire subnormal = exponent < 8'd113;
    // Keep the ten fraction bits, hidden bit and guard. Bits below
    // this window can only contribute to sticky for every finite case.
    wire [11:0] window = {1'b1, din[22:12]};
    wire [3:0] fp_shift = subnormal ? 4'd1 - exponent[3:0] : 4'd0;
    wire [11:0] aligned = window >> fp_shift;
    wire [11:0] discarded_mask = (12'd1 << fp_shift) - 1'b1;
    wire sticky = (|din[11:0]) || (|(window & discarded_mask));
    wire fp_round_up = aligned[0] && (aligned[1] || sticky);
    wire [4:0] half_exp = subnormal ? 5'd0 : exponent[4:0] - 5'd16;
    // A carry from the fraction increments the exponent, including the
    // transitions from subnormal to normal and maximum finite to infinity.
    wire [14:0] fp_rounded = {half_exp, aligned[10:1]} + fp_round_up;
    always @* begin
        sign = din[31];
        magnitude = 16'd0;
        scan = 16'd0;
        leading = 4'd0;
        shift = 5'd0;
        half_exponent = 6'd0;
        significand = 24'd0;
        shifted = 24'd0;
        rounded = 12'd0;
        round_up = 1'b0;
        dout = {sign,15'd0};
        if (mode_int) begin
            magnitude = sign ? (~din[15:0] + 16'd1) : din[15:0];
            // Finite integer conversion needs only 16 magnitude bits.
            if ((din[31:16] != {16{sign}}) || (sign && din[15:0] == 0) || magnitude >= 16'd65520) begin
                dout = {sign,5'h1f,10'd0};
            end else if (magnitude != 0) begin
                scan = magnitude[15:0];
                if (|scan[15:8]) begin scan = scan >> 8; leading = leading + 4'd8; end
                if (|scan[7:4]) begin scan = scan >> 4; leading = leading + 4'd4; end
                if (|scan[3:2]) begin scan = scan >> 2; leading = leading + 4'd2; end
                if (scan[1]) leading = leading + 4'd1;
                half_exponent = {2'd0,leading} + 6'd15;
                significand = {8'd0,magnitude[15:0]};
                if (leading > 4'd10) begin
                    shift = {1'b0,leading} - 5'd10;
                    shifted = significand >> shift;
                    round_up = significand[shift-1'b1] &&
                        ((|(significand & (24'hffffff >> (5'd25-shift)))) || shifted[0]);
                end else begin
                    shifted = significand << (4'd10-leading);
                end
                rounded = {1'b0,shifted[10:0]} + {11'd0,round_up};
                if (rounded[11]) begin
                    half_exponent = half_exponent + 6'd1;
                    rounded = rounded >> 1;
                end
                dout = {sign,half_exponent[4:0],rounded[9:0]};
            end
        end else if (exponent == 8'hff && |din[22:0])
            dout = 16'h7e00;
        else if (exponent > 8'd142)
            dout = {sign, 5'h1f, 10'd0};
        else if (exponent < 8'd102)
            dout = {sign, 15'd0};
        else
            dout = {sign, fp_rounded};
    end
endmodule
