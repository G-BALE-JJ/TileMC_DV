// 256 KiB logical SRAM B. 4096 x 512 legacy rows alias 512 stripes.
// Physical stripe = {slot,offset}. Each bank has one read and one write port.
// Legacy ownership is exclusive while the wide DMA/TE reservation is held.
module bank_b_sram (
    input wire clk,rst_n,wide,
    input wire legacy_re,legacy_we,
    input wire [11:0] legacy_ra,legacy_wa,
    input wire [511:0] legacy_data,
    input wire [63:0] legacy_mask,
    output wire [511:0] legacy_q,
    input wire [15:0] fill_valid,
    input wire [15:0][8:0] fill_addr,
    input wire [15:0][255:0] fill_data,
    input wire consume,
    input wire [8:0] stripe,
    output wire [15:0][255:0] weight_q
);
    reg [2:0] pair_q;
    always @(posedge clk) if (legacy_re && !wide) pair_q <= legacy_ra[2:0];
    for(genvar i=0;i<16;i++) begin: bank
        localparam [2:0] PAIR=i/2;
        wire re=wide ? consume : legacy_re && legacy_ra[2:0]==PAIR;
        wire we=wide ? fill_valid[i] : legacy_we && legacy_wa[2:0]==PAIR;
        wire [8:0] ra=wide ? stripe : legacy_ra[11:3];
        wire [8:0] wa=wide ? fill_addr[i] : legacy_wa[11:3];
        wire [255:0] wd=wide ? fill_data[i] : legacy_data[256*(i%2)+:256];
        wire [31:0] be=wide ? 32'hffffffff : legacy_mask[32*(i%2)+:32];
        // 512 deep x 256 with byte enables fits four RAMB36 per bank.
        (* ram_style="block" *) reg [255:0] ram [0:511];
        reg [255:0] q;
        always @(posedge clk) begin
            if(rst_n && re) q<=ram[ra];
            if(rst_n && we)
                for(int j=0;j<32;j++) if(be[j]) ram[wa][8*j+:8]<=wd[8*j+:8];
        end
        assign weight_q[i]=q;
    end
    wire [4095:0] flat=weight_q;
    assign legacy_q=flat[512*pair_q+:512];
endmodule
