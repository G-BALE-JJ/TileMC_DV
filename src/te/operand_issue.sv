// Reserve both SRAM read ports on the same edge. The U50 SRAM router advertises
// ready from bank ownership independently of valid and returns data one cycle later.
module operand_issue (
    input wire clk, rst_n,
    input wire feed_valid, first, last, accumulate,
    input wire [3:0] mode,
    output wire feed_ready,
    input wire [1:0] bank_ready,
    output wire [1:0] bank_read,
    output reg te_valid, te_first, te_last,
    output wire te_accumulate,
    output reg [3:0] te_mode
);
    assign feed_ready = rst_n && (&bank_ready);
    wire issue = feed_valid && feed_ready;
    assign bank_read = {2{issue}};

    always @(posedge clk) begin
        te_valid <= issue;
        if (issue) begin
            te_first <= first;
            te_last <= last;
            te_mode <= mode;
        end
    end
    // One command bit. Let synthesis replicate the driver locally.
    (* max_fanout=768 *) reg seed_enable;
    always @(posedge clk) if(issue) seed_enable<=accumulate;
    assign te_accumulate=seed_enable;
endmodule
