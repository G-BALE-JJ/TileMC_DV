// 16 TUs, each with 16 existing CUs. One INT8 K pair per accepted cycle.
// GEMM: B[t] broadcast within TU t. GEMV: A[0] broadcast to all 256 lanes.
module tensor_engine (input wire [1:0] quadrant,read_ctx,
    input wire clk,rst_n,valid,first,last,accumulate,gemv,
    input wire [3:0] mode,
    input wire [255:0] a,b,
    input wire [15:0][255:0] bank_q,
    output wire [15:0][511:0] sums,
    output wire done
);
    reg [1:0] ctx_q; reg v,f,l,acc;
    reg [3:0] m;
    reg [255:0] a_q;
    wire [15:0] committed;
    always @(posedge clk or negedge rst_n)
        if(!rst_n) v<=0; else v<=valid;
    always @(posedge clk) begin
        ctx_q<=quadrant;f<=first;
        l<=last;
        m<=mode;
        acc<=accumulate;
        a_q<=gemv ? {16{a[15:0]}} : a;
    end
    for(genvar t=0;t<16;t++) begin: column
        reg [255:0] weight_q;
        always @(posedge clk) weight_q<=gemv ? bank_q[t] : {16{b[16*t+:16]}};
        tensor_unit tu(.quadrant(ctx_q),.read_ctx,.clk,.rst_n,.valid(v),.first(f),.last(l),.accumulate(acc),
            .mode(m),.a(a_q),.b(weight_q),.sums(sums[t]),.done(committed[t]));
    end
    assign done=&committed;
endmodule
