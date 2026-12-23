// A physical SRAM accepts one row and one direction per consumer cycle.
// Lanes 8*g+i select word i or i+8. Lane 24 selects any of 16 words.
// The requests that lose arbitration remain in their existing queues.
module row_select #(parameter bit COHERENT=0) (
    input wire clk, rst_n,
    input wire [24:0] present, write,
    input wire [24:0][15:0] address,
    output wire [24:0] grant,
    output logic [3:0][11:0] row,
    output wire [27:0] slot
);
    for (genvar g=0;g<3;g++) begin: region
        localparam B=g*8;
        logic pick_write;
        always_comb begin
            row[g]='0;
            pick_write=0;
            for(int j=7;j>=0;j--) if(present[B+j]) begin
                if(COHERENT) row[g] |= address[B+j][12:1];
                else row[g]=address[B+j][12:1];
                pick_write=write[B+j];
            end
        end
        for(genvar i=0;i<8;i++) begin: word
            assign grant[B+i]=present[B+i] && (COHERENT ||
                (address[B+i][12:1]==row[g] && write[B+i]==pick_write));
            assign slot[B+i]=address[B+i][0];
            // synthesis translate_off
            always @(posedge clk) if(rst_n && present[B+i]) begin
                if(address[B+i][15:13]!==0) $fatal(1,"Row outside SRAM");
                if(COHERENT && (address[B+i][12:1]!==row[g] || write[B+i]!==pick_write))
                    $fatal(1,"Scalar row collision");
            end
            // synthesis translate_on
        end
    end
    assign grant[24]=present[24];
    assign row[3]=address[24][15:4];
    assign slot[27:24]=address[24][3:0];
endmodule
