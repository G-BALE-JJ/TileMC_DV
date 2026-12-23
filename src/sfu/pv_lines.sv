// One 32-query tile. Each four-row Softmax command emits one column per beat.
// Save the first seven groups and drain complete lines with the eighth.
module pv_lines(
    input wire clk,rst_n,start,finish,
    input wire [2:0] group_id,
    input wire [11:0] base,
    input wire [15:0] length,
    input wire [3:0] valid,
    input wire [63:0] values,
    output reg commit,
    output reg [11:0] row,
    output reg [511:0] data,
    output reg fault
);
    reg active;
    reg [2:0] expected,idx;
    reg [7:0] count,limit;
    reg [11:0] origin;
    wire take=active && (&valid) && count<limit;
    wire [447:0] previous;
    for(genvar i=0;i<7;i++) begin: banks
        (* ram_style="distributed" *) reg [63:0] part[0:127];
        always @(posedge clk) if(take && idx==i) part[count[6:0]]<=values;
        assign previous[64*i+:64]=part[count[6:0]];
    end
    always @(posedge clk) begin
        if(!rst_n) begin
            active<=0; expected<=0; commit<=0; fault<=0; count<=0;
        end else begin
            commit<=0;
            if(start) begin
                if(active || group_id!=expected || length==0 || length>128 ||
                   {1'b0,base}+length>4096 ||
                   (group_id!=0 && (base!=origin || length!=limit))) begin
                    fault<=1;active<=0;
                end else begin
                    idx<=group_id;origin<=base;limit<=length[7:0];count<=0;active<=1;
                end
            end
            if(active && |valid && !take) fault<=1;
            if(take) begin
                count<=count+1'b1;
                if(idx==7 && !fault) begin
                    row<=origin+count;
                    data<={values,previous};
                    commit<=1;
                end
            end
            if(active && finish) begin
                if(count!=limit || |valid) fault<=1;
                active<=0; expected<=idx+1'b1;
            end
        end
    end
endmodule
