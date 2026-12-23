// Per-port reservation in the existing 512-stripe shared SRAM B.
module weight_dma (
    input wire clk,rst_n,start,retire,
    input wire [27:0] offset,
    input wire [20:0] stripes,
    output wire ready,available,
    output reg done,error,
    output wire [15:0] arvalid,
    input wire [15:0] arready,
    output wire [15:0][27:0] araddr,
    output wire [15:0][7:0] arlen,
    input wire [15:0] rvalid,rlast,
    output wire [15:0] rready,
    input wire [15:0][1:0] rresp,
    input wire [15:0][255:0] rdata,
    output wire [15:0] fill_valid,
    output wire [15:0][8:0] fill_addr,
    output wire [15:0][255:0] fill_data
);
    reg active;
    reg [9:0] consumer;
    wire [15:0] idle,fault,valid_row;
    assign ready=!active;
    assign available=active && (&valid_row) && !error;
    always @(posedge clk or negedge rst_n) begin
        if(!rst_n) begin active<=0;consumer<=0;error<=0;done<=0;end
        else begin
            done<=0;
            if(start && ready) begin
                active<=1;consumer<=0;error<=0;
            end else if(active) begin
                if(retire) consumer<=consumer+1'b1;
                if(|fault) error<=1;
                if(&idle && (error || !(|valid_row))) begin active<=0;done<=1;end
            end
        end
    end
    for(genvar i=0;i<16;i++) begin: pc
        reg [22:0] word_addr;
        reg [20:0] left;
        // Modulo 1024 counters disambiguate full and empty. Reserve at AR,
        // publish only after synchronous SRAM write, release after read.
        reg [9:0] reserved,published;
        reg [6:0] read_word;
        wire [9:0] used=reserved-consumer;
        wire [9:0] pending=reserved-published;
        wire [7:0] boundary=8'd128-{1'b0,word_addr[6:0]};
        wire [7:0] count=left<boundary ? left[7:0] : boundary;
        assign idle[i]=left==0 && pending==0;
        assign valid_row[i]=published!=consumer;
        // On error finish the descriptor without exposing further writes.
        assign arvalid[i]=active && left!=0 && (error ? pending<=10'd384 : used<=10'd384);
        assign araddr[i]={word_addr,5'b0};
        assign arlen[i]=count-1'b1;
        assign rready[i]=active && pending!=0;
        wire issue=arvalid[i] && arready[i];
        wire accept=rready[i] && rvalid[i];
        assign fault[i]=accept && (rresp[i]!=0 || rlast[i]!=((&read_word) || (pending==1 && left==0)));
        assign fill_valid[i]=accept && !fault[i] && !error;
        assign fill_addr[i]=published[8:0];
        assign fill_data[i]=rdata[i];
        always @(posedge clk or negedge rst_n) begin
            if(!rst_n) begin read_word<=0;word_addr<=0;left<=0;reserved<=0;published<=0;end
            else if(start && ready) begin
                read_word<=offset[11:5];word_addr<=offset[27:5];left<=stripes;
                reserved<=0;published<=0;
            end else begin
                if(issue) begin
                    word_addr<=word_addr+count;
                    left<=left-count;
                    reserved<=reserved+count;
                end
                if(accept) begin
                    published<=published+1'b1;
                    read_word<=read_word+1'b1;
                end
            end
        end
    end
endmodule
