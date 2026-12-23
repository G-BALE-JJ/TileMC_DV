// Convert committed INT32 tiles to row-major FP16 with the same pipelined
// converters used by the VPU. Cache the two 32-entry FP32 scale vectors.
module dequant_store #(parameter integer ROW_BITS=10) (
    input wire clk,rst_n,start,
    input wire row_start,
    input wire [511:0] row_data,
    output wire row_ready,row_done,row_reject,
    input wire [15:0] gamma_line,beta_line,destination,row_count,row_stride,
    output wire ready,done,reject,
    output wire scale_read,
    output wire [1:0] scale_bank,
    output wire [ROW_BITS-1:0] scale_row,
    input wire scale_ready,scale_valid,
    input wire [511:0] scale_data,
    output wire read_valid,
    output wire [5:0] read_tile,
    input wire result_valid,
    output wire wr_valid,
    input wire wr_ready,
    output wire [1:0] wr_bank,
    output wire [ROW_BITS-1:0] wr_row,
    output wire [511:0] wr_data,
    output wire format_valid,
    output wire [511:0] format_row_scale,format_col_scale,
    input wire format_ready, format_result_valid, format_error,
    input wire [255:0] format_result
);
    localparam [1:0] IDLE=0,LOAD=1,CONVERT=3;
    reg [1:0] state;
    reg [2:0] issued;
    reg [1:0] received;
    reg [ROW_BITS+1:0] gamma_q,beta_q;
    reg [15:0] destination_q,count_q,stride_q;
    reg [511:0] scales[0:3];
    reg [5:0] tile;
    reg bad_scale, bad_request;
    // IDLE rejects a two-row scale group starting in the last row.
    // A row increment therefore cannot carry into the physical SRAM ID.
    // Keep the carry chain off the SRAM enable path.
    wire [ROW_BITS+1:0] source = issued[1] ? beta_q : gamma_q;
    assign scale_bank=source[ROW_BITS+:2];
    assign scale_row=source[ROW_BITS-1:0] + ROW_BITS'(issued[0]);
    assign scale_read=state==LOAD && !issued[2];
    assign ready=rst_n && state==IDLE;
    wire [1023:0] row_scales={scales[1],scales[0]};
    wire [1023:0] column_scales={scales[3],scales[2]};
    wire [511:0] converted;
    wire finished, rejected, gathered, invalid;
    wire converting=state==CONVERT;
    wire start_converted=state==LOAD && scale_valid && received==3;
    assign finished=converting && gathered;
    assign rejected=converting && invalid;
    assign row_done=!converting && gathered;
    assign row_reject=!converting && invalid;
    assign reject=bad_request || rejected || (finished && bad_scale);
    assign done=finished && !bad_scale;
    assign format_valid=state==CONVERT && result_valid;
    for(genvar r=0;r<4;r++) begin: row_lanes
        for(genvar c=0;c<4;c++) begin: col_lanes
            localparam integer I=4*r+c;
            assign format_row_scale[32*I+:32]=row_scales[(tile[5:3]*4+r)*32+:32];
            assign format_col_scale[32*I+:32]=column_scales[(tile[2:0]*4+c)*32+:32];
            assign converted[32*I+:32]={16'b0,format_result[16*I+:16]};
        end
    end
    // The last scale response starts the converted gather. Plain FP16
    // requests bypass the scale state machine and retain their timing.
    wire [15:0] target=row_start ? destination : destination_q;
    attention_store #(.ROW_BITS(ROW_BITS)) gather(.clk,.rst_n,.start(row_start || start_converted),
        .dst_bank(target[ROW_BITS+:2]),.dst_row(target[ROW_BITS-1:0]),
        .row_count(row_start ? row_count : count_q),.row_stride(row_start ? row_stride : stride_q),
        .ready(row_ready),.done(gathered),.reject(invalid),
        .read_valid,.read_tile,.result_valid(converting ? format_result_valid : result_valid),
        .result_data(converting ? converted : row_data),
        .wr_valid,.wr_ready,.wr_bank,.wr_row,.wr_data);
    `ifndef SYNTHESIS
    always @(posedge clk) if(rst_n) begin
        if(row_start && (start || !ready || !row_ready)) $fatal(1,"FP16 gather conflict");
        if(start && (!ready || !row_ready)) $fatal(1,"Conversion conflict");
        if(start_converted && !row_ready) $fatal(1,"Gather still occupied");
    end
    `endif
    always @(posedge clk) begin
        bad_request<=0;
        if(!rst_n) state<=IDLE;
        else case(state)
            IDLE: if(start) begin
                if((destination>>(ROW_BITS+2))!=0 || (gamma_line>>(ROW_BITS+2))!=0 ||
                   (beta_line>>(ROW_BITS+2))!=0 || (&gamma_line[ROW_BITS-1:0]) ||
                   (&beta_line[ROW_BITS-1:0])) bad_request<=1;
                else begin
                    gamma_q<=gamma_line[ROW_BITS+1:0];
                    beta_q<=beta_line[ROW_BITS+1:0];
                    destination_q<=destination;
                    count_q<=row_count; stride_q<=row_stride; issued<=0; received<=0;
                    tile<=0; bad_scale<=0; state<=LOAD;
                end
            end
            LOAD: begin
                if(scale_read && scale_ready) issued<=issued+1'b1;
                if(scale_valid) begin
                    scales[received]<=scale_data;
                    received<=received+1'b1;
                    // gather registers its active bit here. The first tile read is next cycle.
                    if(received==3) state<=CONVERT;
                end
            end

            CONVERT: begin
                if(result_valid) tile<=tile+1'b1;
                if(format_result_valid && format_error) bad_scale<=1;
                if(format_valid && !format_ready) bad_scale<=1;
                if(finished || rejected) state<=IDLE;
            end
            default: state<=IDLE;
        endcase
    end
endmodule
