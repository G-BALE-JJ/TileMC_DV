// Four identical 1R1W memories. The issuer reserves each bank port by
// selecting its client for a command segment. Read responses are one cycle,
// always consumed; the issuer must reserve downstream capacity before issue.
module sram_fabric #(
    parameter int ROW_BITS = 10,
    parameter int CLIENTS = 7,
    parameter int DATA_BITS = 512,
    localparam int ROW_BYTES = DATA_BITS / 8,
    localparam int BYTE_BITS = $clog2(ROW_BYTES),
    localparam int OWNER_BITS = $clog2(CLIENTS+1)
)(
    output wire legacy_re,legacy_we,
    output wire [11:0] legacy_ra,legacy_wa,
    output wire [511:0] legacy_data,
    output wire [63:0] legacy_mask,
    input wire [511:0] legacy_q,
    input logic clk, rst_n,
    input logic [3:0][OWNER_BITS-1:0] rd_owner, wr_owner,
    input logic [CLIENTS-1:0] rd_valid, wr_valid,
    input logic [CLIENTS-1:0][1:0] rd_bank, wr_bank,
    input logic [CLIENTS-1:0][ROW_BITS-1:0] rd_row, wr_row,
    input logic [CLIENTS-1:0][DATA_BITS-1:0] wr_data,
    input logic [CLIENTS-1:0][ROW_BYTES-1:0] wr_mask,
    output logic [CLIENTS-1:0] rd_ready, wr_ready, rsp_valid,
    output logic [CLIENTS-1:0][DATA_BITS-1:0] rsp_data,
    input logic copy_valid,
    output logic copy_ready, copy_done, copy_error,
    input logic [1:0] src_bank, dst_bank,
    input logic [ROW_BITS-1:0] src_row, dst_row,
    input logic [ROW_BITS+BYTE_BITS:0] byte_count
);
    localparam int ROWS = 2**ROW_BITS;
    logic busy, pending;
    logic [1:0] source, destination;
    logic [ROW_BITS-1:0] next_read, next_write;
    logic [ROW_BITS+BYTE_BITS:0] remaining;
    logic [ROW_BYTES-1:0] copy_mask;
    logic [ROW_BITS:0] copy_end;
    logic [3:0][DATA_BITS-1:0] bank_data;
`ifdef PAIRED_HBM
    (* max_fanout = 64 *)
`endif
    logic [CLIENTS-1:0][1:0] response_bank;
    logic [3:0] reading, writing;
    logic [3:0][ROW_BITS-1:0] read_addr, write_addr;
    logic [3:0][DATA_BITS-1:0] write_data;
    logic [3:0][ROW_BYTES-1:0] write_mask;
    logic copy_finished;
    logic [3:0] ram_write;
    logic [3:0][ROW_BITS-1:0] ram_write_addr;
    logic [3:0][DATA_BITS-1:0] ram_write_data;
    logic [3:0][ROW_BYTES-1:0] ram_write_mask;
    logic [3:0] write_pending;
    wire [ROW_BITS+1:0] line_count = (byte_count >> BYTE_BITS) + (|byte_count[BYTE_BITS-1:0]);
    wire [ROW_BITS+1:0] src_end = src_row + line_count;
    wire [ROW_BITS+1:0] dst_end = dst_row + line_count;
    wire invalid_copy = byte_count == 0 || src_end > ROWS || dst_end > ROWS ||
        (src_bank == dst_bank && src_row < dst_end && dst_row < src_end);
`ifdef PAIRED_HBM
    // End the wide selection path at the bank input. Reads can still issue
    // each cycle. Hold a same-row read until the older accepted write commits.
    assign write_pending = ram_write;
    assign copy_ready = rst_n && !busy && !copy_finished;
    always_ff @(posedge clk) copy_done <= rst_n && copy_finished;
`else
    assign write_pending = '0;
    assign copy_ready = rst_n && !busy;
    assign copy_done = copy_finished;
`endif
    always_ff @(posedge clk) begin
        if (!rst_n) begin
            busy <= 0; pending <= 0; copy_finished <= 0; copy_error <= 0;
        end else begin
            copy_finished <= 0; copy_error <= 0;
            if (copy_valid && copy_ready) begin
                if (invalid_copy) copy_error <= 1;
                else begin
                    busy <= 1; source <= src_bank; destination <= dst_bank;
                    // The exclusive end remains fixed throughout the copy.
                    copy_end <= src_end[ROW_BITS:0];
                    next_read <= src_row; next_write <= dst_row; remaining <= byte_count;
                end
            end
            if (busy) begin
                pending <= reading[source];
                if (reading[source]) begin
                    next_read <= next_read + 1'b1;
                    copy_mask <= remaining >= ROW_BYTES ? '1 : (ROW_BYTES'(1) << remaining[BYTE_BITS-1:0])-1'b1;
                    remaining <= remaining >= ROW_BYTES ? remaining-ROW_BYTES : 0;
                end
                if (pending) begin
                    next_write <= next_write + 1'b1;
                    if (remaining == 0) begin busy <= 0; copy_finished <= 1; end
                end
            end
        end
    end
    // Compare the narrow bank and owner fields before selecting data. Fixed
    // compute clients connect to a single bank. DMA clients can reach all four.
    // A unique owner makes the OR reductions one-hot, with no priority chain.
    wire [3:0][CLIENTS-1:0] rd_grant,wr_grant;
    wire [3:0] bypass_full;
    wire [DATA_BITS-1:0] copy_data=bank_data[source];
    for (genvar b=0;b<4;b++) begin: select_bank
        wire copy_rd=busy && source==b;
        wire copy_wr=busy && destination==b;
        wire [CLIENTS-1:0] rsel,wsel;
        for(genvar c=0;c<CLIENTS;c++) begin: clients
            assign rsel[c]=rd_owner[b]==c && rd_bank[c]==b;
            assign wsel[c]=wr_owner[b]==c && wr_bank[c]==b;
        end
        logic [ROW_BITS-1:0] rr,ww;
        logic [ROW_BYTES-1:0] wm;
        logic [DATA_BITS-1:0] wd;
        always_comb begin
            rr='0; ww='0; wm='0; wd='0;
            for(int i=0;i<CLIENTS;i++) begin
                rr |= rd_row[i] & {ROW_BITS{rsel[i]}};
                ww |= wr_row[i] & {ROW_BITS{wsel[i]}};
                wm |= wr_mask[i] & {ROW_BYTES{wsel[i]}};
                wd |= wr_data[i] & {DATA_BITS{wsel[i]}};
            end
        end
        wire issue_wr=rst_n && |(wsel & wr_valid);
        wire protect_src=copy_rd && !copy_wr && remaining!=0 &&
                         ww>=next_read && {1'b0,ww}<copy_end;
        assign wr_grant[b]=rst_n && !copy_wr && !(issue_wr && protect_src) ? wsel:'0;
        assign writing[b]=copy_wr ? pending : issue_wr && !protect_src;
        assign write_addr[b]=copy_wr ? next_write : ww;
        assign write_data[b]=copy_wr ? copy_data : wd;
        assign write_mask[b]=copy_wr ? copy_mask : wm;
        assign read_addr[b]=copy_rd ? next_read : rr;
        wire older_write=write_pending[b] && ram_write_addr[b]==read_addr[b];
        wire same_row=writing[b] && write_addr[b]==rr;
        wire forward_ok=older_write && (&ram_write_mask[b]) && rd_owner[b]==b+2 && CLIENTS==10;
        assign bypass_full[b]=forward_ok && !copy_rd && !same_row && rst_n && |(rsel & rd_valid);
        assign rd_grant[b]=rst_n && !copy_rd && (!older_write || forward_ok) && !same_row ? rsel:'0;
        assign reading[b]=copy_rd ? remaining!=0 && !older_write : !bypass_full[b] && |(rd_grant[b] & rd_valid);
    end
    assign rd_ready=rd_grant[0]|rd_grant[1]|rd_grant[2]|rd_grant[3];
    assign wr_ready=wr_grant[0]|wr_grant[1]|wr_grant[2]|wr_grant[3];
    for (genvar b=0; b<4; b++) begin : banks
`ifdef PAIRED_HBM
        always_ff @(posedge clk) begin
            ram_write[b] <= rst_n && writing[b];
            if (writing[b]) begin
                ram_write_addr[b] <= write_addr[b];
                ram_write_data[b] <= write_data[b];
                ram_write_mask[b] <= write_mask[b];
            end
        end
`else
        assign ram_write[b] = writing[b];
        assign ram_write_addr[b] = write_addr[b];
        assign ram_write_data[b] = write_data[b];
        assign ram_write_mask[b] = write_mask[b];
`endif
        // Keep the synchronous RAM read register free of external data.
        // Select the forwarded line after the edge, holding it across idle cycles.
        logic [DATA_BITS-1:0] read_q, forward_q;
        logic use_forward_q;
        always_ff @(posedge clk) begin
            if (bypass_full[b] || (rst_n && reading[b]))
                use_forward_q <= bypass_full[b];
            if (bypass_full[b]) forward_q <= ram_write_data[b];
        end
        assign bank_data[b] = use_forward_q ? forward_q : read_q;
        if(b==1) begin: split_b
            assign legacy_re=reading[b];
            assign legacy_ra=read_addr[b];
            assign legacy_we=ram_write[b];
            assign legacy_wa=ram_write_addr[b];
            assign legacy_data=ram_write_data[b];
            assign legacy_mask=ram_write_mask[b];
            assign read_q=legacy_q;
        end else begin: plain
`ifdef SRAM_URAM
        // Same synchronous read and byte write enables as the BRAM build.
        // The arbiter above already prevents same-address collisions.
        (* ram_style="ultra" *) logic [DATA_BITS-1:0] mem [0:ROWS-1];
`else
        (* ram_style="block" *) logic [DATA_BITS-1:0] mem [0:ROWS-1];
`endif
        always_ff @(posedge clk) begin
            if (rst_n && reading[b]) read_q <= mem[read_addr[b]];
            if (rst_n && ram_write[b])
                for (int i=0; i<ROW_BYTES; i++)
                    if (ram_write_mask[b][i]) mem[ram_write_addr[b]][8*i+:8] <= ram_write_data[b][8*i+:8];
        end
        end
    end
    always_ff @(posedge clk) begin
        rsp_valid <= rst_n ? rd_ready & rd_valid : '0;
        response_bank <= rd_bank;
    end
    for (genvar c=0; c<CLIENTS; c++) assign rsp_data[c] = bank_data[response_bank[c]];
endmodule

