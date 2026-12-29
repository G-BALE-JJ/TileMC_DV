// CSR access stimulus for TC_CSR_ACCESS (F_CSR_01, F_CSR_02, F_RST_03, and
// address/permission checks of F_CSR_05). Illegal DISPATCH opcode/wmask/OP_FEED
// checks live in csr_dispatch_seq / tilemc_dispatch_err_test.
// All response and pin checks are handled by tilemc_scoreboard and csr_if SVA.
// No legal DISPATCH is issued here, so downstream engines remain idle.
class csr_access_seq extends csr_base_seq;
    `uvm_object_utils(csr_access_seq)

    virtual csr_if vif;
    bit            read_only_pass = 1'b0;
    bit            random_only    = 1'b0;
    int unsigned   num_random     = 300;

    function new(string name = "csr_access_seq");
        super.new(name);
    endfunction

    task automatic rd(bit [31:0] addr);
        bit [31:0] data;
        bit        err;
        read_csr(addr, data, err);
    endtask

    task automatic wr(bit [31:0] addr, bit [31:0] data, bit [3:0] mask);
        bit err;
        write_csr(addr, data, mask, err);
    endtask

    // Read every word offset in the 1 KB CSR window (reset values & undefined offsets).
    task automatic read_all();
        for (int off = 0; off < 256; off++) begin
            bit [7:0] o;
            o = off[7:0];
            rd(csr_addr(o));
        end
    endtask

    // For every plain RW register: full write, then partial write with each of
    // the 16 byte masks, reading back after every partial write.
    task automatic rw_walk();
        for (int off = 0; off < 256; off++) begin
            bit [7:0] o;
            o = off[7:0];
            if (csr_kind(o) != CSR_RW) continue;
            for (int m = 0; m < 16; m++) begin
                wr(csr_addr(o), $urandom(), 4'hf);
                wr(csr_addr(o), $urandom(), m[3:0]);
                rd(csr_addr(o));
            end
        end
    endtask

    // Exercise EVENTS RW1C across all 16 byte masks while idle.
    task automatic events_access();
        rd(csr_addr(CSR_OFF_EVENTS));
        for (int m = 0; m < 16; m++) begin
            wr(csr_addr(CSR_OFF_EVENTS), $urandom(), m[3:0]);
            rd(csr_addr(CSR_OFF_EVENTS));
        end
        wr(csr_addr(CSR_OFF_EVENTS), 32'hffff_ffff, 4'hf);
        rd(csr_addr(CSR_OFF_EVENTS));
        wr(csr_addr(CSR_OFF_EVENTS), 32'h0000_0000, 4'hf);
        rd(csr_addr(CSR_OFF_EVENTS));
    endtask

    task automatic illegal_access();
        bit [7:0]  ro_offs[]    = '{CSR_OFF_VERSION_ID, CSR_OFF_STATUS, CSR_OFF_HOST_REQUEST,
                                    CSR_OFF_SRAM_ROWS, CSR_OFF_PROF_FIRST, CSR_OFF_HBM_FIRST,
                                    CSR_OFF_TICK_FIRST, CSR_OFF_HBM_OVERFLOW, CSR_OFF_HBM_MAGIC};
        bit [7:0]  undef_offs[] = '{8'h07, 8'h08, 8'h0f, 8'h14, 8'h27, 8'h43, 8'h4f, 8'h5a, 8'h5f, 8'h7c, 8'hff};
        bit [31:0] bad_addrs[]  = '{CSR_BASE + 32'h400, 32'h2000_0000, 32'h0000_0000, 32'hffff_fffc};

        // Unaligned addresses (LSB = 1, 2, 3).
        for (int a = 1; a < 4; a++) begin
            rd(csr_addr(CSR_OFF_CPU_MAILBOX) | a[31:0]);
            wr(csr_addr(CSR_OFF_CPU_MAILBOX) | a[31:0], $urandom(), 4'hf);
        end

        // Addresses outside the 0x1000_0000..0x1000_03FF CSR window.
        foreach (bad_addrs[i]) begin
            rd(bad_addrs[i]);
            wr(bad_addrs[i], $urandom(), 4'hf);
        end

        // Writes to read-only registers (RO_CONST, RO_DYN, RO_HOST).
        foreach (ro_offs[i])
            wr(csr_addr(ro_offs[i]), $urandom(), 4'hf);

        // Reads and writes to undefined offsets.
        foreach (undef_offs[i]) begin
            rd(csr_addr(undef_offs[i]));
            wr(csr_addr(undef_offs[i]), $urandom(), 4'hf);
        end

        // Read from write-only DISPATCH.
        rd(csr_addr(CSR_OFF_DISPATCH));
    endtask

    // Random reads and writes across the CSR window plus out-of-window / unaligned addresses.
    // Writes to DISPATCH force a partial mask so no engine is legally dispatched.
    task automatic random_traffic();
        repeat (num_random) begin
            bit [7:0]  o;
            bit [31:0] a;
            bit [3:0]  m;
            o = $urandom();
            m = $urandom();
            a = csr_addr(o);
            case ($urandom_range(0, 9))
                0, 1, 2, 3, 4: rd(a);
                5, 6, 7, 8: begin
                    if (o == CSR_OFF_DISPATCH && m == 4'hf) m = $urandom_range(0, 14);
                    wr(a, $urandom(), m);
                end
                default: begin
                    a = $urandom();
                    if (a[31:10] == CSR_BASE[31:10] && a[1:0] == 2'b00) a[20] = ~a[20];
                    if ($urandom_range(0, 1)) rd(a);
                    else                      wr(a, $urandom(), m);
                end
            endcase
        end
    endtask

    // Drive 0, all-1s, walking-1, walking-0 and random values on host_request
    // and read each back through CSR HOST_REQUEST (0x1000_0014).
    task automatic host_request_walk();
        bit [31:0] rdata;
        bit        err;
        if (vif == null) return;
        drive_host_request(vif, 32'h0000_0000, rdata, err);
        drive_host_request(vif, 32'hffff_ffff, rdata, err);
        for (int i = 0; i < 32; i++) drive_host_request(vif, 32'h1 << i, rdata, err);
        for (int i = 0; i < 32; i++) drive_host_request(vif, ~(32'h1 << i), rdata, err);
        repeat (20) drive_host_request(vif, $urandom(), rdata, err);
        drive_host_request(vif, 32'h0000_0000, rdata, err);
    endtask

    task body();
        if (read_only_pass) begin
            read_all();
        end else if (random_only) begin
            random_traffic();
        end else begin
            read_all();
            rw_walk();
            events_access();
            illegal_access();
            host_request_walk();
        end
    endtask
endclass
