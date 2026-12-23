// Standalone exclusive SRAM owner. Each bank provides a synchronous read
// and an independent full-line write. No other memory masters during a command.
`include "accel_defs.vh"
module sfu_vpu_top #(parameter LANES=8)(
    output wire [100:0] scalar_req,input wire [18:0] scalar_rsp,
    output wire [127:0] add_left,add_right, output wire [3:0] add_enable,
    input wire [127:0] add_return,

 input wire start,input wire [2:0] mode,output wire [2:0] op,
 input wire [15:0] source,destination,scale,gamma,sin_base,cos_base,
 input wire [31:0] nl_shape,
 output wire ready,rd_valid,wr_valid,output wire nl_done,reject,
 output wire [1:0] src_bank,dst_bank,output wire [11:0] src_row,dst_row,
 input wire rd_ready,rsp_valid,wr_ready,input wire [511:0] rsp_data,
 output wire [511:0] wr_data,
 input wire load_valid,param_enable,
 input wire [31:0] load_data,
 input wire [6:0] load_page,
 output wire load_ready,loaded,
 input wire clk,rst_n,issue_valid,
 input wire [208:0] command,input wire [289:0] cfg,
 output wire busy,done,format_error,
 input wire [3:0][511:0] line,
 output wire [3:0] rd,wr,
 output wire [3:0][11:0] rr,ww,
 output wire [3:0][511:0] wd
);
 wire [24:0] sfu_valid,sfu_write,sfu_ready,sfu_rvalid,vec_valid,vec_write,vec_ready,vec_rvalid;
 wire [47:0] sfu_row,vec_row;
 wire [27:0] sfu_slot,vec_slot;
 wire [49:0] sfu_writer,vec_writer;
 wire [127:0] sfu_words,vec_words;
 wire [15:0] sfu_wmask,vec_wmask;
 wire [799:0] sfu_rdata;
 wire core_busy,core_done,core_error;
 wire [3:0] gr,gw;
 wire [3:0] pv_valid;
 wire [63:0] pv_values;
 // One nonlinear pipeline. The remaining four units implement vector/format only.
 sfu_vector #(.ROW_BITS(12),.LANES(LANES)) nonlinear(.shape(nl_shape),.done(nl_done),.*);
 sfu_nice #(.SPM_LINES(16384),.SRAM0_LINES(4096),.SRAM1_LINES(4096),
   .SRAM2_LINES(4096),.SRAM3_LINES(4096),.BANK_AW(16),.SFU_UNITS(4),
   .SCALAR_UNITS(0),.FORMAT_VPU(1),.SCALAR_REQUEST_PIPE(1),.FORMAT_ALWAYS_ACCEPT(1))
 core(.busy(core_busy),.done(core_done),.format_error(core_error),
   .cfg_gamma_line(cfg[0+:16]),
   .cfg_beta_line(cfg[16+:16]),
   .cfg_scale_fp16(cfg[32+:16]),
   .cfg_causal(cfg[48+:16]),
   .cfg_vec_src1_line(cfg[64+:16]),
   .cfg_vec_opcode(cfg[80+:16]),
   .cfg_vec_scale_fp16(cfg[96+:16]),
   .cfg_vec_m(cfg[112+:16]),
   .cfg_vec_k(cfg[128+:16]),
   .cfg_vec_imm(cfg[144+:16]),
   .cfg_vec_src0_offset(cfg[160+:16]),
   .cfg_vec_dst_offset(cfg[176+:16]),
   .cfg_vec_transpose(cfg[192+:16]),
   .cfg_rope_rows(cfg[208+:16]),
   .cfg_rope_dim(cfg[224+:16]),
   .cfg_rope_pos(cfg[240+:16]),
   .cfg_rope_sin_line(cfg[256+:16]),
   .cfg_rope_cos_line(cfg[272+:16]),
   .cfg_rms_accurate(cfg[288]),.cfg_lut_accurate(cfg[289]),.*);

 wire [3:0][11:0] grow;
 wire [3:0][511:0] gd,selected;
 wire [3:0][63:0] gm;
 line_bridge bridge(.rd_ready(4'hf),.wr_ready(4'hf),.line(selected),.*);
 assign rr=grow;

 reg finish,err;
 always @(posedge clk) begin
    finish<=rst_n && core_done;
    err<=rst_n && core_error;
 end
 assign busy=core_busy || core_done;
 assign done=finish;
 assign format_error=err;
 // Read-allocate one complete line on a miss, including a partial write.
 // All writes to the external SRAM commit exactly 64 bytes.
 for(genvar b=0;b<4;b++) begin: bank
    reg [11:0] tag;
    reg valid,dirty,fill;
    reg [511:0] held,patch_data;
    reg [63:0] patch_enable;
    wire access=gr[b] || gw[b];
    wire miss=access && (!valid || tag!=grow[b]);
    wire [511:0] old_data=fill ? line[b] : held;
    wire [511:0] current;
    for(genvar j=0;j<64;j++) begin: bytes
       assign current[8*j+:8]=patch_enable[j] ? patch_data[8*j+:8] : old_data[8*j+:8];
    end
    assign selected[b]=current;
    assign wd[b]=current;
    assign rd[b]=miss;
    assign ww[b]=tag;
    assign wr[b]=(dirty && (miss || core_done));
    always @(posedge clk) begin
       if(!rst_n || issue_valid) begin
          valid<=0; dirty<=0; fill<=0;patch_enable<=0;
       end else begin
          fill<=miss;
          patch_enable<=gw[b] ? gm[b] : '0;
          if(gw[b]) patch_data<=gd[b];
          if(miss) begin valid<=1;tag<=grow[b];end
          if(core_done) begin valid<=0;dirty<=0;end
          else if(miss || gw[b]) dirty<=gw[b];
       end
       held<=current;
    end
    // synthesis translate_off
    always @(posedge clk) if(rst_n) begin
       if(core_done && access) $fatal(1,"unfinished memory access");
       if(issue_valid && dirty) $fatal(1,"uncommitted line");
    end
    // synthesis translate_on
 end
endmodule
