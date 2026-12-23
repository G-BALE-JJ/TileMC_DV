// A column shares issue timing and mode. Control registers are local to this TU.
module tensor_unit(input wire [1:0] quadrant,read_ctx,
    input wire clk, rst_n, valid, first, last, accumulate,
    input wire [3:0] mode,
    input wire [255:0] a,
    input wire [255:0] b,
    output wire [511:0] sums,
    output reg done
);
    wire accept=valid && (mode<=3 || mode==6 || mode==8 || mode==10 || mode==11);
    reg [3:0] valid_q, first_q, seed_q;
    reg [4:0] last_q, fp_q;
    reg valid4;
    (* dont_touch="true" *) reg preload, seed, advance, commit, fp_commit;
    // Four physical CUs per corrected result. Unmodified integer/legacy issue.
    wire compensate=mode==6;
    reg [4:0] finish;
    reg [3:0] advancing;
    reg [4:0] initializing;
    always @(posedge clk or negedge rst_n) begin
        if(!rst_n) begin finish<=0;advancing<=0;initializing<=0;end
        else begin
            finish<={finish[3:0],commit && compensate};
            advancing<={advancing[2:0],advance && compensate};
            initializing<={initializing[3:0],preload && compensate};
        end
    end
    always @(posedge clk or negedge rst_n) begin
        if(!rst_n) begin
            valid_q<=0;
            valid4<=0;
            preload<=0;
            advance<=0;
            commit<=0;
            done<=0;
        end else begin
            valid_q<={valid_q[2:0],accept};
            valid4<=valid_q[3];
            preload<=valid_q[3] && first_q[3];
            advance<=valid4;
            commit<=valid4 && last_q[4];
            done<=compensate ? finish[4] : commit;
        end
    end
    always @(posedge clk) begin
        first_q<={first_q[2:0],first};
        seed_q<={seed_q[2:0],accumulate};
        seed<=seed_q[3];
        last_q<={last_q[3:0],last};
        fp_q<={fp_q[3:0],mode[1]};
        fp_commit<=fp_q[4];
    end
    wire [15:0][15:0] prior,term,total,product_error,lhs,rhs;
    wire [15:0][31:0] normal;
    wire [3:0][15:0] corrected;
    for(genvar r=0;r<16;r++) begin: lane
        cu_core #(.ROLE(r/4)) cu(.quadrant,.read_ctx,.clk,.rst_n,.cfg_data_type(mode),.a(a[16*r+:16]),.b(b[16*r+:16]),
              .preload,.seed,.advance,.commit,.fp_commit,.psum_out(normal[r]),
              .assist(compensate && r>=4),.lhs(lhs[r]),.rhs(rhs[r]),.prior(prior[r]),.term(term[r]),
              .total(total[r]),.product_error(product_error[r]));
        if(r<4) assign sums[32*r+:32]=compensate ? {16'd0,corrected[r]} : normal[r];
        else assign sums[32*r+:32]=normal[r];
    end
    for(genvar i=0;i<4;i++) begin: reduction
        // FastTwoSum error (large - rounded) + small, then include
        // the product error. All adders and feedback states are binary16.
        reg [15:0] x1,y1,s1,small2,delta2,prod2,delta3,prod3,error4,correction,answer;
        wire larger=x1[14:0]>=y1[14:0];
        wire [15:0] next_error;
        assign lhs[i]=0;
        assign rhs[i]=0;
        assign lhs[i+4]=finish[4] ? normal[i][15:0] : (larger ? x1 : y1);
        assign rhs[i+4]=finish[4] ? correction : {~s1[15],s1[14:0]};
        assign lhs[i+8]=delta2;
        assign rhs[i+8]=small2;
        assign lhs[i+12]=delta3;
        assign rhs[i+12]=prod3;
        sum_half feedback(initializing[4] ? 16'd0 : correction,error4,next_error);
        always @(posedge clk) begin
            x1<=prior[i];y1<=term[i];s1<=total[i];
            small2<=larger ? y1 : x1;
            delta2<=total[i+4];prod2<=product_error[i];
            delta3<=total[i+8];prod3<=prod2;
            error4<=total[i+12];
            if(advancing[3]) correction<=next_error;
            if(finish[4]) answer<=total[i+4];
        end
        assign corrected[i]=answer;
    end
endmodule
