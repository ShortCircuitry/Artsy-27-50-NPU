`timescale 1ns/1ps

module act_lut_wb #(
    parameter integer ACC_W = 32,
    parameter integer OUT_W = 8,
    parameter integer BUCKET_BITS = 5, //32 buckets 
    parameter integer LUT_SHIFT = 7 
)(
    input  wire clk,
    input  wire rst_n,
    input  wire in_valid,
    input  wire signed [ACC_W-1:0] acc_in,
    input  wire [4:0] shift_q,    
    input  wire [1:0] act_mode, //0=linear, 1=relu, 2=leaky_relu, 3=lut_mul
    output reg out_valid,
    output reg signed [OUT_W-1:0] y_out
);
    localparam integer LUT_ENTRIES = (1 << BUCKET_BITS);
    localparam signed [OUT_W-1:0] SAT_MAX = (1 << (OUT_W - 1)) - 1;
    localparam signed [OUT_W-1:0] SAT_MIN = -(1 << (OUT_W - 1));
    localparam signed [ACC_W-1:0] SAT_MAX_ACC = {{(ACC_W-OUT_W){SAT_MAX[OUT_W-1]}}, SAT_MAX};
    localparam signed [ACC_W-1:0] SAT_MIN_ACC = {{(ACC_W-OUT_W){SAT_MIN[OUT_W-1]}}, SAT_MIN};

    localparam signed [2*OUT_W-1:0] SAT_MAX_PROD = {{OUT_W{SAT_MAX[OUT_W-1]}}, SAT_MAX};
    localparam signed [2*OUT_W-1:0] SAT_MIN_PROD = {{OUT_W{SAT_MIN[OUT_W-1]}}, SAT_MIN};

    reg signed [OUT_W-1:0] lut_gain [0:LUT_ENTRIES-1];
    initial begin
        lut_gain[0]  = 8'sd0; lut_gain[1] = 8'sd4; lut_gain[2] = 8'sd8; lut_gain[3] = 8'sd12;
        lut_gain[4]  = 8'sd16; lut_gain[5] = 8'sd24; lut_gain[6] = 8'sd32; lut_gain[7] = 8'sd40;
        lut_gain[8]  = 8'sd48; lut_gain[9] = 8'sd56; lut_gain[10] = 8'sd64; lut_gain[11] = 8'sd72;
        lut_gain[12] = 8'sd80; lut_gain[13] = 8'sd88; lut_gain[14] = 8'sd96; lut_gain[15] = 8'sd104;
        lut_gain[16] = 8'sd112; lut_gain[17] = 8'sd120; lut_gain[18] = 8'sd127; lut_gain[19] = 8'sd127;
        lut_gain[20] = 8'sd127; lut_gain[21] = 8'sd120; lut_gain[22] = 8'sd112; lut_gain[23] = 8'sd104;
        lut_gain[24] = 8'sd96; lut_gain[25] = 8'sd88; lut_gain[26] = 8'sd80; lut_gain[27] = 8'sd72;
        lut_gain[28] = 8'sd64; lut_gain[29] = 8'sd48; lut_gain[30] = 8'sd32; lut_gain[31] = 8'sd16;
    end

    wire signed [ACC_W-1:0] shifted_acc = acc_in >>> shift_q;
    reg signed [OUT_W-1:0] q_val;
    wire signed [OUT_W-1:0] q_bucket_shift = q_val >>> 3;
    reg [BUCKET_BITS-1:0] lut_addr;
    wire signed [2*OUT_W-1:0] mult_full = q_val * lut_gain[lut_addr];
    wire signed [2*OUT_W-1:0] mult_shifted = mult_full >>> LUT_SHIFT;
    reg signed [OUT_W-1:0] lut_mul_sat;

    always @(*) begin
        if (shifted_acc > SAT_MAX_ACC)
            q_val = SAT_MAX;
        else if (shifted_acc < SAT_MIN_ACC)
            q_val = SAT_MIN;
        else
            q_val = shifted_acc[OUT_W-1:0];

        if (q_bucket_shift > (LUT_ENTRIES/2 - 1))
            lut_addr = LUT_ENTRIES - 1;
        else if (q_bucket_shift < -(LUT_ENTRIES/2))
            lut_addr = {BUCKET_BITS{1'b0}};
        else
            lut_addr = q_bucket_shift[BUCKET_BITS-1:0] + (LUT_ENTRIES/2);

        if (mult_shifted > SAT_MAX_PROD)
            lut_mul_sat = SAT_MAX;
        else if (mult_shifted < SAT_MIN_PROD)
            lut_mul_sat = SAT_MIN;
        else
            lut_mul_sat = mult_shifted[OUT_W-1:0];
    end

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            out_valid <= 1'b0;
            y_out <= {OUT_W{1'b0}};
        end else begin
            out_valid <= in_valid;
            if (in_valid) begin
                case (act_mode)
                    2'd0:y_out <= q_val;
                    2'd1:y_out <= (q_val < 0) ? {OUT_W{1'b0}} : q_val;
                    2'd2:y_out <= (q_val < 0) ? (q_val >>> 3) : q_val;
                    2'd3:y_out <= lut_mul_sat;
                    default:y_out <= q_val;
                endcase
            end
        end
    end
endmodule
