`timescale 1ns/1ps

module systolic_4x4 #(
    parameter integer IN_W = 8,
    parameter integer ACC_W = 32
)(
    input  wire clk,
    input  wire rst_n,
    input  wire tile_start, // 1-cycle pulse to load 4x4 A, B, bias
    input  wire mac_en, // advance wavefront while tile active
    input  wire [16*IN_W-1:0] a_tile_flat,
    input  wire [16*IN_W-1:0] b_tile_flat,
    input  wire [16*ACC_W-1:0] bias_tile_flat,
    output reg [16*ACC_W-1:0] y_tile_flat,
    output reg y_valid,
    output reg busy
);

    reg signed [ACC_W-1:0] pe_acc [0:3][0:3];
    reg signed [IN_W-1:0] pe_a [0:3][0:3];
    reg signed [IN_W-1:0] pe_b [0:3][0:3];
    reg [2:0] pe_k_cnt [0:3][0:3];
    reg pe_v_a [0:3][0:3];
    reg pe_v_b [0:3][0:3];

    reg signed [IN_W-1:0] a_skew [0:3][0:3];
    reg signed [IN_W-1:0] b_skew [0:3][0:3];
    reg a_v_skew [0:3][0:3];
    reg b_v_skew [0:3][0:3];

    reg signed [IN_W-1:0] a_pipe [0:3][0:3];
    reg signed [IN_W-1:0] b_pipe [0:3][0:3];
    reg signed [ACC_W-1:0] bias_lat [0:3][0:3];

    reg [4:0] step_cnt;
    reg flush_out;

    integer r, c, k;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            y_tile_flat <= {(16*ACC_W){1'b0}};
            y_valid <= 1'b0;
            busy <= 1'b0;
            flush_out <= 1'b0;
            step_cnt <= 5'd0;
            for (r = 0; r < 4; r = r + 1) begin
                for (c = 0; c < 4; c = c + 1) begin
                    pe_acc[r][c] <= {ACC_W{1'b0}};
                    pe_a[r][c] <= {IN_W{1'b0}};
                    pe_b[r][c] <= {IN_W{1'b0}};
                    pe_k_cnt[r][c] <= 3'd0;
                    pe_v_a[r][c] <= 1'b0;
                    pe_v_b[r][c] <= 1'b0;
                    bias_lat[r][c] <= {ACC_W{1'b0}};
                    for (k = 0; k < 4; k = k + 1) begin
                        a_skew[r][k] <= {IN_W{1'b0}};
                        b_skew[c][k] <= {IN_W{1'b0}};
                        a_v_skew[r][k] <= 1'b0;
                        b_v_skew[c][k] <= 1'b0;
                        a_pipe[r][k] <= {IN_W{1'b0}};
                        b_pipe[k][c] <= {IN_W{1'b0}};
                    end
                end
            end
        end else begin
            y_valid <= 1'b0;

            if (flush_out) begin
                for (r = 0; r < 4; r = r + 1) begin
                    for (c = 0; c < 4; c = c + 1) begin
                        y_tile_flat[(r*4 + c)*ACC_W +: ACC_W] <= pe_acc[r][c];
                    end
                end
                y_valid <= 1'b1;
                flush_out <= 1'b0;
                busy <= 1'b0;
                step_cnt <= 5'd0;
            end else if (tile_start) begin
                busy <= 1'b1;
                flush_out <= 1'b0;
                step_cnt <= 5'd0;
                for (r = 0; r < 4; r = r + 1) begin
                    for (c = 0; c < 4; c = c + 1) begin
                        bias_lat[r][c] <= bias_tile_flat[(r*4 + c)*ACC_W +: ACC_W];
                        pe_acc[r][c] <= bias_tile_flat[(r*4 + c)*ACC_W +: ACC_W];
                        pe_a[r][c] <= {IN_W{1'b0}};
                        pe_b[r][c] <= {IN_W{1'b0}};
                        pe_k_cnt[r][c] <= 3'd0;
                        pe_v_a[r][c] <= 1'b0;
                        pe_v_b[r][c] <= 1'b0;
                        for (k = 0; k < 4; k = k + 1) begin
                            a_skew[r][k] <= {IN_W{1'b0}};
                            b_skew[c][k] <= {IN_W{1'b0}};
                            a_v_skew[r][k] <= 1'b0;
                            b_v_skew[c][k] <= 1'b0;
                            a_pipe[r][k] <= a_tile_flat[(r*4 + k)*IN_W +: IN_W];
                            b_pipe[k][c] <= b_tile_flat[(k*4 + c)*IN_W +: IN_W];
                        end
                    end
                end
            end else if (busy && mac_en) begin
                for (r = 0; r < 4; r = r + 1) begin
                    if (step_cnt < 5'd4) begin
                        a_skew[r][0] <= a_pipe[r][step_cnt[1:0]];
                        a_v_skew[r][0] <= 1'b1;
                    end else begin
                        a_skew[r][0] <= {IN_W{1'b0}};
                        a_v_skew[r][0] <= 1'b0;
                    end
                    for (k = 1; k < 4; k = k + 1) begin
                        a_skew[r][k] <= a_skew[r][k-1];
                        a_v_skew[r][k] <= a_v_skew[r][k-1];
                    end
                end

                for (c = 0; c < 4; c = c + 1) begin
                    if (step_cnt < 5'd4) begin
                        b_skew[c][0] <= b_pipe[step_cnt[1:0]][c];
                        b_v_skew[c][0] <= 1'b1;
                    end else begin
                        b_skew[c][0] <= {IN_W{1'b0}};
                        b_v_skew[c][0] <= 1'b0;
                    end
                    for (k = 1; k < 4; k = k + 1) begin
                        b_skew[c][k] <= b_skew[c][k-1];
                        b_v_skew[c][k] <= b_v_skew[c][k-1];
                    end
                end

                for (r = 0; r < 4; r = r + 1) begin
                    for (c = 0; c < 4; c = c + 1) begin
                        if (c == 0) begin
                            case (r)
                                0:begin pe_a[r][0] <= a_skew[0][0]; pe_v_a[r][0] <= a_v_skew[0][0]; end
                                1:begin pe_a[r][0] <= a_skew[1][1]; pe_v_a[r][0] <= a_v_skew[1][1]; end
                                2:begin pe_a[r][0] <= a_skew[2][2]; pe_v_a[r][0] <= a_v_skew[2][2]; end
                                default:begin pe_a[r][0] <= a_skew[3][3]; pe_v_a[r][0] <= a_v_skew[3][3]; end
                            endcase
                        end else begin
                            pe_a[r][c]   <= pe_a[r][c-1];
                            pe_v_a[r][c] <= pe_v_a[r][c-1];
                        end

                        if (r == 0) begin
                            case (c)
                                0:begin pe_b[0][c] <= b_skew[0][0]; pe_v_b[0][c] <= b_v_skew[0][0]; end
                                1:begin pe_b[0][c] <= b_skew[1][1]; pe_v_b[0][c] <= b_v_skew[1][1]; end
                                2:begin pe_b[0][c] <= b_skew[2][2]; pe_v_b[0][c] <= b_v_skew[2][2]; end
                                default: begin pe_b[0][c] <= b_skew[3][3]; pe_v_b[0][c] <= b_v_skew[3][3]; end
                            endcase
                        end else begin
                            pe_b[r][c] <= pe_b[r-1][c];
                            pe_v_b[r][c] <= pe_v_b[r-1][c];
                        end

                        if (pe_v_a[r][c] && pe_v_b[r][c] && (pe_k_cnt[r][c] < 3'd4)) begin
                            pe_acc[r][c] <= pe_acc[r][c] + (pe_a[r][c] * pe_b[r][c]);
                            pe_k_cnt[r][c] <= pe_k_cnt[r][c] + 3'd1;
                        end
                    end
                end

                if (step_cnt == 5'd11) begin
                    flush_out <= 1'b1;
                end else begin
                    step_cnt <= step_cnt + 5'd1;
                end
            end
        end
    end

endmodule
