`timescale 1ns/1ps

module cont #(
    parameter integer ADDR_W = 8
)(
    input  wire clk,
    input  wire rst_n,
    input  wire start,
    input  wire run_en, // unidirectional: 1 = continue, 0 = drain-stop
    input  wire [3:0] bank_ready, // 1 bit per rotary bank
    input  wire tile_load_done, // 1-cycle pulse from npu_top: 16 words buffered
    input  wire y_valid, // from systolic_4x4
    input  wire out_wb_done, // output RAM burst finished
    input  wire [ADDR_W-1:0] tile_stride, // address span per tile 
    input  wire [ADDR_W-1:0] max_addr, // end boundary for current pass
    output reg [1:0] rd_bank,
    output reg [1:0] wr_bank,
    output reg [3:0] bank_clear_rd, // pulse to clear bank_ready after consume
    output reg [ADDR_W-1:0] tile_start,
    output reg [ADDR_W-1:0] tile_end,
    output reg tile_load_en,
    output reg tile_start_pulse,
    output reg mac_en,
    output reg out_wb_start,
    output reg done
);

    localparam [2:0]
        S_IDLE = 3'd0,
        S_WAIT_BANK = 3'd1,
        S_LOAD_TILE = 3'd2,
        S_RUN_MAC = 3'd3,
        S_WRITEBACK = 3'd4,
        S_ADVANCE = 3'd5,
        S_DONE = 3'd6;

    reg [2:0] state;
    reg [3:0] clear_mask_comb;
    reg load_req_sent;

    always @(*) begin
        clear_mask_comb = 4'b0000;
        clear_mask_comb[rd_bank] = 1'b1;
    end

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state <= S_IDLE;
            rd_bank <= 2'd0;
            wr_bank <= 2'd0;
            bank_clear_rd <= 4'b0000;
            tile_start <= {ADDR_W{1'b0}};
            tile_end <= {ADDR_W{1'b0}};
            tile_load_en <= 1'b0;
            tile_start_pulse <= 1'b0;
            mac_en <= 1'b0;
            out_wb_start <= 1'b0;
            done <= 1'b0;
            load_req_sent <= 1'b0;
        end else begin
            bank_clear_rd <= 4'b0000;
            tile_load_en <= 1'b0;
            tile_start_pulse <= 1'b0;
            out_wb_start <= 1'b0;

            case (state)
                S_IDLE: begin
                    done <= 1'b0;
                    mac_en  <= 1'b0;
                    load_req_sent <= 1'b0;
                    if (start) begin
                        tile_start <= {ADDR_W{1'b0}};
                        tile_end <= tile_stride;
                        state <= S_WAIT_BANK;
                    end
                end

                S_WAIT_BANK: begin
                    mac_en <= 1'b0;
                    load_req_sent <= 1'b0;
                    if (!run_en) begin
                        state <= S_DONE;
                    end else if (bank_ready[rd_bank]) begin
                        tile_load_en <= 1'b1;
                        load_req_sent <= 1'b1;
                        state <= S_LOAD_TILE;
                    end
                end

                S_LOAD_TILE: begin
                    mac_en <= 1'b0;
                    if (tile_load_done) begin
                        tile_start_pulse <= 1'b1;
                        mac_en <= 1'b1;
                        load_req_sent <= 1'b0;
                        state <= S_RUN_MAC;
                    end
                end

                S_RUN_MAC: begin
                    mac_en <= 1'b1;
                    if (y_valid) begin
                        mac_en <= 1'b0;
                        out_wb_start <= 1'b1;
                        state <= S_WRITEBACK;
                    end
                end

                S_WRITEBACK: begin
                    if (out_wb_done) begin
                        state <= S_ADVANCE;
                    end
                end

                S_ADVANCE: begin
                    if (!run_en) begin
                        bank_clear_rd <= clear_mask_comb;
                        state <= S_DONE;
                    end else if (tile_end >= max_addr) begin
                        bank_clear_rd <= clear_mask_comb;
                        rd_bank <= rd_bank + 2'd1;
                        wr_bank <= wr_bank + 2'd1;
                        tile_start <= {ADDR_W{1'b0}};
                        tile_end <= tile_stride;
                        state <= S_WAIT_BANK;
                    end else begin
                        tile_start <= tile_end;
                        tile_end <= tile_end + tile_stride;
                        state <= S_WAIT_BANK;
                    end
                end

                S_DONE: begin
                    done <= 1'b1;
                    if (start) begin
                        done <= 1'b0;
                        tile_start <= {ADDR_W{1'b0}};
                        tile_end <= tile_stride;
                        state <= S_WAIT_BANK;
                    end
                end

                default: state <= S_IDLE;
            endcase
        end
    end

endmodule
