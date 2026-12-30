`timescale 1ns/1ps

module fpga_npu_top #(
    parameter integer CLK_HZ = 100_000_000,
    parameter integer DEBOUNCE_MS = 15,
    parameter integer DONE_HOLD_MS = 100,
    parameter integer PRELOAD_WORDS = 16,
    parameter BTN_ACTIVE_HI = 1'b1,
    parameter RST_ACTIVE_HI = 1'b1,
    parameter integer IN_W = 8,
    parameter integer ACC_W = 32,
    parameter integer ADDR_W = 8
)(
    input  wire clk,
    input  wire rst_btn, //button 0 = reset
    input  wire btn_start, //button1 = reload BRAM + start
    input  wire btn_stop, //button 2 = clear run_en (drain-stop)
    input  wire btn_loop, //button 3 = loop-rerun toggle
    input  wire [1:0] sw_act_mode, //switch 0&1 =  activation mode
    input  wire [1:0] sw_shift_q, //switch 2&3 = low 2 bits of shift_q
    output wire [3:0] led, //0=run_en,1=loop_ind,2= done_or_uart_busy,3=bank_ready_any
    output wire uart_tx_stub
);

    localparam integer DEB_CYCLES  = (CLK_HZ / 1000) * DEBOUNCE_MS;
    localparam integer HOLD_CYCLES = (CLK_HZ / 1000) * DONE_HOLD_MS;

    localparam [1:0] ST_IDLE = 2'd0,
                     ST_LOAD = 2'd1,
                     ST_MARK_READY = 2'd2,
                     ST_RUN = 2'd3;

    reg [1:0] rst_sync, start_sync, stop_sync, loop_sync;
    reg [1:0] sw_mode_sync, sw_shift_sync;

    always @(posedge clk) begin
        rst_sync <= {rst_sync[0], rst_btn};
        start_sync <= {start_sync[0], btn_start};
        stop_sync <= {stop_sync[0], btn_stop};
        loop_sync <= {loop_sync[0], btn_loop};
        sw_mode_sync <= {sw_mode_sync[0], sw_act_mode};
        sw_shift_sync <= {sw_shift_sync[0], sw_shift_q};
    end

    wire rst_raw_active = RST_ACTIVE_HI ? rst_sync[1] : ~rst_sync[1];

    reg [3:0] rst_pipe = 4'b1111;
    always @(posedge clk) begin
        if (rst_raw_active)
            rst_pipe <= 4'b1111;
        else
            rst_pipe <= {rst_pipe[2:0], 1'b0};
    end
    wire sys_rst = rst_pipe[3];

    wire start_clean, stop_clean, loop_clean;

    btn_debounce #(.DEB_CYCLES(DEB_CYCLES), .ACTIVE_HI(BTN_ACTIVE_HI)) u_deb_start (
        .clk(clk), .rst(sys_rst), .din(start_sync[1]), .clean_state(start_clean)
    );
    btn_debounce #(.DEB_CYCLES(DEB_CYCLES), .ACTIVE_HI(BTN_ACTIVE_HI)) u_deb_stop (
        .clk(clk), .rst(sys_rst), .din(stop_sync[1]),  .clean_state(stop_clean)
    );
    btn_debounce #(.DEB_CYCLES(DEB_CYCLES), .ACTIVE_HI(BTN_ACTIVE_HI)) u_deb_loop (
        .clk(clk), .rst(sys_rst), .din(loop_sync[1]),  .clean_state(loop_clean)
    );

    reg start_d, stop_d, loop_d;
    always @(posedge clk) begin
        if (sys_rst) begin
            start_d <= 1'b0;
            stop_d <= 1'b0;
            loop_d <= 1'b0;
        end else begin
            start_d <= start_clean;
            stop_d <= stop_clean;
            loop_d <= loop_clean;
        end
    end

    wire start_pulse = start_clean & ~start_d;
    wire stop_pulse = stop_clean & ~stop_d;
    wire loop_pulse = loop_clean & ~loop_d;

    wire [16*ACC_W-1:0] bias_tile_vec;
    genvar bi;
    generate
        for (bi = 0; bi < 16; bi = bi + 1) begin : GEN_BIAS
            wire signed [ACC_W-1:0] lane_bias = ((bi + 1) * 32'sd8) - 32'sd32;
            assign bias_tile_vec[bi*ACC_W +: ACC_W] = lane_bias;
        end
    endgenerate

    reg [1:0] state;
    reg [ADDR_W-1:0] load_cnt;
    reg ext_wr_en;
    reg [ADDR_W-1:0] ext_wr_addr;
    reg [IN_W-1:0] ext_a_wr_data;
    reg [IN_W-1:0] ext_b_wr_data;
    reg ext_mark_bank_ready;
    reg npu_start_pulse;

    reg run_en;
    reg loop_ind;
    reg npu_done_d;
    reg [31:0] done_hold_cnt;

    wire y_ram_we;
    wire [ADDR_W-1:0] y_ram_addr;
    wire [ACC_W-1:0] y_ram_data;
    wire [1:0] rd_bank;
    wire [1:0] wr_bank;
    wire [3:0] bank_ready_out;
    wire [ADDR_W-1:0] tile_start_out;
    wire [ADDR_W-1:0] tile_end_out;
    wire npu_done;

    wire done_rising = npu_done & ~npu_done_d;

    always @(posedge clk) begin
        if (sys_rst) begin
            state <= ST_IDLE;
            load_cnt <= {ADDR_W{1'b0}};
            ext_wr_en <= 1'b0;
            ext_wr_addr <= {ADDR_W{1'b0}};
            ext_a_wr_data <= {IN_W{1'b0}};
            ext_b_wr_data <= {IN_W{1'b0}};
            ext_mark_bank_ready <= 1'b0;
            npu_start_pulse <= 1'b0;
            run_en <= 1'b0;
            loop_ind <= 1'b0;
            npu_done_d <= 1'b0;
            done_hold_cnt <= 32'd0;
        end else begin
            npu_done_d <= npu_done;
            ext_wr_en <= 1'b0;
            ext_mark_bank_ready <= 1'b0;
            npu_start_pulse <= 1'b0;

            if (loop_pulse)
                loop_ind <= ~loop_ind;

            if (done_rising)
                done_hold_cnt <= HOLD_CYCLES;
            else if (done_hold_cnt != 32'd0)
                done_hold_cnt <= done_hold_cnt - 32'd1;

            if (stop_pulse) begin
                run_en <= 1'b0;
                state <= ST_IDLE;
            end else begin
                case (state)
                    ST_IDLE: begin
                        if (start_pulse) begin
                            load_cnt <= {ADDR_W{1'b0}};
                            state <= ST_LOAD;
                        end
                    end

                    ST_LOAD: begin
                        ext_wr_en <= 1'b1;
                        ext_wr_addr <= load_cnt;
                        ext_a_wr_data <= load_cnt + {{(IN_W-1){1'b0}}, 1'b1};
                        ext_b_wr_data <= {{(IN_W-3){1'b0}}, load_cnt[1:0]} + {{(IN_W-2){1'b0}}, 2'd2};

                        if (load_cnt == (PRELOAD_WORDS - 1)) begin
                            state <= ST_MARK_READY;
                        end else begin
                            load_cnt <= load_cnt + {{(ADDR_W-1){1'b0}}, 1'b1};
                        end
                    end

                    ST_MARK_READY: begin
                        ext_mark_bank_ready <= 1'b1;
                        npu_start_pulse <= 1'b1;
                        run_en <= 1'b1;
                        state <= ST_RUN;
                    end

                    ST_RUN: begin
                        if (done_rising && loop_ind) begin
                            load_cnt <= {ADDR_W{1'b0}};
                            state <= ST_LOAD;
                        end
                    end

                    default: state <= ST_IDLE;
                endcase
            end
        end
    end

    npu_top #(
        .IN_W (IN_W),
        .ACC_W (ACC_W),
        .ADDR_W (ADDR_W)
    ) u_npu_top (
        .clk (clk),
        .rst_n (~sys_rst),
        .start (npu_start_pulse),
        .run_en (run_en),
        .act_mode (sw_mode_sync),
        .shift_q ({3'b000, sw_shift_sync}),
        .ext_wr_en (ext_wr_en),
        .ext_wr_addr (ext_wr_addr),
        .ext_a_wr_data (ext_a_wr_data),
        .ext_b_wr_data (ext_b_wr_data),
        .ext_mark_bank_ready (ext_mark_bank_ready),
        .tile_stride (8'd16),
        .max_addr (8'd224),
        .bias_tile_flat (bias_tile_vec),
        .y_ram_we (y_ram_we),
        .y_ram_addr (y_ram_addr),
        .y_ram_data (y_ram_data),
        .rd_bank (rd_bank),
        .wr_bank (wr_bank),
        .bank_ready_out (bank_ready_out),
        .tile_start_out (tile_start_out),
        .tile_end_out (tile_end_out),
        .done (npu_done)
    );

    reg [ADDR_W-1:0] cap_addr [0:15];
    reg [ACC_W-1:0] cap_data [0:15];
    reg [4:0] cap_count;
    reg capturing;
    reg dump_pending;
    reg [4:0] dump_total;

    reg [7:0] tx_data;
    reg tx_start;
    wire tx_busy;

    reg dump_active;
    reg tx_seen_busy;
    reg [4:0] dump_idx;
    reg [3:0] byte_idx;
    reg [1:0] tx_state;

    wire [ACC_W-1:0] cur_data = cap_data[dump_idx[3:0]];
    wire [7:0] cur_addr = cap_addr[dump_idx[3:0]];

    function [7:0] hex_char;
        input [3:0] nib;
        begin
            hex_char = (nib < 4'd10) ? (8'd48 + nib) : (8'd55 + nib);
        end
    endfunction

    integer i;
    always @(posedge clk) begin
        if (sys_rst) begin
            cap_count <= 5'd0;
            capturing <= 1'b1;
            dump_pending <= 1'b0;
            dump_total <= 5'd0;
            for (i = 0; i < 16; i = i + 1) begin
                cap_addr[i] <= {ADDR_W{1'b0}};
                cap_data[i] <= {ACC_W{1'b0}};
            end
        end else begin
            if (dump_pending && !dump_active && (tx_state == 2'd0)) begin
                dump_pending <= 1'b0;
                capturing <= 1'b0;
            end

            if (start_pulse && !dump_active && !dump_pending) begin
                cap_count <= 5'd0;
                capturing <= 1'b1;
            end

            if (capturing && y_ram_we && (cap_count < 5'd16)) begin
                cap_addr[cap_count] <= y_ram_addr;
                cap_data[cap_count] <= y_ram_data;
                if (cap_count == 5'd15) begin
                    cap_count <= 5'd16;
                    dump_total <= 5'd16;
                    dump_pending <= 1'b1;
                    capturing <= 1'b0;
                end else begin
                    cap_count <= cap_count + 5'd1;
                end
            end

            if (done_rising && capturing && (cap_count != 5'd0) && !dump_pending) begin
                dump_total <= cap_count;
                dump_pending <= 1'b1;
                capturing <= 1'b0;
            end
        end
    end

    always @(posedge clk) begin
        if (sys_rst) begin
            tx_start <= 1'b0;
            tx_data <= 8'h00;
            dump_active <= 1'b0;
            tx_seen_busy <= 1'b0;
            dump_idx <= 5'd0;
            byte_idx <= 4'd0;
            tx_state <= 2'd0;
        end else begin
            tx_start <= 1'b0;

            if (dump_pending && !dump_active) begin
                dump_active <= 1'b1;
                tx_seen_busy <= 1'b0;
                dump_idx <= 5'd0;
                byte_idx <= 4'd0;
                tx_state <= 2'd0;
            end else if (dump_active) begin
                case (tx_state)
                    2'd0: begin
                        if (dump_idx >= dump_total) begin
                            dump_active <= 1'b0;
                        end else if (!tx_busy) begin
                            case (byte_idx)
                                4'd0: tx_data <= hex_char(cur_addr[7:4]);
                                4'd1: tx_data <= hex_char(cur_addr[3:0]);
                                4'd2: tx_data <= 8'h3A;
                                4'd3: tx_data <= hex_char(cur_data[31:28]);
                                4'd4: tx_data <= hex_char(cur_data[27:24]);
                                4'd5: tx_data <= hex_char(cur_data[23:20]);
                                4'd6: tx_data <= hex_char(cur_data[19:16]);
                                4'd7: tx_data <= hex_char(cur_data[15:12]);
                                4'd8: tx_data <= hex_char(cur_data[11:8]);
                                4'd9: tx_data <= hex_char(cur_data[7:4]);
                                4'd10: tx_data <= hex_char(cur_data[3:0]);
                                4'd11: tx_data <= 8'h0D;
                                default: tx_data <= 8'h0A;
                            endcase
                            tx_start <= 1'b1;
                            tx_seen_busy <= 1'b0;
                            tx_state <= 2'd1;
                        end
                    end

                    2'd1: begin
                        if (tx_busy)
                            tx_seen_busy <= 1'b1;
                        else if (tx_seen_busy) begin
                            tx_seen_busy <= 1'b0;
                            if (byte_idx == 4'd12) begin
                                byte_idx <= 4'd0;
                                dump_idx <= dump_idx + 5'd1;
                            end else begin
                                byte_idx <= byte_idx + 4'd1;
                            end
                            tx_state <= 2'd0;
                        end
                    end

                    default: tx_state <= 2'd0;
                endcase
            end
        end
    end

    uart_tx #(
        .CLK_HZ (CLK_HZ),
        .BAUD (115200)
    ) u_uart_tx (
        .clk (clk),
        .rst (sys_rst),
        .tx_start (tx_start),
        .tx_data (tx_data),
        .tx (uart_tx_stub),
        .busy (tx_busy)
    );

    reg bank_ready_latched;
    always @(posedge clk) begin
        if (sys_rst)
            bank_ready_latched <= 1'b0;
        else if (start_pulse)
            bank_ready_latched <= 1'b0;
        else if (ext_mark_bank_ready)
            bank_ready_latched <= 1'b1;
    end

    assign led[0] = run_en;
    assign led[1] = loop_ind;
    assign led[2] = (done_hold_cnt != 32'd0) | dump_active;
    assign led[3] = bank_ready_latched | (|bank_ready_out);

endmodule

module uart_tx #(
    parameter integer CLK_HZ = 100_000_000,
    parameter integer BAUD = 115200
)(
    input  wire clk,
    input  wire rst,
    input  wire tx_start,
    input  wire [7:0] tx_data,
    output reg tx,
    output reg busy
);
    localparam integer CLKS_PER_BIT = CLK_HZ / BAUD;

    reg [31:0] clk_cnt;
    reg [3:0] bit_idx;
    reg [9:0] shifter;

    always @(posedge clk) begin
        if (rst) begin
            clk_cnt <= 32'd0;
            bit_idx <= 4'd0;
            shifter <= 10'h3FF;
            tx <= 1'b1;
            busy <= 1'b0;
        end else if (!busy) begin
            tx <= 1'b1;
            if (tx_start) begin
                shifter <= {1'b1, tx_data, 1'b0};
                bit_idx <= 4'd0;
                clk_cnt <= 32'd0;
                busy <= 1'b1;
            end
        end else begin
            tx <= shifter[0];
            if (clk_cnt < (CLKS_PER_BIT - 1)) begin
                clk_cnt <= clk_cnt + 32'd1;
            end else begin
                clk_cnt <= 32'd0;
                if (bit_idx == 4'd9) begin
                    busy <= 1'b0;
                    tx <= 1'b1;
                end else begin
                    shifter <= {1'b1, shifter[9:1]};
                    bit_idx <= bit_idx + 4'd1;
                end
            end
        end
    end
endmodule

module btn_debounce #(
    parameter integer DEB_CYCLES = 1_500_000,
    parameter ACTIVE_HI = 1'b1
)(
    input wire clk,
    input wire rst,
    input wire din,
    output reg clean_state
);
    wire sample = ACTIVE_HI ? din : ~din;

    reg [31:0] cnt;
    reg sync_prev;

    always @(posedge clk) begin
        if (rst) begin
            cnt <= 32'd0;
            sync_prev <= 1'b0;
            clean_state <= 1'b0;
        end else begin
            sync_prev <= sample;
            if (sample != sync_prev) begin
                cnt <= 32'd0;
            end else if (sample != clean_state) begin
                if (cnt >= (DEB_CYCLES - 1)) begin
                    clean_state <= sample;
                    cnt <= 32'd0;
                end else begin
                    cnt <= cnt + 32'd1;
                end
            end else begin
                cnt <= 32'd0;
            end
        end
    end
endmodule
