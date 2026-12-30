`timescale 1ns/1ps

module npu_top #(
    parameter integer IN_W = 8,
    parameter integer ACC_W = 32,
    parameter integer ADDR_W = 8
)(
    input  wire clk,
    input  wire rst_n,
    input  wire start,
    input  wire run_en,

    input  wire [1:0] act_mode,
    input  wire [4:0] shift_q,

    input  wire ext_wr_en,
    input  wire [ADDR_W-1:0] ext_wr_addr,
    input  wire [IN_W-1:0] ext_a_wr_data,
    input  wire [IN_W-1:0] ext_b_wr_data,
    input  wire ext_mark_bank_ready,

    input  wire [ADDR_W-1:0] tile_stride,
    input  wire [ADDR_W-1:0] max_addr,
    input  wire [16*ACC_W-1:0] bias_tile_flat,

    output reg y_ram_we,
    output reg [ADDR_W-1:0] y_ram_addr,
    output reg [ACC_W-1:0] y_ram_data,

    output wire [1:0] rd_bank,
    output wire [1:0] wr_bank,
    output wire [3:0] bank_ready_out,
    output wire [ADDR_W-1:0] tile_start_out,
    output wire [ADDR_W-1:0] tile_end_out,
    output wire done
);

    reg [3:0] bank_ready;
    wire [3:0] bank_clear_rd;
    wire [ADDR_W-1:0] tile_start;
    wire [ADDR_W-1:0] tile_end;
    wire tile_load_en;
    wire tile_start_pulse;
    wire mac_en;
    wire out_wb_start;
    reg out_wb_done;

    wire [IN_W-1:0] a_bank_rd [0:3];
    wire [IN_W-1:0] b_bank_rd [0:3];

    reg [IN_W-1:0] a_tile_buf [0:15];
    reg [IN_W-1:0] b_tile_buf [0:15];
    reg [4:0] load_idx;
    reg loading_tile;
    reg rd_pipe_valid;
    reg [3:0] rd_pipe_idx;
    reg [1:0] rd_pipe_bank;
    reg tile_ready_for_mac;

    wire [16*IN_W-1:0] a_tile_flat;
    wire [16*IN_W-1:0] b_tile_flat;
    wire [16*ACC_W-1:0] y_tile_flat;
    wire y_valid;
    wire mac_busy;

    reg [16*ACC_W-1:0] y_latched;
    reg [16*ACC_W-1:0] wb_src_vec;
    wire [16*ACC_W-1:0] wb_init_vec;
    reg [ADDR_W-1:0] wb_tile_start;
    reg [4:0] wb_idx;
    reg wb_active;
    reg wb_drain_wait;

    reg [ADDR_W-1:0] wb_addr_fifo [0:15];
    reg [4:0] addr_wr_ptr;
    reg [4:0] addr_rd_ptr;
    reg [4:0] addr_fifo_cnt;

    reg lut_in_valid;
    reg signed [ACC_W-1:0] lut_acc_in;
    reg [4:0] lut_words_sent;
    reg [4:0] lut_words_done;
    wire lut_out_valid;
    wire signed [IN_W-1:0] lut_y_out;

    wire bank_rd_en;
    wire[ADDR_W-1:0] bank_rd_addr;

    assign bank_ready_out = bank_ready;
    assign tile_start_out = tile_start;
    assign tile_end_out = tile_end;
    assign wb_init_vec = y_valid ? y_tile_flat : y_latched;

    assign bank_rd_en = (tile_load_en && !loading_tile) || (loading_tile && (load_idx < 5'd16));
    assign bank_rd_addr = tile_start + ((tile_load_en && !loading_tile) ? {ADDR_W{1'b0}} : {{(ADDR_W-4){1'b0}}, load_idx[3:0]});

    genvar g;
    generate
        for (g = 0; g < 4; g = g + 1) begin : GEN_BANKS
            bram_bank #(.DATA_W(IN_W), .ADDR_W(ADDR_W)) u_a_bank (
                .clk (clk),
                .wr_en(ext_wr_en && (wr_bank == g[1:0])),
                .wr_addr (ext_wr_addr),
                .wr_data (ext_a_wr_data),
                .rd_en (bank_rd_en && (rd_bank == g[1:0])),
                .rd_addr (bank_rd_addr),
                .rd_data (a_bank_rd[g])
            );

            bram_bank #(.DATA_W(IN_W), .ADDR_W(ADDR_W)) u_b_bank (
                .clk (clk),
                .wr_en (ext_wr_en && (wr_bank == g[1:0])),
                .wr_addr (ext_wr_addr),
                .wr_data (ext_b_wr_data),
                .rd_en (bank_rd_en && (rd_bank == g[1:0])),
                .rd_addr (bank_rd_addr),
                .rd_data (b_bank_rd[g])
            );
        end
    endgenerate

    genvar i;
    generate
        for (i = 0; i < 16; i = i + 1) begin : GEN_PACK
            assign a_tile_flat[i*IN_W +: IN_W] = a_tile_buf[i];
            assign b_tile_flat[i*IN_W +: IN_W] = b_tile_buf[i];
        end
    endgenerate

    cont #(.ADDR_W(ADDR_W)) u_cont (
        .clk (clk),
        .rst_n (rst_n),
        .start (start),
        .run_en (run_en),
        .bank_ready (bank_ready),
        .tile_load_done (tile_ready_for_mac),
        .y_valid (y_valid),
        .out_wb_done (out_wb_done),
        .tile_stride (tile_stride),
        .max_addr (max_addr),
        .rd_bank (rd_bank),
        .wr_bank (wr_bank),
        .bank_clear_rd (bank_clear_rd),
        .tile_start (tile_start),
        .tile_end (tile_end),
        .tile_load_en (tile_load_en),
        .tile_start_pulse (tile_start_pulse),
        .mac_en (mac_en),
        .out_wb_start (out_wb_start),
        .done (done)
    );

    systolic_4x4 #(.IN_W(IN_W), .ACC_W(ACC_W)) u_sys (
        .clk (clk),
        .rst_n (rst_n),
        .tile_start (tile_ready_for_mac),
        .mac_en (mac_en),
        .a_tile_flat (a_tile_flat),
        .b_tile_flat (b_tile_flat),
        .bias_tile_flat (bias_tile_flat),
        .y_tile_flat (y_tile_flat),
        .y_valid (y_valid),
        .busy (mac_busy)
    );

    act_lut_wb #(
        .ACC_W (ACC_W),
        .OUT_W (IN_W),
        .BUCKET_BITS (5)
    ) u_act_lut_wb (
        .clk (clk),
        .rst_n (rst_n),
        .in_valid (lut_in_valid),
        .acc_in (lut_acc_in),
        .shift_q (shift_q),
        .act_mode (act_mode),
        .out_valid (lut_out_valid),
        .y_out (lut_y_out)
    );

    integer idx, b_i;
    reg push_addr_en;
    reg [ADDR_W-1:0] push_addr_val;
    reg pop_addr_en;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            bank_ready <= 4'b0000;
            loading_tile  <= 1'b0;
            load_idx <= 5'd0;
            rd_pipe_valid <= 1'b0;
            rd_pipe_idx <= 4'd0;
            rd_pipe_bank <= 2'd0;
            tile_ready_for_mac <= 1'b0;
            y_ram_we <= 1'b0;
            y_ram_addr <= {ADDR_W{1'b0}};
            y_ram_data <= {ACC_W{1'b0}};
            y_latched <= {(16*ACC_W){1'b0}};
            wb_src_vec <= {(16*ACC_W){1'b0}};
            wb_tile_start <= {ADDR_W{1'b0}};
            wb_idx <= 5'd0;
            wb_active <= 1'b0;
            wb_drain_wait <= 1'b0;
            out_wb_done <= 1'b0;
            lut_in_valid <= 1'b0;
            lut_acc_in <= {ACC_W{1'b0}};
            lut_words_sent <= 5'd0;
            lut_words_done <= 5'd0;
            addr_wr_ptr <= 5'd0;
            addr_rd_ptr <= 5'd0;
            addr_fifo_cnt <= 5'd0;
            for (idx = 0; idx < 16; idx = idx + 1) begin
                a_tile_buf[idx] <= {IN_W{1'b0}};
                b_tile_buf[idx] <= {IN_W{1'b0}};
                wb_addr_fifo[idx] <= {ADDR_W{1'b0}};
            end
        end else begin
            tile_ready_for_mac <= 1'b0;
            y_ram_we <= 1'b0;
            out_wb_done <= 1'b0;
            lut_in_valid <= 1'b0;
            push_addr_en = 1'b0;
            push_addr_val = {ADDR_W{1'b0}};
            pop_addr_en = 1'b0;

            for (b_i = 0; b_i < 4; b_i = b_i + 1) begin
                if (ext_mark_bank_ready && (wr_bank == b_i[1:0]))
                    bank_ready[b_i] <= 1'b1;
                else if (bank_clear_rd[b_i] && !loading_tile && !tile_load_en)
                    bank_ready[b_i] <= 1'b0;
            end

            if (rd_pipe_valid) begin
                a_tile_buf[rd_pipe_idx] <= a_bank_rd[rd_pipe_bank];
                b_tile_buf[rd_pipe_idx] <= b_bank_rd[rd_pipe_bank];
            end
            rd_pipe_valid <= 1'b0;

            if (tile_load_en && !loading_tile) begin
                loading_tile <= 1'b1;
                load_idx <= 5'd1;
                rd_pipe_valid <= 1'b1;
                rd_pipe_idx <= 4'd0;
                rd_pipe_bank <= rd_bank;
            end else if (loading_tile) begin
                if (load_idx < 5'd16) begin
                    rd_pipe_valid <= 1'b1;
                    rd_pipe_idx <= load_idx[3:0];
                    rd_pipe_bank <= rd_bank;
                    load_idx <= load_idx + 5'd1;
                end else begin
                    loading_tile <= 1'b0;
                    load_idx <= 5'd0;
                    tile_ready_for_mac <= 1'b1;
                end
            end

            if (y_valid) begin
                y_latched <= y_tile_flat;
            end

            if (out_wb_start && !wb_active && !wb_drain_wait) begin
                wb_src_vec <= wb_init_vec;
                wb_tile_start <= tile_start;
                wb_active <= 1'b1;
                wb_idx <= 5'd1;
                lut_in_valid <= 1'b1;
                lut_acc_in <= wb_init_vec[0 +: ACC_W];
                lut_words_sent <= 5'd1;
                lut_words_done <= 5'd0;
                addr_wr_ptr <= 5'd0;
                addr_rd_ptr <= 5'd0;
                addr_fifo_cnt <= 5'd0;
                push_addr_en = 1'b1;
                push_addr_val = tile_start;
            end else if (wb_active) begin
                if (lut_words_sent < 5'd16) begin
                    lut_in_valid <= 1'b1;
                    lut_acc_in <= wb_src_vec[wb_idx[3:0]*ACC_W +: ACC_W];
                    lut_words_sent <= lut_words_sent + 5'd1;
                    wb_idx <= wb_idx + 5'd1;
                    push_addr_en = 1'b1;
                    push_addr_val = wb_tile_start + {{(ADDR_W-4){1'b0}}, wb_idx[3:0]};
                end else begin
                    wb_active <= 1'b0;
                    wb_drain_wait <= 1'b1;
                end
            end

            if (lut_out_valid) begin
                y_ram_we <= 1'b1;
                y_ram_addr <= (addr_fifo_cnt != 5'd0) ? wb_addr_fifo[addr_rd_ptr[3:0]] : {ADDR_W{1'b0}};
                y_ram_data <= {{(ACC_W-IN_W){lut_y_out[IN_W-1]}}, lut_y_out};
                pop_addr_en = (addr_fifo_cnt != 5'd0);

                if (lut_words_done == 5'd15) begin
                    out_wb_done <= 1'b1;
                    wb_drain_wait <= 1'b0;
                    lut_words_done <= 5'd0;
                end else begin
                    lut_words_done <= lut_words_done + 5'd1;
                end
            end

            if (push_addr_en && (addr_fifo_cnt < 5'd16)) begin
                wb_addr_fifo[addr_wr_ptr[3:0]] <= push_addr_val;
                addr_wr_ptr <= addr_wr_ptr + 5'd1;
            end
            if (pop_addr_en) begin
                addr_rd_ptr <= addr_rd_ptr + 5'd1;
            end
            case ({push_addr_en && (addr_fifo_cnt < 5'd16), pop_addr_en})
                2'b10: addr_fifo_cnt <= addr_fifo_cnt + 5'd1;
                2'b01: addr_fifo_cnt <= addr_fifo_cnt - 5'd1;
                default: ;
            endcase
        end
    end

endmodule
