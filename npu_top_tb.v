`timescale 1ns/1ps

module npu_top_tb;
    localparam integer IN_W = 8;
    localparam integer ACC_W = 32;
    localparam integer ADDR_W = 8;
    localparam integer BUCKET_BITS = 5;
    localparam integer DRAIN_AFTER_TILES = 14;
    localparam integer MAX_LOG_TILES = 64;

    reg clk;
    reg rst_n;
    reg start;
    reg run_en;       

    reg [1:0] act_mode;        
    reg [4:0] shift_q;        

    reg ext_wr_en;
    reg [ADDR_W-1:0] ext_wr_addr;
    reg [IN_W-1:0] ext_a_wr_data;
    reg [IN_W-1:0] ext_b_wr_data;
    reg ext_mark_bank_ready;

    reg [ADDR_W-1:0] tile_stride;
    reg [ADDR_W-1:0] max_addr;
    reg [16*ACC_W-1:0] bias_tile_flat;

    wire y_ram_we;
    wire [ADDR_W-1:0] y_ram_addr;
    wire [ACC_W-1:0] y_ram_data;

    wire [1:0] rd_bank;
    wire [1:0] wr_bank;
    wire [3:0] bank_ready_out;
    wire [ADDR_W-1:0] tile_start_out;
    wire [ADDR_W-1:0] tile_end_out;
    wire done;

    reg signed [ACC_W-1:0] y_ram [0:255];
    reg signed [ACC_W-1:0] cur_wb_buf [0:15];
    integer cur_wb_cnt;
    reg signed [ACC_W-1:0] tile_cap_y [0:MAX_LOG_TILES-1][0:15];

    reg signed [IN_W-1:0] ref_a_bank [0:3][0:255];
    reg signed [IN_W-1:0] ref_b_bank [0:3][0:255];
    reg signed [IN_W-1:0] tile_ref_a [0:MAX_LOG_TILES-1][0:15];
    reg signed [IN_W-1:0] tile_ref_b [0:MAX_LOG_TILES-1][0:15];
    reg [1:0] tile_ref_bank [0:MAX_LOG_TILES-1];
    reg [ADDR_W-1:0] tile_ref_start [0:MAX_LOG_TILES-1];
    integer snap_tile_idx;

    reg signed [IN_W-1:0]  tb_lut_mem [0:(1<<BUCKET_BITS)-1];
    integer checked_tiles;
    integer total_errors;
    reg stop_producer;

    npu_top #(
        .IN_W(IN_W),
        .ACC_W(ACC_W),
        .ADDR_W(ADDR_W)
    ) dut (
        .clk(clk),
        .rst_n(rst_n),
        .start(start),
        .run_en(run_en),
        .act_mode(act_mode),
        .shift_q(shift_q),
        .ext_wr_en(ext_wr_en),
        .ext_wr_addr(ext_wr_addr),
        .ext_a_wr_data(ext_a_wr_data),
        .ext_b_wr_data(ext_b_wr_data),
        .ext_mark_bank_ready(ext_mark_bank_ready),
        .tile_stride(tile_stride),
        .max_addr(max_addr),
        .bias_tile_flat(bias_tile_flat),
        .y_ram_we(y_ram_we),
        .y_ram_addr(y_ram_addr),
        .y_ram_data(y_ram_data),
        .rd_bank(rd_bank),
        .wr_bank(wr_bank),
        .bank_ready_out(bank_ready_out),
        .tile_start_out(tile_start_out),
        .tile_end_out(tile_end_out),
        .done(done)
    );

    initial begin
        clk = 1'b0;
        forever #5 clk = ~clk;
    end

    integer s_i;
    always @(posedge clk) begin
        if (!rst_n) begin
            snap_tile_idx <= 0;
        end else if (dut.tile_ready_for_mac && (snap_tile_idx < MAX_LOG_TILES)) begin
            tile_ref_bank[snap_tile_idx] <= rd_bank;
            tile_ref_start[snap_tile_idx] <= tile_start_out;
            for (s_i = 0; s_i < 16; s_i = s_i + 1) begin
                tile_ref_a[snap_tile_idx][s_i] <= ref_a_bank[rd_bank][tile_start_out + s_i];
                tile_ref_b[snap_tile_idx][s_i] <= ref_b_bank[rd_bank][tile_start_out + s_i];
            end
            snap_tile_idx <= snap_tile_idx + 1;
        end
    end

    reg wb_burst_pending;
    reg [1:0] wb_snap_bank;
    reg [ADDR_W-1:0] wb_snap_start;
    integer wb_capture_idx;

    always @(posedge clk) begin
        if (!rst_n) begin
            cur_wb_cnt <= 0;
            wb_capture_idx <= 0;
            wb_burst_pending <= 1'b0;
        end else begin
            if (dut.out_wb_start && !dut.wb_active && !dut.wb_drain_wait) begin
                wb_capture_idx <= 0;
            end

            if (y_ram_we) begin
                y_ram[y_ram_addr] <= $signed(y_ram_data);
                if (wb_capture_idx < 16) begin
                    cur_wb_buf[wb_capture_idx] <= $signed(y_ram_data);
                    wb_capture_idx <= wb_capture_idx + 1;
                end
            end

            if (dut.out_wb_done) begin
                wb_snap_bank <= rd_bank;
                wb_snap_start <= tile_start_out;
                wb_burst_pending <= 1'b1;
            end
        end
    end

    function signed [ACC_W-1:0] expected_act_word;
        input signed [ACC_W-1:0] acc_in;
        input [4:0] sh;
        input [1:0] mode;
        reg signed [ACC_W-1:0] shifted;
        reg signed [IN_W-1:0] q_val;
        integer b_idx_i;
        integer lut_addr_i;
        reg signed [IN_W-1:0] act_out;
        begin
            shifted = acc_in >>> sh;
            if (shifted > 32'sd127)
                q_val = 8'sd127;
            else if (shifted < -32'sd128)
                q_val = -8'sd128;
            else
                q_val = shifted[IN_W-1:0];

            b_idx_i = $signed(q_val) >>> 3;
            if (b_idx_i > 15)
                b_idx_i = 15;
            else if (b_idx_i < -16)
                b_idx_i = -16;

            lut_addr_i = b_idx_i + 16;

            case (mode)
                2'd0:act_out = q_val;
                2'd1:act_out = (q_val < 0) ? 8'sd0 : q_val;
                2'd2:act_out = (q_val < 0) ? ($signed(q_val) >>> 3) : q_val;
                2'd3:act_out = tb_lut_mem[lut_addr_i];
                default: act_out = q_val;
            endcase

            expected_act_word = {{(ACC_W-IN_W){act_out[IN_W-1]}}, act_out};
        end
    endfunction

    task automatic load_rotary_bank;
        input [1:0] bank_id;
        input integer seed;
        integer addr;
        reg signed [IN_W-1:0] a_val;
        reg signed [IN_W-1:0] b_val;
        begin
            while (!stop_producer && (bank_ready_out[bank_id] !== 1'b0)) begin
                @(posedge clk);
            end
            if (!stop_producer) begin
                for (addr = 0; addr < 32; addr = addr + 1) begin
                    a_val = ((addr + seed * 3) % 7) - 2;
                    b_val = ((addr * 2 + seed) % 5) - 1;
                    ref_a_bank[bank_id][addr] = a_val;
                    ref_b_bank[bank_id][addr] = b_val;

                    @(negedge clk);
                    ext_wr_en = 1'b1;
                    ext_wr_addr = addr[ADDR_W-1:0];
                    ext_a_wr_data = a_val;
                    ext_b_wr_data = b_val;
                    ext_mark_bank_ready = 1'b0;
                end
                @(negedge clk);
                ext_wr_en = 1'b0;
                ext_mark_bank_ready = 1'b1;
                @(negedge clk);
                ext_mark_bank_ready = 1'b0;
            end
        end
    endtask

    task automatic check_tile_matmul;
        input integer tile_id;
        input [1:0] bank_id;
        input [ADDR_W-1:0] t_start;
        integer r, c, k, idx;
        reg signed [ACC_W-1:0] expected;
        reg signed [ACC_W-1:0] bias_val;
        reg signed [ACC_W-1:0] got_val;
        integer errors;
        begin
            errors = 0;
            for (r = 0; r < 4; r = r + 1) begin
                for (c = 0; c < 4; c = c + 1) begin
                    idx = r * 4 + c;
                    bias_val = bias_tile_flat[idx*ACC_W +: ACC_W];
                    expected = bias_val;
                    for (k = 0; k < 4; k = k + 1) begin
                        expected = expected +
                            (tile_ref_a[tile_id][r*4 + k] * tile_ref_b[tile_id][k*4 + c]);
                    end

                    got_val = tile_cap_y[tile_id][idx];

                    if (got_val !== expected) begin
                        $display("MISMATCH tile=%0d bank=%0d addr=0x%02h got=%0d exp=%0d (captured_words=%0d)",
                                 tile_id, bank_id, t_start + idx, got_val, expected, cur_wb_cnt);
                        errors = errors + 1;
                    end
                end
            end
            total_errors = total_errors + errors;
            if (errors == 0) begin
                $display("[PASS] tile=%0d bank=%0d tile_start=0x%02h (16/16 Y entries match)",
                         tile_id, bank_id, t_start);
            end
        end
    endtask

    task automatic run_act_mode_check;
        input [1:0] mode;
        input [4:0] sh;
        input [8*16-1:0] mode_name;
        integer w;
        reg signed [ACC_W-1:0] raw_acc;
        reg signed [ACC_W-1:0] exp_y;
        reg signed [ACC_W-1:0] got_y;
        integer mode_errs;
        begin
            mode_errs = 0;
            @(negedge clk);
            act_mode = mode;
            shift_q  = sh;
            @(posedge clk);

            for (w = 0; w < 16; w = w + 1) begin
                raw_acc = tile_cap_y[0][w];
                exp_y = expected_act_word(raw_acc, sh, mode);

                @(negedge clk);
                dut.lut_acc_in  = raw_acc;
                dut.lut_in_valid = 1'b1;
                @(posedge clk);
                @(negedge clk);
                dut.lut_in_valid = 1'b0;

                @(posedge clk);
                #1;
                got_y = $signed(dut.y_ram_data);
                if (got_y !== exp_y) begin
                    $display("ACT MISMATCH [%0s] w=%0d raw=%0d got=%0d exp=%0d",
                             mode_name, w, raw_acc, got_y, exp_y);
                    mode_errs = mode_errs + 1;
                end
            end

            total_errors = total_errors + mode_errs;
            if (mode_errs == 0) begin
                $display("[PASS] act_mode=%0d (%0s) shift_q=%0d (16/16 words match)",
                         mode, mode_name, sh);
            end
        end
    endtask

    integer i, j;
    integer seed_cnt;
    integer watchdog;
    reg run_started;
    reg drain_requested;

    initial begin
        $dumpfile("npu_top_tb.vcd");
        $dumpvars(0, npu_top_tb);

        tb_lut_mem[0] = -8'sd128; tb_lut_mem[1] = -8'sd127; tb_lut_mem[2] = -8'sd126; tb_lut_mem[3] = -8'sd124;
        tb_lut_mem[4] = -8'sd120; tb_lut_mem[5] = -8'sd114; tb_lut_mem[6] = -8'sd105; tb_lut_mem[7] = -8'sd93;
        tb_lut_mem[8] = -8'sd78; tb_lut_mem[9] = -8'sd62; tb_lut_mem[10] = -8'sd45; tb_lut_mem[11] = -8'sd29;
        tb_lut_mem[12] = -8'sd16; tb_lut_mem[13] = -8'sd7; tb_lut_mem[14] = -8'sd2; tb_lut_mem[15] = 8'sd0;
        tb_lut_mem[16] = 8'sd0; tb_lut_mem[17] = 8'sd3; tb_lut_mem[18] = 8'sd9; tb_lut_mem[19] = 8'sd18;
        tb_lut_mem[20] = 8'sd30; tb_lut_mem[21] = 8'sd45; tb_lut_mem[22] = 8'sd62; tb_lut_mem[23] = 8'sd79;
        tb_lut_mem[24] = 8'sd95; tb_lut_mem[25] = 8'sd108; tb_lut_mem[26] = 8'sd117; tb_lut_mem[27] = 8'sd123;
        tb_lut_mem[28] = 8'sd126; tb_lut_mem[29] = 8'sd127; tb_lut_mem[30] = 8'sd127; tb_lut_mem[31] = 8'sd127;

        rst_n = 1'b0;
        start = 1'b0;
        run_en = 1'b1;
        act_mode = 2'd0;
        shift_q = 5'd0;
        run_started = 1'b0;
        drain_requested = 1'b0;
        stop_producer = 1'b0;
        checked_tiles = 0;
        total_errors  = 0;
        cur_wb_cnt = 0;
        ext_wr_en = 1'b0;
        ext_wr_addr = {ADDR_W{1'b0}};
        ext_a_wr_data = {IN_W{1'b0}};
        ext_b_wr_data = {IN_W{1'b0}};
        ext_mark_bank_ready = 1'b0;
        tile_stride = 8'h10;
        max_addr = 8'h20;
        bias_tile_flat = {(16*ACC_W){1'b0}};

        for (i = 0; i < 256; i = i + 1) begin
            y_ram[i] = {ACC_W{1'b0}};
        end
        for (i = 0; i < MAX_LOG_TILES; i = i + 1) begin
            for (j = 0; j < 16; j = j + 1) begin
                tile_cap_y[i][j] = {ACC_W{1'b0}};
                tile_ref_a[i][j] = {IN_W{1'b0}};
                tile_ref_b[i][j] = {IN_W{1'b0}};
            end
        end
        bias_tile_flat[0 +: ACC_W] = 32'sd5;

        repeat (3) @(posedge clk);
        rst_n = 1'b1;
        @(posedge clk);

        load_rotary_bank(2'd0, 1);

        @(negedge clk);
        start = 1'b1;
        @(negedge clk);
        start = 1'b0;
        run_started = 1'b1;
        
        watchdog = 0;
        while (!done && watchdog < 100000) begin
            @(posedge clk);
            if (wb_burst_pending) begin
                #1; 
                cur_wb_cnt = wb_capture_idx;
                if (checked_tiles < MAX_LOG_TILES) begin
                    for (j = 0; j < 16; j = j + 1) begin
                        tile_cap_y[checked_tiles][j] = cur_wb_buf[j];
                    end
                end
                wb_burst_pending = 1'b0;

                check_tile_matmul(checked_tiles, wb_snap_bank, wb_snap_start);
                checked_tiles = checked_tiles + 1;

                if (!drain_requested && checked_tiles >= DRAIN_AFTER_TILES) begin
                    @(negedge clk);
                    run_en = 1'b0;
                    drain_requested = 1'b1;
                    stop_producer = 1'b1;
                    $display("[%0t] Asserted run_en=0 after %0d tiles; waiting for drain",
                             $time, checked_tiles);
                end
            end
            watchdog = watchdog + 1;
        end

        if (!done) begin
            $fatal(1, "TIMEOUT waiting for drain-stop done after %0d tiles", checked_tiles);
        end

        run_act_mode_check(2'd1, 5'd0, "relu");
        run_act_mode_check(2'd2, 5'd1, "leaky_relu_s1");
        run_act_mode_check(2'd3, 5'd0, "bucket_lut_s0");
        run_act_mode_check(2'd3, 5'd2, "bucket_lut_s2");

        if (total_errors == 0) begin
            $display("[%0t] DRAIN-STOP + ACT PASS: %0d tiles verified with 0 errors.",
                     $time, checked_tiles);
        end else begin
            $fatal(1, "DRAIN-STOP + ACT FAIL: %0d total mismatches.", total_errors);
        end
        $finish;
    end

    initial begin : PRODUCER_LOOP
        reg [1:0] cur_bank;
        seed_cnt = 2;
        wait (run_started == 1'b1);
        while (!stop_producer && run_en) begin
            @(posedge clk);
            if (!stop_producer && run_en && (bank_ready_out[wr_bank] === 1'b0)) begin
                cur_bank = wr_bank;
                load_rotary_bank(cur_bank, seed_cnt);
                seed_cnt = seed_cnt + 1;
            end
        end
    end

endmodule
