`timescale 1ns/1ps

module cont_tb;
    localparam integer BANK_W = 2;
    localparam integer K_CYCLES = 6;
    localparam integer NUM_TILES = 4;

    reg clk;
    reg rst_n;
    reg start;
    reg [BANK_W-1:0] bank_sel;

    wire busy;
    wire mac_en;
    wire save;
    wire frame_done;
    wire [BANK_W-1:0] active_bank;
    wire [1:0] tile_idx;
    wire [1:0] state;

    cont #(
        .BANK_W(BANK_W),
        .K_CYCLES(K_CYCLES),
        .NUM_TILES(NUM_TILES)
    ) dut (
        .clk(clk),
        .rst_n(rst_n),
        .start(start),
        .bank_sel(bank_sel),
        .busy(busy),
        .mac_en(mac_en),
        .save(save),
        .frame_done(frame_done),
        .active_bank(active_bank),
        .tile_idx(tile_idx),
        .state(state)
    );

    initial begin
        clk = 1'b0;
        forever #5 clk = ~clk;
    end

    initial begin
        $dumpfile("cont_tb.vcd");
        $dumpvars(0, cont_tb);

        rst_n = 1'b0;
        start = 1'b0;
        bank_sel = 2'd0;

        repeat (2) @(posedge clk);
        rst_n = 1'b1;
        @(posedge clk);

        bank_sel = 2'd0;
        start = 1'b1;
        @(posedge clk);
        start = 1'b0;

        wait (frame_done == 1'b1);
        $display("[%0t] Frame 1 done (bank=%0d)", $time, active_bank);
        @(posedge clk);

        bank_sel = 2'd2;
        start = 1'b1;
        @(posedge clk);
        start = 1'b0;

        wait (frame_done == 1'b1);
        $display("[%0t] Frame 2 done (bank=%0d)", $time, active_bank);
        @(posedge clk);

        $finish;
    end

endmodule
