`timescale 1ns/1ps

module bram_bank #(
    parameter integer DATA_W = 8,
    parameter integer ADDR_W = 8
)(
    input  wire clk,
    input  wire wr_en,
    input  wire [ADDR_W-1:0] wr_addr,
    input  wire [DATA_W-1:0] wr_data,
    input  wire rd_en,
    input  wire [ADDR_W-1:0] rd_addr,
    output reg [DATA_W-1:0] rd_data
);

    localparam integer DEPTH = (1 << ADDR_W);

    (* ram_style = "block" *) reg [DATA_W-1:0] mem [0:DEPTH-1];

    always @(posedge clk) begin
        if (wr_en) begin
            mem[wr_addr] <= wr_data;
        end
    end

    always @(posedge clk) begin
        if (rd_en) begin
            rd_data <= mem[rd_addr];
        end
    end

endmodule
