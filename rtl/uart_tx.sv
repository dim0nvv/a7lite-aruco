`timescale 1ns/1ps
module uart_tx #(
    parameter integer CLKS_PER_BIT = 434
) (
    input logic clk, rst,
    input logic [7:0] data,
    input logic valid,
    output logic ready,
    output wire tx
);
    localparam integer CW = $clog2(CLKS_PER_BIT + 1);
    logic [CW-1:0] count;
    logic [9:0] shift;
    logic [3:0] bits_left;
    assign ready = (bits_left == 0);
    assign tx = ready ? 1'b1 : shift[0];
    always_ff @(posedge clk) begin
        if (rst) begin count <= 0; shift <= '1; bits_left <= 0; end
        else if (ready) begin
            if (valid) begin
                shift <= {1'b1, data, 1'b0};
                bits_left <= 10; count <= CLKS_PER_BIT-1;
            end
        end else if (count != 0) count <= count - 1'b1;
        else begin
            shift <= {1'b1, shift[9:1]};
            bits_left <= bits_left - 1'b1;
            count <= CLKS_PER_BIT-1;
        end
    end
endmodule
