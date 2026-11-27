`timescale 1ns/1ps
module uart_rx #(
    parameter integer CLKS_PER_BIT = 434
) (
    input  logic clk, rst, rx,
    output logic [7:0] data,
    output logic valid, framing_error
);
    (* ASYNC_REG = "TRUE" *) logic rx_meta = 1'b1;
    (* ASYNC_REG = "TRUE" *) logic rx_sync = 1'b1;
    localparam integer CW = $clog2(CLKS_PER_BIT + 1);
    typedef enum logic [2:0] {IDLE, START, DATA, STOP, RECOVER} state_t;
    state_t state;
    logic [CW-1:0] count;
    logic [2:0] bit_index;
    logic [7:0] shift;

    always_ff @(posedge clk) begin
        if (rst) begin rx_meta <= 1'b1; rx_sync <= 1'b1; end
        else begin rx_meta <= rx; rx_sync <= rx_meta; end
    end
    always_ff @(posedge clk) begin
        if (rst) begin
            state <= IDLE; count <= 0; bit_index <= 0;
            shift <= 0; data <= 0; valid <= 0; framing_error <= 0;
        end else begin
            valid <= 0;
            framing_error <= 0;
            case (state)
                IDLE: if (!rx_sync) begin
                    count <= CLKS_PER_BIT/2 - 1;
                    state <= START;
                end
                START: if (count != 0) count <= count - 1'b1;
                    else if (rx_sync) state <= IDLE; // Reject short low glitch.
                    else begin
                        count <= CLKS_PER_BIT-1; bit_index <= 0; state <= DATA;
                    end
                DATA: if (count != 0) count <= count - 1'b1;
                    else begin
                        shift[bit_index] <= rx_sync;
                        count <= CLKS_PER_BIT-1;
                        if (bit_index == 7) state <= STOP;
                        else bit_index <= bit_index + 1'b1;
                    end
                STOP: if (count != 0) count <= count - 1'b1;
                    else if (rx_sync) begin
                        data <= shift; valid <= 1; state <= IDLE;
                    end else begin framing_error <= 1; state <= RECOVER; end
                RECOVER: if (rx_sync) state <= IDLE;
                default: state <= IDLE;
            endcase
        end
    end
endmodule
