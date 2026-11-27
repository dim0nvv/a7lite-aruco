`timescale 1ns/1ps
// One 4-bit nibble per RXC cycle at 100 Mb/s. At this speed RGMII repeats
// data on both edges; control is DV at rise and DV xor ER at fall.
module rgmii_100_unpack(
    input wire clk, rst,
    input wire [3:0] nibble,
    input wire dv, er,
    input wire fifo_ready,
    output reg [9:0] token,
    output reg token_valid,
    output reg overflow
);
    reg half, was_dv, drop, pending_end, bad;
    reg [3:0] low;
    always @(posedge clk) begin
        if (rst) begin
            half<=0; was_dv<=0; drop<=0; pending_end<=0; bad<=0; low<=0;
            token<=0; token_valid<=0; overflow<=0;
        end else begin
            token_valid<=0; was_dv<=dv;
            if (pending_end) begin
                if (fifo_ready) begin token<=10'b1100000000; token_valid<=1; pending_end<=0; end
                if (dv) drop<=1;
            end
            if (dv) begin
                bad<=bad|er;
                if (!half) begin low<=nibble; half<=1; end
                else begin
                    half<=0;
                    if (!drop && !pending_end) begin
                        if (fifo_ready) begin token<={1'b0,bad|er,nibble,low}; token_valid<=1; end
                        else begin overflow<=1; drop<=1; end
                    end
                end
            end else begin
                half<=0;
                if (was_dv) begin
                    if (fifo_ready && !pending_end) begin
                        token<={1'b1,bad|drop|half,8'b0}; token_valid<=1;
                    end else begin pending_end<=1; overflow<=1; end
                    drop<=0; bad<=0;
                end
            end
        end
    end
endmodule

module rgmii_100_rx(
    input wire clk, rst, link_up,
    input wire rgmii_rxc, rgmii_rxctl,
    input wire [3:0] rgmii_rxd,
    output wire [9:0] token,
    output wire valid,
    input wire ready,
    output wire locked,
    output wire overflow
);
    wire rx_input, rx_clock, fb, fb_buf, clk_shift;
    IBUF rx_clock_input(.I(rgmii_rxc),.O(rx_input));
    // Sample 10 ns after both PHY launch edges. Works with either 0 or 2 ns
    // PHY internal RX delay at 100 Mb/s; no vendor-specific delay registers.
    MMCME2_BASE #(.CLKIN1_PERIOD(40.0),.CLKFBOUT_MULT_F(40.0),
        .DIVCLK_DIVIDE(1),.CLKOUT0_DIVIDE_F(40.0),.CLKOUT0_PHASE(90.0)) rx_mmcm(
        .CLKIN1(rx_input),.CLKFBIN(fb_buf),.CLKFBOUT(fb),.CLKOUT0(clk_shift),
        .LOCKED(locked),.PWRDWN(1'b0),.RST(rst || !link_up));
    BUFG rx_feedback(.I(fb),.O(fb_buf));
    BUFG rx_clock_buf(.I(clk_shift),.O(rx_clock));
    wire [4:0] rise, fall;
    wire [4:0] pins={rgmii_rxctl,rgmii_rxd};
    for (genvar i=0;i<5;i=i+1) begin: input_ddr
        IDDR #(.DDR_CLK_EDGE("SAME_EDGE_PIPELINED"),.SRTYPE("SYNC")) ddr(
            .C(rx_clock),.CE(1'b1),.D(pins[i]),.R(1'b0),.S(1'b0),.Q1(rise[i]),.Q2(fall[i]));
    end
    (* ASYNC_REG="TRUE" *) reg [2:0] reset_pipe=3'b111;
    always @(posedge rx_clock or negedge locked)
        if (!locked) reset_pipe<=3'b111;
        else reset_pipe<={reset_pipe[1:0],1'b0};
    wire fifo_full, fifo_empty, wr_busy, rd_busy, almost_full;
    wire [9:0] write_token;
    wire write_valid, rx_overflow;
    rgmii_100_unpack unpack(.clk(rx_clock),.rst(reset_pipe[2] || wr_busy),
        .nibble(rise[3:0]),.dv(rise[4]),.er(rise[4]^fall[4]),
        .fifo_ready(!almost_full && !wr_busy),.token(write_token),
        .token_valid(write_valid),.overflow(rx_overflow));
    xpm_fifo_async #(.FIFO_MEMORY_TYPE("block"),.FIFO_WRITE_DEPTH(8192),
        .WRITE_DATA_WIDTH(10),.READ_DATA_WIDTH(10),.READ_MODE("fwft"),
        .FIFO_READ_LATENCY(0),.CDC_SYNC_STAGES(2),.USE_ADV_FEATURES("0002"),
        .PROG_FULL_THRESH(8180),.WR_DATA_COUNT_WIDTH(14),.RD_DATA_COUNT_WIDTH(14)) rx_fifo(
        .rst(!locked),.wr_clk(rx_clock),.rd_clk(clk),.din(write_token),
        .wr_en(write_valid && !wr_busy),.full(fifo_full),.prog_full(almost_full),
        .wr_rst_busy(wr_busy),.rd_rst_busy(rd_busy),.dout(token),.empty(fifo_empty),
        .rd_en(ready && valid),.sleep(1'b0),.injectsbiterr(1'b0),.injectdbiterr(1'b0));
    assign valid=!fifo_empty && !rd_busy;
    (* ASYNC_REG="TRUE" *) reg overflow_meta=0, overflow_sync=0;
    always @(posedge clk) begin
        if (rst) begin overflow_meta<=0; overflow_sync<=0; end
        else begin overflow_meta<=rx_overflow; overflow_sync<=overflow_meta; end
    end
    assign overflow=overflow_sync;
endmodule
