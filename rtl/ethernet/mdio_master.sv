`timescale 1ns/1ps
module mdio_master #(parameter integer HALF_CYCLES=25)(
    input wire clk, rst, start, read_op,
    input wire [4:0] phy_addr, reg_addr,
    input wire [15:0] write_data,
    input wire mdio_in,
    output wire mdio_low,
    output reg mdc, busy, done, ack,
    output reg [15:0] read_data
);
    reg [63:0] bits_out;
    reg [5:0] bit_index;
    reg reading;
    reg [$clog2(HALF_CYCLES+1)-1:0] count;
    (* ASYNC_REG="TRUE" *) reg mdio_meta, mdio_sync;
    assign mdio_low=busy && !(reading && bit_index>=46) && !bits_out[63];
    always @(posedge clk) begin
        if (rst) begin mdio_meta<=1; mdio_sync<=1; end
        else begin mdio_meta<=mdio_in; mdio_sync<=mdio_meta; end
        if (rst) begin
            mdc<=0; busy<=0; done<=0; ack<=0; read_data<=0;
            bits_out<='1; bit_index<=0; count<=0; reading<=0;
        end else begin
            done<=0;
            if (!busy) begin
                mdc<=0;
                if (start) begin
                    bits_out<={32'hffffffff,2'b01,(read_op ? 2'b10 : 2'b01),phy_addr,reg_addr,2'b10,write_data};
                    reading<=read_op; busy<=1; bit_index<=0; count<=0; ack<=0; read_data<=0;
                end
            end else if (count==HALF_CYCLES-1) begin
                count<=0; mdc<=!mdc;
                if (!mdc) begin
                    if (reading && bit_index==47) ack<=!mdio_sync;
                    if (reading && bit_index>=48) read_data<={read_data[14:0],mdio_sync};
                end else begin
                    bits_out<={bits_out[62:0],1'b1};
                    if (bit_index==63) begin busy<=0; done<=1; end
                    else bit_index<=bit_index+1'b1;
                end
            end else count<=count+1'b1;
        end
    end
endmodule

module phy_100_config #(
    parameter integer RESET_CYCLES=500000, SETTLE_CYCLES=5000000,
    parameter integer POLL_CYCLES=5000000
)(
    input wire clk, rst, mdio_in,
    output wire mdio_low, mdc,
    output reg phy_reset_n, configured, link_up,
    output reg [4:0] phy_address,
    output reg [31:0] phy_id
);
    reg [31:0] timer;
    reg [3:0] step;
    reg waiting, start;
    wire busy, done, ack;
    wire [15:0] read_data;
    reg read_op;
    reg [4:0] reg_addr;
    reg [15:0] write_data;
    mdio_master bus(.clk(clk),.rst(rst),.start(start),.read_op(read_op),
        .phy_addr(phy_address),.reg_addr(reg_addr),.write_data(write_data),
        .mdio_in(mdio_in),.mdio_low(mdio_low),.mdc(mdc),.busy(busy),
        .done(done),.ack(ack),.read_data(read_data));
    always @* begin
        read_op=1; reg_addr=2; write_data=0;
        case(step)
            2: reg_addr=2;
            3: reg_addr=3;
            4: begin read_op=0; reg_addr=9; write_data=0; end // no 1000BASE-T advertisement
            5: begin read_op=0; reg_addr=4; write_data=16'h0101; end // 100 full duplex only
            6: begin read_op=0; reg_addr=0; write_data=16'h1200; end // AN enable + restart
            7: reg_addr=4;
            8: reg_addr=9;
            9: reg_addr=1;
            default: reg_addr=2;
        endcase
    end
    always @(posedge clk) begin
        if (rst) begin
            timer<=0; step<=0; phy_reset_n<=0; configured<=0; link_up<=0;
            phy_address<=1; phy_id<=0; waiting<=0; start<=0;
        end else begin
            start<=0;
            if (step==0) begin
                if (timer==RESET_CYCLES-1) begin timer<=0; phy_reset_n<=1; step<=1; end
                else timer<=timer+1'b1;
            end else if (step==1) begin
                if (timer==SETTLE_CYCLES-1) begin timer<=0; step<=2; end
                else timer<=timer+1'b1;
            end else if (timer!=0) timer<=timer-1'b1;
            else if (!waiting && !busy) begin start<=1; waiting<=1; end
            else if (done) begin
                waiting<=0;
                case(step)
                    2: if (ack && read_data==16'h001c) begin phy_id[31:16]<=read_data; step<=3; end
                       else begin phy_address<=(phy_address==7) ? 1 : phy_address+1'b1; timer<=POLL_CYCLES; end
                    3: if (ack) begin phy_id[15:0]<=read_data; step<=4; end else step<=2;
                    4,5,6: step<=step+1'b1;
                    7: if (ack && (read_data & 16'h01ff)==16'h0101) step<=8;
                       else begin step<=4; timer<=POLL_CYCLES; end
                    8: if (ack && (read_data & 16'h0300)==0) begin step<=9; configured<=1; end
                       else begin step<=4; timer<=POLL_CYCLES; end
                    9: begin link_up<=ack && read_data[2] && read_data[5]; timer<=POLL_CYCLES; end
                    default: step<=0;
                endcase
            end
        end
    end
endmodule
