`timescale 1ns/1ps
module a7lite_aruco_top #(parameter integer OUTER_CORNERS = 0) (
 input wire clk_50m, reset_n, uart_rx_i,
 output wire uart_tx_o, led_heartbeat_n, led_frame_n,
 input wire eth_rxc, eth_rxctl,
 input wire [3:0] eth_rxd,
 output wire eth_rst_n, eth_mdc,
 inout wire eth_mdio,
 output wire eth_txc, eth_txctl,
 output wire [3:0] eth_txd
);
 import eth_crc_pkg::*;
 (* ASYNC_REG="TRUE" *) reg [2:0] reset_pipe=3'b111;
 always @(posedge clk_50m or negedge reset_n)
   if (!reset_n) reset_pipe<=3'b111; else reset_pipe<={reset_pipe[1:0],1'b0};
 wire rst=reset_pipe[2];
 wire mdio_low, configured, link_up, locked, overflow;
 wire [4:0] phy_address;
 wire [31:0] phy_id;
 assign eth_mdio=mdio_low ? 1'b0 : 1'bz;
 phy_100_config phy(.clk(clk_50m),.rst(rst),.mdio_in(eth_mdio),.mdio_low(mdio_low),
   .mdc(eth_mdc),.phy_reset_n(eth_rst_n),.configured(configured),.link_up(link_up),
   .phy_address(phy_address),.phy_id(phy_id));
 // Receive-only milestone: idle TX control/data, continuous 25 MHz TX clock.
 reg txclock=0;
 always @(posedge clk_50m) if (rst) txclock<=0; else txclock<=!txclock;
 assign eth_txc=txclock;
 assign eth_txctl=0; assign eth_txd=0;
 wire [9:0] token;
 wire token_valid, token_ready;
 rgmii_100_rx physical(.clk(clk_50m),.rst(rst),.link_up(link_up),
   .rgmii_rxc(eth_rxc),.rgmii_rxctl(eth_rxctl),.rgmii_rxd(eth_rxd),
   .token(token),.valid(token_valid),.ready(token_ready),.locked(locked),.overflow(overflow));
 (* ASYNC_REG="TRUE" *) reg lock_meta=0,lock_sync=0;
 always @(posedge clk_50m) begin lock_meta<=locked; lock_sync<=lock_meta; end
 reg [31:0] session=735;
 reg core_reset=1;
 wire [63:0] ticks, first_tick, last_tick;
 wire [31:0] mac_packets,mac_errors,filtered,app_packets,app_errors,frames_ok,frame_errors;
 wire [31:0] frame_drops,duplicates,conflicts,last_id,last_crc,fps_last,bytes_last,max_assembly;
 wire frame_done,frame_bank;
 wire scan_begin,pixel_we,det_sending,det_busy;
 wire[13:0]pixel_addr;wire[7:0]pixel_data,det_tx_data;
 aruco_frame_rx receiver(.scan_begin(scan_begin),.pixel_we(pixel_we),.pixel_addr(pixel_addr),.pixel_data(pixel_data),.clk(clk_50m),.rst(rst|core_reset),.session(session),
   .data(token[7:0]),.eof(token[9]),.error(token[8]),.valid(token_valid),.ready(token_ready),
   .frame_done(frame_done),.frame_bank(frame_bank),.read_addr(15'b0),.read_data(),
   .ticks(ticks),.first_tick(first_tick),.last_tick(last_tick),.mac_packets(mac_packets),
   .mac_errors(mac_errors),.filtered(filtered),.app_packets(app_packets),.app_errors(app_errors),
   .frames_ok(frames_ok),.frame_errors(frame_errors),.frame_drops(frame_drops),.duplicates(duplicates),
   .conflicts(conflicts),.last_id(last_id),.last_crc(last_crc),.fps_last(fps_last),
   .bytes_last(bytes_last),.max_assembly(max_assembly));
 wire [7:0] rx_data;
 wire rx_valid, rx_error, tx_ready;
 uart_rx urx(.clk(clk_50m),.rst(rst),.rx(uart_rx_i),.data(rx_data),.valid(rx_valid),.framing_error(rx_error));
 reg sending=0;
 reg [6:0] tx_index=0;
 reg [799:0] snapshot;
 reg [31:0] serial_crc;
 wire [31:0] finished_crc=~serial_crc;
 wire [7:0] tx_data=tx_index<100 ? snapshot[799-8*tx_index -: 8] :
   finished_crc[31-8*(tx_index-100) -: 8];
 uart_tx utx(.clk(clk_50m),.rst(rst),.data(sending?tx_data:det_tx_data),.valid(sending|det_sending),.ready(tx_ready),.tx(uart_tx_o));
 reg [2:0] session_bytes;
 aruco_pipeline #(.OUTER_CORNERS(OUTER_CORNERS)) vision(.clk(clk_50m),.rst(rst|core_reset),.scan_begin(scan_begin),
 .pixel_we(pixel_we),.pixel_addr(pixel_addr),.pixel_data(pixel_data),.frame_done(frame_done),
 .session(session),.frame_id(last_id),.frame_crc(last_crc),
 .request(rx_valid&&rx_data==8'h44&&!sending&&session_bytes==0),
 .tx_ready(tx_ready&&!sending),.tx_data(det_tx_data),.sending(det_sending),.detector_busy(det_busy));
 reg [31:0] new_session;
 reg [23:0] command_timeout;
 reg [25:0] heartbeat;
 assign led_heartbeat_n=~heartbeat[25];
 assign led_frame_n=~frames_ok[0];
 always @(posedge clk_50m) begin
   if (rst) begin
     session<=735; core_reset<=1; sending<=0; tx_index<=0; snapshot<=0; serial_crc<='1;
     session_bytes<=0; new_session<=0; command_timeout<=0; heartbeat<=0;
   end else begin
     core_reset<=0; heartbeat<=heartbeat+1'b1;
     if (session_bytes!=0) begin
       if (command_timeout==5000000 || rx_error) session_bytes<=0;
       else command_timeout<=command_timeout+1'b1;
     end
     if (sending && tx_ready) begin
       if (tx_index<100) serial_crc<=crc_byte(serial_crc,tx_data);
       if (tx_index==103) begin sending<=0; tx_index<=0; end
       else tx_index<=tx_index+1'b1;
     end
     if (rx_valid && !sending && !det_sending) begin
       if (session_bytes!=0) begin
         new_session<={new_session[23:0],rx_data}; session_bytes<=session_bytes-1'b1;
         command_timeout<=0;
         if (session_bytes==1 && {new_session[23:0],rx_data}!=0) begin
           session<={new_session[23:0],rx_data}; core_reset<=1;
         end
       end else if (rx_data==8'h45) begin session_bytes<=4; command_timeout<=0; end // E + session BE
       else if (rx_data==8'h51) begin // Q: atomic 100-byte snapshot + CRC32 BE
         snapshot<={32'h41374531,session,ticks,mac_packets,mac_errors,filtered,
           app_packets,app_errors,frames_ok,frame_errors,frame_drops,duplicates,conflicts,
           last_id,last_crc,first_tick,last_tick,phy_id,
           {23'b0,phy_address,configured,link_up,lock_sync,overflow},fps_last,bytes_last,max_assembly};
         sending<=1; tx_index<=0; serial_crc<='1;
       end
     end
   end
 end
endmodule
