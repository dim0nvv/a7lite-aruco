`timescale 1ns/1ps
module aruco_pipeline #(parameter integer OUTER_CORNERS = 0) (
 input wire clk,rst,scan_begin,pixel_we,frame_done,
 input wire[13:0]pixel_addr,input wire[7:0]pixel_data,
 input wire[31:0]session,frame_id,frame_crc,
 input wire request,tx_ready,
 output wire[7:0]tx_data,output reg sending,
 output wire detector_busy
);
 import eth_crc_pkg::*;
 reg capture;
 wire done;wire[3:0]count;wire[1:0]status;wire[31:0]cycles;wire[1151:0]records;
 reg[31:0]active_id,active_crc,active_session,dropped,completed;
 reg[1407:0]latest,snapshot;
 reg[7:0]index;
 reg[31:0]crc;
 wire[31:0]final_crc=~crc;
 assign tx_data=index<176?snapshot[1407-index*8 -:8]:final_crc[31-(index-176)*8 -:8];
 aruco_detector #(.OUTER_CORNERS(OUTER_CORNERS)) detector(.clk(clk),.rst(rst),.load_we(pixel_we&&capture),
 .load_addr(pixel_addr),.load_data(pixel_data),.start(frame_done&&capture),
 .busy(detector_busy),.done(done),.count(count),.status(status),.cycles(cycles),.records(records));
 always @(posedge clk)begin
  if(rst)begin capture<=0;active_id<=0;active_crc<=0;active_session<=0;dropped<=0;completed<=0;
   latest<={32'h41374431,1376'b0};snapshot<=0;index<=0;crc<='1;sending<=0;end
  else begin
   if(scan_begin)capture<=!detector_busy;
   if(frame_done)begin
    if(capture)begin active_id<=frame_id;active_crc<=frame_crc;active_session<=session;end
    else dropped<=dropped+1'b1;
   end
   if(done)begin
    completed<=completed+1'b1;
    latest<={32'h41374431,active_session,active_id,active_crc,{14'b0,status},{12'b0,count},cycles,dropped,completed+32'd1,records};
   end
   if(request&&!sending)begin snapshot<=latest;sending<=1;index<=0;crc<='1;end
   else if(sending&&tx_ready)begin
    if(index<176)crc<=crc_byte(crc,tx_data);
    if(index==179)begin sending<=0;index<=0;end else index<=index+1'b1;
   end
  end
 end
endmodule
