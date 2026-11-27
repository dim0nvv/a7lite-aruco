`timescale 1ns/1ps
module aruco_detector #(parameter integer OUTER_CORNERS = 0) (
 input wire clk,rst,load_we,start,
 input wire [13:0] load_addr,input wire [7:0] load_data,
 output reg busy,done,output reg [3:0] count,
 output reg [1:0] status,output reg [31:0] cycles,
 output reg [1151:0] records
);
 localparam INIT=0,BL=1,BR=2,BW=3,TR=4,TU=5,FR=6,FU=7,
 PR=8,PU=9,NR=10,NU=11,NA=12,CAND=13,QUAD=14,
 SAMPLE=15,SDIV=16,SR=17,SU=18,BITS=19,MATCH=20,DUPE=21,STORE=22,NEXT=23,END_FRAME=24, SORT_CELLS=25, OTSU_STATS=26, OTSU_SQUARE=27, OTSU_COMPARE=28,
 RETRY_START=29,PROJECTIVE_WAIT=30,QUAD_SCORE=31;
 reg [4:0] state;
 (* ram_style="block" *) reg[7:0] img[0:16383];
 (* ram_style="block" *) reg[21:0] integral[0:15624];
 (* ram_style="block" *) reg binary[0:16383];
 (* ram_style="block" *) reg[13:0] queue[0:16383];
 (* rom_style="distributed" *) reg[15:0] codes[0:199];
 (* rom_style="distributed" *) reg[11:0] combinations[0:69];
 initial begin $readmemh("dictionary.hex",codes);$readmemh("quads.hex",combinations);end
 reg[13:0] img_addr,ii_addr,bin_addr;
 reg[7:0] img_q;reg[21:0] ii_q;reg bin_q;reg[13:0] queue_q;
 reg[6:0] x,y;reg[7:0] init_pos;
 reg[21:0] row_sum;reg[31:0] box_sum;
 reg[1:0] corner_read;
 reg[13:0] head,tail;reg[14:0] pixels;
 reg[6:0] nx,ny;reg[3:0] neighbor;
 reg[6:0] ex[0:7],ey[0:7],qx[0:3],qy[0:3];
 // The extrema are pixel centers. Estimate the outer black boundary in Q8.8.
 // Opposite corners receive equal and opposite offsets, preserving the centroid
 // used for duplicate rejection. CAND excludes components touching the frame.
 function automatic [15:0] report_coord(input [6:0] point, input [6:0] opposite);
  reg [15:0] center;
  begin
   center = {1'b0,point,8'b0};
   if (OUTER_CORNERS && point > opposite) report_coord = center + 16'd128;
   else if (OUTER_CORNERS && point < opposite) report_coord = center - 16'd128;
   else report_coord = center;
  end
 endfunction
 wire [15:0] report_x[0:3],report_y[0:3];
 for(genvar k=0;k<4;k=k+1)begin: output_corners
  assign report_x[k]=report_coord(qx[k],qx[(k+2)%4]);
  assign report_y[k]=report_coord(qy[k],qy[(k+2)%4]);
 end
 reg projective_attempt;
 wire grid_valid,grid_invalid;
 wire [6:0] grid_x,grid_y;
 aruco_projective_grid retry_grid(
  .clk(clk),.rst(rst),.start(busy && state==RETRY_START),
  .advance(busy && state==PROJECTIVE_WAIT && grid_valid),
  .qx(qx),.qy(qy),.valid(grid_valid),.invalid(grid_invalid),
  .sample_x(grid_x),.sample_y(grid_y)
 );
 reg[6:0] combination;reg[15:0] best_area;
 // Twice the oriented area is cross(q2-q0, q3-q1). Register the diagonals
 // before multiplying to keep the ROM/mux lookup off the area comparison path.
 reg signed [7:0] diagonal20_x,diagonal20_y,diagonal31_x,diagonal31_y;
 wire signed [15:0] area_left=diagonal20_x*diagonal31_y;
 wire signed [15:0] area_right=diagonal20_y*diagonal31_x;
 wire signed [16:0] quad_area=$signed({area_left[15],area_left})-$signed({area_right[15],area_right});
 reg[5:0] candidates,cell_index;
 reg[2:0] gx,gy;
 reg[17:0] sample_x_num,sample_y_num;
 reg[6:0] sample_x,sample_y;
 reg[7:0] cells[0:35],minimum,maximum;
 // Otsu on 36 cell intensities. Keep the original spatial cell order for BITS.
 reg[7:0] sorted_cells[0:35],threshold;
 reg[5:0] sort_i,sort_j,otsu_k;
 reg[13:0] total_sum,prefix_sum;
 reg[18:0] otsu_delta;
 reg[37:0] otsu_num,best_num;
 reg[9:0] otsu_den,best_den;
 wire[47:0] otsu_left=otsu_num*best_den;
 wire[47:0] otsu_right=best_num*otsu_den;
 reg[15:0] code;reg border_bad;
 reg[7:0] match_index;reg[1:0] rotation;reg[5:0] marker_id;
 reg[3:0] duplicate_index;
 integer left_edge,right_edge,top_edge,bottom_edge,window_area;
 integer neighbor_x,neighbor_y;
 integer u,v,w0,w1,w2,w3,a,b,c,d;
 integer old_cx,old_cy,new_cx,new_cy,dx,dy;
 reg ii_we,bin_we,q_we;
 reg [13:0] ii_wa,bin_wa,q_wa,q_wd;
 reg [21:0] ii_wd;reg bin_wd;
 wire[11:0] selection=combinations[combination];
 function automatic integer score(input integer direction,input integer xx,input integer yy);
 case(direction)
 0:score=-xx-yy;1:score=-yy;2:score=xx-yy;3:score=xx;
 4:score=xx+yy;5:score=yy;6:score=yy-xx;7:score=-xx;
 endcase endfunction
 // A separate constant-index register for each extremum keeps the update
 // independent of a procedural loop index at the nonblocking assignment.
 for(genvar direction=0; direction<8; direction=direction+1)begin: extrema
  wire signed [31:0] next_score=score(direction,queue_q[6:0],queue_q[13:7]);
  wire signed [31:0] best_score=score(direction,ex[direction],ey[direction]);
  always @(posedge clk)begin
   if(!rst && busy)begin
    if(state==FU && bin_q)begin
     ex[direction]<=x;ey[direction]<=y;
    end else if(state==PU && (next_score>best_score ||
              (next_score==best_score && queue_q<{ey[direction],ex[direction]})))begin
     ex[direction]<=queue_q[6:0];ey[direction]<=queue_q[13:7];
    end
   end
  end
 end
 always @* begin
  left_edge=x<7?0:x-7;right_edge=x>115?124:x+8;
  top_edge=y<7?0:y-7;bottom_edge=y>115?124:y+8;
  window_area=(right_edge-left_edge)*(bottom_edge-top_edge);
  neighbor_x=nx;neighbor_y=ny;
  case(neighbor)
  0:neighbor_x=nx-1;1:neighbor_x=nx+1;2:neighbor_y=ny-1;3:neighbor_y=ny+1;
  4:begin neighbor_x=nx-1;neighbor_y=ny-1;end
  5:begin neighbor_x=nx+1;neighbor_y=ny-1;end
  6:begin neighbor_x=nx-1;neighbor_y=ny+1;end
  7:begin neighbor_x=nx+1;neighbor_y=ny+1;end
  endcase
  img_addr=y*124+x;ii_addr=y*125+x+1;bin_addr=y*124+x;
  if(state==TR||state==TU)case(corner_read)
   0:ii_addr=bottom_edge*125+right_edge;1:ii_addr=top_edge*125+left_edge;
   2:ii_addr=bottom_edge*125+left_edge;3:ii_addr=top_edge*125+right_edge;
  endcase
  if(state==NR||state==NU)bin_addr=neighbor_y*124+neighbor_x;
  if(state==SR||state==SU)img_addr=sample_y*124+sample_x;
  u=2*gx+1;v=2*gy+1;w0=(12-u)*(12-v);w1=u*(12-v);w2=u*v;w3=(12-u)*v;
  a=selection[11:9];b=selection[8:6];c=selection[5:3];d=selection[2:0];
  old_cx=0;old_cy=0;new_cx=0;new_cy=0;
  for(integer j=0;j<4;j=j+1)begin
   old_cx=old_cx+records[1151-duplicate_index*144-16-j*32 -:16];
   old_cy=old_cy+records[1151-duplicate_index*144-32-j*32 -:16];
   new_cx=new_cx+qx[j]*256;new_cy=new_cy+qy[j]*256;
  end
  dx=old_cx>new_cx?old_cx-new_cx:new_cx-old_cx;
  dy=old_cy>new_cy?old_cy-new_cy:new_cy-old_cy;
  ii_we=0;ii_wa=0;ii_wd=0;bin_we=0;bin_wa=0;bin_wd=0;q_we=0;q_wa=0;q_wd=0;
  if(busy)begin
   if(state==INIT)begin ii_we=1;ii_wa=init_pos;end
   else if(state==BL)begin ii_we=1;ii_wa=(y+1)*125;end
   else if(state==BW)begin ii_we=1;ii_wa=(y+1)*125+x+1;ii_wd=ii_q+row_sum+img_q;end
   if(state==TU&&corner_read==3)begin bin_we=1;bin_wa=y*124+x;bin_wd=((img_q+32'd7)*window_area<box_sum-ii_q);end
   else if(state==FU&&bin_q)begin bin_we=1;bin_wa=y*124+x;q_we=1;q_wd={y,x};end
   else if(state==NU&&neighbor_x>=0&&neighbor_x<124&&neighbor_y>=0&&neighbor_y<124&&bin_q)begin
    bin_we=1;bin_wa=neighbor_y*124+neighbor_x;q_we=1;q_wa=tail;q_wd={neighbor_y[6:0],neighbor_x[6:0]};
   end
  end
 end
 always @(posedge clk)begin
  img_q<=img[img_addr];ii_q<=integral[ii_addr];bin_q<=binary[bin_addr];queue_q<=queue[head];
  if(load_we&&!busy)img[load_addr]<=load_data;
  if(ii_we)integral[ii_wa]<=ii_wd;
  if(bin_we)binary[bin_wa]<=bin_wd;
  if(q_we)queue[q_wa]<=q_wd;
 end
 always @(posedge clk)begin
  if(rst)begin busy<=0;done<=0;count<=0;status<=0;cycles<=0;records<=0;state<=INIT;end
  else begin
   done<=0;
   if(!busy)begin
    if(start)begin busy<=1;count<=0;status<=0;cycles<=0;records<=0;state<=INIT;
      init_pos<=0;x<=0;y<=0;candidates<=0;combination<=0;duplicate_index<=0;head<=0;end
   end else begin
    cycles<=cycles+1'b1;
    case(state)
     INIT:if(init_pos==124)state<=BL;else init_pos<=init_pos+1'b1;
     BL:begin row_sum<=0;state<=BR;end
     BR:state<=BW;
     BW:begin
      row_sum<=row_sum+img_q;
      if(x==123)begin x<=0;if(y==123)begin y<=0;corner_read<=0;state<=TR;end
       else begin y<=y+1'b1;state<=BL;end end
      else begin x<=x+1'b1;state<=BR;end
     end
     TR:state<=TU;
     TU:begin
      case(corner_read)0:box_sum<=ii_q;1:box_sum<=box_sum+ii_q;2:box_sum<=box_sum-ii_q;endcase
      if(corner_read==3)begin corner_read<=0;
       if(x==123)begin x<=0;if(y==123)begin y<=0;state<=FR;end else begin y<=y+1'b1;state<=TR;end end
       else begin x<=x+1'b1;state<=TR;end
      end else begin corner_read<=corner_read+1'b1;state<=TR;end
     end
     FR:state<=FU;
     FU:if(bin_q)begin
      head<=0;tail<=1;pixels<=0;
      state<=PR;
     end else state<=NEXT;
     PR:state<=PU;
     PU:begin
      nx<=queue_q[6:0];ny<=queue_q[13:7];head<=head+1'b1;pixels<=pixels+1'b1;neighbor<=0;
      state<=NR;
     end
     NR:state<=NU;
     NU:begin
      if(neighbor_x>=0&&neighbor_x<124&&neighbor_y>=0&&neighbor_y<124&&bin_q)tail<=tail+1'b1;
      if(neighbor==7)state<=NA;else begin neighbor<=neighbor+1'b1;state<=NR;end
     end
     NA:if(head<tail)state<=PR;else state<=CAND;
     CAND:begin
      if(pixels<24||ex[7]==0||ey[1]==0||ex[3]==123||ey[5]==123||ex[3]-ex[7]<11||ey[5]-ey[1]<11)state<=NEXT;
      else if(candidates==32)begin status[0]<=1;state<=END_FRAME;end
      else begin candidates<=candidates+1'b1;combination<=0;best_area<=0;state<=QUAD;end
     end
     QUAD:begin
      diagonal20_x<=$signed({1'b0,ex[c]})-$signed({1'b0,ex[a]});
      diagonal20_y<=$signed({1'b0,ey[c]})-$signed({1'b0,ey[a]});
      diagonal31_x<=$signed({1'b0,ex[d]})-$signed({1'b0,ex[b]});
      diagonal31_y<=$signed({1'b0,ey[d]})-$signed({1'b0,ey[b]});
      state<=QUAD_SCORE;
     end
     QUAD_SCORE:begin
      if(quad_area>0&&$unsigned(quad_area)>best_area)begin
       best_area<=quad_area[15:0];qx[0]<=ex[a];qy[0]<=ey[a];qx[1]<=ex[b];qy[1]<=ey[b];
       qx[2]<=ex[c];qy[2]<=ey[c];qx[3]<=ex[d];qy[3]<=ey[d];
      end
      if(combination==69)begin projective_attempt<=0;cell_index<=0;gx<=0;gy<=0;minimum<=255;maximum<=0;total_sum<=0;state<=SAMPLE;end
      else begin combination<=combination+1'b1;state<=QUAD;end
     end
     SAMPLE:if(best_area<160)state<=NEXT;else begin
      sample_x_num<=w0*qx[0]+w1*qx[1]+w2*qx[2]+w3*qx[3]+72;
      sample_y_num<=w0*qy[0]+w1*qy[1]+w2*qy[2]+w3*qy[3]+72;state<=SDIV;
     end
     SDIV:begin sample_x<=sample_x_num/144;sample_y<=sample_y_num/144;state<=SR;end
     RETRY_START:begin
      projective_attempt<=1;cell_index<=0;gx<=0;gy<=0;
      minimum<=255;maximum<=0;total_sum<=0;state<=PROJECTIVE_WAIT;
     end
     PROJECTIVE_WAIT:begin
      if(grid_invalid)state<=NEXT;
      else if(grid_valid)begin sample_x<=grid_x;sample_y<=grid_y;state<=SR;end
     end
     SR:state<=SU;
     SU:begin
      cells[cell_index]<=img_q;sorted_cells[cell_index]<=img_q;total_sum<=total_sum+img_q;if(img_q<minimum)minimum<=img_q;if(img_q>maximum)maximum<=img_q;
      if(cell_index==35)begin sort_i<=0;sort_j<=1;state<=SORT_CELLS;end
      else begin cell_index<=cell_index+1'b1;if(gx==5)begin gx<=0;gy<=gy+1'b1;end else gx<=gx+1'b1;state<=projective_attempt?PROJECTIVE_WAIT:SAMPLE;end
     end
     SORT_CELLS:begin
      if(sorted_cells[sort_j]<sorted_cells[sort_i])begin
       sorted_cells[sort_i]<=sorted_cells[sort_j];sorted_cells[sort_j]<=sorted_cells[sort_i];
      end
      if(sort_j==35)begin
       if(sort_i==34)begin
        prefix_sum<=0;otsu_k<=0;best_num<=0;best_den<=1;threshold<=minimum;state<=OTSU_STATS;
       end else begin sort_i<=sort_i+1'b1;sort_j<=sort_i+2;end
      end else sort_j<=sort_j+1'b1;
     end
     OTSU_STATS:begin
      prefix_sum<=prefix_sum+sorted_cells[otsu_k];
      otsu_delta<=total_sum*({1'b0,otsu_k}+7'd1)-(prefix_sum+{6'b0,sorted_cells[otsu_k]})*19'd36;
      otsu_den<=({1'b0,otsu_k}+7'd1)*(7'd35-{1'b0,otsu_k});state<=OTSU_SQUARE;
     end
     OTSU_SQUARE:begin otsu_num<=otsu_delta*otsu_delta;state<=OTSU_COMPARE;end
     OTSU_COMPARE:begin
      // Cross products compare exact rational variances without a divider.
      // Strict > keeps the first split on ties, identically to the PC model.
      if(sorted_cells[otsu_k]!=sorted_cells[otsu_k+1]&&otsu_left>otsu_right)begin
       best_num<=otsu_num;best_den<=otsu_den;threshold<=sorted_cells[otsu_k];
      end
      if(otsu_k==34)begin cell_index<=0;gx<=0;gy<=0;code<=0;border_bad<=0;state<=BITS;end
      else begin otsu_k<=otsu_k+1'b1;state<=OTSU_STATS;end
     end
     BITS:begin
      if(gx==0||gx==5||gy==0||gy==5)begin if(cells[cell_index]>threshold)border_bad<=1;end
      else code<={code[14:0],(cells[cell_index]>threshold)};
      if(cell_index==35)begin match_index<=0;state<=MATCH;end
      else begin cell_index<=cell_index+1'b1;if(gx==5)begin gx<=0;gy<=gy+1'b1;end else gx<=gx+1'b1;end
     end
     MATCH:if(border_bad||maximum-minimum<32)state<=projective_attempt?NEXT:RETRY_START;
      else if(code==codes[match_index])begin
       marker_id<=match_index/4;rotation<=match_index[1:0];duplicate_index<=0;state<=DUPE;
      end else if(match_index==199)state<=projective_attempt?NEXT:RETRY_START;else match_index<=match_index+1'b1;
     DUPE:if(duplicate_index==count)state<=STORE;
      else if(records[1151-duplicate_index*144 -:16]==marker_id&&dx+dy<4096)state<=NEXT;
      else duplicate_index<=duplicate_index+1'b1;
     STORE:if(count==8)begin status[1]<=1;state<=END_FRAME;end
      else begin
       records[1151-count*144 -:16]<={10'b0,marker_id};
       for(integer j=0;j<4;j=j+1)begin
        records[1135-count*144-j*32 -:16]<=report_x[(j+rotation)%4];
        records[1119-count*144-j*32 -:16]<=report_y[(j+rotation)%4];
       end
       count<=count+1'b1;state<=NEXT;
      end
     NEXT:if(x==123)begin x<=0;if(y==123)state<=END_FRAME;else begin y<=y+1'b1;state<=FR;end end
      else begin x<=x+1'b1;state<=FR;end
     END_FRAME:begin busy<=0;done<=1;end
     default:begin status<=3;state<=END_FRAME;end
    endcase
   end
  end
 end
endmodule
