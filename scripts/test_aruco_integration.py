import argparse,json,struct,subprocess,sys,zlib,shutil
from pathlib import Path
import cv2
parser=argparse.ArgumentParser()
parser.add_argument('--version',choices=('v3','v4'),default='v4')
v4=parser.parse_args().version=='v4'
R=Path(__file__).resolve().parents[1];O=R/'build'/('aruco-integration-v4' if v4 else 'aruco-integration');O.mkdir(parents=True,exist_ok=True)
sys.path[:0]=[str(R/'aruco'),str(R/'host')]
from protocol import image_packets,decode,encode,IMAGE,crc32
from integer_detector import detect,detect_v4
from aruco_tool import decode as result_decode
def checksum(data):
 s=sum(struct.unpack('!%dH'%(len(data)//2),data));s=(s&65535)+(s>>16);s=(s&65535)+(s>>16);return(~s)&65535
def envelope(data):
 udp=struct.pack('!4H',49152,5000,len(data)+8,0)+data
 ip=struct.pack('!BBHHHBBH4s4s',69,0,len(udp)+20,0,0x4000,64,17,0,b'\xc0\xa8\x07\x01',b'\xff'*4)
 ip=ip[:10]+struct.pack('!H',checksum(ip))+ip[12:]
 eth=b'\xff'*6+bytes.fromhex('0200000000010800')+ip+udp
 return b'\x55'*7+b'\xd5'+eth+struct.pack('<I',zlib.crc32(eth))
from reference import quadrilateral,render
import numpy as np
image=render([{'id':7,'corners':quadrilateral(40).tolist()}],'clean',np.random.default_rng(7))
gold=(detect_v4 if v4 else detect)(image);raw=image.tobytes()
assert [m['id'] for m in gold['markers']] == [7]
for name in ('dictionary.hex','quads.hex'):shutil.copy(R/'aruco/rtl-model'/name,O/name)
for fid in (0,1,2,3):
 chunks=image_packets(raw,735,fid)
 if fid==0:chunks=[encode(IMAGE,735,0,i,16,crc32(raw)^1,decode(p)[6]) for i,p in enumerate(chunks)]
 values=[]
 for p in chunks:values.extend(envelope(p));values.append(512)
 (O/f'frame{fid}.hex').write_text('\n'.join(f'{v:03x}' for v in values))
tb=r'''`timescale 1ns/1ps
module phy_100_config(input clk,rst,mdio_in,output mdio_low,mdc,phy_reset_n,configured,link_up,
output[4:0]phy_address,output[31:0]phy_id);
assign mdio_low=0;assign mdc=0;assign phy_reset_n=1;assign configured=1;assign link_up=1;
assign phy_address=1;assign phy_id=32'h001cc915;endmodule
module rgmii_100_rx(input clk,rst,link_up,rgmii_rxc,rgmii_rxctl,input[3:0]rgmii_rxd,
output[9:0]token,output valid,input ready,output locked,overflow);
reg[9:0]in_data=0;reg in_valid=0;assign token=in_data;assign valid=in_valid;
assign locked=1;assign overflow=0;endmodule
module tb;
reg clk=0;always #10 clk=~clk;reg reset_n=0,rx=1;wire tx;tri1 mdio;
a7lite_aruco_top #(.OUTER_CORNERS(EDGE_MODE)) dut(.clk_50m(clk),.reset_n(reset_n),.uart_rx_i(rx),.uart_tx_o(tx),
.eth_rxc(1'b0),.eth_rxctl(1'b0),.eth_rxd(4'b0),.eth_mdio(mdio));
reg[9:0]tokens[0:16703];
task send_frame(input integer fid);begin
case(fid)0:$readmemh("frame0.hex",tokens);1:$readmemh("frame1.hex",tokens);
2:$readmemh("frame2.hex",tokens);3:$readmemh("frame3.hex",tokens);endcase
for(integer i=0;i<16704;i=i+1)begin
@(negedge clk);while(!dut.token_ready)@(negedge clk);
dut.physical.in_valid=1;dut.physical.in_data=tokens[i];
@(negedge clk);dut.physical.in_valid=0;repeat(2)@(negedge clk);
if(tokens[i][9])repeat(48)@(negedge clk);
end end endtask
task send(input[7:0]v);begin @(negedge clk);rx=0;repeat(434)@(negedge clk);
for(integer i=0;i<8;i=i+1)begin rx=v[i];repeat(434)@(negedge clk);end
rx=1;repeat(434)@(negedge clk);end endtask
task capture(input integer fd);reg[7:0]v;begin
for(integer b=0;b<180;b=b+1)begin @(negedge tx);repeat(651)@(posedge clk);
for(integer i=0;i<8;i=i+1)begin v[i]=tx;repeat(434)@(posedge clk);end
if(tx!==1)$fatal(1,"stop bit");$fwrite(fd,"%02x\n",v);end end endtask
integer fd;
initial begin repeat(10)@(negedge clk);reset_n=1;repeat(10)@(negedge clk);
send_frame(0);wait(dut.receiver.state==0);repeat(10)@(negedge clk);
if(dut.vision.completed!=0||dut.det_busy)$fatal(1,"bad CRC triggered inference");
send_frame(1);wait(dut.det_busy);send_frame(2);wait(!dut.det_busy);repeat(20)@(negedge clk);
if(dut.vision.completed!=1||dut.vision.dropped!=1)$fatal(1,"busy frame not dropped");
fd=$fopen("result1.hex","w");fork send(8'h44);capture(fd);join $fclose(fd);
send_frame(3);wait(dut.det_busy);wait(!dut.det_busy);repeat(20)@(negedge clk);
fd=$fopen("result3.hex","w");fork send(8'h44);capture(fd);join $fclose(fd);
$display("ARUCO_INTEGRATION_PASS");$finish;end
initial begin #100000000;$fatal(1,"watchdog");end
endmodule
'''
(O/'tb.sv').write_text(tb.replace('EDGE_MODE',str(int(v4))))
sources=['ethernet/eth_crc_pkg.sv','uart_rx.sv','uart_tx.sv','aruco/aruco_frame_rx.sv','aruco/aruco_projective_grid.sv','aruco/aruco_detector.sv','aruco/aruco_pipeline.sv','aruco/a7lite_aruco_top.sv']
subprocess.run(['iverilog','-g2012','-s','tb','-o',str(O/'test.vvp'),*[str(R/'rtl'/s) for s in sources],str(O/'tb.sv')],check=True)
report = O/'integration.txt'
report.parent.mkdir(parents=True, exist_ok=True)
with report.open('w') as f:
 run=subprocess.run(['vvp',str(O/'test.vvp')],cwd=O,stdout=f,stderr=subprocess.STDOUT)
print(report.read_text())
if run.returncode:raise SystemExit(run.returncode)
for fid,n in ((1,1),(3,2)):
 record=result_decode(bytes.fromhex((O/f'result{fid}.hex').read_text()))
 assert record['frame_id']==fid and record['completed']==n and record['dropped']==1
 assert record['frame_crc']==crc32(raw) and record['session']==735
 assert record['markers']==gold['markers'] and record['status']==gold['status']
print('UART results match integer oracle including frame association and CRC')
