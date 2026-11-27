`timescale 1ns/1ps
// Byte stream includes preamble/SFD/FCS; eof is a separate token without data.
// No packet/frame becomes valid until all applicable CRCs have passed.
module aruco_frame_rx #(
    parameter integer CLOCK_HZ=50000000,
    parameter integer TIMEOUT_CYCLES=5000000,
    parameter [15:0] UDP_PORT=16'd5000,
    parameter [47:0] LOCAL_MAC=48'h020000a73501,
    parameter [31:0] LOCAL_IP=32'hc0a80702
)(
    input wire clk, rst,
    input wire [31:0] session,
    input wire [7:0] data,
    input wire valid, eof, error,
    output wire ready,
    output wire scan_begin, pixel_we,
    output wire [13:0] pixel_addr,
    output wire [7:0] pixel_data,
    output reg frame_done,
    output reg frame_bank,
    input wire [14:0] read_addr,
    output wire [7:0] read_data,
    output reg [63:0] ticks, first_tick, last_tick,
    output reg [31:0] mac_packets, mac_errors, filtered,
    output reg [31:0] app_packets, app_errors, frames_ok, frame_errors,
    output reg [31:0] frame_drops, duplicates, conflicts,
    output reg [31:0] last_id, last_crc, fps_last, bytes_last, max_assembly
);
    import eth_crc_pkg::*;
    localparam [3:0] SEARCH=0, RECEIVE=1, CHECK_MAC=2, CHECK_NET=3,
        CHECK_APP=4, SELECT_SLOT=5, COPY_READ=6, COPY_WRITE=7,
        COMMIT=8, SCAN_READ=9, SCAN_CRC=10, FINISH=11;
    reg [3:0] state;
    reg [7:0] header [0:69];
    (* ram_style="block" *) reg [7:0] packet_ram [0:2047];
    (* ram_style="block" *) reg [7:0] frame_ram [0:32767];
    reg [7:0] packet_q, frame_q;
    reg [10:0] packet_read;
    reg [14:0] frame_read;
    reg [11:0] count;
    reg [3:0] preamble;
    reg packet_error;
    reg [31:0] mac_crc, app_crc, scan_crc;
    reg [31:0] ip_sum, udp_sum;
    reg [7:0] previous;
    reg [31:0] slot_id[0:1], slot_crc[0:1];
    reg [63:0] slot_start[0:1];
    reg [15:0] mask[0:1];
    reg [1:0] slot_valid, closed;
    reg [31:0] highest;
    reg have_highest, selected, is_duplicate, mismatch, expire_bank;
    reg [10:0] copy_pos;
    reg [13:0] scan_pos;
    reg [31:0] second_cycles, second_frames;
    wire [15:0] ip_len={header[16],header[17]};
    wire [15:0] udp_len={header[38],header[39]};
    wire [31:0] incoming_id={header[54],header[55],header[56],header[57]};
    wire [31:0] incoming_crc={header[62],header[63],header[64],header[65]};
    wire [31:0] incoming_session={header[50],header[51],header[52],header[53]};
    wire [3:0] chunk=header[59][3:0];
    wire [10:0] payload_size=(chunk==15) ? 11'd16 : 11'd1024;
    wire [31:0] pseudo_sum=udp_sum + {16'b0,header[26],header[27]} +
        {16'b0,header[28],header[29]} + {16'b0,header[30],header[31]} +
        {16'b0,header[32],header[33]} + {16'b0,udp_len} + 32'd17;
    wire [47:0] dest_mac={header[0],header[1],header[2],header[3],header[4],header[5]};
    wire [31:0] dest_ip={header[30],header[31],header[32],header[33]};
    wire [31:0] age=ticks[31:0]-slot_start[selected][31:0];
    assign ready=(state==SEARCH || state==RECEIVE);
    assign read_data=frame_q;
    assign scan_begin=(state==SCAN_READ && scan_pos==0);
    assign pixel_we=(state==SCAN_CRC);
    assign pixel_addr=scan_pos;
    assign pixel_data=frame_q;
    always @* begin
        packet_read=11'd70+copy_pos;
        frame_read=read_addr;
        if (state==COPY_READ || state==COPY_WRITE)
            frame_read={selected,chunk,copy_pos[9:0]};
        if (state==SCAN_READ || state==SCAN_CRC) frame_read={selected,scan_pos};
    end
    // No reset on memories: only metadata and CRC commit establish validity.
    always @(posedge clk) begin
        packet_q<=packet_ram[packet_read];
        frame_q<=frame_ram[frame_read];
        if (!rst && state==RECEIVE && valid && !eof && count<2048)
            packet_ram[count[10:0]]<=data;
        if (!rst && state==COPY_WRITE && !is_duplicate)
            frame_ram[{selected,chunk,copy_pos[9:0]}]<=packet_q;
    end
    always @(posedge clk) begin
        if (rst) begin
            state<=SEARCH; preamble<=0; count<=0; packet_error<=0;
            mac_crc<='1; app_crc<='1; scan_crc<='1; ip_sum<=0; udp_sum<=0; previous<=0;
            slot_valid<=0; closed<=0; mask[0]<=0; mask[1]<=0;
            slot_id[0]<=0; slot_id[1]<=0; slot_crc[0]<=0; slot_crc[1]<=0;
            slot_start[0]<=0; slot_start[1]<=0;
            have_highest<=0; highest<=0; selected<=0; is_duplicate<=0; mismatch<=0;
            copy_pos<=0; scan_pos<=0; expire_bank<=0;
            ticks<=0; first_tick<=0; last_tick<=0; mac_packets<=0; mac_errors<=0;
            filtered<=0; app_packets<=0; app_errors<=0; frames_ok<=0; frame_errors<=0;
            frame_drops<=0; duplicates<=0; conflicts<=0; last_id<=0; last_crc<=0;
            frame_done<=0; frame_bank<=0; second_cycles<=0; second_frames<=0;
            fps_last<=0; bytes_last<=0; max_assembly<=0;
        end else begin
            ticks<=ticks+1'b1; frame_done<=0;
            if (second_cycles==CLOCK_HZ-1) begin
                second_cycles<=0; fps_last<=second_frames; bytes_last<=second_frames*32'd15376;
                second_frames<=0;
            end else second_cycles<=second_cycles+1'b1;
            // Housekeeping runs in unused receive cycles, independent of new packets.
            if (ready && !valid) begin
                expire_bank<=!expire_bank;
                if (slot_valid[expire_bank] && !closed[expire_bank] &&
                    ticks-slot_start[expire_bank]>=TIMEOUT_CYCLES) begin
                    closed[expire_bank]<=1; frame_drops<=frame_drops+1'b1;
                end
            end
            case(state)
                SEARCH: if (valid) begin
                    if (eof) preamble<=0;
                    else if (data==8'h55 && !error) begin
                        if (preamble<7) preamble<=preamble+1'b1;
                    end else if (data==8'hd5 && preamble>=7 && !error) begin
                        state<=RECEIVE; count<=0; packet_error<=0; preamble<=0;
                        mac_crc<='1; app_crc<='1; ip_sum<=0; udp_sum<=0;
                    end else preamble<=0;
                end
                RECEIVE: if (valid) begin
                    if (error) packet_error<=1;
                    if (eof) begin state<=CHECK_MAC; if (error) packet_error<=1; end
                    else begin
                        if (count<2048) count<=count+1'b1; else packet_error<=1;
                        if (count<70) header[count]<=data;
                        mac_crc<=crc_byte(mac_crc,data);
                        previous<=data;
                        if (count>=14 && count<34 && count[0])
                            ip_sum<=ip_sum+{16'b0,previous,data};
                        if (count>=34 && count<14+ip_len && count[0])
                            udp_sum<=udp_sum+{16'b0,previous,data};
                        if (count>=42 && count<14+ip_len && !(count>=66 && count<70))
                            app_crc<=crc_byte(app_crc,data);
                    end
                end
                CHECK_MAC: begin
                    mac_packets<=mac_packets+1'b1;
                    if (packet_error || count<64 || count>1518 || mac_crc!=32'hdebb20e3) begin
                        mac_errors<=mac_errors+1'b1; state<=SEARCH;
                    end else state<=CHECK_NET;
                end
                CHECK_NET: begin
                    // Fixed IPv4 header, no fragments/VLAN/IP options; broadcast or local endpoint.
                    if ((dest_mac!=48'hffffffffffff && dest_mac!=LOCAL_MAC) ||
                        {header[12],header[13]}!=16'h0800 || header[14]!=8'h45 ||
                        header[23]!=17 || (header[20]&8'hbf)!=0 || header[21]!=0 ||
                        (dest_ip!=32'hffffffff && dest_ip!=LOCAL_IP) ||
                        {header[36],header[37]}!=UDP_PORT || !checksum_ok(ip_sum) ||
                        udp_len+16'd20!=ip_len || ip_len+16'd18!=count ||
                        ({header[40],header[41]}!=0 && !checksum_ok(pseudo_sum))) begin
                        filtered<=filtered+1'b1; state<=SEARCH;
                    end else state<=CHECK_APP;
                end
                CHECK_APP: begin
                    if ({header[42],header[43],header[44],header[45]}!=32'h41374152 ||
                        header[46]!=1 || header[47]!=1 || {header[48],header[49]}!=0 ||
                        {header[58],header[59][7:4]}!=0 || {header[60],header[61]}!=16 ||
                        udp_len!=payload_size+36 || incoming_session==0 ||
                        ~app_crc!={header[66],header[67],header[68],header[69]}) begin
                        app_errors<=app_errors+1'b1; state<=SEARCH;
                    end else if (incoming_session!=session) begin
                        filtered<=filtered+1'b1; state<=SEARCH;
                    end else begin
                        app_packets<=app_packets+1'b1;
                        selected<=incoming_id[0]; state<=SELECT_SLOT;
                    end
                end
                SELECT_SLOT: begin
                    if (have_highest && incoming_id<highest && incoming_id!=highest-1) state<=SEARCH;
                    else if (slot_valid[selected] && slot_id[selected]==incoming_id && closed[selected]) begin
                        duplicates<=duplicates+1'b1; state<=SEARCH;
                    end else if (slot_valid[selected] && slot_id[selected]==incoming_id &&
                                 ticks-slot_start[selected]>=TIMEOUT_CYCLES) begin
                        closed[selected]<=1; frame_drops<=frame_drops+1'b1; state<=SEARCH;
                    end else if (slot_valid[selected] && slot_id[selected]==incoming_id &&
                                 slot_crc[selected]!=incoming_crc) begin
                        closed[selected]<=1; conflicts<=conflicts+1'b1; state<=SEARCH;
                    end else begin
                        if (!have_highest || incoming_id>highest) begin
                            have_highest<=1; highest<=incoming_id;
                        end
                        if (!slot_valid[selected] || slot_id[selected]!=incoming_id) begin
                            if (slot_valid[selected] && !closed[selected]) frame_drops<=frame_drops+1'b1;
                            slot_valid[selected]<=1; closed[selected]<=0; mask[selected]<=0;
                            slot_id[selected]<=incoming_id; slot_crc[selected]<=incoming_crc;
                            slot_start[selected]<=ticks; is_duplicate<=0;
                        end else is_duplicate<=mask[selected][chunk];
                        copy_pos<=0; mismatch<=0; state<=COPY_READ;
                    end
                end
                COPY_READ: state<=COPY_WRITE;
                COPY_WRITE: begin
                    if (is_duplicate && packet_q!=frame_q) mismatch<=1;
                    if (copy_pos==payload_size-1) state<=COMMIT;
                    else begin copy_pos<=copy_pos+1'b1; state<=COPY_READ; end
                end
                COMMIT: begin
                    if (mismatch) begin
                        closed[selected]<=1; conflicts<=conflicts+1'b1; state<=SEARCH;
                    end else if (is_duplicate) begin
                        duplicates<=duplicates+1'b1; state<=SEARCH;
                    end else begin
                        mask[selected]<=mask[selected] | (16'b1<<chunk);
                        if ((mask[selected] | (16'b1<<chunk))==16'hffff) begin
                            scan_pos<=0; scan_crc<='1; state<=SCAN_READ;
                        end else state<=SEARCH;
                    end
                end
                SCAN_READ: state<=SCAN_CRC;
                SCAN_CRC: begin
                    scan_crc<=crc_byte(scan_crc,frame_q);
                    if (scan_pos==15375) state<=FINISH;
                    else begin scan_pos<=scan_pos+1'b1; state<=SCAN_READ; end
                end
                FINISH: begin
                    closed[selected]<=1; state<=SEARCH;
                    if (~scan_crc!=slot_crc[selected]) frame_errors<=frame_errors+1'b1;
                    else begin
                        frame_done<=1; frame_bank<=selected; frames_ok<=frames_ok+1'b1;
                        if (frames_ok==0) first_tick<=ticks;
                        last_tick<=ticks; last_id<=slot_id[selected]; last_crc<=~scan_crc;
                        if (age>max_assembly) max_assembly<=age;
                        second_frames<=(second_cycles==CLOCK_HZ-1) ? 1 : second_frames+1'b1;
                    end
                end
                default: state<=SEARCH;
            endcase
        end
    end
endmodule
