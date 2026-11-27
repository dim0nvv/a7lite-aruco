"""Send GRAY8 frames via Ethernet; read FPGA counters over UART (115200 8N1)."""
import argparse, ipaddress, json, secrets, socket, struct, sys, time, zlib
from pathlib import Path
ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'aruco'))
import protocol as p

FIELDS=['magic','session','ticks_hi','ticks_lo','mac_packets','mac_errors','filtered',
        'app_packets','app_errors','frames_ok','frame_errors','frame_drops','duplicates',
        'conflicts','last_id','last_crc','first_hi','first_lo','last_hi','last_lo','phy_id',
        'phy_flags','fps_last','bytes_last','max_assembly']

def parse_status(data):
    if len(data)!=104 or data[:4]!=b'A7E1':
        raise ValueError('Not Ethernet firmware A7E1 (or incomplete UART response)')
    if zlib.crc32(data[:100])!=int.from_bytes(data[100:],'big'):
        raise ValueError('UART snapshot CRC mismatch')
    d=dict(zip(FIELDS,struct.unpack('!25I',data[:100])))
    for name,hi,lo in [('ticks','ticks_hi','ticks_lo'),('first_tick','first_hi','first_lo'),('last_tick','last_hi','last_lo')]:
        d[name]=(d[hi]<<32)|d[lo]
    d['phy_id_hex']=f"{d['phy_id']:08x}"
    d['phy_address']=(d['phy_flags']>>4)&31
    for name,mask in [('configured',8),('link_up',4),('rx_clock_locked',2),('fifo_overflow',1)]:
        d[name]=bool(d['phy_flags']&mask)
    return d

def query(port):
    port.write(b'Q'); port.flush()
    data=bytearray(); end=time.monotonic()+2
    while len(data)<104 and time.monotonic()<end:
        data.extend(port.read(104-len(data)))
    return parse_status(bytes(data))

def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--port',default='COM8')
    parser.add_argument('--status',action='store_true',help='Only read counters; no Ethernet traffic')
    parser.add_argument('--bind',help='IPv4 address of the wired PC adapter, required for sending')
    parser.add_argument('--interface-index',type=int,help='Windows outgoing adapter ifIndex (IP_UNICAST_IF)')
    parser.add_argument('--frames',type=int,default=400)
    parser.add_argument('--fps',type=float,default=40)
    parser.add_argument('--raw',type=Path,help='Optional 15376-byte grayscale image; otherwise varied deterministic frames')
    parser.add_argument('--output',type=Path,default=ROOT/'reports/ethernet/hardware.json')
    args=parser.parse_args()
    if args.frames<2 or args.frames>1000000 or not 0<args.fps<=400:
        parser.error('frames must be 2..1000000; fps must be >0 and <=400')
    if not args.status:
        if not args.bind: parser.error('--bind must identify the wired adapter IPv4 address')
        address=ipaddress.IPv4Address(args.bind)
        if address.is_unspecified or address.is_multicast or address.is_loopback:
            parser.error('--bind must be a physical adapter address')
    fixed=args.raw.read_bytes() if args.raw else None
    if fixed is not None and len(fixed)!=p.FRAME_BYTES: parser.error('RAW must contain 15376 bytes')
    import serial
    with serial.Serial(args.port,115200,timeout=0.2,write_timeout=2) as port:
        time.sleep(0.1); port.reset_input_buffer()
        before=query(port)
        if args.status:
            print(json.dumps(before,indent=2)); return
        if not all(before[k] for k in ('configured','link_up','rx_clock_locked')):
            raise RuntimeError('100M PHY link/clock is not ready: '+json.dumps(before))
        if before['fifo_overflow']:
            raise RuntimeError('FIFO overflow is latched; press K3 and retry after link negotiation')
        session=secrets.randbelow(0xffffffff)+1
        port.write(b'E'+struct.pack('!I',session)); port.flush(); time.sleep(0.05)
        initial=query(port)
        if initial['session']!=session or initial['frames_ok']:
            raise RuntimeError('Session reset did not complete')
        # Prepared before the run, avoiding per-pixel Python work inside timing loop.
        images=[fixed] if fixed is not None else [bytes((i*17+fid*31+53)&255 for i in range(p.FRAME_BYTES)) for fid in range(256)]
        lateness=[]
        with socket.socket(socket.AF_INET,socket.SOCK_DGRAM) as sock:
            sock.setsockopt(socket.SOL_SOCKET,socket.SO_BROADCAST,1)
            if args.interface_index is not None:
                if sys.platform!='win32' or args.interface_index<=0:
                    raise ValueError('--interface-index requires Windows and a positive ifIndex')
                sock.setsockopt(socket.IPPROTO_IP,31,struct.pack('!I',args.interface_index))
            sock.bind((args.bind,0)); sock.settimeout(1)
            start=time.perf_counter()
            for fid in range(args.frames):
                deadline=start+fid/args.fps
                delay=deadline-time.perf_counter()
                if delay>0: time.sleep(delay)
                lateness.append(max(0,time.perf_counter()-deadline))
                image=images[fid%len(images)]
                for payload in p.image_packets(image,session,fid):
                    sock.sendto(payload,('255.255.255.255',5000))
            send_seconds=time.perf_counter()-start
        time.sleep(0.25)
        final=query(port)
    elapsed=(final['last_tick']-final['first_tick'])/50000000
    fps=(final['frames_ok']-1)/elapsed if elapsed>0 and final['frames_ok']>1 else 0
    passed=(final['session']==session and final['frames_ok']==args.frames and
            final['last_id']==args.frames-1 and final['last_crc']==p.crc32(image) and
            not any(final[k] for k in ('mac_errors','app_errors','frame_errors','frame_drops','conflicts','fifo_overflow')))
    report={'scope':'physical Ethernet receiver; UART counter telemetry',
            'bind':args.bind,'interface_index':args.interface_index,
            'requested_fps':args.fps,'sent_frames':args.frames,'sender_seconds':send_seconds,
            'sender_max_lateness_ms':max(lateness)*1000,'receiver_interval_fps':fps,
            'receiver_payload_bytes_per_second':fps*p.FRAME_BYTES,'integrity_pass':passed,
            'throughput_within_one_percent':fps>=args.fps*0.99,
            'initial':initial,'final':final}
    args.output.parent.mkdir(parents=True,exist_ok=True)
    args.output.write_text(json.dumps(report,indent=2),encoding='utf-8')
    print(json.dumps(report,indent=2))
    if not passed or not report['throughput_within_one_percent']: raise SystemExit(1)

if __name__=='__main__': main()
