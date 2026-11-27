"""Ethernet image input and UART hardware ArUco result, including a paced stream test."""
import argparse,json,secrets,socket,struct,sys,threading,time,zlib
from pathlib import Path
from ethernet_tool import ROOT,query
from protocol import image_packets,crc32
sys.path.insert(0,str(ROOT/'aruco'))
from reference import read_frame,annotated,save_image
from integer_detector import detect,detect_v4

def decode(data):
    if len(data)!=180 or data[:4]!=b'A7D1' or zlib.crc32(data[:176])!=int.from_bytes(data[176:],'big'):
        raise ValueError('Invalid hardware ArUco response or CRC')
    session,fid,crc,status,n,cycles,dropped,completed=struct.unpack('!IIIHHIII',data[4:32])
    if n>8 or status>3:raise ValueError('Invalid marker count/status')
    markers=[]
    for i in range(n):
        mid,*coords=struct.unpack_from('!9H',data,32+18*i)
        if mid>=50 or any(c>123*256 for c in coords):raise ValueError('Invalid marker')
        markers.append({'id':mid,'corners':[[coords[k]/256,coords[k+1]/256] for k in range(0,8,2)]})
    return dict(session=session,frame_id=fid,frame_crc=crc,status=status,cycles=cycles,
                processing_ms=cycles/50000,dropped=dropped,completed=completed,markers=markers)

def result(port):
    port.write(b'D');port.flush();data=bytearray();end=time.monotonic()+2
    while len(data)<180 and time.monotonic()<end:data.extend(port.read(180-len(data)))
    return decode(bytes(data))

def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('image',type=Path)
    parser.add_argument('--port',default='COM8');parser.add_argument('--bind',required=True)
    parser.add_argument('--interface-index',type=int,required=True)
    parser.add_argument('--frames',type=int,default=1);parser.add_argument('--fps',type=float,default=40)
    parser.add_argument('--out',type=Path)
    parser.add_argument('--version',choices=('v3','v4'),default='v4',help='Detector model matching the loaded bitstream')
    args=parser.parse_args()
    if args.out is None:
        args.out=ROOT/'reports'/('aruco-corners-v4' if args.version=='v4' else 'aruco-retry-v3')/'hardware.json'
    if not 1<=args.frames<=100000 or not 0<args.fps<=50 or args.interface_index<=0:parser.error('Invalid frames/fps/interface')
    frame=read_frame(args.image);raw=frame.tobytes();gold=(detect_v4 if args.version=='v4' else detect)(frame)
    import serial
    samples={};errors=[];stop=threading.Event()
    with serial.Serial(args.port,115200,timeout=.1,write_timeout=2) as port:
        port.reset_input_buffer();state=query(port)
        if not(state['link_up'] and state['rx_clock_locked']):raise RuntimeError('Ethernet not ready')
        result(port) # firmware capability check before resetting the session
        session=secrets.randbelow(0xffffffff)+1;port.write(b'E'+struct.pack('!I',session));time.sleep(.05)
        def collect():
            try:
                while not stop.is_set():
                    record=result(port)
                    if record['session']==session and record['completed']:
                        samples[record['frame_id']]=record
            except Exception as exc:errors.append(str(exc));stop.set()
        thread=threading.Thread(target=collect);thread.start()
        try:
            with socket.socket(socket.AF_INET,socket.SOCK_DGRAM) as sock:
                sock.setsockopt(socket.SOL_SOCKET,socket.SO_BROADCAST,1)
                sock.setsockopt(socket.IPPROTO_IP,31,struct.pack('!I',args.interface_index));sock.bind((args.bind,0))
                start=time.perf_counter()
                for fid in range(args.frames):
                    delay=start+fid/args.fps-time.perf_counter()
                    if delay>0:time.sleep(delay)
                    if errors:break
                    for packet in image_packets(raw,session,fid):sock.sendto(packet,('255.255.255.255',5000))
                end=time.monotonic()+2
                while args.frames-1 not in samples and not errors and time.monotonic()<end:time.sleep(.01)
        finally:stop.set();thread.join(timeout=3)
        if thread.is_alive():raise RuntimeError('UART reader did not stop')
        final=query(port)
    mismatches=[fid for fid,r in samples.items() if r['frame_crc']!=crc32(raw) or r['markers']!=gold['markers'] or r['status']!=gold['status']]
    last=samples.get(args.frames-1)
    passed=(not errors and not mismatches and len(samples)==args.frames and last is not None and last['completed']==args.frames and
            last['dropped']==0 and final['frames_ok']==args.frames)
    elapsed_ticks=final['last_tick']-final['first_tick']
    measured_fps=(final['frames_ok']-1)*50000000/elapsed_ticks if elapsed_ticks>0 else None
    report=dict(passed=passed,frames_sent=args.frames,requested_fps=args.fps,measured_rx_fps=measured_fps,unique_results_observed=len(samples),
        missing_uart_snapshots=sorted(set(range(args.frames))-samples.keys()),
        errors=errors,mismatches=mismatches,expected_integer=gold,latest=last,
        max_observed_processing_ms=max((r['processing_ms'] for r in samples.values()),default=None),
        ethernet=final,results=list(samples.values()))
    args.out.parent.mkdir(parents=True,exist_ok=True);args.out.write_text(json.dumps(report,indent=2),encoding='utf-8')
    if last:save_image(args.out.with_suffix('.png'),annotated(frame,[],last['markers']))
    print(json.dumps({k:v for k,v in report.items() if k!='results'},indent=2))
    if not passed:raise SystemExit(1)
if __name__=='__main__':
    # Python 3.10 sleep uses the Windows timer quantum. Without a 1 ms
    # request, 25 ms deadlines can produce ~15.6 ms gaps between frames:
    # shorter than one UART snapshot. Restore the timer on every exit.
    timer=None
    if sys.platform=='win32':
        import ctypes
        timer=ctypes.WinDLL('winmm')
        if timer.timeBeginPeriod(1)!=0:raise RuntimeError('Cannot request 1 ms Windows timer')
    try:main()
    finally:
        if timer is not None:timer.timeEndPeriod(1)
