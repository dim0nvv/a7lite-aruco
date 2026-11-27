"""Measure Kiyo -> A7-Lite -> UART using fresh camera frames and matching CRCs."""
import argparse
from contextlib import nullcontext
import ctypes
import hashlib
import json
from pathlib import Path
import queue
import secrets
import socket
import struct
import subprocess
import sys
import threading
import time

import cv2
import numpy as np

CLOCK = time.perf_counter


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--project', required=True, type=Path)
    ap.add_argument('--port', required=True)
    ap.add_argument('--bind', required=True)
    ap.add_argument('--ifindex', required=True, type=int)
    ap.add_argument('--seconds', type=int, default=600)
    ap.add_argument('--fps', type=float, default=42)
    ap.add_argument('--exposure', type=int, default=-7)
    ap.add_argument('--gain', type=float, default=1)
    ap.add_argument('--bitstream',type=Path,help='Record the loaded bitstream file and its SHA-256')
    ap.add_argument('--preview', action='store_true', help='Open live FPGA overlay; closing the window stops acquisition')
    ap.add_argument('--width', type=int, default=1280)
    ap.add_argument('--height', type=int, default=720)
    run(ap.parse_args())


def run(args, *, on_frame=None, closed=None):
    """Stream checked results. Interactive callers own the window and its lifetime."""
    record_run = on_frame is None
    sys.path.insert(0, str(args.project / 'host'))
    from aruco_tool import decode, result, query, image_packets, crc32
    import serial
    session = secrets.randbelow(0xffffffff) + 1
    out = Path(__file__).parent / ('run_%s_%08x' % (time.strftime('%H%M%S'), session))
    if record_run:
        out.mkdir()
        settings = dict(vars(args))
        if args.bitstream:
            settings['bitstream_sha256'] = hashlib.sha256(args.bitstream.read_bytes()).hexdigest()
        (out/'settings.json').write_text(json.dumps(settings,default=str,indent=2))
    cv2.setNumThreads(1)
    cap = cv2.VideoCapture(0, cv2.CAP_DSHOW)
    if not cap.isOpened():
        raise RuntimeError('Kiyo unavailable')
    for key, value in [(3, args.width), (4, args.height), (5, 60),
                       (6, cv2.VideoWriter_fourcc(*'MJPG')), (21, 0), (15, args.exposure)]:
        cap.set(key, value)
    mode = [cap.get(k) for k in (3, 4, 5, 15)]
    stop = threading.Event()
    view_closed = closed if closed is not None else threading.Event()
    view = None
    if args.preview:
        view = socket.socket(socket.AF_INET,socket.SOCK_DGRAM)
        view.bind(('127.0.0.1',0))
        def view_ready():
            return bool(ctypes.windll.user32.FindWindowW(None,'ArUco • Камера и результат ПЛИС'))
        if not view_ready():
            exe = Path(sys.executable).with_name('pythonw.exe')
            subprocess.Popen([str(exe),'-B',str(Path(__file__).with_name('preview.py'))])
            for _ in range(25):
                time.sleep(.1)
                if view_ready():
                    break
            else:
                cap.release()
                raise RuntimeError('preview did not open')
    condition = threading.Condition()
    latest = []
    errors = []
    samples = queue.Queue(16)

    def capture():
        idx = 0
        while not stop.is_set():
            ok, img = cap.read()
            if not ok:
                errors.append('camera read failed')
                break
            idx += 1
            with condition:
                latest[:] = [idx, CLOCK(), img]
                condition.notify()

    def writer():
        while True:
            pair = samples.get()
            if pair is None:
                return
            fid, square = pair
            if not cv2.imwrite(str(out / f'{fid:06d}.png'), square):
                errors.append('sample write failed')

    camera = threading.Thread(target=capture, daemon=True)
    archive = threading.Thread(target=writer, daemon=True)
    camera.start()
    if record_run:
        archive.start()
    timer = ctypes.WinDLL('winmm')
    timer.timeBeginPeriod(1)
    rows = []
    seen = set()
    duplicate_count = 0
    try:
        log_file = (out/'frames.jsonl').open('w', buffering=1) if record_run else nullcontext(None)
        with log_file as log, serial.Serial(args.port, 115200, timeout=.1, write_timeout=1) as port, socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
            port.reset_input_buffer()
            initial = query(port)
            if not all(initial[k] for k in ('configured','link_up','rx_clock_locked')):
                raise RuntimeError('Ethernet link down')
            result(port)
            port.write(b'E' + struct.pack('!I', session))
            time.sleep(.1)
            if query(port)['session'] != session:
                raise RuntimeError('session reset failed')
            sock.setsockopt(socket.SOL_SOCKET, socket.SO_BROADCAST, 1)
            sock.setsockopt(socket.IPPROTO_IP, 31, struct.pack('!I', args.ifindex))
            sock.bind((args.bind, 0))
            with condition:
                if not condition.wait_for(lambda: bool(latest), timeout=5):
                    raise RuntimeError('no camera frames')
            time.sleep(1)
            start = CLOCK()
            deadline = start
            last_idx = 0
            next_sample = 0
            camera_start = latest[0]
            requests = queue.Queue()
            previous_request = threading.Event()
            previous_request.set()
            def receive():
                next_display = 0.
                try:
                    while True:
                        item = requests.get()
                        if item is None:
                            return
                        row, checksum, latch, due, raw = item
                        remaining = due-CLOCK()
                        if remaining>0:
                            time.sleep(remaining)
                        port.write(b'D')
                        port.flush()
                        latch.set()
                        record = decode(port.read(180))
                        if (record['session'], record['frame_id'], record['frame_crc']) != (session,row['frame'],checksum) or not record['completed']:
                            raise RuntimeError(f"unmatched snapshot for frame {row['frame']}: {record}")
                        row.update(received=CLOCK()-start, **record)
                        if record_run:
                            log.write(json.dumps(row)+'\n')
                            rows.append(row)
                        else:
                            on_frame(raw, row)
                        if view and CLOCK() >= next_display:
                            now = CLOCK()
                            if view_ready():
                                meta = json.dumps(row,separators=(',',':')).encode()
                                view.sendto(b'A7PV'+struct.pack('!I',len(meta))+meta+raw,('127.0.0.1',39427))
                            else:
                                view_closed.set()
                            next_display = now+1/15
                except Exception as exc:
                    errors.append(str(exc))
            uart = threading.Thread(target=receive, daemon=True)
            uart.start()
            fid = 0
            try:
                if record_run:
                    print('LIVE', out, mode, flush=True)
                while not errors and not view_closed.is_set():
                    delay = deadline - CLOCK()
                    if delay > 0:
                        time.sleep(delay)
                    if not previous_request.wait(.3):
                        errors.append('UART request stalled')
                        break
                    with condition:
                        if not condition.wait_for(lambda: latest[0] > last_idx, timeout=2):
                            raise RuntimeError('stalled camera')
                        idx, captured, image = latest
                    if (args.seconds and CLOCK() - start >= args.seconds) or view_closed.is_set():
                        break
                    last_idx = idx
                    h, w = image.shape[:2]
                    side = min(h,w)
                    x, y = (w-side)//2, (h-side)//2
                    square = cv2.cvtColor(image[y:y+side,x:x+side], cv2.COLOR_BGR2GRAY)
                    small = cv2.resize(square, (124,124), interpolation=cv2.INTER_AREA)
                    raw = cv2.convertScaleAbs(small,alpha=args.gain).tobytes()
                    checksum = crc32(raw)
                    if record_run:
                        if checksum in seen:
                            duplicate_count += 1
                        seen.add(checksum)
                    sent = CLOCK()
                    for packet in image_packets(raw, session, fid):
                        sock.sendto(packet, ('255.255.255.255', 5000))
                    sampled = record_run and sent-start >= next_sample
                    if sampled:
                        samples.put_nowait((fid, square))
                        next_sample += 1 if next_sample < 30 else 4
                    row = dict(frame=fid, source=idx, captured=captured-start, sent=sent-start,
                               sample=sampled)
                    previous_request = threading.Event()
                    requests.put((row,checksum,previous_request,CLOCK()+.010,raw))
                    fid += 1
                    deadline = max(deadline+1/args.fps, sent+0.8/args.fps)
                    if fid % 1000 == 0 and rows:
                        print('frames', fid, 'fps', round(fid/(CLOCK()-start),2),
                              'IDs', [m['id'] for m in rows[-1]['markers']], flush=True)
            finally:
                requests.put(None)
                uart.join(3)
                if uart.is_alive():
                    raise RuntimeError('UART did not drain')
            if not record_run:
                if errors:
                    raise RuntimeError(errors[0])
                return
            final = query(port)
            elapsed = CLOCK()-start
            taken = latest[0]-camera_start
    finally:
        stop.set()
        camera.join(3)
        cap.release()
        if record_run:
            samples.put(None)
            archive.join()
        if view:
            view.close()
        timer.timeEndPeriod(1)
    n = len(rows)
    ticks = final['last_tick']-final['first_tick']
    integrity = (n > 0 and fid == n == final['frames_ok'] == rows[-1]['completed'] and
                 final['session'] == session and not rows[-1]['dropped'] and
                 not any(final[k] for k in ('mac_errors','frame_errors','app_errors','frame_drops','duplicates','conflicts','fifo_overflow')) and not errors)
    summary = dict(session=session, duration=elapsed, requested_seconds=args.seconds, mode=mode, gain=args.gain,
                   camera_delivery_fps=taken/elapsed, results=n, output_fps=n/elapsed,
                   distinct_crc=len(seen), repeated_crc=duplicate_count,
                   distinct_fps=len(seen)/elapsed, board_fps=(n-1)*5e7/ticks if ticks else None,
                   capture_to_uart_p95_ms=float(np.percentile([(r['received']-r['captured'])*1000 for r in rows],95)) if n else None,
                   integrity=integrity, passed=integrity and len(seen)/elapsed >= 40 and elapsed>=600 and not view_closed.is_set(),
                   errors=errors, ethernet=final)
    (out/'summary.json').write_text(json.dumps(summary,indent=2))
    print(json.dumps(summary), flush=True)


if __name__ == '__main__':
    main()
