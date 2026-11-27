"""Show the actual 124x124 input with the FPGA result for the same frame."""
import argparse
import json
from pathlib import Path
import socket
import struct
import time
import tkinter as tk
import zlib

import cv2
import numpy as np

PORT = 39427


def frame_photo(raw, row):
    if zlib.crc32(raw)!=row['frame_crc']:
        return
    frame = np.frombuffer(raw,np.uint8).reshape(124,124)
    rgb = cv2.cvtColor(cv2.resize(frame,(496,496),interpolation=cv2.INTER_NEAREST),cv2.COLOR_GRAY2RGB)
    for m in row['markers']:
        points = np.rint(np.array(m['corners'])*4+1.5).astype('int32')
        cv2.polylines(rgb,[points],True,(40,255,115),2,cv2.LINE_AA)
        cv2.circle(rgb,tuple(points[0]),5,(255,190,50),-1)
        x,y = points[0]
        cv2.putText(rgb,f"ID {m['id']}",(max(2,min(425,x)),max(20,y-7)),0,.65,(40,255,115),2)
    return tk.PhotoImage(data=b'P6\n496 496\n255\n'+rgb.tobytes(),format='PPM')


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('run',type=Path,nargs='?')
    args = ap.parse_args()
    sock = socket.socket(socket.AF_INET,socket.SOCK_DGRAM)
    sock.bind(('127.0.0.1',PORT))
    sock.setblocking(False)
    log = (args.run/'frames.jsonl').open() if args.run else None
    gain = 1
    if args.run and (args.run/'settings.json').exists():
        gain = json.loads((args.run/'settings.json').read_text())['gain']
    root = tk.Tk()
    root.title('ArUco • Камера и результат ПЛИС')
    root.geometry('550x635')
    root.configure(bg='#182027')
    root.attributes('-topmost',True)
    root.after(4000,lambda:root.attributes('-topmost',False))
    canvas = tk.Label(root,bg='#182027')
    canvas.pack(pady=(12,4))
    status = tk.StringVar(value='Ожидаю изображение с камеры…')
    tk.Label(root,textvariable=status,font=('Segoe UI',15,'bold'),bg='#182027',fg='white').pack()
    detail = tk.StringVar()
    tk.Label(root,textvariable=detail,font=('Segoe UI',10),bg='#182027',fg='#d0dce5').pack(pady=4)
    root.bind('<Escape>',lambda event:root.destroy())
    pending = None
    last_live = 0.

    def draw(raw, row, mode):
        photo = frame_photo(raw, row)
        if photo is None:
            return
        canvas.configure(image=photo)
        canvas.image = photo
        ids = ', '.join(str(m['id']) for m in row['markers'])
        status.set('ПЛИС видит ID '+ids if ids else 'ПЛИС не обнаружила маркер')
        detail.set(f"{mode}  •  кадр {row['frame']}  •  124×124  •  Esc закрывает окно")

    def tick():
        nonlocal pending,last_live
        packet = None
        while True:
            try:
                packet = sock.recv(32000)
            except BlockingIOError:
                break
        if packet and packet[:4]==b'A7PV' and len(packet)>15384:
            n, = struct.unpack_from('!I',packet,4)
            if len(packet)==8+n+15376:
                row = json.loads(packet[8:8+n])
                draw(packet[8+n:],row,'Прямой эфир')
                last_live=time.monotonic()
        if log and not last_live:
            while True:
                pos = log.tell()
                line = log.readline()
                if not line.endswith('\n'):
                    log.seek(pos)
                    break
                row = json.loads(line)
                if row['sample']:
                    pending=row
            if pending:
                file = args.run / ("%06d.png" % pending['frame'])
                if file.exists():
                    im = cv2.imread(str(file),0)
                    if im is not None:
                        low = cv2.resize(im,(124,124),interpolation=cv2.INTER_AREA)
                        draw(cv2.convertScaleAbs(low,alpha=gain).tobytes(),pending,'Контрольный кадр каждые 4 с')
                        pending=None
            if (args.run/'summary.json').exists():
                detail.set('Прогон завершён • показан последний контрольный кадр')
        elif last_live and time.monotonic()-last_live>2:
            detail.set('Поток остановлен • показан последний полученный кадр')
        root.after(70,tick)
    root.after(0,tick)
    try:
        root.mainloop()
    finally:
        sock.close()
        if log:
            log.close()


if __name__=='__main__':
    main()
