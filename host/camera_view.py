"""Interactive camera -> FPGA -> UART viewer for the local A7-Lite bench."""
import argparse
from collections import deque
import ctypes
import json
from pathlib import Path
import subprocess
import sys
import threading
import time
import tkinter as tk
from types import SimpleNamespace

from live import run
from preview import frame_photo


def connection():
    from serial.tools import list_ports
    ports = [p.device for p in list_ports.comports() if p.vid == 0x1A86]
    if len(ports) != 1:
        raise RuntimeError('Подключи USB UART платы. Нужен один доступный адаптер CH340.')
    command = """
    $ErrorActionPreference = 'Stop'
    @(Get-NetAdapter -Physical | Where-Object {
        $_.Status -eq 'Up' -and [int]$_.NdisPhysicalMedium -eq 14
    } | ForEach-Object {
        Get-NetIPAddress -AddressFamily IPv4 -InterfaceIndex $_.ifIndex |
            Where-Object { $_.AddressState -eq 'Preferred' -and -not $_.SkipAsSource } |
            Select-Object IPAddress,InterfaceIndex
    }) | ConvertTo-Json -Compress
    """
    res = subprocess.run(['powershell.exe','-NoProfile','-NonInteractive','-Command',command],
                         capture_output=True, creationflags=subprocess.CREATE_NO_WINDOW,
                         check=True, timeout=20)
    interfaces = json.loads(res.stdout) if res.stdout.strip() else []
    if isinstance(interfaces,dict):
        interfaces = [interfaces]
    if len(interfaces) != 1:
        raise RuntimeError('Для прямого подключения нужен один активный проводной Ethernet с IPv4.')
    return ports[0], interfaces[0]['IPAddress'], interfaces[0]['InterfaceIndex']


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--project',type=Path,default=Path(__file__).resolve().parents[1])
    args = ap.parse_args()
    root = tk.Tk()
    title = 'ArUco — живой просмотр'
    root.title(title)
    root.configure(bg='#182027')
    canvas = tk.Label(root,bg='#182027',width=496,height=496)
    placeholder = tk.PhotoImage(width=496,height=496)
    canvas.configure(image=placeholder)
    canvas.pack(padx=12,pady=(12,4))
    status = tk.StringVar(value='Подключаю камеру и плату…')
    detail = tk.StringVar(value='Kiyo → Ethernet → ПЛИС → UART')
    tk.Label(root,textvariable=status,font=('Segoe UI',14,'bold'),bg='#182027',fg='white',
             wraplength=500).pack()
    tk.Label(root,textvariable=detail,font=('Segoe UI',10),bg='#182027',fg='#d0dce5',
             wraplength=500).pack(padx=10,pady=(2,10))

    closed = threading.Event()
    latest = deque(maxlen=1)
    problems = []

    def acquire():
        try:
            port, address, index = connection()
            config = SimpleNamespace(project=args.project,port=port,bind=address,ifindex=index,
                                     width=1280,height=720,fps=43,exposure=-10,gain=5,
                                     seconds=0,preview=False)
            if not closed.is_set():
                run(config,on_frame=lambda raw,row:latest.append((raw,row)),closed=closed)
        except Exception as exc:
            problems.append(str(exc))

    worker = threading.Thread(target=acquire)
    worker.start()
    def close(event=None):
        closed.set()
        root.withdraw()
        root.quit()
    root.protocol('WM_DELETE_WINDOW',close)
    root.bind('<Escape>',close)
    last_drawn = -1
    rate_frame = None
    rate_time = 0.
    rate = 0.
    updated = time.monotonic()
    def refresh():
        nonlocal last_drawn,rate_frame,rate_time,rate,updated
        now = time.monotonic()
        if problems:
            status.set('Поток остановлен')
            detail.set(problems[0])
            return
        if latest:
            raw,row = latest[0]
            fid = row['frame']
            if fid != last_drawn:
                photo = frame_photo(raw,row)
                if photo is not None:
                    canvas.configure(image=photo)
                    canvas.image = photo
                    ids = ', '.join(str(m['id']) for m in row['markers'])
                    status.set('ПЛИС видит ID '+ids if ids else 'Маркер не обнаружен')
                    t = row['received']
                    if rate_frame is None or t-rate_time >= 1:
                        if rate_frame is not None:
                            rate=(fid-rate_frame)/(t-rate_time)
                        rate_frame,rate_time=fid,t
                        root.title(f'{title} · кадр {fid}')
                    fps = f' · {rate:.1f} результата/с' if rate else ''
                    detail.set(f'124×124 · кадр {fid}{fps} · Esc — закрыть')
                    last_drawn,updated=fid,now
            elif now-updated>2:
                status.set('Ожидаю следующий ответ платы')
                detail.set(f'Последний подтверждённый кадр {last_drawn}')
        root.after(15,refresh)
    root.after(0,refresh)
    try:
        root.mainloop()
    finally:
        closed.set()
        worker.join()
        root.destroy()


if __name__=='__main__':
    # A second double click must not open a second camera or reset the board.
    kernel = ctypes.WinDLL('kernel32',use_last_error=True)
    kernel.CreateMutexW.argtypes = [ctypes.c_void_p,ctypes.c_int,ctypes.c_wchar_p]
    kernel.CreateMutexW.restype = ctypes.c_void_p
    handle = kernel.CreateMutexW(None,False,r'Local\A7LiteArUcoCameraView')
    if not handle:
        raise ctypes.WinError(ctypes.get_last_error())
    if ctypes.get_last_error()!=183:
        try:
            main()
        finally:
            kernel.CloseHandle(ctypes.c_void_p(handle))
