"""Tk panel and bounded latest-frame SSH reader. No ROS or robot commands."""
from collections import deque
import io
import json
from pathlib import Path
import shlex
import subprocess
import threading
import time
import tkinter as tk
from tkinter import ttk

from camera_relay import HEADER, MAGIC, MAX_META, MAX_JPEG

RELAY = Path(__file__).with_name('camera_relay.py')


def read_exact(stream, size):
    data = bytearray()
    while len(data) < size:
        chunk = stream.read(size - len(data))
        if not chunk:
            raise EOFError('Camera stream ended')
        data.extend(chunk)
    return bytes(data)


def read_frame(stream):
    magic, meta_len, jpeg_len = HEADER.unpack(read_exact(stream, HEADER.size))
    if magic != MAGIC or not (0 < meta_len <= MAX_META and 0 < jpeg_len <= MAX_JPEG):
        raise ValueError('Invalid camera stream header')
    meta = json.loads(read_exact(stream, meta_len))
    jpeg = read_exact(stream, jpeg_len)
    if not isinstance(meta, dict) or not jpeg.startswith(b'\xff\xd8') or not jpeg.endswith(b'\xff\xd9'):
        raise ValueError('Invalid camera stream payload')
    return meta, jpeg


def ssh_command(host, source, name):
    if not host or host.startswith('-') or any(ch.isspace() for ch in host):
        raise ValueError('Invalid SSH host')
    if name not in ('rgb1', 'rgb2'):
        raise ValueError('Invalid camera name')
    return ['ssh', '-T', '-o', 'BatchMode=yes', '-o', 'ConnectTimeout=7',
            '-o', 'ServerAliveInterval=3', '-o', 'ServerAliveCountMax=2', host,
            shlex.join(['python3', '-u', '-c', RELAY.read_text(), source, name])]


class CameraStream:
    def __init__(self, host, source, name):
        self.lock = threading.Lock()
        self.latest = None
        self.error = None
        self.stderr = deque(maxlen=12)
        self.started = time.monotonic()
        self.received = 0
        self.closed = False
        self.process = subprocess.Popen(ssh_command(host, source, name), stdin=subprocess.PIPE,
                                        stdout=subprocess.PIPE, stderr=subprocess.PIPE)
        threading.Thread(target=self._diagnostics, daemon=True).start()
        threading.Thread(target=self._read, daemon=True).start()

    def _diagnostics(self):
        # Drain stderr so libcamera/SSH logs cannot block the video stream.
        try:
            while True:
                line = self.process.stderr.readline(2048)
                if not line:
                    break
                with self.lock:
                    self.stderr.append(line.decode(errors='replace').strip())
        except (OSError, ValueError):
            pass

    def _read(self):
        try:
            while not self.closed:
                meta, jpeg = read_frame(self.process.stdout)
                with self.lock:
                    self.received += 1
                    self.latest = (self.received, time.monotonic(), meta, jpeg)
        except (EOFError, OSError, ValueError) as exc:
            with self.lock:
                self.error = str(exc)
        finally:
            try:
                self.process.stdout.close()
            except OSError:
                pass

    def snapshot(self):
        with self.lock:
            return self.latest, self.error, ' | '.join(self.stderr)[-1000:]

    def close(self):
        if self.closed:
            return
        self.closed = True
        # EOF tells the remote relay to release its own camera. Never kill a
        # Pi camera server or patrol. The local SSH process is the only target.
        try:
            self.process.stdin.close()
        except OSError:
            pass
        def reap():
            try:
                self.process.wait(timeout=2)
            except subprocess.TimeoutExpired:
                self.process.terminate()
                try:
                    self.process.wait(timeout=2)
                except subprocess.TimeoutExpired:
                    self.process.kill()
                    self.process.wait()
            finally:
                self.process.stderr.close()
        threading.Thread(target=reap, daemon=True).start()


class CameraPanel(ttk.LabelFrame):
    def __init__(self, parent, host, source):
        super().__init__(parent, text='Live Pi camera', padding=8)
        self.host, self.source = host, source
        self.stream = None
        self.last = 0
        self.image = None
        self.original = None
        self.times = deque(maxlen=30)
        self.columnconfigure(0, weight=1)
        self.rowconfigure(1, weight=1)
        bar = ttk.Frame(self)
        bar.grid(row=0, column=0, sticky='ew', pady=(0, 5))
        self.name = tk.StringVar(value='rgb2')
        self.select = ttk.Combobox(bar, textvariable=self.name, values=('rgb2','rgb1'), width=7, state='readonly')
        self.select.pack(side='left', padx=(0, 4))
        self.start_btn = ttk.Button(bar, text='Start camera', command=self.start)
        self.start_btn.pack(side='left', padx=3)
        self.stop_btn = ttk.Button(bar, text='Stop', command=self.stop, state='disabled')
        self.stop_btn.pack(side='left', padx=3)
        self.canvas = tk.Canvas(self, width=420, height=260, bg='#171d26', highlightthickness=0)
        self.canvas.grid(row=1, column=0, sticky='nsew')
        self.canvas.bind('<Configure>', lambda _: self.draw())
        self.status = tk.StringVar(value='RGB2 = navigation camera; RGB1 = arm camera. Preview only.')
        ttk.Label(self, textvariable=self.status, wraplength=400, justify='left').grid(row=2,column=0,sticky='ew',pady=5)
        self.after(80, self.poll)

    def draw(self):
        c = self.canvas
        c.delete('all')
        w, h = max(1,c.winfo_width()), max(1,c.winfo_height())
        if self.original is None:
            c.create_text(w/2,h/2,text='Camera preview\nPress Start camera',fill='#cbd5e1',justify='center')
            self.image = None
        else:
            im = self.original.copy()
            im.thumbnail((w,h), getattr(self.Image, "Resampling", self.Image).BILINEAR)
            self.image = self.ImageTk.PhotoImage(im, master=c)
            c.create_image(w/2,h/2,image=self.image)

    def start(self):
        if self.stream is not None:
            return
        try:
            from PIL import Image, ImageTk
            self.Image, self.ImageTk = Image, ImageTk
            self.stream = CameraStream(self.host.get().strip(), self.source, self.name.get())
        except ImportError:
            self.status.set('Install on laptop: sudo apt install python3-pil python3-pil.imagetk')
            return
        except (OSError, ValueError) as exc:
            self.status.set(f'Cannot start camera: {exc}')
            return
        self.last = 0
        self.times.clear()
        self.start_btn.configure(state='disabled')
        self.select.configure(state='disabled')
        self.stop_btn.configure(state='normal')
        self.status.set(f'Connecting to {self.name.get()} via SSH…')

    def stop(self, message='Camera stopped.'):
        if self.stream is not None:
            self.stream.close()
            self.stream = None
        self.original = None
        self.draw()
        self.select.configure(state='readonly')
        self.start_btn.configure(state='normal')
        self.stop_btn.configure(state='disabled')
        self.status.set(message)

    def poll(self):
        if self.stream is not None:
            latest, error, logs = self.stream.snapshot()
            now = time.monotonic()
            if error or self.stream.process.poll() is not None:
                self.stop('Camera disconnected: '+(logs or error or 'SSH exited'))
            elif latest is None and now-self.stream.started > 18:
                self.stop('No camera frames. Check SSH / Pi camera ownership. '+logs)
            elif latest is not None:
                seq, received, meta, jpeg = latest
                if now-received > 6:
                    self.stop('Camera stream stalled. '+logs)
                elif seq != self.last:
                    try:
                        with self.Image.open(io.BytesIO(jpeg)) as im:
                            if im.width*im.height > 40_000_000:
                                raise ValueError('Preview image too large')
                            self.original = im.convert('RGB')
                        if meta.get('rotate_180'):
                            self.original = self.original.transpose(getattr(self.Image, "Transpose", self.Image).ROTATE_180)
                        self.last = seq
                        self.times.append(received)
                        fps = (len(self.times)-1)/max(.001,self.times[-1]-self.times[0]) if len(self.times)>1 else 0
                        self.draw()
                        self.status.set(f"{meta.get('name','camera')} | {meta.get('source','SSH')} | {self.original.width}×{self.original.height} | {fps:.1f} displayed FPS")
                    except (OSError, ValueError, TypeError) as exc:
                        self.stop(f'Image decode failed: {exc}')
        self.after(80, self.poll)

    def close(self):
        if self.stream is not None:
            self.stream.close()
            self.stream = None
