"""Live 3D view of a flight controller's attitude and IMU, in the browser.

Reads the console's 'v' stream (50 Hz: roll, pitch, gyro rates, accelerometer) over USB and serves a page that
draws the bicopter turning with the board. Needs only Python 3 and pyserial (pip install pyserial).

    python imu_viewer.py COM13            # then open http://127.0.0.1:8765 (opened automatically)
    python imu_viewer.py                  # first Espressif / USB-serial port found

The port is opened without resetting the board. Works with any unit whose console takes typed commands
(unit 1 over its native USB; not unit 2, whose console input is switched off). Ctrl+C stops the stream and exits.
"""
import argparse
import collections
import json
import os
import sys
import threading
import time
import webbrowser
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import serial
from serial.tools import list_ports

HERE = os.path.dirname(os.path.abspath(__file__))
USB_IDS = {0x303A, 0x10C4, 0x1A86, 0x0403}  # Espressif native USB, CP210x, CH340, FTDI


class Feed:
    """Latest sample and console messages, shared between the serial thread and the web clients."""

    def __init__(self):
        self.cond = threading.Condition()
        self.samples = collections.deque(maxlen=500)  # (seq, sample): every sample goes to the page, none skipped
        self.seq = 0
        self.logs = collections.deque(maxlen=200)
        self.log_seq = 0
        self.status = 'starting'

    def put_sample(self, sample):
        with self.cond:
            self.seq += 1
            self.samples.append((self.seq, sample))
            self.cond.notify_all()

    def put_log(self, text):
        with self.cond:
            self.log_seq += 1
            self.logs.append((self.log_seq, text))
            self.cond.notify_all()

    def set_status(self, text):
        with self.cond:
            self.status = text
            self.cond.notify_all()


def parse_v(line):
    """'V ms roll pitch gr gp gy ax ay az' (0.01 deg, 0.1 deg/s, mg) -> dict in deg, deg/s, g."""
    parts = line.split()
    if len(parts) != 10:
        return None
    try:
        v = [int(p) for p in parts[1:]]
    except ValueError:
        return None
    return {'t': v[0], 'roll': v[1] / 100, 'pitch': v[2] / 100, 'gr': v[3] / 10, 'gp': v[4] / 10, 'gy': v[5] / 10,
            'ax': v[6] / 1000, 'ay': v[7] / 1000, 'az': v[8] / 1000}


def serial_worker(port, feed, stop):
    while not stop.is_set():
        try:
            s = serial.Serial()
            s.port, s.baudrate, s.timeout = port, 115200, 0.05
            s.dtr = False  # opening must not reset the board
            s.rts = False
            s.open()
        except serial.SerialException:
            feed.set_status(f'waiting for {port}')
            time.sleep(1.0)
            continue
        feed.set_status(f'connected to {port}')
        feed.put_log(f'[viewer] connected to {port}, starting the v stream')
        buf = b''
        last_sample = 0.0
        last_request = 0.0
        try:
            while not stop.is_set():
                now = time.time()
                if (now - last_sample > 1.0) and (now - last_request > 1.0):
                    s.write(b'v\n')  # (re)start the stream, e.g. after the board was reset
                    last_request = now
                buf += s.read(s.in_waiting or 1)  # returns as soon as bytes arrive (or after 50 ms)
                while b'\n' in buf:
                    raw, buf = buf.split(b'\n', 1)
                    line = raw.decode('utf-8', errors='replace').strip()
                    if not line:
                        continue
                    if line.startswith('V '):
                        sample = parse_v(line)
                        if sample:
                            last_sample = now
                            feed.put_sample(sample)
                    elif not all(p.lstrip('-').isdigit() for p in line.split()):  # skip the tail of a cut V line
                        feed.put_log(line)
            try:
                s.write(b'x\n')  # stop the stream when the viewer exits
            except serial.SerialException:
                pass
        except serial.SerialException as e:
            feed.set_status(f'{port} lost ({e.__class__.__name__}), reconnecting')
            feed.put_log(f'[viewer] {port} disconnected, reconnecting')
            time.sleep(0.5)
        finally:
            s.close()


def make_handler(feed):
    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *args):
            pass

        def do_GET(self):
            if self.path in ('/', '/index.html'):
                with open(os.path.join(HERE, 'viewer.html'), 'rb') as f:
                    body = f.read()
                self.send_response(200)
                self.send_header('Content-Type', 'text/html; charset=utf-8')
                self.send_header('Content-Length', str(len(body)))
                self.end_headers()
                self.wfile.write(body)
            elif self.path == '/events':
                self.stream()
            else:
                self.send_error(404)

        def stream(self):
            self.send_response(200)
            self.send_header('Content-Type', 'text/event-stream')
            self.send_header('Cache-Control', 'no-cache')
            self.end_headers()
            seen_seq, seen_log, seen_status, last_status_sent = feed.seq, 0, None, 0.0  # samples from now on
            try:
                while True:
                    with feed.cond:
                        feed.cond.wait_for(lambda: feed.seq != seen_seq or feed.log_seq != seen_log
                                           or feed.status != seen_status, timeout=1.0)
                        samples = [(n, x) for n, x in feed.samples if n > seen_seq]
                        seen_seq = feed.seq
                        logs = [(n, t) for n, t in feed.logs if n > seen_log]
                        status = feed.status
                    out = []
                    for n, text in logs:
                        out.append('event: log\ndata: ' + json.dumps(text) + '\n\n')
                        seen_log = n
                    for _, sample in samples:
                        out.append('data: ' + json.dumps(sample) + '\n\n')
                    if status != seen_status or time.time() - last_status_sent > 1.0:
                        out.append('event: status\ndata: ' + json.dumps(status) + '\n\n')
                        seen_status, last_status_sent = status, time.time()
                    if out:
                        self.wfile.write(''.join(out).encode())
                        self.wfile.flush()
            except (BrokenPipeError, ConnectionResetError, ConnectionAbortedError):
                pass

    return Handler


def find_port():
    for p in list_ports.comports():
        if p.vid in USB_IDS:
            return p.device
    return None


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('port', nargs='?', help='serial port, e.g. COM13 (default: first ESP32 USB port)')
    ap.add_argument('--http-port', type=int, default=8765)
    ap.add_argument('--no-browser', action='store_true', help='do not open the page automatically')
    args = ap.parse_args()

    port = args.port or find_port()
    if not port:
        sys.exit('no ESP32 USB port found - plug the flight controller in or name the port, e.g. COM13')

    feed = Feed()
    stop = threading.Event()
    worker = threading.Thread(target=serial_worker, args=(port, feed, stop), daemon=True)
    worker.start()

    server = ThreadingHTTPServer(('127.0.0.1', args.http_port), make_handler(feed))
    server.daemon_threads = True
    url = f'http://127.0.0.1:{args.http_port}'
    print(f'IMU viewer: {port} -> {url}   (Ctrl+C to stop)')
    if not args.no_browser:
        webbrowser.open(url)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        stop.set()
        worker.join(timeout=2)
        server.server_close()


if __name__ == '__main__':
    main()
