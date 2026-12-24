#!/usr/bin/env python3
"""Tiny fake rtl_tcp server for smoke-testing the web UI without hardware."""
import argparse
import math
import socket
import struct
import threading
import time


def serve(host: str, port: int) -> None:
    srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    srv.bind((host, port))
    srv.listen(1)
    print(f"fake rtl_tcp on {host}:{port}", flush=True)
    while True:
        conn, addr = srv.accept()
        print("client", addr, flush=True)
        conn.sendall(b"RTL0" + struct.pack(">II", 5, 29))
        stop = threading.Event()

        def reader() -> None:
            try:
                while not stop.is_set():
                    data = conn.recv(5)
                    if not data:
                        break
            except OSError:
                pass
            stop.set()

        threading.Thread(target=reader, daemon=True).start()
        try:
            # 2.88 MSPS complex IQ. Slowly sweeping FM carrier + noise.
            rate = 2880000
            chunk = 16384
            phase = 0.0
            t0 = time.monotonic()
            sent = 0
            while not stop.is_set():
                buf = bytearray(chunk * 2)
                for i in range(chunk):
                    # Vary instantaneous frequency to exercise the FM demodulator.
                    f = 30000.0 * math.sin(2 * math.pi * 440.0 * (sent + i) / rate)
                    phase += 2 * math.pi * f / rate
                    if phase > math.pi:
                        phase -= 2 * math.pi
                    ii = int(127.5 + 80.0 * math.cos(phase))
                    qq = int(127.5 + 80.0 * math.sin(phase))
                    buf[2 * i] = ii
                    buf[2 * i + 1] = qq
                conn.sendall(buf)
                sent += chunk
                target = t0 + sent / rate
                delay = target - time.monotonic()
                if delay > 0:
                    time.sleep(delay)
        except OSError:
            pass
        finally:
            stop.set()
            conn.close()


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--host", default="127.0.0.1")
    ap.add_argument("--port", type=int, default=1234)
    a = ap.parse_args()
    serve(a.host, a.port)
