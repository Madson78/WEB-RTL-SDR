#!/usr/bin/env python3
"""WebSDR direct client for Radiola Linux.

Implements the WebSDR protocol used by the Android project:
  * tmp/bandinfo.js parser
  * RFC6455 WebSocket client (stdlib sockets)
  * stateful audio decoder (A-law + adaptive 20-tap predictor)
  * palette waterfall decoder (format 9, 1024 bins)
  * server directory parser
"""
from __future__ import annotations

import base64
import ctypes
import html
import json
import math
import os
import re
import socket
import ssl
import struct
import threading
import time
import urllib.parse
import urllib.request
from collections.abc import Callable

USER_AGENT = "Radiola-Linux/0.8"
DIRECTORY_URL = "http://websdr.ewi.utwente.nl/~~websdrlistk?v=1&fmt=2&chseq=0"


# --------------------------------------------------------------------------
# WebSocket client (RFC 6455, text + binary, ping/pong, no extensions)
# --------------------------------------------------------------------------
class WebSocket:
    sock: socket.socket
    _buf: bytes
    _send_lock: threading.Lock
    closed: bool

    def __new__(
        cls, url: str, origin: str | None = None, timeout: float = 10.0, _redirects: int = 0
    ) -> WebSocket:
        parsed = urllib.parse.urlparse(url)
        # WebSDR base URLs are http/https; treat them as ws/wss respectively.
        secure = parsed.scheme in ("wss", "https")
        host = parsed.hostname or ""
        port = parsed.port or (443 if secure else 80)
        path = parsed.path or "/"
        if parsed.query:
            path += "?" + parsed.query
        raw = socket.create_connection((host, port), timeout=timeout)
        if secure:
            ctx = ssl.create_default_context()
            raw = ctx.wrap_socket(raw, server_hostname=host)
        raw.settimeout(timeout)
        key = base64.b64encode(os.urandom(16)).decode()
        headers = [
            f"GET {path} HTTP/1.1",
            f"Host: {host}" + (f":{port}" if port not in (80, 443) else ""),
            "Upgrade: websocket",
            "Connection: Upgrade",
            f"Sec-WebSocket-Key: {key}",
            "Sec-WebSocket-Version: 13",
            f"User-Agent: Mozilla/5.0 (compatible; {USER_AGENT})",
        ]
        if origin:
            headers.append(f"Origin: {origin}")
        raw.sendall(("\r\n".join(headers) + "\r\n\r\n").encode("latin-1"))
        buf = b""
        while b"\r\n\r\n" not in buf:
            chunk = raw.recv(4096)
            if not chunk:
                raw.close()
                raise ConnectionError("WebSocket handshake closed")
            buf += chunk
            if len(buf) > 65536:
                raw.close()
                raise ConnectionError("WebSocket handshake too large")
        head, rest = buf.split(b"\r\n\r\n", 1)
        lines = head.split(b"\r\n")
        status = lines[0].decode("latin-1", "replace")
        if " 101 " not in status:
            hdrs = {}
            for line in lines[1:]:
                if b":" in line:
                    k, v = line.split(b":", 1)
                    hdrs[k.strip().lower()] = v.strip()
            raw.close()
            if _redirects < 4 and (" 301 " in status or " 302 " in status or " 307 " in status or " 308 " in status) and b"location" in hdrs:
                location = hdrs[b"location"].decode("latin-1", "replace")
                new_url = urllib.parse.urljoin(url, location)
                if new_url.startswith("ws://") or new_url.startswith("wss://") or new_url.startswith("http://") or new_url.startswith("https://"):
                    # Follow redirect; if scheme switched to https, the origin follows.
                    new_parsed = urllib.parse.urlparse(new_url)
                    new_origin = origin
                    if new_parsed.scheme in ("https", "wss"):
                        new_origin = f"https://{new_parsed.netloc}"
                    return cls(new_url, origin=new_origin, timeout=timeout, _redirects=_redirects + 1)
            raise ConnectionError(f"WebSocket handshake failed: {status}")
        ws = super().__new__(cls)
        ws.sock = raw
        ws._buf = rest
        ws._send_lock = threading.Lock()
        ws.closed = False
        raw.settimeout(None)
        return ws

    def __init__(self, url: str, origin: str | None = None, timeout: float = 10.0, _redirects: int = 0) -> None:
        # Connection (and redirects) are handled in __new__.
        pass

    def _read_exact(self, count: int) -> bytes:
        data = bytearray()
        if self._buf:
            take = min(count, len(self._buf))
            data += self._buf[:take]
            self._buf = self._buf[take:]
        while len(data) < count:
            chunk = self.sock.recv(count - len(data))
            if not chunk:
                raise EOFError("WebSocket closed")
            data += chunk
        return bytes(data)

    def _send_frame(self, opcode: int, payload: bytes) -> None:
        head = bytearray([0x80 | (opcode & 0x0F)])
        length = len(payload)
        if length < 126:
            head.append(0x80 | length)
        elif length < 65536:
            head.append(0x80 | 126)
            head += struct.pack(">H", length)
        else:
            head.append(0x80 | 127)
            head += struct.pack(">Q", length)
        mask = os.urandom(4)
        head += mask
        masked = bytes(b ^ mask[i & 3] for i, b in enumerate(payload))
        with self._send_lock:
            if self.closed:
                raise OSError("WebSocket is closed")
            self.sock.sendall(bytes(head) + masked)

    def send_text(self, text: str) -> None:
        self._send_frame(0x1, text.encode("utf-8"))

    def recv(self) -> tuple[int, bytes]:
        fragments = bytearray()
        message_opcode = 0
        while True:
            header = self._read_exact(2)
            fin = (header[0] & 0x80) != 0
            opcode = header[0] & 0x0F
            masked = (header[1] & 0x80) != 0
            length = header[1] & 0x7F
            if length == 126:
                length = struct.unpack(">H", self._read_exact(2))[0]
            elif length == 127:
                length = struct.unpack(">Q", self._read_exact(8))[0]
            mask = self._read_exact(4) if masked else b""
            payload = self._read_exact(length) if length else b""
            if masked:
                payload = bytes(b ^ mask[i & 3] for i, b in enumerate(payload))
            if opcode == 0x8:
                raise EOFError("WebSocket close frame")
            if opcode == 0x9:
                try:
                    self._send_frame(0xA, payload)
                except OSError:
                    pass
                continue
            if opcode == 0xA:
                continue
            if opcode == 0x0:
                fragments += payload
                if fin:
                    return message_opcode, bytes(fragments)
                continue
            if opcode in (0x1, 0x2):
                if fin:
                    return opcode, payload
                message_opcode = opcode
                fragments = bytearray(payload)
            # other reserved opcodes are ignored

    def close(self) -> None:
        if self.closed:
            return
        self.closed = True
        try:
            self._send_frame(0x8, b"")
        except Exception:  # noqa: BLE001
            pass
        try:
            self.sock.shutdown(socket.SHUT_RDWR)
        except OSError:
            pass
        try:
            self.sock.close()
        except OSError:
            pass


# --------------------------------------------------------------------------
# Bit reader (MSB-first)
# --------------------------------------------------------------------------
class Bits:
    __slots__ = ("data", "pos")

    def __init__(self, data: bytes, pos: int = 0) -> None:
        self.data = data
        self.pos = pos

    def read(self, count: int) -> int:
        if count < 0 or self.pos + count > len(self.data) * 8:
            raise ValueError("Truncated WebSDR bitstream")
        value = 0
        for _ in range(count):
            byte = self.data[self.pos >> 3]
            bit = (byte >> (7 - (self.pos & 7))) & 1
            value = (value << 1) | bit
            self.pos += 1
        return value

    def peek32(self) -> int:
        value = 0
        total = len(self.data) * 8
        base = self.pos
        for offset in range(32):
            bitpos = base + offset
            bit = ((self.data[bitpos >> 3] >> (7 - (bitpos & 7))) & 1) if bitpos < total else 0
            value = (value << 1) | bit
        return value


def _int32(value) -> int:
    if isinstance(value, float):
        # Kotlin Double.toLong().toInt(): truncate toward zero, then wrap.
        n = int(value)
    else:
        n = int(value)
    n &= 0xFFFFFFFF
    return n - 0x100000000 if n >= 0x80000000 else n


def _int16(value: int) -> int:
    value &= 0xFFFF
    return value - 0x10000 if value >= 0x8000 else value


def _alaw(value: int) -> int:
    code = value ^ 0x55
    exponent = (code >> 4) & 7
    magnitude = (code & 15) << 4
    magnitude += 8 if exponent == 0 else 264
    if exponent > 1:
        magnitude <<= (exponent - 1)
    return _int16(magnitude if (code & 128) else -magnitude)


# --------------------------------------------------------------------------
# Audio decoder (port of WebSdrProtocol.kt)
# --------------------------------------------------------------------------
class AudioDecoder:
    def __init__(self) -> None:
        self.sample_rate = 8000
        self.signal = -1
        self.quantizer = 0
        self.flags = 0
        self.rice = 0
        self.integrator = 0.0
        self.coeff = [0.0] * 20
        self.history = [0.0] * 20

    @property
    def signal_dbm(self) -> float | None:
        return (self.signal / 10.0 - 127.0) if self.signal >= 0 else None

    def _reset(self) -> None:
        self.coeff = [0.0] * 20
        self.history = [0.0] * 20
        self.integrator = 0.0

    def decode(self, data: bytes):
        if len(data) > 1_000_000:
            raise ValueError("WebSDR audio message too large")
        records = []
        offset = 0
        n = len(data)
        while offset < n:
            tag = data[offset]

            def need(count: int) -> None:
                if offset + count > n:
                    raise ValueError("Truncated WebSDR audio record")

            if tag >= 0xF0:
                need(2)
                self.signal = ((tag & 15) << 8) | data[offset + 1]
                offset += 2
            elif tag == 0x80:
                need(129)
                samples = [_alaw(data[offset + 1 + i]) for i in range(128)]
                records.append((self.sample_rate, samples))
                self._reset()
                offset += 129
            elif tag == 0x81:
                need(3)
                rate = (data[offset + 1] << 8) | data[offset + 2]
                if not (4000 <= rate <= 48000):
                    raise ValueError(f"Unsupported WebSDR audio rate: {rate}")
                self.sample_rate = rate
                offset += 3
            elif tag == 0x82:
                need(3)
                self.quantizer = (data[offset + 1] << 8) | data[offset + 2]
                offset += 3
            elif tag == 0x83:
                need(2)
                self.flags = data[offset + 1]
                offset += 2
            elif tag == 0x84:
                records.append((self.sample_rate, [0] * 128))
                self._reset()
                offset += 1
                if offset == n - 1 and data[offset] == 0:
                    return records
            elif tag in (0x85, 0x87):
                need(7)
                offset += 7
            elif tag == 0x86:
                offset += 1
            elif tag < 0x80 or (0x90 <= tag <= 0xDF):
                header_bits = 1 if tag < 0x80 else 4
                if header_bits == 4:
                    self.rice = 14 - (tag >> 4)
                if not (1 <= self.rice <= 5) or self.quantizer <= 0:
                    raise ValueError("Missing WebSDR codec initialization")
                bits = Bits(data, offset * 8 + header_bits)
                samples = []
                for _ in range(128):
                    lookahead = bits.peek32()
                    limit = 15 - self.rice
                    if lookahead == 0:
                        zeros = 0
                    else:
                        zeros = min(limit, 32 - lookahead.bit_length())
                    if zeros < limit:
                        bits.read(zeros + 1)
                        quotient = zeros
                    else:
                        bits.read(zeros)
                        quotient = bits.read(8)

                    def threshold(k: int) -> int:
                        return {2: 8, 3: 4, 4: 2, 5: 1}.get(k, 999)

                    shift = min(
                        self.rice - 1,
                        (1 if quotient >= threshold(self.rice) else 0)
                        + (1 if quotient >= threshold(self.rice - 1) else 0),
                    )
                    magnitude = (quotient << (self.rice - 1)) + (
                        bits.read(self.rice - 1 - shift) << shift
                    )
                    residual = magnitude if bits.read(1) == 0 else -magnitude - (1 << shift)

                    prediction = 0.0
                    for tap in range(20):
                        prediction += self.coeff[tap] * self.history[tap]
                    fixed = _int32(prediction)
                    predicted = (fixed >> 12) if fixed >= 0 else ((fixed + 4095) >> 12)
                    scaled = residual * float(self.quantizer) + self.quantizer / 2.0
                    adaptation = _int32(scaled) >> 4
                    rate_shift = 12 if (self.flags & 16) else 14
                    for tap in range(19, -1, -1):
                        self.coeff[tap] += -(_int32(self.coeff[tap]) >> 7) + (
                            _int32(self.history[tap] * adaptation) >> rate_shift
                        )
                        if tap > 0:
                            self.history[tap] = self.history[tap - 1]
                    self.history[0] = predicted + scaled
                    sample_val = _int32(self.history[0] + (_int32(self.integrator) >> 4))
                    samples.append(_int16(sample_val))
                    if self.flags & 16:
                        self.integrator = 0.0
                    else:
                        self.integrator += _int32(_int32(self.history[0]) << 4) >> 3
                records.append((self.sample_rate, samples))
                offset = (bits.pos + 7) // 8
            else:
                raise ValueError(f"Unknown WebSDR audio record: {tag}")
        return records


# --------------------------------------------------------------------------
# Optional native decoder (fast path; same math in websdr_codec.cpp)
# --------------------------------------------------------------------------
_native_lib = None
_native_checked = False


def _get_native_lib() -> ctypes.CDLL | None:
    global _native_lib, _native_checked
    if _native_checked:
        return _native_lib
    _native_checked = True
    path = os.environ.get(
        "RADIOLA_LIB",
        os.path.join(os.path.dirname(os.path.abspath(__file__)), "build", "libsdr_linux.so"),
    )
    try:
        lib = ctypes.CDLL(path)
        lib.ws_audio_create.restype = ctypes.c_void_p
        lib.ws_audio_destroy.argtypes = [ctypes.c_void_p]
        lib.ws_audio_decode.argtypes = [
            ctypes.c_void_p, ctypes.c_char_p, ctypes.c_int,
            ctypes.POINTER(ctypes.c_int16), ctypes.c_int,
            ctypes.POINTER(ctypes.c_int), ctypes.POINTER(ctypes.c_int),
        ]
        lib.ws_audio_decode.restype = ctypes.c_int
        lib.ws_audio_decode_to_pcm.argtypes = [
            ctypes.c_void_p, ctypes.c_char_p, ctypes.c_int,
            ctypes.POINTER(ctypes.c_int16), ctypes.c_int,
            ctypes.POINTER(ctypes.c_int), ctypes.POINTER(ctypes.c_int),
        ]
        lib.ws_audio_decode_to_pcm.restype = ctypes.c_int
        lib.ws_waterfall_create.argtypes = [ctypes.c_int]
        lib.ws_waterfall_create.restype = ctypes.c_void_p
        lib.ws_waterfall_destroy.argtypes = [ctypes.c_void_p]
        lib.ws_waterfall_set_format.argtypes = [ctypes.c_void_p, ctypes.c_int]
        lib.ws_waterfall_set_format.restype = None
        lib.ws_waterfall_decode.argtypes = [
            ctypes.c_void_p, ctypes.c_char_p, ctypes.c_int,
            ctypes.POINTER(ctypes.c_int), ctypes.POINTER(ctypes.c_int),
            ctypes.POINTER(ctypes.c_int), ctypes.POINTER(ctypes.c_int),
        ]
        lib.ws_waterfall_decode.restype = ctypes.c_int
        lib.ws_waterfall_to_db.argtypes = [
            ctypes.POINTER(ctypes.c_int), ctypes.c_int, ctypes.POINTER(ctypes.c_float),
        ]
        lib.ws_waterfall_to_db.restype = None
    except Exception:  # noqa: BLE001
        lib = None
    _native_lib = lib
    return lib


class NativeAudioDecoder:
    def __init__(self) -> None:
        lib = _get_native_lib()
        if lib is None:
            raise RuntimeError("Native decoder library is not available")
        self.lib = lib
        self.dec = self.lib.ws_audio_create()
        self.buf = (ctypes.c_int16 * 65536)()
        self.pcm_buf = (ctypes.c_int16 * 131072)()
        self.sample_rate = 8000
        self.signal = -1

    @property
    def signal_dbm(self) -> float | None:
        return (self.signal / 10.0 - 127.0) if self.signal >= 0 else None

    def decode(self, data: bytes):
        rate = ctypes.c_int()
        signal = ctypes.c_int()
        n = self.lib.ws_audio_decode(
            self.dec, data, len(data), self.buf, 65536,
            ctypes.byref(rate), ctypes.byref(signal),
        )
        if n < 0:
            raise ValueError("Invalid WebSDR audio")
        self.sample_rate = rate.value
        self.signal = signal.value
        if n == 0:
            return []
        return [(self.sample_rate, list(self.buf[:n]))]

    def decode_to_pcm(self, data: bytes):
        rate = ctypes.c_int()
        signal = ctypes.c_int()
        n = self.lib.ws_audio_decode_to_pcm(
            self.dec, data, len(data), self.pcm_buf, 131072,
            ctypes.byref(rate), ctypes.byref(signal),
        )
        if n < 0:
            raise ValueError("Invalid WebSDR audio")
        self.sample_rate = rate.value
        self.signal = signal.value
        if n == 0:
            return self.sample_rate, self.signal, b""
        return self.sample_rate, self.signal, ctypes.string_at(self.pcm_buf, n * 2)

    def __del__(self) -> None:
        try:
            if getattr(self, "dec", None):
                self.lib.ws_audio_destroy(self.dec)
                self.dec = None
        except Exception:  # noqa: BLE001
            pass


def make_audio_decoder():
    lib = _get_native_lib()
    if lib is not None:
        return NativeAudioDecoder()
    return AudioDecoder()


class NativeWaterfallDecoder:
    def __init__(self, width: int = 1024, fmt: int = 9) -> None:
        lib = _get_native_lib()
        if lib is None:
            raise RuntimeError("Native decoder library is not available")
        self.lib = lib
        self.width = width
        self.format = 12 if fmt == 12 else 9
        self.dec = self.lib.ws_waterfall_create(width)
        self.lib.ws_waterfall_set_format(self.dec, self.format)
        self.levels_buf = (ctypes.c_int * width)()
        self.db_buf = (ctypes.c_float * width)()
        self.zoom = 0
        self.start = 0
        self.position_known = False

    def decode_db(self, packet: bytes):
        zoom = ctypes.c_int()
        start = ctypes.c_int()
        known = ctypes.c_int()
        rc = self.lib.ws_waterfall_decode(
            self.dec, packet, len(packet), self.levels_buf,
            ctypes.byref(zoom), ctypes.byref(start), ctypes.byref(known),
        )
        if rc < 0:
            raise ValueError("Invalid WebSDR waterfall packet")
        self.zoom = zoom.value
        self.start = start.value
        self.position_known = bool(known.value)
        if rc == 0:
            return None
        if self.format == 12:
            return [float(v) for v in self.levels_buf[:self.width]]
        self.lib.ws_waterfall_to_db(self.levels_buf, self.width, self.db_buf)
        return list(self.db_buf[:self.width])

    def __del__(self) -> None:
        try:
            if getattr(self, "dec", None):
                self.lib.ws_waterfall_destroy(self.dec)
                self.dec = None
        except Exception:  # noqa: BLE001
            pass


def make_waterfall_decoder(width: int = 1024, fmt: int = 9):
    lib = _get_native_lib()
    if lib is not None:
        return NativeWaterfallDecoder(width, fmt)
    if fmt == 12:
        return Wfc4WaterfallDecoder(width)
    return WaterfallDecoder(width)


# --------------------------------------------------------------------------
# Waterfall decoder (format 9 palette, port of PaletteDecoder)
# --------------------------------------------------------------------------
class PaletteDecoder:
    def __init__(self, width: int = 1024) -> None:
        self.width = width
        self.levels = [8] * width
        self.refinement = [0] * width

    def reset(self) -> None:
        self.levels = [8] * self.width
        self.refinement = [0] * self.width

    def decode(self, data: bytes) -> list[int]:
        bits = Bits(data)
        context = 0
        accumulated = 0
        for bin_index in range(self.width):
            delta = self._delta(bits, context)
            context = 0 if abs(delta) == 0 else (1 if abs(delta) == 1 else 2)
            accumulated += delta << 4
            value = self.levels[bin_index] + accumulated
            if value < 0:
                value = 8
            elif value > 255:
                value = 248
            self.levels[bin_index] = value
            self.refinement[bin_index] = min(4, self.refinement[bin_index] + 1) if delta == 0 else 0
        return self.levels

    @staticmethod
    def _delta(bits: Bits, context: int) -> int:
        if bits.read(1) == 0:
            return 0
        if context == 1:
            return 1 if bits.read(1) == 0 else -1
        base = 1 if context == 0 else 3
        branch = bits.read(2)
        if branch == 0:
            return base
        if branch == 1:
            return -base
        if branch == 2:
            return base + 2
        if bits.read(1) == 0:
            return -base - 2
        negative = bits.read(1) != 0
        branch = bits.read(2)
        if branch == 0:
            value = base + 4
        elif branch == 1:
            value = base + 6
        elif branch == 2:
            value = 11 if context == 2 else 9 + bits.read(1) * 2
        else:
            value = 13 + bits.read(1) * 2
        return -value if negative else value

    @staticmethod
    def to_db(levels: list[int]) -> list[float]:
        return [-94.0 + level * (69.0 / 255.0) for level in levels]


class WaterfallDecoder:
    def __init__(self, width: int = 1024) -> None:
        self.width = width
        self.rows = PaletteDecoder(width)
        self.zoom = 0
        self.start = 0
        self.position_known = False

    def decode(self, packet: bytes):
        if not packet or len(packet) > 65536:
            raise ValueError("Invalid WebSDR waterfall packet")
        data = packet
        if packet[0] == 0xFF:
            if len(packet) < 2:
                raise ValueError("Truncated WebSDR waterfall metadata")
            kind = packet[1]
            if kind == 0xFF:
                data = packet[1:]
            elif kind == 1:
                if len(packet) < 8:
                    raise ValueError("Truncated WebSDR waterfall metadata")
                z = packet[2]
                if z < 128:
                    self.zoom = z
                self.start = (
                    packet[3]
                    | (packet[4] << 8)
                    | (packet[5] << 16)
                    | (packet[6] << 24)
                )
                self.position_known = True
                return None
            elif kind == 2:
                if len(packet) < 4 or (packet[2] | (packet[3] << 8)) != self.width:
                    raise ValueError("Unexpected WebSDR waterfall width")
                self.rows.reset()
                return None
            else:
                raise ValueError("Unknown WebSDR waterfall metadata")
        return self.rows.decode(data)

    def decode_db(self, packet: bytes):
        levels = self.decode(packet)
        if levels is None:
            return None
        return PaletteDecoder.to_db(levels)


class _Wfc4Bits:
    __slots__ = ("data", "pos")
    def __init__(self, data: bytes) -> None:
        self.data = data
        self.pos = 0

    def bit(self) -> int:
        if self.pos >= len(self.data) * 8:
            raise ValueError("Truncated WFC4 row")
        value = (self.data[self.pos >> 3] >> (7 - (self.pos & 7))) & 1
        self.pos += 1
        return value

    def bits(self, count: int) -> int:
        value = 0
        for _ in range(count):
            value = (value << 1) | self.bit()
        return value


class Wfc4WaterfallDecoder:
    """Format-12 WFC4 dBFS waterfall rows (used by FernSDR-derived WebSDRs)."""
    def __init__(self, width: int = 1024) -> None:
        self.width = width
        self.prev = [-100] * width
        self.zoom = 0
        self.start = 0
        self.position_known = False

    def _row(self, data: bytes):
        br = _Wfc4Bits(data)
        use_intra = br.bit()
        k = br.bits(4)
        pred = -100
        out = [0] * self.width
        def rice() -> int:
            q = 0
            while br.bit():
                q += 1
                if q >= 24:
                    br.bit()
                    return br.bits(32)
            return (q << k) | (br.bits(k) if k else 0)
        def gamma() -> int:
            zeros = 0
            while br.bit() == 0:
                zeros += 1
                if zeros > 32:
                    raise ValueError("Bad WFC4 gamma code")
            value = 1
            for _ in range(zeros):
                value = (value << 1) | br.bit()
            return value - 1
        i = 0
        while i < self.width:
            if br.bit() == 0:
                run = gamma() + 1
                if run > self.width - i:
                    raise ValueError("Bad WFC4 run")
                for _ in range(run):
                    value = pred if use_intra else self.prev[i]
                    if value < -200 or value > 100:
                        raise ValueError("Bad WFC4 reference")
                    out[i] = value
                    pred = value
                    i += 1
            else:
                u = rice()
                delta = (u >> 1) ^ -(u & 1)
                value = (pred if use_intra else self.prev[i]) + delta
                if value < -200 or value > 100:
                    raise ValueError("Bad WFC4 delta")
                out[i] = value
                pred = value
                i += 1
        return out

    def decode_db(self, packet: bytes):
        if not packet or len(packet) > 65536:
            raise ValueError("Invalid WebSDR waterfall packet")
        data = packet
        if packet[0] == 0xFF:
            if len(packet) < 2:
                raise ValueError("Truncated WebSDR waterfall metadata")
            kind = packet[1]
            if kind == 0xFF:
                data = packet[1:]
            elif kind == 1:
                if len(packet) < 8:
                    raise ValueError("Truncated WebSDR waterfall metadata")
                z = packet[2]
                if z < 128:
                    self.zoom = z
                self.start = (
                    packet[3]
                    | (packet[4] << 8)
                    | (packet[5] << 16)
                    | (packet[6] << 24)
                )
                self.position_known = True
                self.prev = [-100] * self.width
                return None
            elif kind == 2:
                if len(packet) < 4 or (packet[2] | (packet[3] << 8)) != self.width:
                    raise ValueError("Unexpected WebSDR waterfall width")
                self.prev = [-100] * self.width
                return None
            else:
                raise ValueError("Unknown WebSDR waterfall metadata")
        try:
            row = self._row(data)
        except (IndexError, ValueError):
            self.prev = [-100] * self.width
            raise ValueError("Invalid WebSDR waterfall packet")
        self.prev = row
        return [float(v) for v in row]
# --------------------------------------------------------------------------
def _strip_html(value: str) -> str:
    return re.sub(r"<[^>]*>", "", html.unescape(value or "")).strip()


def parse_bandinfo(script: str) -> list[dict]:
    if "var bandinfo" not in script:
        raise ValueError("No WebSDR tuner bands found")
    table = script.split("var bandinfo", 1)[1].split("var freqbands", 1)[0]
    chunks = re.split(r"\{\s*centerfreq\s*:", table)[1:]
    bands = []
    for index, chunk in enumerate(chunks):
        try:
            center = float(chunk.split(",", 1)[0].strip())
        except ValueError:
            continue

        def number(key: str, fallback: float = float("nan")) -> float:
            m = re.search(r"\b" + re.escape(key) + r"\s*:\s*([-+0-9.eE]+)", chunk)
            if not m:
                return fallback
            try:
                return float(m.group(1))
            except ValueError:
                return fallback

        span_khz = number("samplerate")
        if not (math.isfinite(center) and center >= 0 and math.isfinite(span_khz)):
            continue
        span = span_khz * 1000.0
        if not (100.0 <= span <= 2_000_000_000.0):
            continue
        vfo_khz = number("vfo", center / 1000.0)
        maxzoom = number("maxzoom", 0.0)
        maxlinbw = number("maxlinbw", 12.0)
        if not math.isfinite(maxlinbw):
            maxlinbw = 12.0
        wf = number("wf", 9.0)
        waterfall_format = 12 if math.isfinite(wf) and int(wf) == 12 else 9
        # Band name (HTML entities / tags possible).
        name = ""
        m = re.search(r"\bname\s*:\s*(['\"])", chunk)
        if m:
            quote = m.group(1)
            i = m.end()
            out = []
            while i < len(chunk):
                ch = chunk[i]
                i += 1
                if ch == quote:
                    break
                if ch == "\\" and i < len(chunk) and chunk[i] in (quote, "\\"):
                    out.append(chunk[i])
                    i += 1
                else:
                    out.append(ch)
            name = _strip_html("".join(out))
        center_hz = int(round(center * 1000.0))
        span_hz = int(round(span))
        bands.append(
            {
                "index": index,
                "name": name or f"Band {index + 1}",
                "centerHz": center_hz,
                "spanHz": span_hz,
                "lowHz": center_hz - span_hz // 2,
                "highHz": center_hz + span_hz // 2,
                "vfoHz": int(round(vfo_khz * 1000.0)),
                "maxZoom": int(max(0, min(20, maxzoom))),
                "maxLinearHz": int(max(1000, min(100_000, maxlinbw * 1000.0))),
                "waterfallFormat": waterfall_format,
            }
        )
    if not bands:
        raise ValueError("No WebSDR tuner bands found")
    return bands


def receiver_base(url: str) -> str:
    if "://" not in url:
        url = "http://" + url
    parsed = urllib.parse.urlparse(url)
    path = parsed.path or "/"
    if not path.endswith("/"):
        last = path.rsplit("/", 1)[-1]
        if last.lower().endswith((".html", ".htm")):
            path = path.rsplit("/", 1)[0] + "/"
        else:
            path = path + "/"
    return urllib.parse.urlunparse((parsed.scheme, parsed.netloc, path, "", "", ""))


def fetch_bandinfo(url: str, timeout: float = 15.0) -> tuple[list[dict], str]:
    base = receiver_base(url)
    req = urllib.request.Request(
        urllib.parse.urljoin(base, "tmp/bandinfo.js"),
        headers={"User-Agent": USER_AGENT},
    )
    with urllib.request.urlopen(req, timeout=timeout) as response:
        raw = response.read(2_000_001)
        if len(raw) > 2_000_000:
            raise ValueError("Band description too large")
        final_url = response.geturl()
        text = raw.decode("utf-8", "replace")
    bands = parse_bandinfo(text)
    resolved_base = urllib.parse.urljoin(final_url, "../")
    return bands, resolved_base


def parse_directory(text: str) -> list[dict]:
    start = text.find("[")
    if start < 0:
        raise ValueError("Missing directory array")
    data = json.loads(text[start:])
    servers = []
    seen = set()
    for entry in data:
        if not isinstance(entry, dict):
            continue
        url = str(entry.get("url", "")).strip()
        parsed = urllib.parse.urlparse(url)
        if parsed.scheme not in ("http", "https") or not parsed.hostname:
            continue
        try:
            raw_lon, raw_lat = entry.get("lon"), entry.get("lat")
            if raw_lon is None or raw_lat is None:
                continue
            lon = float(raw_lon)
            lat = float(raw_lat)
        except (TypeError, ValueError):
            continue
        if not (math.isfinite(lon) and math.isfinite(lat)):
            continue
        if not (-180 <= lon <= 180 and -90 <= lat <= 90):
            continue
        key = url.rstrip("/")
        if key in seen:
            continue
        seen.add(key)
        users = None
        try:
            users_val = int(str(entry.get("users", "")).strip())
            if users_val >= 0:
                users = users_val
        except (TypeError, ValueError):
            pass
        bands = []
        for band in entry.get("bands") or []:
            if not isinstance(band, dict):
                continue
            try:
                raw_low, raw_high = band.get("l"), band.get("h")
                if raw_low is None or raw_high is None:
                    continue
                low = float(raw_low)
                high = float(raw_high)
            except (TypeError, ValueError):
                continue
            if math.isfinite(low) and math.isfinite(high) and low >= 0 and high > low:
                bands.append({"lowMHz": low, "highMHz": high, "antenna": _strip_html(str(band.get("a", "")))})
        name = _strip_html(str(entry.get("desc", ""))) or parsed.hostname
        servers.append(
            {
                "url": url,
                "name": name,
                "qth": _strip_html(str(entry.get("qth", ""))),
                "lon": lon,
                "lat": lat,
                "users": users,
                "bands": bands,
            }
        )
    if not servers:
        raise ValueError("Empty directory")
    return servers


_directory_lock = threading.Lock()
_directory_cache: tuple[float, list[dict]] | None = None


def fetch_directory(force: bool = False) -> tuple[list[dict], float]:
    global _directory_cache
    with _directory_lock:
        now = time.time()
        if not force and _directory_cache and now - _directory_cache[0] < 600:
            return _directory_cache[1], _directory_cache[0]
    req = urllib.request.Request(DIRECTORY_URL, headers={"User-Agent": USER_AGENT})
    try:
        with urllib.request.urlopen(req, timeout=12) as response:
            text = response.read(2_000_001).decode("utf-8", "replace")
        servers = parse_directory(text)
    except Exception:
        with _directory_lock:
            if _directory_cache:
                return _directory_cache[1], _directory_cache[0]
        raise
    with _directory_lock:
        _directory_cache = (time.time(), servers)
    return servers, _directory_cache[0]


# --------------------------------------------------------------------------
# WebSDR session
# --------------------------------------------------------------------------
class WebSdrSession:
    def __init__(self) -> None:
        self.lock = threading.RLock()
        self.running = False
        self.stop_event = threading.Event()
        self.source_url = ""
        self.base = ""
        self.host = ""
        self.origin = ""
        self.bands: list[dict] = []
        self.current_band = 0
        self.frequency_hz = 0
        self.mode = 1  # AM
        self.bandwidth_hz = 9000
        self.signal_dbm: float | None = None
        self.error: str | None = None
        self.last_error: str | None = None
        self.audio_rate = 8000
        self.ws_audio: WebSocket | None = None
        self.ws_water: WebSocket | None = None
        self.threads: list[threading.Thread] = []

        self.audio_lock = threading.Lock()
        self.pcm_callback: Callable[[bytes], None] | None = None
        self.pcm = bytearray()
        self.audio_produced = 0
        self.audio_dropped = 0
        self.resample_pos = 0.0
        self.resample_prev = 0
        self.resample_rate = 0

        self.spectrum_lock = threading.Lock()
        self.spectrum: list[float] = []
        self.spectrum_center = 0
        self.spectrum_span = 0
        self.spectrum_generation = 0
        self.spectrum_timestamp = 0
        self.waterfall_rows = 0

    # -- lifecycle --------------------------------------------------------
    def start(self, url: str, frequency_hz: int, mode: int, bandwidth_hz: int | None) -> None:
        bands, base = fetch_bandinfo(url)
        parsed = urllib.parse.urlparse(base)
        self.source_url = url
        self.base = base
        self.host = parsed.hostname or parsed.netloc
        self.origin = f"{parsed.scheme}://{parsed.netloc}"
        self.bands = bands
        if mode == 0:  # WFM is not available on WebSDR
            mode = 1
        self.mode = mode
        # Choose a band containing the requested frequency, or the nearest one.
        chosen = None
        for band in bands:
            if band["lowHz"] <= frequency_hz <= band["highHz"]:
                chosen = band
                break
        if chosen is None:
            chosen = min(
                bands,
                key=lambda b: min(abs(frequency_hz - b["lowHz"]), abs(frequency_hz - b["highHz"])),
            )
            frequency_hz = chosen["vfoHz"] if chosen["lowHz"] <= chosen["vfoHz"] <= chosen["highHz"] else chosen["centerHz"]
        else:
            if not (chosen["lowHz"] <= frequency_hz <= chosen["highHz"]):
                frequency_hz = chosen["centerHz"]
        self.current_band = chosen["index"]
        self.frequency_hz = int(frequency_hz)
        self.bandwidth_hz = int(bandwidth_hz) if bandwidth_hz else self._default_bandwidth(mode)
        self._clamp_bandwidth()
        self.error = None
        self.last_error = None
        self.stop_event.clear()
        self.running = True
        self.audio_rate = 8000
        with self.audio_lock:
            self.pcm.clear()
            self.resample_pos = 0.0
            self.resample_prev = 0
            self.resample_rate = 0
            self.audio_produced = 0
            self.audio_dropped = 0
        with self.spectrum_lock:
            self.spectrum = []
            self.spectrum_center = chosen["centerHz"]
            self.spectrum_span = chosen["spanHz"]
            self.spectrum_generation += 1
            self.spectrum_timestamp = time.time_ns()
            self.waterfall_rows = 0
        self.threads = [
            threading.Thread(target=self._audio_loop, name="websdr-audio", daemon=True),
            threading.Thread(target=self._waterfall_loop, name="websdr-waterfall", daemon=True),
        ]
        for thread in self.threads:
            thread.start()

    @staticmethod
    def _default_bandwidth(mode: int) -> int:
        return {1: 9000, 2: 10000, 5: 500}.get(mode, 2400)

    def _band(self) -> dict:
        return self.bands[self.current_band]

    def _bandwidth_limit(self) -> int:
        band = self._band()
        edge = int(band["maxLinearHz"] * 0.95)
        if self.mode == 2:
            limit = 30_000
        elif self.mode == 1:
            limit = edge * 2
        elif self.mode == 5:
            limit = (edge - 750) * 2
        else:
            limit = edge - 150
        return max(100, min(100_000, limit))

    def _clamp_bandwidth(self) -> None:
        self.bandwidth_hz = max(100, min(self.bandwidth_hz, self._bandwidth_limit()))

    def stop(self) -> None:
        self.running = False
        self.stop_event.set()
        for attr in ("ws_audio", "ws_water"):
            ws = getattr(self, attr)
            setattr(self, attr, None)
            if ws is not None:
                ws.close()
        for thread in self.threads:
            thread.join(timeout=2.0)
        self.threads = []
        self.bands = []
        self.error = None
        self.last_error = None
        with self.audio_lock:
            self.pcm.clear()
        with self.spectrum_lock:
            self.spectrum = []
            self.spectrum_generation += 1

    # -- controls ---------------------------------------------------------
    def tuning_command(self) -> str:
        with self.lock:
            band = self._band()
            width = self.bandwidth_hz / 1000.0
            mode = self.mode
            if mode == 3:  # USB
                low = 0.15
            elif mode == 4:  # LSB
                low = -0.15 - width
            elif mode == 5:  # CW
                low = -0.75 - width / 2.0
            else:
                low = -width / 2.0
            frequency = self.frequency_hz / 1000.0 + (0.75 if mode == 5 else 0.0)
            native = 1 if mode == 1 else (4 if mode == 2 else 0)
            return (
                f"GET /~~param?f={frequency:.3f}&band={band['index']}"
                f"&lo={low:.5f}&hi={low + width:.5f}&mode={native}&name=Radiola"
            )

    def _send_tuning(self) -> None:
        ws = self.ws_audio
        if ws is None:
            return
        try:
            ws.send_text(self.tuning_command())
        except Exception as exc:  # noqa: BLE001
            self.last_error = f"WebSDR tuning: {exc}"

    def set_frequency(self, frequency_hz: int) -> tuple[bool, str]:
        with self.lock:
            band = None
            for b in self.bands:
                if b["lowHz"] <= frequency_hz <= b["highHz"]:
                    band = b
                    break
            if band is None:
                return False, "Частота вне диапазонов этого WebSDR"
            changed = band["index"] != self.current_band
            self.current_band = band["index"]
            self.frequency_hz = int(frequency_hz)
            self._clamp_bandwidth()
            if changed:
                ws = self.ws_water
                self.ws_water = None
                if ws is not None:
                    ws.close()
                with self.spectrum_lock:
                    band_now = self._band()
                    self.spectrum_center = band_now["centerHz"]
                    self.spectrum_span = band_now["spanHz"]
                    self.spectrum = []
                    self.spectrum_generation += 1
        self._send_tuning()
        return True, ""

    def select_band(self, index: int) -> tuple[bool, str]:
        with self.lock:
            if not (0 <= index < len(self.bands)):
                return False, "Неизвестный диапазон"
            band = self.bands[index]
            target = band["vfoHz"] if band["lowHz"] <= band["vfoHz"] <= band["highHz"] else band["centerHz"]
        return self.set_frequency(target)

    def set_mode(self, mode: int) -> tuple[bool, str]:
        if mode == 0:
            return False, "WFM не поддерживается WebSDR"
        if not (0 <= mode <= 5):
            return False, "Недопустимый режим"
        with self.lock:
            if mode != self.mode:
                self.bandwidth_hz = self._default_bandwidth(mode)
            self.mode = mode
            self._clamp_bandwidth()
        self._send_tuning()
        return True, ""

    def set_bandwidth(self, hz: int) -> tuple[bool, str]:
        with self.lock:
            self.bandwidth_hz = int(hz)
            self._clamp_bandwidth()
        self._send_tuning()
        return True, ""

    # -- audio ------------------------------------------------------------
    def _append_audio(self, rate: int, samples: list[int]) -> None:
        if rate != self.resample_rate:
            self.resample_rate = rate
            self.resample_pos = 0.0
            self.resample_prev = 0
        step = rate / 48000.0
        pos = self.resample_pos
        prev = self.resample_prev
        out = bytearray()
        length = len(samples)
        while pos < length:
            i = int(math.floor(pos))
            if i < 0:
                # Between previous block's last sample and current sample 0.
                if length:
                    frac = pos + 1.0
                    val = prev + (samples[0] - prev) * frac
                else:
                    val = prev
            elif i + 1 < length:
                frac = pos - i
                a = samples[i]
                val = a + (samples[i + 1] - a) * frac
            else:
                val = samples[i]
            s = _int16(int(round(val)))
            out += struct.pack("<hh", s, s)
            pos += step
        self.resample_pos = pos - length
        if length:
            self.resample_prev = samples[-1]
        if out:
            with self.audio_lock:
                self.pcm += out
                self.audio_produced += len(out) // 4
                limit = 48000 * 4 * 2  # 2 seconds stereo 16-bit
                if len(self.pcm) > limit:
                    drop = ((len(self.pcm) - limit) // 4) * 4
                    del self.pcm[:drop]
                    self.audio_dropped += drop // 4
            self._notify_pcm(bytes(out))

    def _notify_pcm(self, data: bytes) -> None:
        callback = self.pcm_callback
        if callback is not None and data:
            try:
                callback(data)
            except Exception:  # noqa: BLE001
                pass

    def _append_pcm_bytes(self, data: bytes) -> None:
        if not data:
            return
        with self.audio_lock:
            self.pcm += data
            self.audio_produced += len(data) // 4
            limit = 48000 * 4 * 2  # 2 seconds stereo 16-bit
            if len(self.pcm) > limit:
                drop = ((len(self.pcm) - limit) // 4) * 4
                del self.pcm[:drop]
                self.audio_dropped += drop // 4

    def pull_audio(self, max_bytes: int) -> bytes:
        with self.audio_lock:
            n = min(max_bytes, len(self.pcm))
            n -= n % 4
            if n <= 0:
                return b""
            data = bytes(self.pcm[:n])
            del self.pcm[:n]
            return data

    def _audio_loop(self) -> None:
        decoder = make_audio_decoder()
        versioned = True
        while not self.stop_event.is_set():
            ws = None
            try:
                path = "~~stream?v=11" if versioned else "~~stream"
                url = urllib.parse.urljoin(self.base, path)
                ws = WebSocket(url, origin=self.origin, timeout=10)
                self.ws_audio = ws
                ws.send_text(self.tuning_command())
                while not self.stop_event.is_set():
                    opcode, data = ws.recv()
                    if opcode != 0x2:
                        continue
                    if isinstance(decoder, NativeAudioDecoder):
                        rate, _signal, pcm = decoder.decode_to_pcm(data)
                        with self.lock:
                            self.signal_dbm = decoder.signal_dbm
                            self.audio_rate = rate
                        if pcm:
                            self._append_pcm_bytes(pcm)
                            self._notify_pcm(pcm)
                    else:
                        records = decoder.decode(data)
                        with self.lock:
                            self.signal_dbm = decoder.signal_dbm
                            self.audio_rate = decoder.sample_rate
                        for rate, samples in records:
                            self._append_audio(rate, samples)
            except Exception as exc:  # noqa: BLE001
                if not self.stop_event.is_set():
                    self.last_error = f"WebSDR audio: {exc}"
                    if versioned and (" 400 " in str(exc) or " 422 " in str(exc)):
                        versioned = False
            finally:
                if self.ws_audio is ws:
                    self.ws_audio = None
                if ws is not None:
                    ws.close()
            if not self.stop_event.wait(1.5):
                continue

    # -- waterfall --------------------------------------------------------
    def _waterfall_loop(self) -> None:
        while not self.stop_event.is_set():
            with self.lock:
                if not self.bands:
                    band = None
                else:
                    band = self._band()
            if band is None:
                self.stop_event.wait(0.5)
                continue
            band_index = band["index"]
            waterfall_format = 12 if int(band.get("waterfallFormat", 9)) == 12 else 9
            ws = None
            try:
                url = urllib.parse.urljoin(
                    self.base,
                    f"~~waterstream{band_index}?format={waterfall_format}&width=1024&zoom=0&start=0",
                )
                ws = WebSocket(url, origin=self.origin, timeout=10)
                self.ws_water = ws
                ws.send_text(
                    f"GET /~~waterparam?band={band_index}&zoom=0&start=0&slow=1&scale=1"
                )
                decoder = make_waterfall_decoder(1024, waterfall_format)
                while not self.stop_event.is_set():
                    with self.lock:
                        if self.current_band != band_index:
                            break
                        current_band = self._band()
                    opcode, data = ws.recv()
                    if opcode != 0x2:
                        continue
                    db = decoder.decode_db(data)
                    if db is None:
                        continue
                    if decoder.position_known and decoder.zoom == 0 and decoder.start == 0:
                        with self.spectrum_lock:
                            self.spectrum = db
                            self.spectrum_center = current_band["centerHz"]
                            self.spectrum_span = current_band["spanHz"]
                            self.spectrum_generation += 1
                            self.spectrum_timestamp = time.time_ns()
                            self.waterfall_rows += 1
                        with self.lock:
                            if self.last_error and self.last_error.startswith("WebSDR waterfall:"):
                                self.last_error = None
            except Exception as exc:  # noqa: BLE001
                if not self.stop_event.is_set():
                    with self.lock:
                        changed = self.current_band != band_index
                    if not changed:
                        self.last_error = f"WebSDR waterfall: {exc}"
            finally:
                if self.ws_water is ws:
                    self.ws_water = None
                if ws is not None:
                    ws.close()
            if not self.stop_event.is_set():
                self.stop_event.wait(1.0)

    # -- snapshots --------------------------------------------------------
    def spectrum_snapshot(self) -> dict:
        with self.spectrum_lock:
            bins = list(self.spectrum) if self.spectrum else [-120.0] * 2048
            return {
                "centerHz": int(self.spectrum_center),
                "generation": int(self.spectrum_generation),
                "timestampNs": int(self.spectrum_timestamp),
                "session": 1,
                "sampleRate": int(self.spectrum_span),
                "spanHz": int(self.spectrum_span),
                "bins": [round(v, 1) for v in bins],
            }

    def status_fields(self) -> dict:
        with self.lock:
            bands = [
                {
                    "index": b["index"],
                    "name": b["name"],
                    "centerHz": b["centerHz"],
                    "spanHz": b["spanHz"],
                    "lowHz": b["lowHz"],
                    "highHz": b["highHz"],
                    "vfoHz": b["vfoHz"],
                    "maxLinearHz": b["maxLinearHz"],
                    "waterfallFormat": int(b.get("waterfallFormat", 9)),
                }
                for b in self.bands
            ]
            band = self._band() if self.bands else None
            signal = self.signal_dbm if self.signal_dbm is not None else -180.0
            with self.audio_lock:
                queued = len(self.pcm) // 4
            return {
                "running": bool(self.running),
                "frequencyHz": int(self.frequency_hz),
                "centerHz": int(band["centerHz"]) if band else 0,
                "offsetHz": int(self.frequency_hz - band["centerHz"]) if band else 0,
                "spanHz": int(band["spanHz"]) if band else 0,
                "bandName": band["name"] if band else "",
                "mode": int(self.mode),
                "bandwidthHz": int(self.bandwidth_hz),
                "signalDb": float(signal),
                "lastError": self.last_error or self.error or 0,
                "audioRate": int(self.audio_rate),
                "audioProduced": int(self.audio_produced),
                "audioDropped": int(self.audio_dropped),
                "audioQueued": int(queued),
                "bytes": int(self.audio_produced * 4),
                "blocks": int(self.waterfall_rows),
                "bands": bands,
                "currentBand": int(self.current_band) if self.bands else 0,
                "error": self.error or self.last_error or "",
            }
