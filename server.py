#!/usr/bin/env python3
"""Radiola Linux web server.

Loads the native DSP core (libsdr_linux.so) through ctypes and exposes
receiver control, spectrum/waterfall data, RDS and a live WAV audio stream
through a small HTTP API, plus a static web UI.
"""
from __future__ import annotations

import argparse
import base64
import ctypes
import hashlib
import json
import math
import os
import queue
import re
import select
import socket
import struct
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import parse_qs, urlparse

import websdr

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = HERE
DEFAULT_LIB = os.path.join(HERE, "build", "libsdr_linux.so")
WEB_DIR = os.path.join(HERE, "web")
MAP_ASSETS = os.path.join(ROOT, "app", "src", "main", "assets", "map")
PROFILES = os.path.join(ROOT, "app", "src", "main", "dsp", "profiles.json")

SPECTRUM_SIZE = 8192
SPECTRUM_OUT = 2048

# Jitter pre-buffer value used when enabled (disabled by default; API /api/jitter).
AUDIO_JITTER_MS = 500
AUDIO_TICK_SEC = 0.02
AUDIO_RATE_LIMIT_MS = 2000
RECORD_DIR = os.path.join(HERE, "records")


def _clamp(value: float, low: float, high: float) -> float:
    return max(low, min(high, value))


def wav_header(data_bytes: int) -> bytes:
    """44-byte stereo 48 kHz 16-bit WAV header with exact chunk sizes."""
    return struct.pack(
        "<4sI4s4sIHHIIHH4sI",
        b"RIFF", 36 + data_bytes, b"WAVE", b"fmt ", 16, 1, 2, 48000,
        48000 * 4, 4, 16, b"data", data_bytes,
    )


class PlaybackMetrics:
    """Thread-safe counters and live state of the adaptive WAV playback buffer."""

    def __init__(self) -> None:
        self.lock = threading.Lock()
        self.underruns = 0
        self.dropped_bytes = 0
        self.gap_ms = 0.0
        self.target_ms = 5.0
        self.queue_ms = 0.0
        self.playback_rate = 1.0
        self.packet_ms = 0.0
        self.arrival_jitter_ms = 0.0
        self.max_arrival_gap_ms = 0.0
        self.streams = 0

    def publish(
        self,
        *,
        target_ms: float,
        queue_ms: float,
        playback_rate: float,
        packet_ms: float,
        arrival_jitter_ms: float,
        max_arrival_gap_ms: float,
    ) -> None:
        with self.lock:
            self.target_ms = target_ms
            self.queue_ms = queue_ms
            self.playback_rate = playback_rate
            self.packet_ms = packet_ms
            self.arrival_jitter_ms = arrival_jitter_ms
            self.max_arrival_gap_ms = max_arrival_gap_ms

    def bump(self, *, underrun: int = 0, dropped_bytes: int = 0, gap_ms: float = 0.0) -> None:
        with self.lock:
            self.underruns += underrun
            self.dropped_bytes += dropped_bytes
            self.gap_ms += gap_ms

    def add_stream(self, delta: int) -> None:
        with self.lock:
            self.streams += delta

    def snapshot(self) -> dict[str, int | float]:
        with self.lock:
            return {
                "underruns": self.underruns,
                "droppedBytes": self.dropped_bytes,
                "gapMs": round(self.gap_ms, 1),
                "targetMs": round(self.target_ms, 1),
                "queueMs": round(self.queue_ms, 1),
                "playbackRate": round(self.playback_rate, 5),
                "packetMs": round(self.packet_ms, 1),
                "arrivalJitterMs": round(self.arrival_jitter_ms, 1),
                "maxArrivalGapMs": round(self.max_arrival_gap_ms, 1),
                "streams": self.streams,
            }


class Engine:
    def __init__(self, lib_path: str) -> None:
        self.lib = ctypes.CDLL(lib_path)
        L = self.lib
        c_i = ctypes.c_int
        c_ll = ctypes.c_longlong
        c_f = ctypes.c_float
        c_ull = ctypes.c_ulonglong
        p_i = ctypes.POINTER(c_i)
        p_ll = ctypes.POINTER(c_ll)
        p_f = ctypes.POINTER(c_f)
        p_ull = ctypes.POINTER(c_ull)
        p_us = ctypes.POINTER(ctypes.c_ushort)
        p_i16 = ctypes.POINTER(ctypes.c_int16)
        p_uc = ctypes.POINTER(ctypes.c_ubyte)

        L.radiola_version.restype = ctypes.c_char_p
        L.radiola_start_usb.argtypes = [c_i, c_ll]
        L.radiola_start_usb.restype = c_i
        L.radiola_start_tcp_fd.argtypes = [c_i, c_ll, c_i, c_i]
        L.radiola_start_tcp_fd.restype = c_i
        L.radiola_cancel_tcp_stream.argtypes = []
        L.radiola_set_frequency.argtypes = [c_ll]
        L.radiola_set_frequency.restype = c_i
        L.radiola_set_demodulation.argtypes = [c_i]
        L.radiola_set_demodulation.restype = c_i
        L.radiola_visible_span_hz.argtypes = [c_i]
        L.radiola_visible_span_hz.restype = c_i
        L.radiola_set_bandwidth.argtypes = [c_i, c_i]
        L.radiola_set_gain_controls.argtypes = [c_i, c_i, c_i, c_i]
        L.radiola_set_gain_controls.restype = c_i
        L.radiola_get_tuner_gains.argtypes = [p_i, c_i]
        L.radiola_get_tuner_gains.restype = c_i
        L.radiola_read_audio.argtypes = [p_i16, c_i]
        L.radiola_read_audio.restype = c_i
        L.radiola_discard_audio.argtypes = []
        L.radiola_get_spectrum.argtypes = [p_f, c_i, p_ll, p_ull, p_ull, p_ull, p_i]
        L.radiola_get_spectrum.restype = c_i
        L.radiola_spectrum_generation.argtypes = []
        L.radiola_spectrum_generation.restype = c_ull
        L.radiola_get_rds.argtypes = [p_us, p_i, p_i, ctypes.c_char_p, c_i, ctypes.c_char_p, c_i, p_ll, p_ll, p_ll]
        L.radiola_get_rds.restype = c_i
        L.radiola_stop_stream.argtypes = []
        L.radiola_get_stream_stats.argtypes = [p_ll]
        L.radiola_get_stream_stats.restype = c_i
        L.radiola_get_tcp_stats.argtypes = [p_ll]
        L.radiola_get_tcp_stats.restype = c_i
        L.radiola_set_squelch.argtypes = [c_i, c_f]
        L.radiola_squelch_open.restype = c_i
        L.radiola_set_audio_post.argtypes = [c_i, c_i]
        L.radiola_set_audio_post.restype = None
        L.radiola_set_audio_nr.argtypes = [c_i]
        L.radiola_set_audio_nr.restype = None
        L.radiola_set_iq_correction.argtypes = [c_i]
        L.radiola_set_iq_correction.restype = None
        L.radiola_subtone.argtypes = [p_i, p_i]
        L.radiola_subtone.restype = c_i
        L.radiola_cw_text.argtypes = [ctypes.c_char_p, c_i, p_i, p_i]
        L.radiola_cw_text.restype = c_i
        L.radiola_cw_process_pcm.argtypes = [ctypes.c_char_p, c_i]
        L.radiola_cw_process_pcm.restype = None
        L.radiola_cw_reset.argtypes = []
        L.radiola_cw_reset.restype = None
        L.radiola_cw_set_tone.argtypes = [c_f]
        L.radiola_cw_set_tone.restype = None
        L.radiola_set_noise_blanker.argtypes = [c_i]
        L.radiola_set_noise_blanker.restype = None
        L.radiola_set_wfm_options.argtypes = [c_i, c_i]
        L.radiola_set_wfm_options.restype = None
        L.radiola_set_audio_agc_speed.argtypes = [c_i]
        L.radiola_set_audio_agc_speed.restype = None
        L.radiola_set_ctcss_squelch.argtypes = [c_i]
        L.radiola_set_ctcss_squelch.restype = None
        L.radiola_set_wfm_stereo.argtypes = [c_i]
        L.radiola_wfm_stereo_locked.restype = c_i
        L.radiola_channel_signal.restype = c_f
        L.radiola_set_meter_only.argtypes = [c_i]
        L.radiola_select_lora.argtypes = [c_i, c_i, c_i]
        L.radiola_enable_dmr.argtypes = [c_i]
        L.radiola_select_dmr_slot.argtypes = [c_i]
        L.radiola_clear_dmr_history.argtypes = []
        L.radiola_read_iq.argtypes = [p_uc, c_i]
        L.radiola_read_iq.restype = c_i
        L.radiola_discard_iq.argtypes = []
        L.radiola_set_iq_tap.argtypes = [c_i]
        L.radiola_set_iq_tap.restype = None
        L.radiola_iq_info.argtypes = [p_ll, p_ll, p_ull, p_ll, p_ll]
        L.radiola_iq_info.restype = c_i

        self.lock = threading.RLock()
        self.spectrum_buf = (ctypes.c_float * SPECTRUM_SIZE)()
        self.audio_buf = (ctypes.c_int16 * 8192)()
        self.iq_buf = (ctypes.c_ubyte * 131072)()
        self.cw_buf = ctypes.create_string_buffer(256)
        self.websdr: websdr.WebSdrSession | None = None
        self.state = {
            "source": None,
            "host": None,
            "port": None,
            "url": None,
            "mode": 0,
            "bandwidths": {},
            "rf_agc": True,
            "gain": 197,
            "audio_agc": True,
            "hum_filter": False,
            "auto_notch": False,
            "nr_mode": 0,
            "iq_correction": False,
            "noise_blanker": False,
            "wfm_deemphasis_us": 50,
            "wfm_dc_removal": True,
            "agc_speed": 1,
            "ctcss_squelch_tenths": 0,
            "bias_t": False,
            "squelch_enabled": False,
            "squelch_threshold": -65,
            "wfm_stereo": False,
            "lora": None,
            "dmr": False,
            "dmr_slot": 0,
            "frequency": 100_000_000,
            "last_error": None,
        }
        self.audio_active = False
        self.audio_generation = 0
        self.jitter_ms = AUDIO_JITTER_MS
        self.jitter_enabled = False
        self.playback = PlaybackMetrics()
        self.record_lock = threading.Lock()
        self.record_file = None
        self.record_name: str | None = None
        self.record_bytes = 0

    # -- profiles ---------------------------------------------------------
    @staticmethod
    def profiles() -> dict:
        with open(PROFILES, encoding="utf-8") as fh:
            cfg = json.load(fh)
        modes = sorted(cfg["modes"], key=lambda m: int(m["id"]))
        by_name = {m["name"]: m for m in modes}
        order = ["WFM", "NFM", "AM", "USB", "LSB", "CW"]
        return {
            "rates": cfg["rates"],
            "modes": [by_name[n] for n in order],
        }

    # -- helpers ----------------------------------------------------------
    def _error_text(self, code: int, action: str) -> str:
        if code == -100:
            return "Поток уже запущен"
        if code == -101:
            return "Не удалось открыть сокет"
        if code < 0:
            return f"{action}: ошибка {code}"
        return ""

    def start_tcp(self, host: str, port: int, frequency: int) -> dict:
        with self.lock:
            if self.state.get("source") == "websdr":
                return {"ok": False, "error": "Сначала остановите WebSDR"}
            try:
                sock = socket.create_connection((host, int(port)), timeout=5.0)
            except OSError as exc:
                return {"ok": False, "error": f"Не удалось подключиться к {host}:{port}: {exc}"}
            try:
                sock.settimeout(5.0)
                header = b""
                while len(header) < 12:
                    chunk = sock.recv(12 - len(header))
                    if not chunk:
                        break
                    header += chunk
                if len(header) < 12 or header[:4] != b"RTL0":
                    sock.close()
                    return {"ok": False, "error": "Сервер не является RTL-TCP (нет заголовка RTL0)"}
                tuner, gains = struct.unpack(">II", header[4:12])
                sock.settimeout(None)
                self.state["mode"] = self.state["mode"] or 0
                self.lib.radiola_set_demodulation(int(self.state["mode"]))
                code = self.lib.radiola_start_tcp_fd(sock.fileno(), int(frequency), int(tuner), int(gains))
                sock.close()
            except Exception as exc:  # noqa: BLE001
                sock.close()
                return {"ok": False, "error": str(exc)}
            if code != 0:
                return {"ok": False, "error": self._error_text(code, "Запуск RTL-TCP")}
            self.state.update(source="tcp", host=host, port=int(port), frequency=int(frequency), last_error=None)
            self._apply_settings()
            self.audio_active = True
        self._reset_audio()
        return {"ok": True}

    def start_usb(self, device: int, frequency: int) -> dict:
        with self.lock:
            if self.state.get("source") == "websdr":
                return {"ok": False, "error": "Сначала остановите WebSDR"}
            self.lib.radiola_set_demodulation(int(self.state["mode"]))
            code = self.lib.radiola_start_usb(int(device), int(frequency))
            if code != 0:
                return {"ok": False, "error": self._error_text(code, "Запуск RTL-SDR USB")}
            self.state.update(source="usb", device=int(device), frequency=int(frequency), last_error=None)
            self._apply_settings()
            self.audio_active = True
        self._reset_audio()
        return {"ok": True}

    def _websdr_pcm(self, data: bytes) -> None:
        if data and int(self.state.get("mode", 0)) == 5:
            self.lib.radiola_cw_process_pcm(data, len(data))

    def start_websdr(self, url: str, frequency: int) -> dict:
        old = None
        with self.lock:
            active_source = self.state.get("source")
            if active_source == "websdr":
                # Switching to another WebSDR: replace the current session.
                old = self.websdr
                self.websdr = None
                self.state.update(source=None, host=None, port=None, url=None)
                self.audio_active = False
            elif active_source:
                return {"ok": False, "error": "Сначала остановите текущий поток"}
            if not url.strip():
                return {"ok": False, "error": "Укажите адрес WebSDR"}
            session = websdr.WebSdrSession()
            session.pcm_callback = self._websdr_pcm
        if old is not None:
            old.stop()
        try:
            session.start(
                url.strip(),
                int(frequency),
                int(self.state["mode"]),
                self.state["bandwidths"].get(str(self.state["mode"])),
            )
        except Exception as exc:  # noqa: BLE001
            session.stop()
            return {"ok": False, "error": f"WebSDR: {exc}"}
        with self.lock:
            self.websdr = session
            parsed = urlparse(session.base)
            fields = session.status_fields()
            self.state.update(
                source="websdr",
                url=url.strip(),
                host=parsed.hostname or parsed.netloc,
                port=parsed.port or (443 if parsed.scheme == "https" else 80),
                frequency=int(fields["frequencyHz"]),
                mode=int(fields["mode"]),
                last_error=None,
            )
            self.state["bandwidths"][str(fields["mode"])] = int(fields["bandwidthHz"])
            self.audio_active = True
        self._reset_audio()
        return {"ok": True}

    def stop(self) -> dict:
        session = None
        with self.lock:
            session = self.websdr
            self.websdr = None
            self.lib.radiola_stop_stream()
            self.state.update(source=None, host=None, port=None, url=None)
            self.audio_active = False
        if session is not None:
            session.stop()
        self._reset_audio()
        return {"ok": True}

    def _apply_settings(self) -> None:
        st = self.state
        self.lib.radiola_set_gain_controls(
            1 if st["rf_agc"] else 0, int(st["gain"]),
            1 if st["audio_agc"] else 0, 1 if st["bias_t"] else 0)
        self.lib.radiola_set_squelch(1 if st["squelch_enabled"] else 0, float(st["squelch_threshold"]))
        self.lib.radiola_set_wfm_stereo(1 if st["wfm_stereo"] else 0)
        self.lib.radiola_set_audio_agc_speed(int(st["agc_speed"]))
        self.lib.radiola_set_wfm_options(int(st["wfm_deemphasis_us"]),
                                         1 if st["wfm_dc_removal"] else 0)
        self.lib.radiola_set_noise_blanker(1 if st["noise_blanker"] else 0)
        self.lib.radiola_set_ctcss_squelch(int(st["ctcss_squelch_tenths"]))
        self.lib.radiola_set_audio_post(
            1 if st["hum_filter"] else 0, 1 if st["auto_notch"] else 0)
        self.lib.radiola_set_audio_nr(int(st["nr_mode"]))
        self.lib.radiola_set_iq_correction(1 if st["iq_correction"] else 0)
        for mode, hz in st["bandwidths"].items():
            self.lib.radiola_set_bandwidth(int(mode), int(hz))
        self.lib.radiola_set_demodulation(int(st["mode"]))
        self.lib.radiola_set_frequency(int(st["frequency"]))
        lora = st.get("lora")
        if lora:
            self.lib.radiola_select_lora(int(lora.get("sf", 7)), int(lora.get("bandwidth", 125000)), int(lora.get("sync", 0x12)))
        self.lib.radiola_enable_dmr(1 if st["dmr"] else 0)
        self.lib.radiola_select_dmr_slot(int(st["dmr_slot"]))

    def tune(self, frequency: int) -> dict:
        with self.lock:
            frequency = max(500_000, min(1_766_000_000, int(frequency)))
            changed = frequency != int(self.state["frequency"])
            if self.state.get("source") == "websdr" and self.websdr is not None:
                ok, error = self.websdr.set_frequency(frequency)
                if not ok:
                    return {"ok": False, "error": error}
                self.state["frequency"] = frequency
            else:
                self.state["frequency"] = frequency
                if self.state["source"]:
                    code = self.lib.radiola_set_frequency(frequency)
                    if code != 0:
                        return {"ok": False, "error": self._error_text(code, "Настройка")}
        if changed:
            self._reset_audio()
        return {"ok": True}

    def set_mode(self, mode: int) -> dict:
        if not 0 <= mode <= 5:
            return {"ok": False, "error": "Недопустимый режим"}
        reset = False
        with self.lock:
            if self.state.get("source") == "websdr" and self.websdr is not None:
                ok, error = self.websdr.set_mode(mode)
                if not ok:
                    return {"ok": False, "error": error}
                self.state["mode"] = mode
                self.state["bandwidths"][str(mode)] = int(self.websdr.bandwidth_hz)
                reset = True
            else:
                self.state["mode"] = mode
                if self.state["source"]:
                    code = self.lib.radiola_set_demodulation(mode)
                    if code != 0:
                        return {"ok": False, "error": self._error_text(code, "Смена режима")}
                    # keep frequency in sync after possible retune
                    self.lib.radiola_set_frequency(int(self.state["frequency"]))
                    reset = True
        if reset:
            self._reset_audio()
        return {"ok": True}

    def set_bandwidth(self, mode: int, hz: int) -> dict:
        with self.lock:
            self.state["bandwidths"][str(mode)] = int(hz)
            if self.state.get("source") == "websdr" and self.websdr is not None:
                if mode == self.websdr.mode:
                    ok, error = self.websdr.set_bandwidth(hz)
                    if not ok:
                        return {"ok": False, "error": error}
                    self.state["bandwidths"][str(mode)] = int(self.websdr.bandwidth_hz)
                return {"ok": True}
            self.lib.radiola_set_bandwidth(int(mode), int(hz))
            return {"ok": True}

    def select_band(self, index: int) -> dict:
        with self.lock:
            if self.state.get("source") != "websdr" or self.websdr is None:
                return {"ok": False, "error": "WebSDR не подключён"}
            ok, error = self.websdr.select_band(int(index))
            if not ok:
                return {"ok": False, "error": error}
            fields = self.websdr.status_fields()
            self.state["frequency"] = int(fields["frequencyHz"])
        self._reset_audio()
        return {"ok": True}

    def set_gain(self, payload: dict) -> dict:
        with self.lock:
            st = self.state
            if "rfAgc" in payload:
                st["rf_agc"] = bool(payload["rfAgc"])
            if "gain" in payload:
                st["gain"] = max(-100, min(600, int(payload["gain"])))
            if "audioAgc" in payload:
                st["audio_agc"] = bool(payload["audioAgc"])
            if "biasT" in payload:
                st["bias_t"] = bool(payload["biasT"])
            if "agcSpeed" in payload:
                st["agc_speed"] = max(0, min(2, int(payload["agcSpeed"])))
            if st.get("source") == "websdr":
                return {"ok": True}
            code = self.lib.radiola_set_gain_controls(
                1 if st["rf_agc"] else 0, int(st["gain"]),
                1 if st["audio_agc"] else 0, 1 if st["bias_t"] else 0)
            if code != 0:
                return {"ok": False, "error": self._error_text(code, "Усиление")}
            self.lib.radiola_set_audio_agc_speed(int(st["agc_speed"]))
            return {"ok": True}

    def set_squelch(self, enabled: bool, threshold: float) -> dict:
        with self.lock:
            self.state["squelch_enabled"] = bool(enabled)
            self.state["squelch_threshold"] = float(threshold)
            if self.state.get("source") == "websdr":
                return {"ok": True}
            self.lib.radiola_set_squelch(1 if enabled else 0, float(threshold))
            return {"ok": True}

    def set_stereo(self, enabled: bool) -> dict:
        with self.lock:
            self.state["wfm_stereo"] = bool(enabled)
            if self.state.get("source") == "websdr":
                return {"ok": True}
            self.lib.radiola_set_wfm_stereo(1 if enabled else 0)
            return {"ok": True}

    def set_audio_post(
        self, hum: object = None, notch: object = None, nr: int | float | str | None = None
    ) -> dict:
        with self.lock:
            if hum is not None:
                self.state["hum_filter"] = bool(hum)
            if notch is not None:
                self.state["auto_notch"] = bool(notch)
            if nr is not None:
                self.state["nr_mode"] = max(0, min(3, int(nr)))
            if self.state.get("source") != "websdr":
                self.lib.radiola_set_audio_post(
                    1 if self.state["hum_filter"] else 0,
                    1 if self.state["auto_notch"] else 0,
                )
                self.lib.radiola_set_audio_nr(int(self.state["nr_mode"]))
            return {
                "ok": True,
                "humFilter": self.state["hum_filter"],
                "autoNotch": self.state["auto_notch"],
                "nrMode": self.state["nr_mode"],
            }

    def set_iq_correction(self, enabled: bool) -> dict:
        with self.lock:
            self.state["iq_correction"] = bool(enabled)
            if self.state.get("source") != "websdr":
                self.lib.radiola_set_iq_correction(1 if self.state["iq_correction"] else 0)
            return {"ok": True, "iqCorrection": self.state["iq_correction"]}

    def set_noise_blanker(self, enabled: bool) -> dict:
        with self.lock:
            self.state["noise_blanker"] = bool(enabled)
            if self.state.get("source") != "websdr":
                self.lib.radiola_set_noise_blanker(1 if self.state["noise_blanker"] else 0)
            return {"ok": True, "noiseBlanker": self.state["noise_blanker"]}

    def set_wfm_options(
        self, deemphasis_us: int | float | str | None = None, dc_removal: object = None
    ) -> dict:
        with self.lock:
            if deemphasis_us is not None:
                self.state["wfm_deemphasis_us"] = max(0, min(1000, int(deemphasis_us)))
            if dc_removal is not None:
                self.state["wfm_dc_removal"] = bool(dc_removal)
            if self.state.get("source") != "websdr":
                self.lib.radiola_set_wfm_options(
                    int(self.state["wfm_deemphasis_us"]),
                    1 if self.state["wfm_dc_removal"] else 0,
                )
            return {
                "ok": True,
                "wfmDeemphasisUs": self.state["wfm_deemphasis_us"],
                "wfmDcRemoval": self.state["wfm_dc_removal"],
            }

    def set_ctcss_squelch(self, tenths: int | float | str | None) -> dict:
        with self.lock:
            value = 0 if tenths is None else max(0, min(3000, int(tenths)))
            self.state["ctcss_squelch_tenths"] = value
            if self.state.get("source") != "websdr":
                self.lib.radiola_set_ctcss_squelch(value)
            return {"ok": True, "ctcssSquelchTenths": value}

    def set_lora(self, payload: dict) -> dict:
        with self.lock:
            cfg = {
                "sf": int(payload.get("sf", 7)),
                "bandwidth": int(payload.get("bandwidth", 125000)),
                "sync": int(payload.get("sync", 0x12)),
            }
            self.state["lora"] = cfg
            self.lib.radiola_select_lora(cfg["sf"], cfg["bandwidth"], cfg["sync"])
            return {"ok": True}

    def gains(self) -> list[int]:
        arr = (ctypes.c_int * 64)()
        n = self.lib.radiola_get_tuner_gains(arr, 64)
        return [int(arr[i]) for i in range(max(0, n))]

    # -- data -------------------------------------------------------------
    def spectrum(self) -> dict:
        center = ctypes.c_longlong()
        generation = ctypes.c_ulonglong()
        timestamp = ctypes.c_ulonglong()
        session = ctypes.c_ulonglong()
        rate = ctypes.c_int()
        self.lib.radiola_get_spectrum(self.spectrum_buf, SPECTRUM_SIZE, ctypes.byref(center),
                                      ctypes.byref(generation), ctypes.byref(timestamp),
                                      ctypes.byref(session), ctypes.byref(rate))
        step = SPECTRUM_SIZE // SPECTRUM_OUT
        values = []
        for i in range(SPECTRUM_OUT):
            v = self.spectrum_buf[i * step]
            for k in range(1, step):
                x = self.spectrum_buf[i * step + k]
                if x > v:
                    v = x
            values.append(round(v, 1))
        return {
            "centerHz": int(center.value),
            "generation": int(generation.value),
            "timestampNs": int(timestamp.value),
            "session": int(session.value),
            "sampleRate": int(rate.value),
            "spanHz": int(rate.value),
            "bins": values,
        }

    def spectrum_data(self) -> dict:
        with self.lock:
            session = self.websdr
        if session is not None and self.state.get("source") == "websdr":
            return session.spectrum_snapshot()
        return self.spectrum()

    def rds(self) -> dict:
        pi = ctypes.c_ushort()
        pty = ctypes.c_int()
        flags = ctypes.c_int()
        ps = ctypes.create_string_buffer(16)
        text = ctypes.create_string_buffer(96)
        freq = ctypes.c_longlong()
        age = ctypes.c_longlong()
        groups = ctypes.c_longlong()
        self.lib.radiola_get_rds(ctypes.byref(pi), ctypes.byref(pty), ctypes.byref(flags),
                                 ps, 16, text, 96, ctypes.byref(freq), ctypes.byref(age), ctypes.byref(groups))
        return {
            "pi": int(pi.value),
            "pty": int(pty.value),
            "flags": int(flags.value),
            "ps": ps.value.decode("latin-1", "replace"),
            "text": text.value.decode("latin-1", "replace"),
            "frequencyHz": int(freq.value),
            "ageMs": int(age.value),
            "groups": int(groups.value),
        }

    def subtone(self) -> dict:
        tone = ctypes.c_int()
        dcs = ctypes.c_int()
        self.lib.radiola_subtone(ctypes.byref(tone), ctypes.byref(dcs))
        return {
            "ctcssHz": round(tone.value / 10.0, 1) if tone.value else None,
            "dcs": bool(dcs.value),
        }

    def morse_text(self) -> dict:
        wpm = ctypes.c_int()
        chars = ctypes.c_int()
        n = self.lib.radiola_cw_text(self.cw_buf, 256, ctypes.byref(wpm), ctypes.byref(chars))
        return {
            "text": self.cw_buf.value.decode("utf-8", "replace") if n > 0 else "",
            "wpm": int(wpm.value),
            "chars": int(chars.value),
        }

    def iq_info(self) -> dict:
        rate = ctypes.c_longlong()
        center = ctypes.c_longlong()
        generation = ctypes.c_ulonglong()
        dropped = ctypes.c_longlong()
        queued = ctypes.c_longlong()
        running = bool(self.lib.radiola_iq_info(
            ctypes.byref(rate), ctypes.byref(center), ctypes.byref(generation),
            ctypes.byref(dropped), ctypes.byref(queued),
        ))
        return {
            "running": running,
            "sampleRate": int(rate.value),
            "centerHz": int(center.value),
            "frequencyHz": int(self.state["frequency"]) if running else 0,
            "generation": int(generation.value),
            "droppedBytes": int(dropped.value),
            "queuedBytes": int(queued.value),
            "format": "u8iq",
            "endpoint": "/api/iq.ws",
        }

    def read_iq_bytes(self, max_bytes: int = 32768) -> bytes:
        limit = min(int(max_bytes), len(self.iq_buf))
        n = self.lib.radiola_read_iq(self.iq_buf, limit)
        if n <= 0:
            return b""
        return ctypes.string_at(self.iq_buf, n)

    def discard_iq(self) -> None:
        self.lib.radiola_discard_iq()

    def set_iq_tap(self, enabled: bool) -> None:
        self.lib.radiola_set_iq_tap(1 if enabled else 0)

    def read_audio_bytes(self, max_samples: int) -> bytes:
        session = self.websdr
        if session is not None and self.state.get("source") == "websdr":
            return session.pull_audio(max_samples * 2)
        n = self.lib.radiola_read_audio(self.audio_buf, max_samples)
        if n <= 0:
            return b""
        return ctypes.string_at(self.audio_buf, n * 2)

    def flush_audio(self) -> None:
        session = self.websdr
        if session is not None and self.state.get("source") == "websdr":
            with session.audio_lock:
                session.pcm.clear()
            return
        self.lib.radiola_discard_audio()

    def _reset_audio(self) -> None:
        """Drop queued PCM and signal active /api/audio.wav streams to re-prebuffer."""
        self.flush_audio()
        self.lib.radiola_cw_set_tone(750.0 if self.state.get("source") == "websdr" else 700.0)
        self.lib.radiola_cw_reset()
        with self.lock:
            self.audio_generation += 1

    def audio_config(self) -> tuple[int, int, bool]:
        with self.lock:
            return self.audio_generation, self.jitter_ms, self.jitter_enabled

    def set_jitter(self, ms: int | float | str | None = None, enabled: object = None) -> dict:
        with self.lock:
            changed = False
            if ms is not None:
                value = max(0, min(3000, int(ms)))
                if value != self.jitter_ms:
                    self.jitter_ms = value
                    changed = True
            if enabled is not None:
                value = enabled if isinstance(enabled, bool) else str(enabled).lower() in ("1", "true", "yes", "on")
                if value != self.jitter_enabled:
                    self.jitter_enabled = value
                    changed = True
            result = {
                "ok": True,
                "jitterMs": self.jitter_ms,
                "jitterEnabled": self.jitter_enabled,
            }
        if changed:
            self._reset_audio()
        return result

    # -- WAV recording ----------------------------------------------------
    def _record_info_locked(self) -> dict:
        active = self.record_file is not None
        return {
            "active": active,
            "file": self.record_name if active else None,
            "bytes": self.record_bytes,
            "durationSec": round(self.record_bytes / (48000 * 4), 2),
        }

    def recording_status(self) -> dict:
        with self.record_lock:
            return self._record_info_locked()

    def start_recording(self, name: str | None = None) -> dict:
        with self.record_lock:
            if self.record_file is not None:
                return {"ok": False, "error": "Запись уже идёт", **self._record_info_locked()}
            os.makedirs(RECORD_DIR, exist_ok=True)
            stamp = time.strftime("%Y%m%d-%H%M%S")
            safe = re.sub(r"[^A-Za-z0-9._-]+", "_", (name or "").strip()).strip("._-")[:40]
            base = f"{stamp}-{safe}" if safe else f"record-{stamp}"
            filename = base + ".wav"
            counter = 1
            while os.path.exists(os.path.join(RECORD_DIR, filename)):
                filename = f"{base}-{counter}.wav"
                counter += 1
            try:
                fh = open(os.path.join(RECORD_DIR, filename), "wb")
                fh.write(wav_header(0))
            except OSError as exc:
                return {"ok": False, "error": f"Не удалось создать запись: {exc}"}
            self.record_file = fh
            self.record_name = filename
            self.record_bytes = 0
            return {"ok": True, **self._record_info_locked()}

    def stop_recording(self) -> dict:
        with self.record_lock:
            fh = self.record_file
            if fh is None:
                return {"ok": False, "error": "Запись не активна"}
            name = self.record_name or ""
            size = self.record_bytes
            self.record_file = None
            self.record_name = None
            try:
                fh.seek(0)
                fh.write(wav_header(size))
                fh.close()
            except OSError as exc:
                return {"ok": False, "error": f"Не удалось сохранить запись: {exc}"}
            return {
                "ok": True,
                "file": name,
                "bytes": size,
                "durationSec": round(size / (48000 * 4), 2),
                "url": f"/api/records/{name}",
            }

    def record_chunk(self, data: bytes) -> None:
        if not data:
            return
        with self.record_lock:
            fh = self.record_file
            if fh is None:
                return
            try:
                fh.write(data)
                self.record_bytes += len(data)
            except OSError:
                try:
                    fh.close()
                except OSError:
                    pass
                self.record_file = None
                self.record_name = None

    def status(self) -> dict:
        with self.lock:
            if self.state.get("source") == "websdr" and self.websdr is not None:
                fs = self.websdr.status_fields()
                self.state["mode"] = int(fs["mode"])
                self.state["frequency"] = int(fs["frequencyHz"])
                self.state["bandwidths"][str(fs["mode"])] = int(fs["bandwidthHz"])
                return {
                    "version": self.lib.radiola_version().decode(),
                    "running": bool(fs["running"]),
                    "source": "websdr",
                    "host": self.state["host"],
                    "port": self.state["port"],
                    "frequencyHz": int(fs["frequencyHz"]),
                    "centerHz": int(fs["centerHz"]),
                    "offsetHz": int(fs["offsetHz"]),
                    "spanHz": int(fs["spanHz"]),
                    "mode": int(fs["mode"]),
                    "bandwidths": dict(self.state["bandwidths"]),
                    "rfAgc": self.state["rf_agc"],
                    "gain": int(self.state["gain"]),
                    "audioAgc": self.state["audio_agc"],
                    "humFilter": self.state["hum_filter"],
                    "autoNotch": self.state["auto_notch"],
                    "nrMode": self.state["nr_mode"],
                    "iqCorrection": self.state["iq_correction"],
                    "noiseBlanker": self.state["noise_blanker"],
                    "agcSpeed": self.state["agc_speed"],
                    "wfmDeemphasisUs": self.state["wfm_deemphasis_us"],
                    "wfmDcRemoval": self.state["wfm_dc_removal"],
                    "ctcssSquelchTenths": self.state["ctcss_squelch_tenths"],
                    "biasT": self.state["bias_t"],
                    "squelchEnabled": self.state["squelch_enabled"],
                    "squelchThreshold": self.state["squelch_threshold"],
                    "squelchOpen": True,
                    "wfmStereo": False,
                    "wfmStereoLocked": False,
                    "jitterMs": self.jitter_ms,
                    "jitterEnabled": self.jitter_enabled,
                    "audioPlayback": self.playback.snapshot(),
                    "recording": self.recording_status(),
                    "iq": self.iq_info(),
                    "iqRecording": IQ_RECORDER.status(),
                    "ctcssHz": None,
                    "dcs": False,
                    "lora": None,
                    "dmr": False,
                    "signalDb": float(fs["signalDb"]),
                    "bytes": int(fs["bytes"]),
                    "blocks": int(fs["blocks"]),
                    "lastError": fs["lastError"],
                    "audioProduced": int(fs["audioProduced"]),
                    "audioDropped": int(fs["audioDropped"]),
                    "hardwareTunes": 0,
                    "digitalTunes": 0,
                    "audioTrimmed": 0,
                    "audioQueued": int(fs["audioQueued"]),
                    "tcpStats": [0] * 10,
                    "wsd": {
                        "url": self.websdr.source_url,
                        "bands": fs["bands"],
                        "currentBand": int(fs["currentBand"]),
                        "bandName": fs["bandName"],
                        "spanHz": int(fs["spanHz"]),
                        "audioRate": int(fs["audioRate"]),
                        "error": fs["error"],
                        "bandwidthHz": int(fs["bandwidthHz"]),
                    },
                    "profiles": self.profiles(),
                }
            stats_raw = (ctypes.c_longlong * 12)()
            tcp_raw = (ctypes.c_longlong * 10)()
            self.lib.radiola_get_stream_stats(stats_raw)
            self.lib.radiola_get_tcp_stats(tcp_raw)
            stats = list(stats_raw)
            tcp = list(tcp_raw)
            signal_db = float(self.lib.radiola_channel_signal())
            sub = self.subtone()
            return {
                "version": self.lib.radiola_version().decode(),
                "running": bool(stats[2]),
                "source": self.state["source"],
                "host": self.state["host"],
                "port": self.state["port"],
                "frequencyHz": int(self.state["frequency"]),
                "centerHz": int(stats[6]),
                "offsetHz": int(stats[7]),
                "spanHz": 2880000,
                "mode": int(self.state["mode"]),
                "bandwidths": dict(self.state["bandwidths"]),
                "rfAgc": self.state["rf_agc"],
                "gain": int(self.state["gain"]),
                "audioAgc": self.state["audio_agc"],
                "humFilter": self.state["hum_filter"],
                "autoNotch": self.state["auto_notch"],
                "nrMode": self.state["nr_mode"],
                "iqCorrection": self.state["iq_correction"],
                "noiseBlanker": self.state["noise_blanker"],
                "agcSpeed": self.state["agc_speed"],
                "wfmDeemphasisUs": self.state["wfm_deemphasis_us"],
                "wfmDcRemoval": self.state["wfm_dc_removal"],
                "ctcssSquelchTenths": self.state["ctcss_squelch_tenths"],
                "biasT": self.state["bias_t"],
                "squelchEnabled": self.state["squelch_enabled"],
                "squelchThreshold": self.state["squelch_threshold"],
                "squelchOpen": bool(self.lib.radiola_squelch_open()),
                "wfmStereo": self.state["wfm_stereo"],
                "wfmStereoLocked": bool(self.lib.radiola_wfm_stereo_locked()),
                "jitterMs": self.jitter_ms,
                "jitterEnabled": self.jitter_enabled,
                "audioPlayback": self.playback.snapshot(),
                "recording": self.recording_status(),
                "iq": self.iq_info(),
                "iqRecording": IQ_RECORDER.status(),
                "ctcssHz": sub["ctcssHz"],
                "dcs": sub["dcs"],
                "lora": self.state["lora"],
                "dmr": self.state["dmr"],
                "signalDb": signal_db,
                "bytes": stats[0],
                "blocks": stats[1],
                "lastError": stats[3],
                "audioProduced": stats[4],
                "audioDropped": stats[5],
                "hardwareTunes": stats[8],
                "digitalTunes": stats[9],
                "audioTrimmed": stats[10],
                "audioQueued": stats[11],
                "tcpStats": tcp,
                "profiles": self.profiles(),
            }


class IqHub:
    """Fan-out raw IQ chunks from the native ring to IQ stream clients."""
    def __init__(self, engine: Engine, chunk_bytes: int = 32768, max_queue: int = 64) -> None:
        self.engine = engine
        self.chunk_bytes = chunk_bytes
        self.max_queue = max_queue
        self.lock = threading.Lock()
        self.clients: list[queue.Queue[bytes]] = []
        self.thread: threading.Thread | None = None
        self.running = False
        self.generation = 0
        self.token = 0
        self.thread_token = 0
    def attach(self) -> queue.Queue[bytes]:
        client: queue.Queue[bytes] = queue.Queue(maxsize=self.max_queue)
        with self.lock:
            if not self.clients:
                self.engine.set_iq_tap(True)
            self.clients.append(client)
            self.running = True
            if (
                self.thread is None
                or not self.thread.is_alive()
                or self.thread_token != self.token
            ):
                self.token += 1
                token = self.token
                self.thread_token = token
                self.thread = threading.Thread(
                    target=self._run, args=(token,), name="iq-hub", daemon=True
                )
                self.thread.start()
        self.engine.discard_iq()
        return client
    def detach(self, client: queue.Queue[bytes]) -> None:
        with self.lock:
            removed = client in self.clients
            if removed:
                self.clients.remove(client)
            if removed and not self.clients:
                self.running = False
                # Invalidate any still-exiting worker so a new attach always
                # starts a fresh thread instead of reusing a dying one.
                self.token += 1
                self.engine.set_iq_tap(False)
    def _run(self, token: int) -> None:
        while True:
            with self.lock:
                if (
                    not self.running
                    or not self.clients
                    or self.token != token
                ):
                    return
                clients = list(self.clients)
            info = self.engine.iq_info()
            if not info["running"]:
                time.sleep(0.02)
                continue
            if info["generation"] != self.generation:
                self.generation = info["generation"]
                for client in clients:
                    while True:
                        try:
                            client.get_nowait()
                        except queue.Empty:
                            break
            data = self.engine.read_iq_bytes(self.chunk_bytes)
            if not data:
                time.sleep(0.003)
                continue
            for client in clients:
                try:
                    client.put_nowait(data)
                except queue.Full:
                    try:
                        client.get_nowait()
                    except queue.Empty:
                        pass
                    try:
                        client.put_nowait(data)
                    except queue.Full:
                        pass
_XOR80_TABLE = bytes((i ^ 0x80) for i in range(256))


class _IqRecordSession:
    """Immutable metadata plus per-recording state owned by one worker."""
    __slots__ = (
        "name", "fh", "client", "stop_event", "thread", "fmt", "sample_type",
        "sample_rate", "block_align", "center_hz", "raw_bytes", "error", "stopping",
    )
    def __init__(
        self,
        name: str,
        fh,
        client: queue.Queue[bytes],
        stop_event: threading.Event,
        fmt: str,
        sample_type: str,
        sample_rate: int,
        block_align: int,
        center_hz: int,
    ) -> None:
        self.name = name
        self.fh = fh
        self.client = client
        self.stop_event = stop_event
        self.thread: threading.Thread | None = None
        self.fmt = fmt
        self.sample_type = sample_type
        self.sample_rate = sample_rate
        self.block_align = block_align
        self.center_hz = center_hz
        self.raw_bytes = 0
        self.error: str | None = None
        self.stopping = False


class IqRecorder:
    """Writes the live raw IQ stream to WAV or RF64 (8-bit u8 or signed 16-bit)."""
    WAV_MAX_DATA_BYTES = 0xFFFFFFFF - 36
    def __init__(self, hub: IqHub) -> None:
        self.hub = hub
        self.lock = threading.Lock()
        self.session: _IqRecordSession | None = None
        self.finished: dict | None = None
        # Compatibility mirrors for external inspection.
        self.active = False
        self.file = None
        self.name: str | None = None
        self.client: queue.Queue[bytes] | None = None
        self.thread: threading.Thread | None = None
        self.stop_event: threading.Event | None = None
        self.raw_bytes = 0
        self.sample_rate = 2880000
        self.sample_type = "u8"
        self.format = "rf64"
        self.center_hz = 0
        self.block_align = 2
        self.error: str | None = None
    def _complete_locked(self, session: _IqRecordSession) -> dict:
        raw = session.raw_bytes
        data_bytes = raw * (2 if session.sample_type == "int16" else 1)
        duration = round(raw / (2 * session.sample_rate), 2) if session.sample_rate else 0.0
        result: dict = {
            "ok": True,
            "file": session.name,
            "bytes": raw,
            "fileBytes": data_bytes,
            "durationSec": duration,
            "sampleRate": session.sample_rate,
            "sampleType": session.sample_type,
            "format": session.fmt,
            "centerHz": session.center_hz,
            "url": f"/api/records/{session.name}",
        }
        self.finished = {
            "file": session.name,
            "bytes": raw,
            "durationSec": duration,
            "sampleRate": session.sample_rate,
            "sampleType": session.sample_type,
            "format": session.fmt,
            "centerHz": session.center_hz,
            "url": result["url"],
        }
        if session.error:
            result["warning"] = session.error
            self.finished["warning"] = session.error
        self.session = None
        self.active = False
        self.file = None
        self.client = None
        self.stop_event = None
        self.thread = None
        self.raw_bytes = 0
        self.error = session.error
        return result
    def _status_locked(self) -> dict:
        session = self.session
        if session is not None:
            raw = session.raw_bytes
            result: dict = {
                "active": True,
                "file": session.name,
                "bytes": raw,
                "durationSec": round(raw / (2 * session.sample_rate), 2) if session.sample_rate else 0.0,
                "sampleRate": session.sample_rate,
                "sampleType": session.sample_type,
                "format": session.fmt,
                "centerHz": session.center_hz,
            }
            if session.error:
                result["warning"] = session.error
            return result
        if self.finished:
            return {"active": False, **self.finished}
        return {"active": False, "file": None, "bytes": 0, "durationSec": 0.0}
    def status(self) -> dict:
        with self.lock:
            return self._status_locked()
    def start(
        self, name: str | None = None, sample_type: str = "u8", fmt: str = "rf64"
    ) -> dict:
        with self.lock:
            if self.session is not None or self.active:
                return {"ok": False, "error": "Запись IQ уже идёт", **self._status_locked()}
            sample_type = sample_type if sample_type in ("u8", "int16") else "u8"
            fmt = fmt if fmt in ("wav", "rf64") else "rf64"
            info = self.hub.engine.iq_info()
            rate = int(info["sampleRate"]) or 2880000
            center = int(info["centerHz"]) if info["running"] else 0
            os.makedirs(RECORD_DIR, exist_ok=True)
            stamp = time.strftime("%Y%m%d-%H%M%S")
            safe = re.sub(r"[^A-Za-z0-9._-]+", "_", (name or "").strip()).strip("._-")[:40]
            base = f"iq-{stamp}-{safe}" if safe else f"iq-{stamp}"
            filename = base + ".wav"
            counter = 1
            while os.path.exists(os.path.join(RECORD_DIR, filename)):
                filename = f"{base}-{counter}.wav"
                counter += 1
            bits = 16 if sample_type == "int16" else 8
            channels = 2
            block_align = channels * bits // 8
            fmt_chunk = struct.pack(
                "<4sIHHIIHH", b"fmt ", 16, 1, channels, rate, rate * block_align, block_align, bits
            )
            if fmt == "rf64":
                header = (
                    b"RF64" + struct.pack("<I", 0xFFFFFFFF) + b"WAVE"
                    + b"ds64" + struct.pack("<I", 28) + struct.pack("<QQQI", 0, 0, 0, 0)
                    + fmt_chunk + b"data" + struct.pack("<I", 0xFFFFFFFF)
                )
            else:
                header = b"RIFF" + struct.pack("<I", 0) + b"WAVE" + fmt_chunk + b"data" + struct.pack("<I", 0)
            path = os.path.join(RECORD_DIR, filename)
            fh = None
            try:
                fh = open(path, "wb")
                fh.write(header)
                client = self.hub.attach()
            except Exception as exc:  # noqa: BLE001
                if fh is not None:
                    try:
                        fh.close()
                    except OSError:
                        pass
                try:
                    os.remove(path)
                except OSError:
                    pass
                return {"ok": False, "error": f"Не удалось создать запись IQ: {exc}"}
            stop_event = threading.Event()
            session = _IqRecordSession(
                filename, fh, client, stop_event, fmt, sample_type, rate, block_align, center
            )
            session.thread = threading.Thread(
                target=self._run, args=(session,), name="iq-recorder", daemon=True
            )
            self.session = session
            self.file = fh
            self.name = filename
            self.client = client
            self.stop_event = stop_event
            self.thread = session.thread
            self.raw_bytes = 0
            self.sample_rate = rate
            self.sample_type = sample_type
            self.format = fmt
            self.center_hz = center
            self.block_align = block_align
            self.error = None
            self.finished = None
            self.active = True
            try:
                session.thread.start()
            except Exception as exc:  # noqa: BLE001
                self.hub.detach(client)
                try:
                    fh.close()
                except OSError:
                    pass
                try:
                    os.remove(path)
                except OSError:
                    pass
                self.session = None
                self.active = False
                self.file = None
                self.name = None
                self.client = None
                self.stop_event = None
                self.thread = None
                self.raw_bytes = 0
                self.error = None
                return {"ok": False, "error": f"Не удалось запустить запись IQ: {exc}"}
            return {"ok": True, **self._status_locked()}
    def _run(self, session: _IqRecordSession) -> None:
        fh = session.fh
        factor = 2 if session.sample_type == "int16" else 1
        try:
            while not session.stop_event.is_set():
                try:
                    data = session.client.get(timeout=0.2)
                except queue.Empty:
                    continue
                if not data:
                    continue
                if session.sample_type == "u8":
                    out = bytes(data)
                else:
                    translated = data.translate(_XOR80_TABLE)
                    converted = bytearray(len(data) * 2)
                    converted[1::2] = translated
                    out = converted
                with self.lock:
                    raw_now = session.raw_bytes
                if session.fmt == "wav" and (raw_now + len(data)) * factor > self.WAV_MAX_DATA_BYTES:
                    with self.lock:
                        session.error = (
                            session.error
                            or "Достигнут лимит WAV 4 ГиБ — запись остановлена; выберите RF64"
                        )
                    break
                fh.write(out)
                with self.lock:
                    session.raw_bytes += len(data)
                    if self.session is session:
                        self.raw_bytes = session.raw_bytes
        except OSError as exc:
            with self.lock:
                session.error = f"Ошибка записи IQ: {exc}"
        finally:
            with self.lock:
                raw = session.raw_bytes
                fmt = session.fmt
                sample_type = session.sample_type
                sample_rate = session.sample_rate
                block_align = session.block_align
                if self.session is session:
                    self.error = session.error
            try:
                self._patch_header(fh, raw, fmt, sample_type, sample_rate, block_align)
            except OSError as exc:
                with self.lock:
                    session.error = session.error or f"Ошибка закрытия IQ-записи: {exc}"
            finally:
                try:
                    fh.flush()
                except OSError:
                    pass
                try:
                    fh.close()
                except OSError:
                    pass
            auto_detach = False
            with self.lock:
                if self.session is session:
                    self.error = session.error
                    if not session.stopping:
                        self._complete_locked(session)
                        auto_detach = True
            if auto_detach:
                self.hub.detach(session.client)
    @staticmethod
    def _patch_header(
        fh, raw_bytes: int, fmt: str, sample_type: str, sample_rate: int, block_align: int
    ) -> None:
        data_bytes = raw_bytes * (2 if sample_type == "int16" else 1)
        if fmt == "rf64":
            fh.seek(0, os.SEEK_END)
            file_size = fh.tell()
            samples = data_bytes // max(1, block_align)
            fh.seek(20)
            fh.write(struct.pack("<QQQ", max(0, file_size - 8), data_bytes, samples))
        else:
            fh.seek(4)
            fh.write(struct.pack("<I", min(0xFFFFFFFF, 36 + data_bytes)))
            fh.seek(40)
            fh.write(struct.pack("<I", min(0xFFFFFFFF, data_bytes)))
        fh.flush()
    def stop(self) -> dict:
        with self.lock:
            session = self.session
            if session is None:
                if self.finished:
                    return {"ok": False, "error": "Запись IQ уже остановлена", **self.finished}
                return {"ok": False, "error": "Запись IQ не активна"}
            if session.stopping:
                return {"ok": False, "error": "Остановка записи IQ уже выполняется"}
            session.stopping = True
            session.stop_event.set()
            thread = session.thread
        if thread is not None and thread is not threading.current_thread():
            thread.join(timeout=3.0)
        if thread is not None and thread.is_alive():
            self.hub.detach(session.client)
            with self.lock:
                session.stopping = False
            return {"ok": False, "error": "Не удалось остановить запись IQ", **self._status_locked()}
        self.hub.detach(session.client)
        with self.lock:
            if self.session is not session:
                return {"ok": False, "error": "Сессия записи IQ уже завершена"}
            return self._complete_locked(session)


class AudioHub:
    """Single adaptive PCM playback pump shared by all audio stream clients."""

    def __init__(self, engine: Engine, max_queue: int = 128) -> None:
        self.engine = engine
        self.max_queue = max_queue
        self.lock = threading.Lock()
        self.clients: list[queue.Queue[tuple[str, bytes]]] = []
        self.thread: threading.Thread | None = None
        self.running = False
        self.token = 0

    def attach(self) -> queue.Queue[tuple[str, bytes]]:
        client: queue.Queue[tuple[str, bytes]] = queue.Queue(maxsize=self.max_queue)
        token = 0
        with self.lock:
            should_start = not self.running or self.thread is None or not self.thread.is_alive()
            self.clients.append(client)
            self.engine.playback.add_stream(1)
            if should_start:
                self.token += 1
                self.running = True
                self.engine.flush_audio()
                token = self.token
                self.thread = threading.Thread(target=self._run, args=(token,), name="audio-hub", daemon=True)
                self.thread.start()
        if should_start:
            self._broadcast(token, "reset", b"")
        return client

    def detach(self, client: queue.Queue[tuple[str, bytes]]) -> None:
        with self.lock:
            if client not in self.clients:
                return
            self.clients.remove(client)
            self.engine.playback.add_stream(-1)
            if not self.clients:
                self.running = False
                self.token += 1

    def _alive(self, token: int) -> bool:
        with self.lock:
            return self.running and self.token == token and bool(self.clients)

    def _broadcast(self, token: int, kind: str, data: bytes) -> None:
        with self.lock:
            if self.token != token:
                return
            clients = list(self.clients)
        for client in clients:
            if kind != "data":
                while True:
                    try:
                        client.get_nowait()
                    except queue.Empty:
                        break
            try:
                client.put_nowait((kind, data))
            except queue.Full:
                if kind == "data":
                    try:
                        client.get_nowait()
                    except queue.Empty:
                        pass
                    try:
                        client.put_nowait((kind, data))
                    except queue.Full:
                        pass

    def _run(self, token: int) -> None:
        try:
            self._pump(token)
        finally:
            with self.lock:
                if self.token == token:
                    self.running = False

    def _pump(self, token: int) -> None:
        engine = self.engine
        metrics = engine.playback
        bytes_per_second = 48000 * 4
        bytes_per_ms = bytes_per_second / 1000
        tick_sec = AUDIO_TICK_SEC
        tick_bytes = int(bytes_per_second * tick_sec)  # 20 ms stereo 16-bit
        limit_ms = float(AUDIO_RATE_LIMIT_MS)
        limit_bytes = int(bytes_per_second * limit_ms / 1000)

        buf = bytearray()
        fraction = 0.0
        rate = 1.0
        packet_ms = last_packet_ms = 5.0
        arrival_jitter_ms = max_arrival_gap_ms = 0.0
        last_arrival = -1.0
        generation, user_jitter_ms, jitter_enabled = engine.audio_config()
        target_ms = max(20.0, float(user_jitter_ms)) if jitter_enabled else 5.0
        smoothed_queue_ms = target_ms
        started = False
        next_tick = time.monotonic()
        last_sent = next_tick
        smoothing = 1 - math.exp(-tick_sec / 0.2)

        while self._alive(token):
            generation_now, user_jitter_ms, jitter_enabled = engine.audio_config()
            if generation_now != generation:
                # Frequency/source/mode/jitter changed: discard stale PCM and re-prebuffer.
                generation = generation_now
                buf.clear()
                started = False
                fraction = 0.0
                rate = 1.0
                packet_ms = last_packet_ms = 5.0
                arrival_jitter_ms = max_arrival_gap_ms = 0.0
                last_arrival = -1.0
                target_ms = max(20.0, float(user_jitter_ms)) if jitter_enabled else 5.0
                smoothed_queue_ms = target_ms
                next_tick = time.monotonic()
                last_sent = next_tick
                self._broadcast(token, "reset", b"")

            # Drain only up to the desired mean queue, so bursty WebSDR
            # packets cannot push latency toward the 2 s safety cap.
            desired_mean = min(target_ms + packet_ms / 2, limit_ms - packet_ms / 2 - 3)
            # Drain one tick ahead so the queue settles around desired_mean
            # after the chunk emitted in this iteration.
            desired_bytes = int((desired_mean + tick_sec * 1000) * bytes_per_ms)
            reads = 0
            while engine.audio_active and len(buf) < desired_bytes and reads < 8:
                data = engine.read_audio_bytes(4096)
                if not data:
                    break
                arrival = time.monotonic()
                duration_ms = len(data) / bytes_per_ms
                elapsed_ms = (arrival - last_arrival) * 1000 if last_arrival > 0 else duration_ms
                last_arrival = arrival
                max_arrival_gap_ms = max(max_arrival_gap_ms, elapsed_ms)
                decay = math.exp(-elapsed_ms / 10000)
                packet_ms = max(duration_ms, packet_ms * decay)
                arrival_jitter_ms = max(
                    min(limit_ms, elapsed_ms - last_packet_ms),
                    arrival_jitter_ms * decay,
                    0.0,
                )
                last_packet_ms = duration_ms
                if jitter_enabled:
                    required = _clamp(packet_ms + arrival_jitter_ms + 3, 5.0, limit_ms)
                    target_ms = max(float(user_jitter_ms), required, target_ms - elapsed_ms * 0.2 / 1000)
                else:
                    # Jitter buffer disabled: minimal headroom derived from
                    # the measured packet cadence, capped at 60 ms and never
                    # grown by the user reserve or underruns.
                    required = packet_ms + arrival_jitter_ms + 3.0
                    target_ms = _clamp(min(required, 60.0), 5.0, limit_ms)
                buf += data
                if len(buf) > limit_bytes:
                    drop = ((len(buf) - limit_bytes) // 4) * 4
                    del buf[:drop]
                    metrics.bump(dropped_bytes=drop)
                reads += 1

            now = time.monotonic()
            if not started:
                # Start with one extra tick above target + half-packet so
                # the chunk emitted right after starting leaves the queue
                # at least at target (rather than one tick below it).
                start_ms = max(5.0, min(target_ms + packet_ms / 2 + tick_sec * 1000, limit_ms))
                if len(buf) >= start_ms * bytes_per_ms:
                    started = True
                    smoothed_queue_ms = len(buf) / bytes_per_ms
                    last_sent = now
                    next_tick = now
                else:
                    metrics.publish(
                        target_ms=target_ms,
                        queue_ms=len(buf) / bytes_per_ms,
                        playback_rate=rate,
                        packet_ms=packet_ms,
                        arrival_jitter_ms=arrival_jitter_ms,
                        max_arrival_gap_ms=max_arrival_gap_ms,
                    )
                    time.sleep(0.01)
                    continue

            # Stay aligned with wall clock without a burst of catch-up ticks.
            if next_tick < now - tick_sec:
                next_tick = now
            sent_ticks = 0
            while next_tick <= now + 0.001 and sent_ticks < 4:
                queue_ms = len(buf) / bytes_per_ms
                smoothed_queue_ms += (queue_ms - smoothed_queue_ms) * smoothing
                desired_mean = min(target_ms + packet_ms / 2, limit_ms - packet_ms / 2 - 3)
                correction = _clamp((smoothed_queue_ms - desired_mean) * 0.0005, -0.005, 0.005)
                rate += (1 + correction - rate) * smoothing

                step = tick_bytes * rate + fraction
                advance = max(4, int(step) // 4 * 4)
                if len(buf) < advance:
                    # Underrun: pause rather than pad silence, grow the
                    # target buffer and resume only after re-prebuffering.
                    gap = min(1000.0, max(0.0, (time.monotonic() - last_sent) * 1000))
                    metrics.bump(underrun=1, gap_ms=gap)
                    started = False
                    rate = 1.0
                    fraction = 0.0
                    smoothed_queue_ms = 0.0
                    if jitter_enabled:
                        target_ms = _clamp(max(target_ms * 1.5, target_ms + 10), 5.0, limit_ms)
                    next_tick = now + tick_sec
                    break
                out = bytes(buf[:advance])
                del buf[:advance]
                fraction = max(0.0, step - advance)
                engine.record_chunk(out)
                self._broadcast(token, "data", out)
                last_sent = now
                next_tick += tick_sec
                sent_ticks += 1

            metrics.publish(
                target_ms=target_ms,
                queue_ms=len(buf) / bytes_per_ms,
                playback_rate=rate,
                packet_ms=packet_ms,
                arrival_jitter_ms=arrival_jitter_ms,
                max_arrival_gap_ms=max_arrival_gap_ms,
            )
            sleep_time = next_tick - time.monotonic()
            if sleep_time > 0:
                time.sleep(min(sleep_time, tick_sec))


ENGINE: Engine
IQ_HUB: IqHub
IQ_RECORDER: IqRecorder
AUDIO_HUB: AudioHub


class Handler(BaseHTTPRequestHandler):
    protocol_version = "HTTP/1.1"

    def log_message(self, format: str, *args) -> None:  # quiet
        if os.environ.get("RADIOLA_DEBUG"):
            super().log_message(format, *args)

    def _json(self, obj, status: int = 200) -> None:
        data = json.dumps(obj, ensure_ascii=False).encode()
        self.send_response(status)
        self.send_header("Content-Type", "application/json; charset=utf-8")
        self.send_header("Content-Length", str(len(data)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(data)

    def _body(self) -> dict:
        try:
            length = int(self.headers.get("Content-Length", "0") or "0")
        except ValueError as exc:
            raise ValueError("Некорректный Content-Length") from exc
        if length < 0 or length > 10_000_000:
            raise ValueError("Некорректная длина тела запроса")
        raw = self.rfile.read(length) if length else b""
        if not raw.strip():
            return {}
        try:
            obj = json.loads(raw.decode("utf-8"))
        except (UnicodeDecodeError, json.JSONDecodeError) as exc:
            raise ValueError("Некорректный JSON") from exc
        if not isinstance(obj, dict):
            raise ValueError("Ожидается JSON-объект")
        return obj

    def do_GET(self) -> None:  # noqa: N802
        path = urlparse(self.path).path
        try:
            if path == "/api/status":
                self._json(ENGINE.status())
            elif path == "/api/spectrum":
                self._json(ENGINE.spectrum_data())
            elif path == "/api/rds":
                self._json(ENGINE.rds())
            elif path == "/api/morse":
                self._json({"ok": True, **ENGINE.morse_text()})
            elif path == "/api/gains":
                self._json({"gains": ENGINE.gains()})
            elif path == "/api/directory/websdr":
                query = parse_qs(urlparse(self.path).query)
                force = query.get("refresh", ["0"])[0] in ("1", "true", "yes")
                try:
                    servers, updated = websdr.fetch_directory(force)
                    self._json({"ok": True, "servers": servers, "updatedAt": updated})
                except Exception as exc:  # noqa: BLE001
                    self._json({"ok": False, "error": str(exc), "servers": []}, 502)
            elif path.startswith("/api/map/"):
                self._map_asset(path.rsplit("/", 1)[-1])
            elif path.startswith("/api/records/"):
                self._record_file(path.rsplit("/", 1)[-1])
            elif path == "/api/iq/info":
                self._json({"ok": True, **ENGINE.iq_info()})
            elif path == "/api/iq.ws":
                self._iq_ws()
            elif path == "/api/iq.raw":
                self._iq_raw()
            elif path == "/api/audio.ws":
                self._audio_ws()
            elif path == "/api/audio.wav":
                self._audio()
            elif path == "/api/audio.pcm":
                self._audio_pcm()
            else:
                self._static(path)
        except (BrokenPipeError, ConnectionResetError):
            pass

    def do_POST(self) -> None:  # noqa: N802
        path = urlparse(self.path).path
        try:
            body = self._body()
            if path == "/api/start":
                source = body.get("source", "tcp")
                freq = int(body.get("frequency", 100_000_000))
                if source == "usb":
                    result = ENGINE.start_usb(int(body.get("device", 0)), freq)
                elif source == "websdr":
                    result = ENGINE.start_websdr(str(body.get("url", "")), freq)
                else:
                    result = ENGINE.start_tcp(str(body.get("host", "127.0.0.1")),
                                              int(body.get("port", 1234)), freq)
            elif path == "/api/stop":
                result = ENGINE.stop()
            elif path == "/api/tune":
                result = ENGINE.tune(int(body.get("frequency", 0)))
            elif path == "/api/mode":
                result = ENGINE.set_mode(int(body.get("mode", 0)))
            elif path == "/api/bandwidth":
                result = ENGINE.set_bandwidth(int(body.get("mode", 0)), int(body.get("hz", 0)))
            elif path == "/api/band":
                result = ENGINE.select_band(int(body.get("index", 0)))
            elif path == "/api/gain":
                result = ENGINE.set_gain(body)
            elif path == "/api/squelch":
                result = ENGINE.set_squelch(bool(body.get("enabled", False)), float(body.get("threshold", -65)))
            elif path == "/api/stereo":
                result = ENGINE.set_stereo(bool(body.get("enabled", False)))
            elif path == "/api/audio/post":
                result = ENGINE.set_audio_post(
                    hum=body.get("hum"), notch=body.get("notch"), nr=body.get("nr")
                )
            elif path == "/api/iq/correction":
                result = ENGINE.set_iq_correction(bool(body.get("enabled", False)))
            elif path == "/api/iq/blanker":
                result = ENGINE.set_noise_blanker(bool(body.get("enabled", False)))
            elif path == "/api/iq/record/start":
                result = IQ_RECORDER.start(
                    str(body.get("name", "")) or None,
                    str(body.get("sampleType", "u8")),
                    str(body.get("format", "rf64")),
                )
            elif path == "/api/iq/record/stop":
                result = IQ_RECORDER.stop()
            elif path == "/api/wfm/options":
                result = ENGINE.set_wfm_options(
                    deemphasis_us=body.get("deemphasisUs"), dc_removal=body.get("dcRemoval")
                )
            elif path == "/api/ctcss/squelch":
                result = ENGINE.set_ctcss_squelch(body.get("tenths"))
            elif path == "/api/jitter":
                result = ENGINE.set_jitter(ms=body.get("ms"), enabled=body.get("enabled"))
            elif path == "/api/record/start":
                result = ENGINE.start_recording(str(body.get("name", "")) or None)
            elif path == "/api/record/stop":
                result = ENGINE.stop_recording()
            elif path == "/api/lora":
                result = ENGINE.set_lora(body)
            else:
                result = {"ok": False, "error": "Неизвестный запрос"}
            self._json(result)
        except (BrokenPipeError, ConnectionResetError):
            pass
        except (ValueError, TypeError, KeyError, OverflowError) as exc:
            try:
                self._json({"ok": False, "error": f"Некорректные параметры: {exc}"}, 400)
            except (BrokenPipeError, ConnectionResetError):
                pass
        except Exception as exc:  # noqa: BLE001
            try:
                self._json({"ok": False, "error": str(exc)}, 500)
            except (BrokenPipeError, ConnectionResetError):
                pass

    def _map_asset(self, name: str) -> None:
        if name not in ("land.geojson", "borders.json", "cities.json"):
            self.send_error(404)
            return
        path = os.path.join(MAP_ASSETS, name)
        if not os.path.isfile(path):
            self.send_error(404)
            return
        with open(path, "rb") as fh:
            data = fh.read()
        content_type = "application/json; charset=utf-8"
        self.send_response(200)
        self.send_header("Content-Type", content_type)
        self.send_header("Content-Length", str(len(data)))
        self.send_header("Cache-Control", "public, max-age=3600")
        self.end_headers()
        self.wfile.write(data)

    def _record_file(self, name: str) -> None:
        if (
            not name.endswith(".wav")
            or name.startswith(".")
            or "/" in name
            or "\\" in name
            or not re.fullmatch(r"[A-Za-z0-9._-]+", name)
        ):
            self.send_error(404)
            return
        with ENGINE.record_lock:
            active_name = ENGINE.record_name if ENGINE.record_file is not None else None
        iq_status = IQ_RECORDER.status()
        if active_name == name or (iq_status.get("active") and iq_status.get("file") == name):
            self._json({"ok": False, "error": "Запись ещё идёт"}, 409)
            return
        path = os.path.join(RECORD_DIR, name)
        try:
            file_size = os.path.getsize(path)
            fh = open(path, "rb")
        except OSError:
            self.send_error(404)
            return
        start = 0
        end = file_size - 1
        status = 200
        range_header = self.headers.get("Range")
        if range_header:
            match = re.fullmatch(r"\s*bytes=(\d*)-(\d*)\s*", range_header)
            if not match or (not match.group(1) and not match.group(2)) or file_size <= 0:
                fh.close()
                self.send_response(416)
                self.send_header("Content-Range", f"bytes */{file_size}")
                self.send_header("Content-Length", "0")
                self.end_headers()
                return
            if match.group(1):
                start = int(match.group(1))
                end = int(match.group(2)) if match.group(2) else file_size - 1
                if start >= file_size or end < start:
                    fh.close()
                    self.send_response(416)
                    self.send_header("Content-Range", f"bytes */{file_size}")
                    self.send_header("Content-Length", "0")
                    self.end_headers()
                    return
                end = min(end, file_size - 1)
            else:
                suffix = int(match.group(2))
                if suffix <= 0:
                    fh.close()
                    self.send_response(416)
                    self.send_header("Content-Range", f"bytes */{file_size}")
                    self.send_header("Content-Length", "0")
                    self.end_headers()
                    return
                start = max(0, file_size - suffix)
                end = file_size - 1
            status = 206
        length = max(0, end - start + 1)
        try:
            self.send_response(status)
            self.send_header("Content-Type", "audio/wav")
            self.send_header("Accept-Ranges", "bytes")
            if status == 206:
                self.send_header("Content-Range", f"bytes {start}-{end}/{file_size}")
            self.send_header("Content-Disposition", f'attachment; filename="{name}"')
            self.send_header("Content-Length", str(length))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            fh.seek(start)
            remaining = length
            while remaining > 0:
                chunk = fh.read(min(256 * 1024, remaining))
                if not chunk:
                    break
                self.wfile.write(chunk)
                remaining -= len(chunk)
        finally:
            fh.close()
    def _static(self, path: str) -> None:
        rel = "index.html" if path == "/" else path.lstrip("/")
        full = os.path.normpath(os.path.join(WEB_DIR, rel))
        if not full.startswith(WEB_DIR + os.sep) and full != os.path.join(WEB_DIR, "index.html"):
            self.send_error(403)
            return
        if not os.path.isfile(full):
            self.send_error(404)
            return
        ext = os.path.splitext(full)[1].lower()
        types = {
            ".html": "text/html; charset=utf-8",
            ".js": "application/javascript; charset=utf-8",
            ".css": "text/css; charset=utf-8",
            ".svg": "image/svg+xml",
            ".png": "image/png",
            ".ico": "image/x-icon",
        }
        with open(full, "rb") as fh:
            data = fh.read()
        self.send_response(200)
        self.send_header("Content-Type", types.get(ext, "application/octet-stream"))
        self.send_header("Content-Length", str(len(data)))
        self.send_header("Cache-Control", "no-cache")
        self.end_headers()
        self.wfile.write(data)

    def _audio_pcm(self) -> None:
        """Chunked raw PCM stream: 48 kHz, stereo, signed 16-bit little-endian."""
        query = parse_qs(urlparse(self.path).query)
        if query.get("fresh", ["0"])[0] in ("1", "true", "yes"):
            ENGINE.flush_audio()
        self.send_response(200)
        self.send_header("Content-Type", "application/octet-stream")
        self.send_header("Transfer-Encoding", "chunked")
        self.send_header("Cache-Control", "no-store")
        self.end_headers()

        def chunk(data: bytes) -> None:
            if not data:
                return
            self.wfile.write(f"{len(data):x}\r\n".encode() + data + b"\r\n")

        client = AUDIO_HUB.attach()
        try:
            while True:
                try:
                    kind, data = client.get(timeout=0.5)
                except queue.Empty:
                    if self._http_client_closed():
                        break
                    continue
                if kind == "data":
                    chunk(data)
        except (BrokenPipeError, ConnectionResetError, OSError):
            return
        finally:
            AUDIO_HUB.detach(client)

    def _audio(self) -> None:
        """Infinite chunked WAV stream of 48 kHz stereo PCM with adaptive playback."""
        self.send_response(200)
        self.send_header("Content-Type", "audio/wav")
        self.send_header("Transfer-Encoding", "chunked")
        self.send_header("Cache-Control", "no-store")
        self.end_headers()

        def chunk(data: bytes) -> None:
            if not data:
                return
            self.wfile.write(f"{len(data):x}\r\n".encode() + data + b"\r\n")

        header = struct.pack(
            "<4sI4s4sIHHIIHH4sI",
            b"RIFF", 0xFFFFFFFF, b"WAVE", b"fmt ", 16, 1, 2, 48000,
            48000 * 4, 4, 16, b"data", 0xFFFFFFFF,
        )
        chunk(header)
        client = AUDIO_HUB.attach()
        try:
            while True:
                try:
                    kind, data = client.get(timeout=0.5)
                except queue.Empty:
                    if self._http_client_closed():
                        break
                    continue
                if kind == "data":
                    chunk(data)
        except (BrokenPipeError, ConnectionResetError, OSError):
            return
        finally:
            AUDIO_HUB.detach(client)

    def _ws_send(self, opcode: int, payload: bytes) -> None:
        length = len(payload)
        header = bytearray([0x80 | opcode])
        if length < 126:
            header.append(length)
        elif length < 65536:
            header.append(126)
            header += struct.pack(">H", length)
        else:
            header.append(127)
            header += struct.pack(">Q", length)
        self.wfile.write(bytes(header) + payload)

    def _http_client_closed(self) -> bool:
        try:
            readable, _, _ = select.select([self.connection], [], [], 0)
        except (OSError, ValueError):
            return True
        if not readable:
            return False
        try:
            data = self.connection.recv(4096)
        except OSError:
            return True
        return not data

    def _ws_client_closed(self) -> bool:
        buf = getattr(self, "_ws_recv_buf", None)
        if buf is None:
            buf = bytearray()
            self._ws_recv_buf = buf
        try:
            readable, _, _ = select.select([self.connection], [], [], 0)
        except (OSError, ValueError):
            return True
        if readable:
            try:
                chunk = self.connection.recv(4096)
            except OSError:
                return True
            if not chunk:
                return True
            buf.extend(chunk)
            if len(buf) > 1_000_000:
                return True
        while True:
            if len(buf) < 2:
                return False
            b0, b1 = buf[0], buf[1]
            opcode = b0 & 0x0F
            masked = (b1 & 0x80) != 0
            length = b1 & 0x7F
            pos = 2
            if length == 126:
                if len(buf) < 4:
                    return False
                length = struct.unpack(">H", bytes(buf[2:4]))[0]
                pos = 4
            elif length == 127:
                if len(buf) < 10:
                    return False
                length = struct.unpack(">Q", bytes(buf[2:10]))[0]
                pos = 10
            if length > 1_000_000:
                return True
            mask = b""
            if masked:
                if len(buf) < pos + 4:
                    return False
                mask = bytes(buf[pos:pos + 4])
                pos += 4
            if len(buf) < pos + length:
                return False
            payload = bytes(buf[pos:pos + length])
            del buf[:pos + length]
            if masked and payload:
                payload = bytes(payload[i] ^ mask[i & 3] for i in range(len(payload)))
            if opcode == 0x9:  # Ping -> Pong
                try:
                    self._ws_send(0xA, payload)
                except OSError:
                    return True
            elif opcode == 0x8:  # Close -> echo Close and stop
                if not getattr(self, "_ws_close_sent", False):
                    self._ws_close_sent = True
                    try:
                        self._ws_send(0x8, payload[:125])
                    except OSError:
                        pass
                return True
            # Pong and client data/continuation frames are ignored.

    def _iq_meta(self, extra: dict | None = None) -> str:
        info = ENGINE.iq_info()
        meta = {
            "type": "iq-meta",
            "running": info["running"],
            "sampleRate": info["sampleRate"],
            "centerHz": info["centerHz"],
            "frequencyHz": info["frequencyHz"],
            "format": info["format"],
            "generation": info["generation"],
        }
        if extra:
            meta.update(extra)
        return json.dumps(meta, ensure_ascii=False)

    def _iq_ws(self) -> None:
        """Raw IQ WebSocket stream: u8 interleaved I/Q at 2.88 MSPS plus JSON metadata."""
        key = self.headers.get("Sec-WebSocket-Key", "")
        upgrade = self.headers.get("Upgrade", "").lower()
        if "websocket" not in upgrade or not key:
            self.send_error(400, "WebSocket upgrade required")
            return
        accept = base64.b64encode(
            hashlib.sha1((key + "258EAFA5-E914-47DA-95CA-C5AB0DC85B11").encode()).digest()
        ).decode()
        self.send_response(101)
        self.send_header("Upgrade", "websocket")
        self.send_header("Connection", "Upgrade")
        self.send_header("Sec-WebSocket-Accept", accept)
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.flush()
        self.close_connection = True
        self._ws_recv_buf = bytearray()
        self._ws_close_sent = False
        self._ws_send(0x1, self._iq_meta({"type": "iq-start"}).encode())
        client = IQ_HUB.attach()
        last_check = time.monotonic()
        last_meta = last_check
        last_generation = ENGINE.iq_info()["generation"]
        try:
            while True:
                try:
                    data = client.get(timeout=0.05)
                except queue.Empty:
                    data = b""
                if data:
                    self._ws_send(0x2, data)
                now = time.monotonic()
                if now - last_meta >= 0.5:
                    last_meta = now
                    info = ENGINE.iq_info()
                    if info["generation"] != last_generation:
                        last_generation = info["generation"]
                        self._ws_send(0x1, self._iq_meta({"type": "iq-start"}).encode())
                if now - last_check >= 0.5:
                    last_check = now
                    if self._ws_client_closed():
                        break
        except (BrokenPipeError, ConnectionResetError, OSError):
            return
        finally:
            IQ_HUB.detach(client)

    def _iq_raw(self) -> None:
        """Chunked raw IQ HTTP stream (u8 interleaved I/Q at 2.88 MSPS)."""
        info = ENGINE.iq_info()
        self.send_response(200)
        self.send_header("Content-Type", "application/octet-stream")
        self.send_header("Transfer-Encoding", "chunked")
        self.send_header("Cache-Control", "no-store")
        self.send_header("X-Sample-Rate", str(info["sampleRate"]))
        self.send_header("X-Center-Hz", str(info["centerHz"]))
        self.send_header("X-Iq-Format", info["format"])
        self.end_headers()

        def chunk(data: bytes) -> None:
            if not data:
                return
            self.wfile.write(f"{len(data):x}\r\n".encode() + data + b"\r\n")

        client = IQ_HUB.attach()
        try:
            while True:
                try:
                    data = client.get(timeout=0.5)
                except queue.Empty:
                    if self._http_client_closed():
                        break
                    continue
                chunk(data)
        except (BrokenPipeError, ConnectionResetError, OSError):
            return
        finally:
            IQ_HUB.detach(client)

    def _audio_ws(self) -> None:
        """PCM WebSocket stream (48 kHz stereo s16le binary frames, ~20 ms each)."""
        key = self.headers.get("Sec-WebSocket-Key", "")
        upgrade = self.headers.get("Upgrade", "").lower()
        if "websocket" not in upgrade or not key:
            self.send_error(400, "WebSocket upgrade required")
            return
        accept = base64.b64encode(
            hashlib.sha1((key + "258EAFA5-E914-47DA-95CA-C5AB0DC85B11").encode()).digest()
        ).decode()
        self.send_response(101)
        self.send_header("Upgrade", "websocket")
        self.send_header("Connection", "Upgrade")
        self.send_header("Sec-WebSocket-Accept", accept)
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.flush()
        self.close_connection = True
        self._ws_recv_buf = bytearray()
        self._ws_close_sent = False
        client = AUDIO_HUB.attach()
        last_check = time.monotonic()
        try:
            while True:
                try:
                    kind, data = client.get(timeout=0.05)
                except queue.Empty:
                    kind, data = "", b""
                if kind == "data":
                    self._ws_send(0x2, data)
                elif kind == "reset":
                    self._ws_send(0x1, b'{"type":"reset"}')
                now = time.monotonic()
                if now - last_check >= 0.5:
                    last_check = now
                    if self._ws_client_closed():
                        break
        except (BrokenPipeError, ConnectionResetError, OSError):
            return
        finally:
            AUDIO_HUB.detach(client)

def main() -> None:
    parser = argparse.ArgumentParser(description="Radiola Linux web UI")
    parser.add_argument("--host", default="0.0.0.0")
    parser.add_argument("--port", type=int, default=8888)
    parser.add_argument("--lib", default=DEFAULT_LIB)
    args = parser.parse_args()

    global ENGINE, IQ_HUB, IQ_RECORDER, AUDIO_HUB
    ENGINE = Engine(args.lib)
    IQ_HUB = IqHub(ENGINE)
    IQ_RECORDER = IqRecorder(IQ_HUB)
    AUDIO_HUB = AudioHub(ENGINE)
    server = ThreadingHTTPServer((args.host, args.port), Handler)
    server.daemon_threads = True
    print(f"Radiola {ENGINE.lib.radiola_version().decode()} — http://{args.host}:{args.port}/", flush=True)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        ENGINE.stop()
        server.server_close()


if __name__ == "__main__":
    main()
