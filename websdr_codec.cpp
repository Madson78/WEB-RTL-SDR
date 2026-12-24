// Native WebSDR audio decoder (port of WebSdrProtocol.kt) for real-time Linux decoding.
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <cstdlib>

namespace {

struct BitReader {
    const uint8_t* data;
    int size;
    int pos;
    bool ok = true;

    int read(int count) {
        if (count < 0 || count > 24 || pos + count > size * 8) { ok = false; return 0; }
        int value = 0;
        for (int i = 0; i < count; ++i) {
            const int bit = (data[pos >> 3] >> (7 - (pos & 7))) & 1;
            value = (value << 1) | bit;
            ++pos;
        }
        return value;
    }

    uint32_t peek32() const {
        uint32_t value = 0;
        const int total = size * 8;
        for (int offset = 0; offset < 32; ++offset) {
            const int bitpos = pos + offset;
            const uint32_t bit = bitpos < total ? ((data[bitpos >> 3] >> (7 - (bitpos & 7))) & 1) : 0;
            value = (value << 1) | bit;
        }
        return value;
    }
};

inline int32_t wrap32(int64_t value) {
    return static_cast<int32_t>(static_cast<uint32_t>(static_cast<uint64_t>(value)));
}

inline int32_t i32(double value) {
    return wrap32(static_cast<int64_t>(value));
}

inline int16_t i16(int32_t value) {
    return static_cast<int16_t>(static_cast<uint16_t>(static_cast<uint32_t>(value)));
}

inline int16_t alaw(int value) {
    const int code = value ^ 0x55;
    const int exponent = (code >> 4) & 7;
    int magnitude = (code & 15) << 4;
    magnitude += exponent == 0 ? 8 : 264;
    if (exponent > 1) magnitude <<= (exponent - 1);
    return i16((code & 128) ? magnitude : -magnitude);
}

inline int thresholdFor(int k) {
    switch (k) {
        case 2: return 8;
        case 3: return 4;
        case 4: return 2;
        case 5: return 1;
        default: return 999;
    }
}

// Fractional windowed-sinc resampler used to lift WebSDR audio (rate <= 48 kHz)
// to 48 kHz. 16 taps (8 per side) with a Blackman window and cutoff at 0.48 of
// the input rate; 512 fractional phases with linear interpolation between rows.
constexpr int kResampleHalf = 8;
constexpr int kResampleTaps = 2 * kResampleHalf;
constexpr int kResamplePhases = 512;

struct ResampleTable {
    float weights[kResamplePhases + 1][kResampleTaps];

    ResampleTable() {
        constexpr double pi = 3.14159265358979323846;
        constexpr double cutoff = 0.48;
        for (int phase = 0; phase <= kResamplePhases; ++phase) {
            const double frac = static_cast<double>(phase) / kResamplePhases;
            for (int k = 0; k < kResampleTaps; ++k) {
                // Tap k samples x[floor(pos) + k - half + 1]; ideal bandlimited
                // interpolation is sinc(off - frac) where off = k - half + 1.
                const double t = static_cast<double>(k - kResampleHalf + 1) - frac;
                const double scaled = 2.0 * cutoff * t;
                const double sinc = std::abs(scaled) < 1e-9
                    ? 1.0 : std::sin(pi * scaled) / (pi * scaled);
                const double u = t / kResampleHalf;
                const double window = std::abs(u) >= 1.0 ? 0.0
                    : 0.42 + 0.5 * std::cos(pi * u) + 0.08 * std::cos(2.0 * pi * u);
                weights[phase][k] = static_cast<float>(2.0 * cutoff * sinc * window);
            }
            double sum = 0.0;
            for (int k = 0; k < kResampleTaps; ++k) sum += weights[phase][k];
            if (std::abs(sum) > 1e-12) {
                const float norm = static_cast<float>(1.0 / sum);
                for (int k = 0; k < kResampleTaps; ++k) weights[phase][k] *= norm;
            }
        }
    }
};

const ResampleTable& resampleTable() {
    static const ResampleTable table;
    return table;
}

} // namespace

struct WebSdrAudioDecoder {
    int sampleRate = 8000;
    int signal = -1;
    int quantizer = 0;
    int flags = 0;
    int rice = 0;
    double integrator = 0.0;
    double coeff[20] = {};
    double history[20] = {};
    double resamplePos = 0.0;
    int resampleRate = 0;
    float resampleTail[2 * kResampleHalf] = {};

    void reset() {
        for (double& value : coeff) value = 0.0;
        for (double& value : history) value = 0.0;
        integrator = 0.0;
    }
};

struct WebSdrWaterfallDecoder {
    int width = 1024;
    int zoom = 0;
    int start = 0;
    bool positionKnown = false;
    int format = 9; // 9 = PA3FWM palette, 12 = WFC4 dBFS rows
    int levels[1024] = {};
    int refinement[1024] = {};
    int prev[1024] = {};
    void reset() {
        for (int i = 0; i < width && i < 1024; ++i) {
            levels[i] = 8;
            refinement[i] = 0;
            prev[i] = -100;
        }
    }
    void resetPrev() {
        for (int i = 0; i < width && i < 1024; ++i) prev[i] = -100;
    }
};
static int paletteDelta(BitReader& bits, int context) {
    if (bits.read(1) == 0) return 0;
    if (context == 1) return bits.read(1) == 0 ? 1 : -1;
    const int base = context == 0 ? 1 : 3;
    const int branch = bits.read(2);
    if (branch == 0) return base;
    if (branch == 1) return -base;
    if (branch == 2) return base + 2;
    if (bits.read(1) == 0) return -base - 2;
    const bool negative = bits.read(1) != 0;
    const int next = bits.read(2);
    int value;
    if (next == 0) value = base + 4;
    else if (next == 1) value = base + 6;
    else if (next == 2) value = context == 2 ? 11 : 9 + bits.read(1) * 2;
    else value = 13 + bits.read(1) * 2;
    return negative ? -value : value;
}
static bool wfc4Gamma(BitReader& bits, uint32_t& value) {
    int zeros = 0;
    while (bits.read(1) == 0) {
        if (!bits.ok || ++zeros > 31) {
            bits.ok = false;
            return false;
        }
    }
    if (!bits.ok) return false;
    uint32_t v = 1;
    for (int i = 0; i < zeros; ++i) {
        v = (v << 1) | static_cast<uint32_t>(bits.read(1));
    }
    if (!bits.ok) return false;
    value = v - 1;
    return true;
}
static uint32_t wfc4Bits32(BitReader& bits) {
    uint32_t v = 0;
    for (int i = 0; i < 32; ++i) {
        v = (v << 1) | static_cast<uint32_t>(bits.read(1));
        if (!bits.ok) return 0;
    }
    return v;
}
static uint32_t wfc4Rice(BitReader& bits, int k) {
    uint32_t quotient = 0;
    while (bits.read(1) != 0) {
        if (!bits.ok) return 0;
        if (++quotient >= 24) {
            (void)bits.read(1);
            return wfc4Bits32(bits);
        }
    }
    if (!bits.ok) return 0;
    uint32_t v = quotient << k;
    if (k > 0) v |= static_cast<uint32_t>(bits.read(k));
    return v;
}
static int wfc4Decode(WebSdrWaterfallDecoder* d, const uint8_t* data, int len, int* out) {
    BitReader bits{data, len, 0};
    const int useIntra = bits.read(1);
    const int k = bits.read(4);
    if (!bits.ok) {
        d->resetPrev();
        return -1;
    }
    int pred = -100;
    int i = 0;
    while (i < d->width) {
        const int tag = bits.read(1);
        if (!bits.ok) {
            d->resetPrev();
            return -1;
        }
        if (tag == 0) {
            uint32_t gamma = 0;
            if (!wfc4Gamma(bits, gamma)) {
                d->resetPrev();
                return -1;
            }
            const uint64_t run = static_cast<uint64_t>(gamma) + 1;
            if (run > static_cast<uint64_t>(d->width - i)) {
                d->resetPrev();
                return -1;
            }
            for (uint64_t j = 0; j < run; ++j) {
                const int v = useIntra ? pred : d->prev[i];
                if (v < -200 || v > 100) {
                    d->resetPrev();
                    return -1;
                }
                out[i] = v;
                pred = v;
                ++i;
            }
        } else {
            const uint32_t u = wfc4Rice(bits, k);
            if (!bits.ok) {
                d->resetPrev();
                return -1;
            }
            const int64_t delta = (u & 1u)
                ? -static_cast<int64_t>((u >> 1) + 1u)
                : static_cast<int64_t>(u >> 1);
            const int64_t base = useIntra ? pred : d->prev[i];
            const int64_t val = base + delta;
            if (val < -200 || val > 100) {
                d->resetPrev();
                return -1;
            }
            out[i] = static_cast<int>(val);
            pred = out[i];
            ++i;
        }
    }
    for (int j = 0; j < d->width; ++j) d->prev[j] = out[j];
    return 1;
}
extern "C" {
WebSdrAudioDecoder* ws_audio_create(void) {
    return new WebSdrAudioDecoder();
}
WebSdrWaterfallDecoder* ws_waterfall_create(int width) {
    auto* decoder = new WebSdrWaterfallDecoder();
    decoder->width = width > 0 && width <= 1024 ? width : 1024;
    decoder->format = 9;
    decoder->reset();
    return decoder;
}
void ws_waterfall_destroy(WebSdrWaterfallDecoder* decoder) {
    delete decoder;
}
void ws_waterfall_set_format(WebSdrWaterfallDecoder* decoder, int format) {
    if (!decoder) return;
    decoder->format = format == 12 ? 12 : 9;
    decoder->reset();
}
int ws_waterfall_decode(WebSdrWaterfallDecoder* d, const uint8_t* packet, int len,
                        int* outLevels, int* outZoom, int* outStart, int* outKnown) {
    if (!d || !packet || len <= 0 || len > 65536) return -1;
    const uint8_t* data = packet;
    int dataLen = len;
    if (packet[0] == 255) {
        if (len < 2) return -1;
        const int kind = packet[1];
        if (kind == 255) {
            data = packet + 1;
            dataLen = len - 1;
        } else if (kind == 1) {
            if (len < 8) return -1;
            const int z = packet[2];
            if (z < 128) d->zoom = z;
            d->start = static_cast<int>(packet[3] | (packet[4] << 8) | (packet[5] << 16) | (packet[6] << 24));
            d->positionKnown = true;
            d->resetPrev();
            if (outZoom) *outZoom = d->zoom;
            if (outStart) *outStart = d->start;
            if (outKnown) *outKnown = 1;
            return 0;
        } else if (kind == 2) {
            if (len < 4 || ((packet[2] | (packet[3] << 8)) != d->width)) return -1;
            d->reset();
            if (outZoom) *outZoom = d->zoom;
            if (outStart) *outStart = d->start;
            if (outKnown) *outKnown = d->positionKnown ? 1 : 0;
            return 0;
        } else {
            return -1;
        }
    }
    if (d->format == 12) {
        if (dataLen <= 0) return -1;
        if (wfc4Decode(d, data, dataLen, d->levels) < 0) return -1;
        if (outLevels) std::memcpy(outLevels, d->levels, sizeof(int) * d->width);
        if (outZoom) *outZoom = d->zoom;
        if (outStart) *outStart = d->start;
        if (outKnown) *outKnown = d->positionKnown ? 1 : 0;
        return 1;
    }
    BitReader bits{data, dataLen, 0};
    int context = 0;
    int accumulated = 0;
    for (int bin = 0; bin < d->width; ++bin) {
        const int delta = paletteDelta(bits, context);
        if (!bits.ok) return -1;
        const int ad = delta < 0 ? -delta : delta;
        context = ad == 0 ? 0 : (ad == 1 ? 1 : 2);
        accumulated += delta << 4;
        int value = d->levels[bin] + accumulated;
        if (value < 0) value = 8;
        else if (value > 255) value = 248;
        d->levels[bin] = value;
        d->refinement[bin] = delta == 0 ? std::min(4, d->refinement[bin] + 1) : 0;
    }
    if (outLevels) std::memcpy(outLevels, d->levels, sizeof(int) * d->width);
    if (outZoom) *outZoom = d->zoom;
    if (outStart) *outStart = d->start;
    if (outKnown) *outKnown = d->positionKnown ? 1 : 0;
    return 1;
}
void ws_waterfall_to_db(const int* levels, int width, float* out) {
    if (!levels || !out || width <= 0) return;
    for (int i = 0; i < width; ++i) out[i] = -94.0f + static_cast<float>(levels[i]) * (69.0f / 255.0f);
}

void ws_audio_destroy(WebSdrAudioDecoder* decoder) {
    delete decoder;
}

int ws_audio_decode(WebSdrAudioDecoder* d, const uint8_t* data, int len,
                    int16_t* out, int maxSamples, int* outRate, int* outSignal) {
    if (!d || !data || !out || len <= 0 || len > 1000000 || maxSamples <= 0) return -1;
    int produced = 0;
    int offset = 0;
    while (offset < len) {
        const int tag = data[offset];
        if (tag >= 0xF0) {
            if (offset + 2 > len) return -1;
            d->signal = ((tag & 15) << 8) | data[offset + 1];
            offset += 2;
        } else if (tag == 0x80) {
            if (offset + 129 > len || produced + 128 > maxSamples) return -1;
            for (int i = 0; i < 128; ++i) out[produced++] = alaw(data[offset + 1 + i]);
            d->reset();
            offset += 129;
        } else if (tag == 0x81) {
            if (offset + 3 > len) return -1;
            const int rate = (data[offset + 1] << 8) | data[offset + 2];
            if (rate < 4000 || rate > 48000) return -1;
            d->sampleRate = rate;
            offset += 3;
        } else if (tag == 0x82) {
            if (offset + 3 > len) return -1;
            d->quantizer = (data[offset + 1] << 8) | data[offset + 2];
            offset += 3;
        } else if (tag == 0x83) {
            if (offset + 2 > len) return -1;
            d->flags = data[offset + 1];
            offset += 2;
        } else if (tag == 0x84) {
            if (produced + 128 > maxSamples) return -1;
            for (int i = 0; i < 128; ++i) out[produced++] = 0;
            d->reset();
            offset += 1;
            if (offset == len - 1 && data[offset] == 0) break;
        } else if (tag == 0x85 || tag == 0x87) {
            if (offset + 7 > len) return -1;
            offset += 7;
        } else if (tag == 0x86) {
            offset += 1;
        } else if (tag < 0x80 || (tag >= 0x90 && tag <= 0xDF)) {
            const int headerBits = tag < 0x80 ? 1 : 4;
            if (headerBits == 4) d->rice = 14 - (tag >> 4);
            if (d->rice < 1 || d->rice > 5 || d->quantizer <= 0) return -1;
            if (produced + 128 > maxSamples) return -1;
            BitReader bits{data, len, offset * 8 + headerBits};
            for (int sample = 0; sample < 128; ++sample) {
                const uint32_t lookahead = bits.peek32();
                const int limit = 15 - d->rice;
                int zeros = 0;
                if (lookahead != 0) zeros = std::min(limit, __builtin_clz(lookahead));
                int quotient;
                if (zeros < limit) {
                    bits.read(zeros + 1);
                    quotient = zeros;
                } else {
                    bits.read(zeros);
                    quotient = bits.read(8);
                }
                const int shift = std::min(d->rice - 1,
                    (quotient >= thresholdFor(d->rice) ? 1 : 0) +
                    (quotient >= thresholdFor(d->rice - 1) ? 1 : 0));
                const int magnitude = (quotient << (d->rice - 1)) +
                    (bits.read(d->rice - 1 - shift) << shift);
                const int residual = bits.read(1) == 0 ? magnitude : -magnitude - (1 << shift);
                if (!bits.ok) return -1;
                double prediction = 0.0;
                for (int tap = 0; tap < 20; ++tap) prediction += d->coeff[tap] * d->history[tap];
                const int32_t fixed = i32(prediction);
                const int32_t predicted = fixed >= 0 ? (fixed >> 12) : ((fixed + 4095) >> 12);
                const double scaled = residual * static_cast<double>(d->quantizer) + d->quantizer / 2.0;
                const int32_t adaptation = i32(scaled) >> 4;
                const int rateShift = (d->flags & 16) ? 12 : 14;
                for (int tap = 19; tap >= 0; --tap) {
                    const int32_t c = i32(d->coeff[tap]);
                    const int32_t h = i32(d->history[tap] * adaptation);
                    d->coeff[tap] += static_cast<double>(-(c >> 7) + (h >> rateShift));
                    if (tap > 0) d->history[tap] = d->history[tap - 1];
                }
                d->history[0] = static_cast<double>(predicted) + scaled;
                const int32_t integrator32 = i32(d->integrator);
                out[produced++] = i16(wrap32(static_cast<int64_t>(d->history[0] + static_cast<double>(integrator32 >> 4))));
                if (d->flags & 16) {
                    d->integrator = 0.0;
                } else {
                    const int32_t h0 = i32(d->history[0]);
                    const int32_t shifted = wrap32(static_cast<int64_t>(h0) << 4) >> 3;
                    d->integrator += static_cast<double>(shifted);
                }
            }
            offset = (bits.pos + 7) / 8;
            if (offset > len) return -1;
        } else {
            return -1;
        }
    }
    if (outRate) *outRate = d->sampleRate;
    if (outSignal) *outSignal = d->signal;
    return produced;
}

// Decode one WebSDR audio message directly into 48 kHz stereo interleaved PCM.
// Returns the number of int16 values written (even), or -1 on error.
int ws_audio_decode_to_pcm(WebSdrAudioDecoder* d, const uint8_t* data, int len,
                           int16_t* outStereo, int maxValues, int* outRate, int* outSignal) {
    if (!d || !data || !outStereo || len <= 0 || len > 1000000 || maxValues <= 1) return -1;
    static thread_local int16_t mono[65536];
    const int produced = ws_audio_decode(d, data, len, mono, 65536, outRate, outSignal);
    if (produced < 0) return -1;
    if (produced == 0) return 0;
    const int rate = d->sampleRate;
    if (rate != d->resampleRate) {
        d->resampleRate = rate;
        d->resamplePos = 0.0;
        for (float& value : d->resampleTail) value = 0.0f;
    }
    constexpr int prefix = 2 * kResampleHalf;
    static thread_local float combined[65536 + prefix];
    for (int i = 0; i < prefix; ++i) combined[i] = d->resampleTail[i];
    for (int i = 0; i < produced; ++i) combined[prefix + i] = static_cast<float>(mono[i]);
    const ResampleTable& table = resampleTable();
    const double step = static_cast<double>(rate) / 48000.0;
    const double limitPos = static_cast<double>(produced - kResampleHalf);
    const int total = prefix + produced;
    double pos = d->resamplePos;
    int written = 0;
    while (pos < limitPos) {
        const int x0 = static_cast<int>(std::floor(pos));
        const double frac = pos - x0;
        const double scaled = frac * kResamplePhases;
        const int phase = static_cast<int>(scaled);
        const float blend = static_cast<float>(scaled - phase);
        const float* w0 = table.weights[phase];
        const float* w1 = table.weights[phase + 1];
        const int base = prefix + x0 - kResampleHalf + 1;
        float acc = 0.0f;
        for (int k = 0; k < kResampleTaps; ++k) {
            const int idx = base + k;
            if (idx >= 0 && idx < total) {
                acc += combined[idx] * (w0[k] + (w1[k] - w0[k]) * blend);
            }
        }
        if (written + 2 > maxValues) return -1;
        const long rounded = std::lround(acc);
        const int16_t s = static_cast<int16_t>(std::clamp(rounded, -32768L, 32767L));
        outStereo[written++] = s;
        outStereo[written++] = s;
        pos += step;
    }
    d->resamplePos = pos - produced;
    for (int i = 0; i < prefix; ++i) d->resampleTail[i] = combined[produced + i];
    if (outRate) *outRate = rate;
    if (outSignal) *outSignal = d->signal;
    return written;
}

} // extern "C"
