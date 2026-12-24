#include "latest_frame_mailbox.h"
#include <cstring>
#include "visual_timings.h"
#include "audio_queue_policy.h"
#include <unistd.h>
#include <cstdio>
#include <atomic>
#include <mutex>
#include <thread>
#include <chrono>
#include <array>
#include <algorithm>
#include <complex>
#include <cmath>
#include <rtl-sdr.h>
#include "wfm_demodulator.h"
#include "nfm_demodulator.h"
#include "dmr/stream.h"
#include "lora/stream.h"
#include "ssb_demodulator.h"
#include "am_demodulator.h"
#include "audio_agc.h"
#include "audio_post.h"
#include "iq_correct.h"
#include "noise_blanker.h"
#include "ctcss.h"
#include "cw_decoder.h"
#include "tuning_plan.h"
#include "squelch.h"
#include "spectrum_dc.h"
#include "rf_gain_controller.h"
#include "rtl_tcp_transport.h"
#include "rtl_tcp_usb_capture.h"

namespace {
constexpr int spectrumSize = 8192;
constexpr int fftStages = 13;

constexpr int halfChannelBins(int bandwidth) {
    // 500 kHz times 8192 bins exceeds INT32_MAX.
    const int bins = int(int64_t(bandwidth) * spectrumSize / (2 * WfmDemodulator::inputSampleRate));
    return std::max(1, bins);
}
static_assert(halfChannelBins(500000) == 711);
static_assert(halfChannelBins(62500) == 88);
static_assert(halfChannelBins(100) == 1);
struct SpectrumJob {
    std::array<unsigned char, spectrumSize * 2> samples{};
    std::complex<float> displayBias{};
    uint64_t tuning = 0, timestampNs = 0, session = 0;
    int bandwidth = 0, passbandOffset = 0, mode = 0;
};
struct StreamState {
    rtlsdr_dev_t *device = nullptr;
    int fd = -1;
    bool tcp = false;
    int tcp_tuner = 0, tcp_gain_count = 0;
    RtlTcpReceiveMetrics tcp_metrics;
    std::thread worker;
    std::atomic<uint64_t> bytes{0};
    std::atomic<uint64_t> blocks{0};
    std::atomic<int> running{0};
    std::atomic<int> last_error{0};
    std::array<float, spectrumSize> spectrum{};
    std::mutex spectrum_mutex;
    std::atomic<uint64_t> spectrum_generation{0};
    std::thread spectrum_worker;
    LatestFrameMailbox<SpectrumJob> spectrum_mailbox;
    SpectrumDc displayDc;
    std::atomic<bool> spectrum_running{false}, meter_only{false};
    std::atomic<uint64_t> spectrum_session{0}, spectrum_submitted{0};
    uint64_t spectrum_timestamp_ns = 0, spectrum_frame_session = 0;
    uint64_t next_spectrum_ns = 0; // IQ producer only; no IQ rate limit.
    uint64_t tcp_spectrum_samples = 0; // Sample clock survives bursty TCP delivery.
    int64_t spectrum_center_hz = 0; // Protected by spectrum_mutex.
    std::atomic<TuningPlan> tuning{TuningPlan{}};
    std::atomic<uint64_t> hardware_tunes{0};
    std::atomic<uint64_t> digital_tunes{0};
    std::atomic<bool> wfm_stereo_enabled{false};
    std::atomic<bool> wfm_stereo_locked{false};
    WfmDemodulator wfm;
    std::mutex rds_mutex;
    RdsSnapshot rds_snapshot;
    int64_t rds_frequency_hz = 0;
    uint64_t active_tuning = 0; // IQ callback only.
    uint32_t active_gain_revision = 0; // IQ callback only.
    NfmDemodulator nfm;
    dmr::Stream dmr;
    lora::Stream lora;
    SsbDemodulator ssb;
    AmDemodulator am;
    AudioAgc audio_agc;
    AudioPost audio_post;
    std::atomic<bool> hum_filter{false};
    std::atomic<bool> auto_notch{false};
    std::atomic<int> nr_mode{0};
    IqCorrect iq_correct;
    std::atomic<bool> iq_correction{false};
    bool iq_correction_active = false; // IQ callback thread only
    CtcssDecoder ctcss;
    CwDecoder cw;
    ToneGate tone_gate;
    std::atomic<int> subtone_tenths{0};
    std::atomic<bool> subtone_dcs{false};
    std::atomic<int> ctcss_squelch_tenths{0};
    int ctcss_gate_tone = 0; // IQ callback thread only
    IqNoiseBlanker noise_blanker_proc;
    std::atomic<bool> noise_blanker{false};
    bool noise_blanker_active = false; // IQ callback thread only
    std::atomic<int> wfm_deemphasis_us{50};
    std::atomic<bool> wfm_dc_removal{true};
    std::atomic<int> agc_speed{1};
    Squelch squelch;
    // One atomic snapshot keeps enabled and threshold coherent during dragging.
    std::atomic<int> squelch_setting{SquelchSetting::encode(false, -65)};
    std::atomic<bool> squelch_open{true};
    std::atomic<float> channel_signal{-180.f}; // FFT worker writes; IQ producer reads.

    std::atomic<bool> audio_agc_enabled{true};
    bool rf_agc = true; // Protected by stream_mutex.
    bool bias_t = false; // Protected by stream_mutex.
    int gain_tenths_db = 197;
    RfGainController rf_gain_controller; // Protected by stream_mutex.
    std::array<std::atomic<int>, DspProfiles::modes.size()> bandwidths{}; // zero selects the profile default
    bool wasLora = false;
    int active_demodulation = RadioMode::WFM; // IQ callback thread only
    ChannelIqTap channel_iq;
    // One producer/consumer cursor pair for both outputs. A frame is published
    // only after its stereo playback and mono decoder samples are complete.
    static constexpr size_t audioCapacity = 32768;
    std::array<int16_t, audioCapacity> audio{};
    std::array<int16_t, audioCapacity / 2> decoder_audio{};
    std::atomic<uint32_t> audio_head{0};
    std::atomic<uint32_t> audio_tail{0};
    std::atomic<uint64_t> audio_produced{0};
    std::atomic<uint64_t> audio_dropped{0};
    std::atomic<uint64_t> audio_trimmed{0};
    // Raw IQ tap (8-bit interleaved I/Q at inputSampleRate) for external decoders.
    static constexpr size_t iqCapacity = 1u << 22; // 4 MiB (~0.73 s at 2.88 MSPS).
    std::array<unsigned char, iqCapacity> iq{};
    std::mutex iq_mutex;
    std::atomic<uint32_t> iq_head{0}, iq_tail{0};
    std::atomic<uint64_t> iq_dropped{0}, iq_generation{0};
    std::atomic<bool> iq_tap_enabled{false};
    VisualTiming demod_timing, fft_timing, jni_timing;
};

StreamState stream;
std::mutex stream_mutex;
RtlTcpUsbCapture usb_server;

void pushIq(const unsigned char* samples, uint32_t length, bool reset) {
    if (!stream.iq_tap_enabled.load(std::memory_order_relaxed)) return;
    std::lock_guard<std::mutex> lock(stream.iq_mutex);
    uint32_t head = stream.iq_head.load(std::memory_order_relaxed);
    uint32_t tail = stream.iq_tail.load(std::memory_order_relaxed);
    if (reset) {
        tail = head;
        stream.iq_generation.fetch_add(1, std::memory_order_relaxed);
    }
    const size_t count = std::min<size_t>(length, StreamState::iqCapacity);
    const unsigned char* src = samples + (length - count);
    const uint32_t used = head - tail;
    if (count > StreamState::iqCapacity - used) {
        const uint32_t overflow = static_cast<uint32_t>(count - (StreamState::iqCapacity - used));
        tail += overflow;
        stream.iq_dropped.fetch_add(overflow, std::memory_order_relaxed);
    }
    for (size_t i = 0; i < count; ++i) {
        stream.iq[(head + i) & (StreamState::iqCapacity - 1)] = src[i];
    }
    stream.iq_head.store(head + static_cast<uint32_t>(count), std::memory_order_relaxed);
    stream.iq_tail.store(tail, std::memory_order_relaxed);
}

void resetIqRing() {
    std::lock_guard<std::mutex> lock(stream.iq_mutex);
    stream.iq_head.store(0, std::memory_order_relaxed);
    stream.iq_tail.store(0, std::memory_order_relaxed);
    stream.iq_dropped.store(0, std::memory_order_relaxed);
    stream.iq_generation.fetch_add(1, std::memory_order_relaxed);
}

int apply_rf_gain() {
    if (stream.tcp) {
        const bool combinedManual = stream.tcp_tuner == 5 || stream.tcp_tuner == 6;
        return stream.rf_gain_controller.apply(stream.rf_agc, stream.gain_tenths_db, combinedManual,
            [](int mode) { return rtl_tcp_command(stream.fd, 0x03, mode); },
            [](int gain) { return rtl_tcp_command(stream.fd, 0x04, static_cast<uint32_t>(gain)); });
    }
    if (!stream.device) return 0;
    int selectedGain = stream.gain_tenths_db;
    if (!stream.rf_agc) {
        std::array<int, 64> gains{};
        const int count = rtlsdr_get_tuner_gains(stream.device, nullptr);
        if (count <= 0 || count > static_cast<int>(gains.size())) return -103;
        rtlsdr_get_tuner_gains(stream.device, gains.data());
        const auto nearest = std::min_element(gains.begin(), gains.begin() + count, [](int a, int b) {
            return std::abs(a - stream.gain_tenths_db) < std::abs(b - stream.gain_tenths_db);
        });
        selectedGain = *nearest;
    }
    const auto tuner = rtlsdr_get_tuner_type(stream.device);
    const bool combinedManual = tuner == RTLSDR_TUNER_R820T || tuner == RTLSDR_TUNER_R828D;
    const int result = stream.rf_gain_controller.apply(stream.rf_agc, selectedGain, combinedManual,
        [](int mode) { return rtlsdr_set_tuner_gain_mode(stream.device, mode); },
        [](int gain) { return rtlsdr_set_tuner_gain(stream.device, gain); });
    if (result == 0 && !stream.rf_agc) stream.gain_tenths_db = selectedGain;
    return result;
}

int channelBandwidth(int mode, bool dmrActive) {
    const int configured = stream.bandwidths[mode].load(std::memory_order_relaxed);
    return dmrActive || !configured ? DspProfiles::modes[mode].bandwidthHz : configured;
}

void on_iq(unsigned char *samples, uint32_t length, void *) {
    const uint64_t demodStarted = visualNowNs();
    stream.bytes.fetch_add(length, std::memory_order_relaxed);
    stream.blocks.fetch_add(1, std::memory_order_relaxed);
    const bool iqCorrection = stream.iq_correction.load(std::memory_order_relaxed);
    if (iqCorrection != stream.iq_correction_active) {
        stream.iq_correction_active = iqCorrection;
        stream.iq_correct.reset();
    }
    if (iqCorrection) stream.iq_correct.process(samples, length);
    const bool blankerOn = stream.noise_blanker.load(std::memory_order_relaxed);
    if (blankerOn != stream.noise_blanker_active) {
        stream.noise_blanker_active = blankerOn;
        stream.noise_blanker_proc.reset();
    }
    if (blankerOn) stream.noise_blanker_proc.process(samples, length);
    const auto plan = stream.tuning.load(std::memory_order_acquire);
    const int mode = plan.mode;
    const uint64_t tuning = plan.packed();
    const int offsetHz = plan.offsetHz;
    const bool retuned = tuning != stream.active_tuning;
    if (retuned || mode != stream.active_demodulation) {
        stream.wfm.resetRds();
        stream.active_tuning = tuning;
        stream.audio_post.reset();
        stream.ctcss.reset();
        stream.cw.reset();
        stream.tone_gate.reset();
        stream.subtone_tenths.store(0, std::memory_order_relaxed);
        stream.subtone_dcs.store(false, std::memory_order_relaxed);
    }
    pushIq(samples, length, retuned);
    if (mode != stream.active_demodulation) {
        stream.wfm.reset();
        stream.am.reset();
        stream.nfm.reset();
        stream.ssb.reset();
        stream.audio_agc.reset();
        stream.active_demodulation = mode;
    } else if (retuned && mode == RadioMode::WFM) {
        stream.wfm.retune();
    } else if (retuned && mode == RadioMode::NFM) {
        stream.nfm.retune();
    }
    const bool dmrActive = mode == RadioMode::NFM && stream.dmr.begin(stream.spectrum_session.load(), tuning);
    const int loraWidth = mode == RadioMode::NFM ? stream.lora.bandwidth() : 0;
    if (stream.wasLora && !loraWidth) {
        stream.nfm.reset();
        stream.squelch.reset();
        stream.audio_agc.reset();
    }
    stream.wasLora = loraWidth != 0;
    const int bandwidth = loraWidth ? loraWidth : channelBandwidth(mode, dmrActive);
    const int passband_offset = RadioMode::passbandOffset(mode, bandwidth);
    const auto gainRevision = stream.rf_gain_controller.revision();
    const bool rfChanged = retuned || gainRevision != stream.active_gain_revision;
    stream.active_gain_revision = gainRevision;
    const bool audioAgc = stream.audio_agc_enabled.load(std::memory_order_relaxed);
    auto* iqTap = !loraWidth && stream.channel_iq.begin(stream.spectrum_session.load(std::memory_order_relaxed),
        tuning, mode, demodStarted, bandwidth, passband_offset) ? &stream.channel_iq : nullptr;
    std::array<int16_t, 4096> pcm{};
    std::array<int16_t, 2048> decoderPcm;
    std::array<float,2048> discriminator;
    size_t audio_count;
    if (loraWidth) {
        audio_count = std::min(pcm.size() / 2, stream.lora.process(samples, length, stream.spectrum_session.load(), tuning));
    } else if (mode == RadioMode::WFM) {
        stream.wfm.setBandwidth(bandwidth);
        stream.wfm.setFrequencyOffset(offsetHz);
        stream.wfm.setStereo(stream.wfm_stereo_enabled.load(std::memory_order_relaxed));
        stream.wfm.setDeemphasisUs(stream.wfm_deemphasis_us.load(std::memory_order_relaxed));
        stream.wfm.setDcRemoval(stream.wfm_dc_removal.load(std::memory_order_relaxed));
        audio_count = stream.wfm.process(samples, length, pcm.data(), pcm.size(), iqTap);
    } else if (mode == RadioMode::NFM) {
        stream.nfm.setBandwidth(bandwidth);
        stream.nfm.setFrequencyOffset(offsetHz);
        audio_count = stream.nfm.process(samples, length, pcm.data(), pcm.size() / 2, iqTap,
                                         dmrActive ? discriminator.data() : nullptr, &stream.ctcss);
        stream.subtone_tenths.store(stream.ctcss.toneTenths(), std::memory_order_relaxed);
        stream.subtone_dcs.store(stream.ctcss.dcsLocked(), std::memory_order_relaxed);
        std::copy_n(pcm.data(), audio_count, decoderPcm.data()); // SSTV before playback AGC
        if (dmrActive) stream.dmr.process(discriminator.data(), pcm.data(), audio_count);
    } else if (mode == RadioMode::AM) {
        stream.am.setBandwidth(bandwidth);
        stream.am.setFrequencyOffset(offsetHz);
        stream.am.setAudioAgc(audioAgc, rfChanged);
        audio_count = stream.am.process(samples, length, pcm.data(), pcm.size() / 2, iqTap);
    } else {
        stream.ssb.setBandwidth(mode, bandwidth);
        stream.ssb.setFrequencyOffset(offsetHz);
        stream.ssb.setAudioAgc(audioAgc, rfChanged);
        audio_count = stream.ssb.process(samples, length, mode, pcm.data(), pcm.size() / 2, iqTap, decoderPcm.data());
    }
    stream.wfm_stereo_locked.store(mode == RadioMode::WFM && stream.wfm.stereoLocked(), std::memory_order_relaxed);
    {
        std::lock_guard<std::mutex> lock(stream.rds_mutex);
        stream.rds_snapshot = mode == RadioMode::WFM ? stream.wfm.rdsSnapshot() : RdsSnapshot{};
        stream.rds_frequency_hz = static_cast<int64_t>(tuning >> 32) + offsetHz;
    }
    const size_t frames = mode == RadioMode::WFM ? audio_count / 2 : audio_count;
    const int sql = stream.squelch_setting.load(std::memory_order_relaxed);
    const bool enabled = SquelchSetting::enabled(sql);
    const float threshold = static_cast<float>(SquelchSetting::threshold(sql));
    const float signal = stream.channel_signal.load(std::memory_order_relaxed);
    bool open;
    if (loraWidth) {
        // PCM is already zero. Keep the audio clock and squelch indicator running.
        audio_count = frames * 2;
        open = stream.squelch.update(frames, enabled, threshold, signal);
    } else {
        if (mode != RadioMode::WFM) {
            for (size_t i = audio_count; i-- > 0;) pcm[2 * i] = pcm[2 * i + 1] = pcm[i];
            audio_count *= 2;
        }
        if (RadioMode::fm(mode)) {
            const int agcSpeed = stream.agc_speed.load(std::memory_order_relaxed);
            stream.audio_agc.process(pcm.data(), audio_count, audioAgc, 2, agcSpeed);
        }
        open = stream.squelch.process(pcm.data(), audio_count, enabled, threshold, signal, 2);
        const bool hum = stream.hum_filter.load(std::memory_order_relaxed);
        const bool notch = stream.auto_notch.load(std::memory_order_relaxed);
        const int nrMode = stream.nr_mode.load(std::memory_order_relaxed);
        stream.audio_post.process(pcm.data(), audio_count, 2, hum, notch, nrMode);
        if (mode == RadioMode::CW) stream.cw.process(pcm.data(), audio_count);
        const int ctcssRequired = stream.ctcss_squelch_tenths.load(std::memory_order_relaxed);
        if (ctcssRequired != stream.ctcss_gate_tone) {
            stream.ctcss_gate_tone = ctcssRequired;
            stream.tone_gate.reset();
        }
        if (ctcssRequired != 0 && mode == RadioMode::NFM) {
            const bool toneMatch = stream.ctcss.toneTenths() == ctcssRequired;
            stream.tone_gate.process(pcm.data(), audio_count, toneMatch, 2);
            if (!toneMatch) open = false;
        } else if (ctcssRequired != 0) {
            // Tone squelch is only meaningful for NFM.
            stream.tone_gate.reset();
        }
    }
    stream.squelch_open.store(open, std::memory_order_relaxed);
    uint32_t head = stream.audio_head.load(std::memory_order_relaxed);
    const uint32_t tail = stream.audio_tail.load(std::memory_order_acquire);
    const bool hasDecoder = !loraWidth && (RadioMode::productDetector(mode) || mode == RadioMode::NFM);
    const size_t accepted = std::min(audio_count, stream.audio.size() - (head - tail));
    for (size_t sample = 0; sample < accepted; sample += 2) {
        const size_t index = (head + sample) & (stream.audio.size() - 1);
        stream.audio[index] = pcm[sample];
        stream.audio[index + 1] = pcm[sample + 1];
        stream.decoder_audio[index / 2] = hasDecoder ? decoderPcm[sample / 2] : 0;
    }
    if (accepted < audio_count) stream.audio_dropped.fetch_add(audio_count - accepted, std::memory_order_relaxed);
    head += accepted;
    stream.audio_head.store(head, std::memory_order_release);
    stream.audio_produced.fetch_add(frames, std::memory_order_relaxed);
    stream.demod_timing.record(visualNowNs() - demodStarted);
    const bool meterOnly = stream.meter_only.load(std::memory_order_relaxed);
    std::complex<float> displayBias{};
    if (!meterOnly) {
        displayBias = stream.displayDc.update(samples, length, WfmDemodulator::inputSampleRate);
    } else {
        stream.displayDc.reset();
    }
    if (length < spectrumSize * 2) return;

    if (stream.tcp) {
        // The server delivers many USB samples in one TCP burst. Wall-clock
        // gating always selects the beginning of that burst and can miss a
        // retune already present later in the same data. Use the IQ clock:
        // Reduce FFT work when only the signal meter is visible.
        const uint64_t samplesPerFrame = WfmDemodulator::inputSampleRate / (meterOnly ? 10 : 30);
        stream.tcp_spectrum_samples += length / 2;
        if (stream.tcp_spectrum_samples < samplesPerFrame) return;
        stream.tcp_spectrum_samples %= samplesPerFrame;
    } else {
        const uint64_t now = visualNowNs();
        const uint64_t interval = 1000000000ULL / (meterOnly ? 10 : 30);
        if (now < stream.next_spectrum_ns) return;
        stream.next_spectrum_ns = stream.next_spectrum_ns == 0 ? now + interval : stream.next_spectrum_ns + interval;
        if (stream.next_spectrum_ns <= now) stream.next_spectrum_ns = now + interval;
    }
    stream.spectrum_mailbox.submit([&](SpectrumJob& job) {
        const auto* latest = stream.tcp ? samples + length - job.samples.size() : samples;
        std::memcpy(job.samples.data(), latest, job.samples.size());
        job.displayBias = displayBias;
        job.tuning = tuning; job.timestampNs = demodStarted;
        job.session = stream.spectrum_session.load(std::memory_order_relaxed);
        job.bandwidth = bandwidth; job.passbandOffset = passband_offset; job.mode = mode;
    });
    stream.spectrum_submitted.fetch_add(1, std::memory_order_relaxed);
}

void calculate_spectrum(const SpectrumJob& job) {
    const uint64_t fftStarted = visualNowNs();
    const auto* samples = job.samples.data();
    const auto tuning = job.tuning;
    const int offsetHz = static_cast<int32_t>(tuning & 0xffffffffu);
    const int bandwidth = job.bandwidth, passband_offset = job.passbandOffset;
    constexpr int n = spectrumSize;
    constexpr float pi = 3.14159265358979323846f;
    static const auto window = [] {
        std::array<float, n> result{};
        for (int i = 0; i < n; ++i) {
            result[i] = 0.5f - 0.5f * std::cos(2.0f * pi * i / (n - 1));
        }
        return result;
    }();
    static const auto stage_steps = [] {
        std::array<std::complex<float>, fftStages> result{};
        for (int stage = 0; stage < fftStages; ++stage) {
            const float angle = -2.0f * pi / (1 << (stage + 1));
            result[stage] = {std::cos(angle), std::sin(angle)};
        }
        return result;
    }();
    std::array<std::complex<float>, n> values;
    for (int i = 0; i < n; ++i) {
        values[i] = std::complex<float>(
            (static_cast<float>(samples[2 * i]) - 127.5f) / 128.0f,
            (static_cast<float>(samples[2 * i + 1]) - 127.5f) / 128.0f
        ) * window[i];
    }
    for (int i = 1, j = 0; i < n; ++i) {
        int bit = n >> 1;
        for (; j & bit; bit >>= 1) j ^= bit;
        j ^= bit;
        if (i < j) std::swap(values[i], values[j]);
    }
    for (int len = 2, stage = 0; len <= n; len <<= 1, ++stage) {
        const std::complex<float> step = stage_steps[stage];
        for (int base = 0; base < n; base += len) {
            std::complex<float> phase(1.0f, 0.0f);
            for (int j = 0; j < len / 2; ++j) {
                auto even = values[base + j];
                auto odd = values[base + j + len / 2] * phase;
                values[base + j] = even + odd;
                values[base + j + len / 2] = even - odd;
                phase *= step;
            }
        }
    }
    const int center_bin = static_cast<int>(std::lround(n / 2.0 + (offsetHz + passband_offset) * static_cast<double>(n) / WfmDemodulator::inputSampleRate));
    const int half_bins = halfChannelBins(bandwidth);
    const int first = std::max(0, center_bin - half_bins);
    const int last = std::min(n - 1, center_bin + half_bins);
    const bool meterOnly = stream.meter_only.load(std::memory_order_relaxed);
    const auto power = [&](int i) { return std::norm(values[(i + n / 2) % n]) / (n * n); };
    const auto db = [](float value) { return 10.0f * std::log10(value + 1.0e-18f); };
    std::array<float, n> frame;
    float signal = -180.f;
    if (meterOnly) {
        float peak = 0.f;
        for (int i = first; i <= last; ++i) peak = std::max(peak, power(i));
        signal = db(peak);
    } else {
        for (int i = 0; i < n; ++i) frame[i] = db(power(i));
        for (int i = first; i <= last; ++i) signal = std::max(signal, frame[i]);
    }
    // The meter and squelch above use the original spectrum, even at zero beat.
    if (!meterOnly && job.displayBias != std::complex<float>{}) {
        for (int k = -1; k <= 1; ++k) {
            const auto corrected = values[(k + n) % n] - SpectrumDc::contribution(job.displayBias, k, n);
            frame[n / 2 + k] = db(std::norm(corrected) / (n * n));
        }
    }
    stream.fft_timing.record(visualNowNs() - fftStarted);
    if (!stream.spectrum_running.load(std::memory_order_acquire)) return;
    const int loraWidth = job.mode == RadioMode::NFM ? stream.lora.bandwidth() : 0;
    const int effectiveWidth = loraWidth ? loraWidth : channelBandwidth(job.mode, job.mode == RadioMode::NFM && stream.dmr.enabled());
    const auto current = stream.tuning.load();
    if (current.packed() == tuning && current.mode == job.mode && effectiveWidth == bandwidth)
        stream.channel_signal.store(signal, std::memory_order_relaxed);
    if (meterOnly) return;
    std::lock_guard<std::mutex> lock(stream.spectrum_mutex);
    stream.spectrum = frame;
    stream.spectrum_center_hz = static_cast<int64_t>(tuning >> 32);
    stream.spectrum_timestamp_ns = job.timestampNs;
    stream.spectrum_frame_session = job.session;
    stream.spectrum_generation.fetch_add(1, std::memory_order_relaxed);
}

void initialize_processing(const TuningPlan& plan) {
    stream.bytes = 0;
    stream.blocks = 0;
    stream.last_error = 0;
    {
        std::lock_guard<std::mutex> spectrumLock(stream.spectrum_mutex);
        stream.spectrum_generation = 0; stream.spectrum_timestamp_ns = 0; stream.spectrum_frame_session = 0;
    }
    stream.spectrum_session.fetch_add(1);
    stream.spectrum_submitted = 0; stream.next_spectrum_ns = 0; stream.tcp_spectrum_samples = 0;
    stream.displayDc.reset();
    stream.spectrum_mailbox.reset();
    stream.demod_timing.reset(); stream.fft_timing.reset(); stream.jni_timing.reset();
    stream.tuning.store(plan, std::memory_order_release);
    stream.hardware_tunes = 1;
    stream.digital_tunes = 0;
    stream.wfm.reset();
    stream.active_tuning = plan.packed();
    stream.active_gain_revision = stream.rf_gain_controller.revision();
    {
        std::lock_guard<std::mutex> lock(stream.rds_mutex);
        stream.rds_snapshot = {};
        stream.rds_frequency_hz = 0;
    }
    stream.am.reset();
    stream.nfm.reset();
    stream.ssb.reset();
    stream.audio_agc.reset();
    stream.audio_post.reset();
    stream.iq_correct.reset();
    stream.iq_correction_active = stream.iq_correction.load(std::memory_order_relaxed);
    stream.ctcss.reset();
    stream.cw.reset();
    stream.tone_gate.reset();
    stream.ctcss_gate_tone = stream.ctcss_squelch_tenths.load(std::memory_order_relaxed);
    stream.noise_blanker_proc.reset();
    stream.noise_blanker_active = stream.noise_blanker.load(std::memory_order_relaxed);
    stream.subtone_tenths = 0;
    stream.subtone_dcs = false;
    stream.squelch.reset();
    stream.channel_signal = -180.f;
    stream.squelch_open = false;
    stream.active_demodulation = plan.mode;
    stream.audio_head = 0;
    stream.audio_tail = 0;
    stream.audio_produced = 0;
    stream.audio_dropped = 0;
    stream.audio_trimmed = 0;
    resetIqRing();
    stream.running = 1;
    stream.spectrum_running = true;
    stream.spectrum_worker = std::thread([] {
        SpectrumJob job;
        while (stream.spectrum_mailbox.take(job)) calculate_spectrum(job);
    });
}
}

// ---------------------------------------------------------------------------
// Linux C API (no JNI). Generated from the Android bridge core above.
// ---------------------------------------------------------------------------
#include <fcntl.h>
#include <sys/types.h>
#include <sys/socket.h>
#include <netinet/in.h>

static int applyTuningPlan(const TuningPlan& plan) {
    if (plan.hardwareRetune) {
        const int result = stream.tcp ? rtl_tcp_command(stream.fd, 0x01, static_cast<uint32_t>(plan.centerHz))
            : rtlsdr_set_center_freq(stream.device, static_cast<uint32_t>(plan.centerHz));
        if (result != 0) return result;
        stream.hardware_tunes.fetch_add(1, std::memory_order_relaxed);
    } else if (plan.offsetHz != stream.tuning.load().offsetHz) {
        stream.digital_tunes.fetch_add(1, std::memory_order_relaxed);
    }
    stream.tuning.store(plan, std::memory_order_release);
    return 0;
}

extern "C" {

const char* radiola_version(void) { return "0.8.0-linux"; }

int radiola_start_usb(int device_index, long long frequency_hz) {
    std::lock_guard<std::mutex> lock(stream_mutex);
    if (stream.device || stream.fd >= 0 || usb_server.opened()) return -100;
    rtlsdr_dev_t* device = nullptr;
    int result = rtlsdr_open(&device, device_index);
    if (result != 0) return result;
    stream.device = device;
    stream.tcp = false;
    const auto plan = TuningPlan::forFrequency(frequency_hz, 0, stream.tuning.load().mode);
    if (result == 0) result = rtlsdr_set_sample_rate(stream.device, WfmDemodulator::inputSampleRate);
    if (result == 0) result = rtlsdr_set_center_freq(stream.device, static_cast<uint32_t>(plan.centerHz));
    if (result == 0) result = rtlsdr_set_agc_mode(stream.device, 0);
    stream.rf_gain_controller.reset();
    if (result == 0) result = apply_rf_gain();
    if (result == 0) result = rtlsdr_set_bias_tee(stream.device, stream.bias_t ? 1 : 0);
    if (result == 0) result = rtlsdr_reset_buffer(stream.device);
    if (result != 0) {
        if (stream.device) rtlsdr_close(stream.device);
        stream.device = nullptr;
        return result;
    }
    stream.fd = open("/dev/null", O_RDONLY);
    initialize_processing(plan);
    stream.worker = std::thread([] {
        int r = rtlsdr_read_async(stream.device, on_iq, nullptr, 8, 32768);
        stream.last_error = r;
        stream.running = 0;
        stream.spectrum_running = false;
        stream.spectrum_mailbox.stop();
    });
    return 0;
}

int radiola_start_tcp_fd(int fd, long long frequency_hz, int tuner, int gains) {
    std::lock_guard<std::mutex> lock(stream_mutex);
    if (stream.device || stream.fd >= 0 || usb_server.opened()) return -100;
    if (fd < 0) return -101;
    stream.fd = dup(fd);
    if (stream.fd < 0) return -101;
    stream.tcp = true;
    stream.tcp_tuner = tuner;
    stream.tcp_gain_count = gains;
    const auto plan = TuningPlan::forFrequency(frequency_hz, 0, stream.tuning.load().mode);
    int result = rtl_tcp_command(stream.fd, 0x02, WfmDemodulator::inputSampleRate);
    if (!result) result = rtl_tcp_command(stream.fd, 0x01, static_cast<uint32_t>(plan.centerHz));
    if (!result) result = rtl_tcp_command(stream.fd, 0x08, 0);
    stream.rf_gain_controller.reset();
    if (!result) result = apply_rf_gain();
    if (!result) result = rtl_tcp_command(stream.fd, 0x0e, stream.bias_t ? 1 : 0);
    if (result) { close(stream.fd); stream.fd = -1; stream.tcp = false; return result; }
    initialize_processing(plan);
    stream.worker = std::thread([] {
        stream.tcp_metrics.reset();
        const int result = read_rtl_tcp(stream.fd, stream.running, stream.tcp_metrics,
            [](unsigned char* samples, size_t size) { on_iq(samples, static_cast<uint32_t>(size), nullptr); });
        stream.last_error = result;
        stream.running = 0;
        stream.spectrum_running = false;
        stream.spectrum_mailbox.stop();
    });
    return 0;
}

void radiola_cancel_tcp_stream(void) {
    std::lock_guard<std::mutex> lock(stream_mutex);
    if (!stream.tcp || stream.fd < 0) return;
    if (stream.running.load()) rtl_tcp_command(stream.fd, 0x0e, 0);
    stream.running = 0;
    shutdown(stream.fd, SHUT_RDWR);
}

int radiola_set_frequency(long long frequency_hz) {
    std::lock_guard<std::mutex> lock(stream_mutex);
    if (!stream.device && !stream.tcp) return -1;
    const auto old = stream.tuning.load();
    return applyTuningPlan(TuningPlan::forFrequency(frequency_hz, old.centerHz, old.mode));
}

int radiola_set_demodulation(int mode) {
    if (!RadioMode::valid(mode)) return -1;
    std::lock_guard<std::mutex> lock(stream_mutex);
    const auto old = stream.tuning.load();
    if (!stream.device && !stream.tcp) {
        stream.tuning.store({0, 0, static_cast<uint8_t>(mode), false});
        return 0;
    }
    return applyTuningPlan(TuningPlan::forFrequency(old.frequencyHz(), old.centerHz, mode));
}

int radiola_visible_span_hz(int mode) {
    return WfmDemodulator::inputSampleRate - 2 * TuningPlan::shiftHz(mode);
}

void radiola_set_bandwidth(int mode, int hz) {
    if (!RadioMode::valid(mode)) return;
    const auto& profile = DspProfiles::modes[mode];
    stream.bandwidths[mode].store(hz == 0 ? 0 : std::clamp(hz, profile.minBandwidthHz, profile.maxBandwidthHz),
        std::memory_order_release);
}

int radiola_set_gain_controls(int rf_agc, int gain, int audio_agc, int bias_t) {
    std::lock_guard<std::mutex> lock(stream_mutex);
    stream.rf_agc = rf_agc != 0;
    stream.gain_tenths_db = std::clamp(gain, -100, 600);
    stream.audio_agc_enabled = audio_agc != 0;
    if (stream.bias_t != (bias_t != 0)) {
        if (stream.device || stream.tcp) {
            const int result = stream.tcp ? rtl_tcp_command(stream.fd, 0x0e, bias_t ? 1 : 0)
                : rtlsdr_set_bias_tee(stream.device, bias_t ? 1 : 0);
            if (result != 0) return result;
        }
        stream.bias_t = bias_t != 0;
    }
    return apply_rf_gain();
}

int radiola_get_tuner_gains(int* output, int max_count) {
    std::lock_guard<std::mutex> lock(stream_mutex);
    if (!output || max_count <= 0) return 0;
    if (stream.tcp && (stream.tcp_tuner == 5 || stream.tcp_tuner == 6) && stream.tcp_gain_count == 29) {
        constexpr int supported[] = {0,9,14,27,37,77,87,125,144,157,166,197,207,229,254,280,297,328,338,364,372,386,402,421,434,439,445,480,496};
        int count = std::min(max_count, 29);
        std::copy_n(supported, count, output);
        return count;
    }
    std::array<int, 64> gains{};
    const int count = stream.device ? rtlsdr_get_tuner_gains(stream.device, nullptr) : 0;
    if (count <= 0 || count > static_cast<int>(gains.size())) return 0;
    rtlsdr_get_tuner_gains(stream.device, gains.data());
    const int copied = std::min(count, max_count);
    std::copy_n(gains.data(), copied, output);
    return copied;
}

int radiola_read_audio(int16_t* output, int max_samples) {
    if (!output || max_samples <= 0) return 0;
    const uint32_t tail = stream.audio_tail.load(std::memory_order_relaxed);
    const uint32_t head = stream.audio_head.load(std::memory_order_acquire);
    if (audioQueueOverdue(head, tail)) {
        stream.audio_tail.store(head, std::memory_order_release);
        stream.audio_trimmed.fetch_add(head - tail, std::memory_order_relaxed);
        return 0;
    }
    const uint32_t available = head - tail;
    const uint32_t count = std::min<uint32_t>(available, static_cast<uint32_t>(max_samples)) & ~1u;
    if (count) {
        const size_t index = tail & (stream.audio.size() - 1);
        const size_t first = std::min<size_t>(count, stream.audio.size() - index);
        std::memcpy(output, stream.audio.data() + index, first * sizeof(int16_t));
        if (count > first) std::memcpy(output + first, stream.audio.data(), (count - first) * sizeof(int16_t));
        stream.audio_tail.store(tail + count, std::memory_order_release);
    }
    return static_cast<int>(count);
}

int radiola_read_audio_with_decoder(int16_t* output, int16_t* decoder, int max_stereo_samples) {
    if (!output || max_stereo_samples <= 0) return 0;
    const uint32_t tail = stream.audio_tail.load(std::memory_order_relaxed);
    const uint32_t head = stream.audio_head.load(std::memory_order_acquire);
    if (audioQueueOverdue(head, tail)) {
        stream.audio_tail.store(head, std::memory_order_release);
        stream.audio_trimmed.fetch_add(head - tail, std::memory_order_relaxed);
        return 0;
    }
    const uint32_t available = head - tail;
    const uint32_t count = std::min<uint32_t>(available, static_cast<uint32_t>(max_stereo_samples)) & ~1u;
    if (count) {
        const size_t index = tail & (stream.audio.size() - 1);
        const size_t first = std::min<size_t>(count, stream.audio.size() - index);
        std::memcpy(output, stream.audio.data() + index, first * sizeof(int16_t));
        if (count > first) std::memcpy(output + first, stream.audio.data(), (count - first) * sizeof(int16_t));
        if (decoder) {
            std::memcpy(decoder, stream.decoder_audio.data() + index / 2, (first / 2) * sizeof(int16_t));
            if (count > first) std::memcpy(decoder + first / 2, stream.decoder_audio.data(), ((count - first) / 2) * sizeof(int16_t));
        }
        stream.audio_tail.store(tail + count, std::memory_order_release);
    }
    return static_cast<int>(count);
}

void radiola_discard_audio(void) {
    const uint32_t head = stream.audio_head.load(std::memory_order_acquire);
    stream.audio_tail.store(head, std::memory_order_release);
}

int radiola_get_spectrum(float* bins, int max_bins, long long* center_hz, unsigned long long* generation,
                         unsigned long long* timestamp_ns, unsigned long long* session, int* sample_rate) {
    if (!bins || max_bins < spectrumSize) return -1;
    std::lock_guard<std::mutex> lock(stream.spectrum_mutex);
    std::memcpy(bins, stream.spectrum.data(), spectrumSize * sizeof(float));
    if (center_hz) *center_hz = stream.spectrum_center_hz;
    if (generation) *generation = stream.spectrum_generation.load(std::memory_order_relaxed);
    if (timestamp_ns) *timestamp_ns = stream.spectrum_timestamp_ns;
    if (session) *session = stream.spectrum_frame_session;
    if (sample_rate) *sample_rate = WfmDemodulator::inputSampleRate;
    return 0;
}

unsigned long long radiola_spectrum_generation(void) {
    return stream.spectrum_generation.load(std::memory_order_relaxed);
}

int radiola_get_rds(unsigned short* pi, int* pty, int* flags, char* ps, int ps_len,
                    char* text, int text_len, long long* frequency_hz, long long* age_ms, long long* groups) {
    RdsSnapshot snapshot;
    int64_t frequency;
    {
        std::lock_guard<std::mutex> lock(stream.rds_mutex);
        snapshot = stream.rds_snapshot;
        frequency = stream.rds_frequency_hz;
    }
    if (pi) *pi = snapshot.pi;
    if (pty) *pty = snapshot.pty;
    if (flags) *flags = (snapshot.psReady ? 1 : 0) | (snapshot.textReady ? 2 : 0) |
        (snapshot.tp ? 4 : 0) | (snapshot.ta ? 8 : 0);
    if (ps && ps_len > 0) {
        const int n = std::min<int>(ps_len - 1, 8);
        std::memcpy(ps, snapshot.ps.data(), n);
        ps[n] = 0;
    }
    if (text && text_len > 0) {
        const int n = std::min<int>(text_len - 1, 64);
        std::memcpy(text, snapshot.text.data(), n);
        text[n] = 0;
    }
    if (frequency_hz) *frequency_hz = frequency;
    if (age_ms) *age_ms = snapshot.ageMs;
    if (groups) *groups = static_cast<long long>(snapshot.groups);
    return 0;
}

void radiola_stop_stream(void) {
    std::lock_guard<std::mutex> lock(stream_mutex);
    if (!stream.device && !stream.tcp && stream.fd < 0) return;
    if (stream.tcp) {
        stream.running = 0;
        shutdown(stream.fd, SHUT_RDWR);
    }
    for (int attempt = 0; !stream.tcp && stream.device && attempt < 100 && stream.running.load(); ++attempt) {
        rtlsdr_cancel_async(stream.device);
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    if (stream.worker.joinable()) stream.worker.join();
    stream.spectrum_running = false;
    stream.spectrum_mailbox.stop();
    if (stream.spectrum_worker.joinable()) stream.spectrum_worker.join();
    if (stream.device) {
        rtlsdr_set_bias_tee(stream.device, 0);
        rtlsdr_close(stream.device);
    }
    stream.device = nullptr;
    stream.rf_gain_controller.reset();
    if (stream.fd >= 0) close(stream.fd);
    stream.fd = -1;
    stream.tcp = false;
    stream.running = 0;
    resetIqRing();
}

int radiola_get_stream_stats(long long* out12) {
    if (!out12) return -1;
    const auto plan = stream.tuning.load();
    const long long values[] = {
        static_cast<long long>(stream.bytes.load()),
        static_cast<long long>(stream.blocks.load()),
        static_cast<long long>(stream.running.load()),
        static_cast<long long>(stream.last_error.load()),
        static_cast<long long>(stream.audio_produced.load()),
        static_cast<long long>(stream.audio_dropped.load()),
        plan.centerHz,
        plan.offsetHz,
        static_cast<long long>(stream.hardware_tunes.load()),
        static_cast<long long>(stream.digital_tunes.load()),
        static_cast<long long>(stream.audio_trimmed.load()),
        static_cast<long long>(std::min<uint32_t>(stream.audio_head.load() - stream.audio_tail.load(), stream.audio.size()) / 2)
    };
    std::copy_n(values, 12, out12);
    return 0;
}

int radiola_get_tcp_stats(long long* out10) {
    if (!out10) return -1;
    auto& m = stream.tcp_metrics;
    const long long values[] = {static_cast<long long>(m.bytes.load()), static_cast<long long>(m.reads.load()),
        static_cast<long long>(m.blocks.load()), static_cast<long long>(m.started.load()), static_cast<long long>(m.lastBlock.load()),
        static_cast<long long>(m.maxGap.load()), static_cast<long long>(m.gaps20.load()), static_cast<long long>(m.gaps50.load()),
        static_cast<long long>(m.maxQueued.load()), static_cast<long long>(m.queued.load())};
    std::copy_n(values, 10, out10);
    return 0;
}

int radiola_get_visual_stats(long long* out11) {
    if (!out11) return -1;
    VisualTiming* stages[] = {&stream.demod_timing, &stream.fft_timing, &stream.jni_timing};
    for (int i = 0; i < 3; ++i) {
        out11[3*i] = stages[i]->total.load();
        out11[3*i+1] = stages[i]->count.load();
        out11[3*i+2] = stages[i]->maximum.load();
    }
    out11[9] = stream.spectrum_submitted.load();
    out11[10] = stream.spectrum_mailbox.replaced();
    return 0;
}

void radiola_set_audio_post(int hum_filter, int auto_notch) {
    stream.hum_filter.store(hum_filter != 0, std::memory_order_relaxed);
    stream.auto_notch.store(auto_notch != 0, std::memory_order_relaxed);
}

void radiola_set_audio_nr(int mode) {
    stream.nr_mode.store(std::clamp(mode, 0, 3), std::memory_order_relaxed);
}

void radiola_set_iq_correction(int enabled) {
    stream.iq_correction.store(enabled != 0, std::memory_order_relaxed);
}

void radiola_set_noise_blanker(int enabled) {
    stream.noise_blanker.store(enabled != 0, std::memory_order_relaxed);
}

void radiola_set_wfm_options(int deemphasis_us, int dc_removal) {
    stream.wfm_deemphasis_us.store(std::clamp(deemphasis_us, 0, 1000), std::memory_order_relaxed);
    stream.wfm_dc_removal.store(dc_removal != 0, std::memory_order_relaxed);
}

void radiola_set_audio_agc_speed(int speed) {
    stream.agc_speed.store(std::clamp(speed, 0, 2), std::memory_order_relaxed);
}

void radiola_set_ctcss_squelch(int tenths) {
    stream.ctcss_squelch_tenths.store(std::clamp(tenths, 0, 3000), std::memory_order_relaxed);
}

void radiola_set_squelch(int enabled, float threshold) {
    const int db = static_cast<int>(std::lround(std::clamp(threshold, -90.f, 34.f)));
    stream.squelch_setting.store(SquelchSetting::encode(enabled != 0, db), std::memory_order_relaxed);
}
int radiola_squelch_open(void) { return stream.squelch_open.load(std::memory_order_relaxed) ? 1 : 0; }
void radiola_set_wfm_stereo(int enabled) { stream.wfm_stereo_enabled.store(enabled != 0, std::memory_order_relaxed); }
int radiola_wfm_stereo_locked(void) { return stream.wfm_stereo_locked.load(std::memory_order_relaxed) ? 1 : 0; }

int radiola_cw_text(char* output, int max_len, int* wpm, int* chars) {
    return stream.cw.snapshot(output, max_len, wpm, chars);
}

void radiola_cw_process_pcm(const uint8_t* data, int length) {
    if (!data || length < 2) return;
    static thread_local int16_t buffer[4096];
    int offset = 0;
    while (offset + 1 < length) {
        int chunk = std::min(length - offset, static_cast<int>(sizeof(buffer)));
        chunk &= ~1;
        std::memcpy(buffer, data + offset, static_cast<size_t>(chunk));
        stream.cw.process(buffer, static_cast<size_t>(chunk / 2));
        offset += chunk;
    }
}

void radiola_cw_reset(void) {
    stream.cw.reset();
}

void radiola_cw_set_tone(float hz) {
    stream.cw.setToneHz(hz);
}

int radiola_subtone(int* ctcss_tenths, int* dcs) {
    const int tone = stream.subtone_tenths.load(std::memory_order_relaxed);
    const int dcsLocked = stream.subtone_dcs.load(std::memory_order_relaxed) ? 1 : 0;
    if (ctcss_tenths) *ctcss_tenths = tone;
    if (dcs) *dcs = dcsLocked;
    return (tone != 0 || dcsLocked != 0) ? 1 : 0;
}
float radiola_channel_signal(void) { return stream.channel_signal.load(std::memory_order_relaxed); }
void radiola_set_meter_only(int value) { stream.meter_only.store(value != 0, std::memory_order_relaxed); }

void radiola_select_lora(int sf, int bandwidth, int sync) {
    stream.lora.select(sf, bandwidth, sync);
}

int radiola_lora_packet(long long hz, int known, int* out_sf, int* out_bw, int* out_sync, int* out_cr,
                        long long* out_time_ms, unsigned char* out_data, int max_data) {
    const auto tuning = stream.tuning.load().packed();
    if (static_cast<int64_t>(tuning >> 32) != hz) return 0;
    lora::Packet packet;
    int64_t timeMs = 0;
    const auto count = stream.lora.read(stream.spectrum_session.load(), tuning, known, packet, timeMs);
    if (!count) return 0;
    if (out_sf) *out_sf = packet.sf;
    if (out_bw) *out_bw = packet.bandwidth;
    if (out_sync) *out_sync = packet.sync;
    if (out_cr) *out_cr = packet.cr;
    if (out_time_ms) *out_time_ms = timeMs;
    if (out_data && max_data > 0) {
        const int n = std::min<int>(max_data, packet.size);
        std::memcpy(out_data, packet.bytes.data(), n);
    }
    return static_cast<int>(count);
}

void radiola_enable_dmr(int enabled) { stream.dmr.enable(enabled != 0); }
void radiola_select_dmr_slot(int slot) { stream.dmr.selectSlot(slot); }
void radiola_clear_dmr_history(void) { stream.dmr.clearHistory(); }

int radiola_audio_rate(void) { return DspProfiles::audioRate; }

void radiola_set_iq_tap(int enabled) {
    stream.iq_tap_enabled.store(enabled != 0, std::memory_order_relaxed);
    std::lock_guard<std::mutex> lock(stream.iq_mutex);
    stream.iq_tail.store(stream.iq_head.load(std::memory_order_relaxed), std::memory_order_relaxed);
}

int radiola_read_iq(unsigned char* output, int max_bytes) {
    if (!output || max_bytes <= 0) return 0;
    std::lock_guard<std::mutex> lock(stream.iq_mutex);
    const uint32_t head = stream.iq_head.load(std::memory_order_relaxed);
    const uint32_t tail = stream.iq_tail.load(std::memory_order_relaxed);
    const uint32_t count = std::min<uint32_t>(head - tail, static_cast<uint32_t>(max_bytes)) & ~1u;
    if (!count) return 0;
    const size_t index = tail & (StreamState::iqCapacity - 1);
    const size_t first = std::min<size_t>(count, StreamState::iqCapacity - index);
    std::memcpy(output, stream.iq.data() + index, first);
    if (count > first) std::memcpy(output + first, stream.iq.data(), count - first);
    stream.iq_tail.store(tail + count, std::memory_order_relaxed);
    return static_cast<int>(count);
}

void radiola_discard_iq(void) {
    std::lock_guard<std::mutex> lock(stream.iq_mutex);
    stream.iq_tail.store(stream.iq_head.load(std::memory_order_relaxed), std::memory_order_relaxed);
}

int radiola_iq_info(long long* sample_rate, long long* center_hz, unsigned long long* generation,
                    long long* dropped, long long* queued) {
    const auto plan = stream.tuning.load(std::memory_order_relaxed);
    const bool running = stream.running.load(std::memory_order_relaxed) != 0;
    if (sample_rate) *sample_rate = WfmDemodulator::inputSampleRate;
    if (center_hz) *center_hz = running ? static_cast<long long>(plan.centerHz) : 0LL;
    if (generation) *generation = stream.iq_generation.load(std::memory_order_relaxed);
    if (dropped) *dropped = static_cast<long long>(stream.iq_dropped.load(std::memory_order_relaxed));
    if (queued) {
        std::lock_guard<std::mutex> lock(stream.iq_mutex);
        *queued = static_cast<long long>(stream.iq_head.load(std::memory_order_relaxed)
            - stream.iq_tail.load(std::memory_order_relaxed));
    }
    return running ? 1 : 0;
}

} // extern "C"
