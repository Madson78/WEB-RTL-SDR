#include "latest_frame_mailbox.h"
#include <cstring>
#include "visual_timings.h"
#include "audio_queue_policy.h"
#include <jni.h>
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
    VisualTiming demod_timing, fft_timing, jni_timing;
};

StreamState stream;
std::mutex stream_mutex;
RtlTcpUsbCapture usb_server;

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
    const auto plan = stream.tuning.load(std::memory_order_acquire);
    const int mode = plan.mode;
    const uint64_t tuning = plan.packed();
    const int offsetHz = plan.offsetHz;
    const bool retuned = tuning != stream.active_tuning;
    if (retuned || mode != stream.active_demodulation) {
        stream.wfm.resetRds();
        stream.active_tuning = tuning;
    }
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
        audio_count = stream.wfm.process(samples, length, pcm.data(), pcm.size(), iqTap);
    } else if (mode == RadioMode::NFM) {
        stream.nfm.setBandwidth(bandwidth);
        stream.nfm.setFrequencyOffset(offsetHz);
        audio_count = stream.nfm.process(samples, length, pcm.data(), pcm.size() / 2, iqTap,
                                         dmrActive ? discriminator.data() : nullptr);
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
        if (RadioMode::fm(mode)) stream.audio_agc.process(pcm.data(), audio_count, audioAgc, 2);
        open = stream.squelch.process(pcm.data(), audio_count, enabled, threshold, signal, 2);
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
    stream.squelch.reset();
    stream.channel_signal = -180.f;
    stream.squelch_open = false;
    stream.active_demodulation = plan.mode;
    stream.audio_head = 0;
    stream.audio_tail = 0;
    stream.audio_produced = 0;
    stream.audio_dropped = 0;
    stream.audio_trimmed = 0;
    stream.running = 1;
    stream.spectrum_running = true;
    stream.spectrum_worker = std::thread([] {
        SpectrumJob job;
        while (stream.spectrum_mailbox.take(job)) calculate_spectrum(job);
    });
}
}

extern "C" JNIEXPORT jint JNICALL
Java_com_example_sdr_NativeSdr_startStream(JNIEnv *, jobject, jint fd, jlong frequency_hz) {
    std::lock_guard<std::mutex> lock(stream_mutex);
    if (stream.fd >= 0 || usb_server.opened()) return -100;
    stream.tcp = false;
    stream.fd = dup(fd);
    if (stream.fd < 0) return -101;
    int result = rtlsdr_open_fd(&stream.device, stream.fd);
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
        close(stream.fd);
        stream.fd = -1;
        return result;
    }
    initialize_processing(plan);
    stream.worker = std::thread([] {
        int result = rtlsdr_read_async(stream.device, on_iq, nullptr, 8, 32768);
        stream.last_error = result;
        stream.running = 0;
        stream.spectrum_running = false;
        stream.spectrum_mailbox.stop();
    });
    return 0;
}

extern "C" JNIEXPORT jint JNICALL
Java_com_example_sdr_NativeSdr_startTcpStream(JNIEnv *, jobject, jint fd, jlong frequency_hz, jint tuner, jint gains) {
    std::lock_guard<std::mutex> lock(stream_mutex);
    if (stream.fd >= 0 || usb_server.opened()) return -100;
    stream.fd = dup(fd);
    if (stream.fd < 0) return -101;
    stream.tcp = true; stream.tcp_tuner = tuner; stream.tcp_gain_count = gains;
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
        stream.last_error = result; stream.running = 0;
        stream.spectrum_running = false; stream.spectrum_mailbox.stop();
    });
    return 0;
}

extern "C" JNIEXPORT void JNICALL
Java_com_example_sdr_NativeSdr_cancelTcpStream(JNIEnv *, jobject) {
    std::lock_guard<std::mutex> lock(stream_mutex);
    if (!stream.tcp || stream.fd < 0) return;
    if (stream.running.load()) rtl_tcp_command(stream.fd, 0x0e, 0);
    stream.running = 0;
    shutdown(stream.fd, SHUT_RDWR);
}

// Called under stream_mutex on the hardware worker. Never use the RTL driver
// offset-tuning command here: the Blog driver maps it to Bias-T on R82xx.
static int applyTuning(const TuningPlan& plan) {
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

extern "C" JNIEXPORT jint JNICALL
Java_com_example_sdr_NativeSdr_setFrequency(JNIEnv *, jobject, jlong frequency_hz) {
    std::lock_guard<std::mutex> lock(stream_mutex);
    if (!stream.device && !stream.tcp) return -1;
    const auto old = stream.tuning.load();
    return applyTuning(TuningPlan::forFrequency(frequency_hz, old.centerHz, old.mode));
}

extern "C" JNIEXPORT jint JNICALL
Java_com_example_sdr_NativeSdr_setDemodulation(JNIEnv *, jobject, jint mode) {
    if (!RadioMode::valid(mode)) return -1;
    std::lock_guard<std::mutex> lock(stream_mutex);
    const auto old = stream.tuning.load();
    if (!stream.device && !stream.tcp) {
        stream.tuning.store({0, 0, static_cast<uint8_t>(mode), false});
        return 0;
    }
    return applyTuning(TuningPlan::forFrequency(old.frequencyHz(), old.centerHz, mode));
}

extern "C" JNIEXPORT jint JNICALL
Java_com_example_sdr_NativeSdr_visibleSpanHz(JNIEnv *, jobject, jint mode) {
    return WfmDemodulator::inputSampleRate - 2 * TuningPlan::shiftHz(mode);
}

extern "C" JNIEXPORT void JNICALL
Java_com_example_sdr_NativeSdr_setBandwidth(JNIEnv *, jobject, jint mode, jint hz) {
    if (!RadioMode::valid(mode)) return;
    const auto& profile = DspProfiles::modes[mode];
    stream.bandwidths[mode].store(hz == 0 ? 0 : std::clamp(static_cast<int>(hz), profile.minBandwidthHz, profile.maxBandwidthHz), std::memory_order_release);
}

extern "C" JNIEXPORT jint JNICALL
Java_com_example_sdr_NativeSdr_setGainControls(JNIEnv *, jobject, jboolean rf_agc, jint gain, jboolean audio_agc, jboolean bias_t) {
    std::lock_guard<std::mutex> lock(stream_mutex);
    stream.rf_agc = rf_agc;
    stream.gain_tenths_db = std::clamp(static_cast<int>(gain), -100, 600);
    stream.audio_agc_enabled = audio_agc;
    if (stream.bias_t != static_cast<bool>(bias_t)) {
        if (stream.device || stream.tcp) {
            const int result = stream.tcp ? rtl_tcp_command(stream.fd, 0x0e, bias_t ? 1 : 0)
                : rtlsdr_set_bias_tee(stream.device, bias_t ? 1 : 0);
            if (result != 0) return result;
        }
        stream.bias_t = bias_t;
    }
    return apply_rf_gain();
}

extern "C" JNIEXPORT jintArray JNICALL
Java_com_example_sdr_NativeSdr_tunerGains(JNIEnv *env, jobject) {
    std::lock_guard<std::mutex> lock(stream_mutex);
    std::array<int, 64> gains{};
    if (stream.tcp && (stream.tcp_tuner == 5 || stream.tcp_tuner == 6) && stream.tcp_gain_count == 29) {
        constexpr jint supported[] = {0,9,14,27,37,77,87,125,144,157,166,197,207,229,254,280,297,328,338,364,372,386,402,421,434,439,445,480,496};
        jintArray result = env->NewIntArray(29);
        if (result) env->SetIntArrayRegion(result, 0, 29, supported);
        return result;
    }
    const int count = stream.device ? rtlsdr_get_tuner_gains(stream.device, nullptr) : 0;
    if (count <= 0 || count > static_cast<int>(gains.size())) return env->NewIntArray(0);
    rtlsdr_get_tuner_gains(stream.device, gains.data());
    jintArray result = env->NewIntArray(count);
    if (result) env->SetIntArrayRegion(result, 0, count, gains.data());
    return result;
}

extern "C" JNIEXPORT jint JNICALL
Java_com_example_sdr_NativeSdr_readAudio(JNIEnv *env, jobject, jshortArray output, jshortArray decoder) {
    if (!output) return 0;
    const uint32_t tail = stream.audio_tail.load(std::memory_order_relaxed);
    const uint32_t head = stream.audio_head.load(std::memory_order_acquire);
    if (audioQueueOverdue(head, tail)) {
        stream.audio_tail.store(head, std::memory_order_release);
        stream.audio_trimmed.fetch_add(head - tail, std::memory_order_relaxed);
        return 0;
    }
    const uint32_t available = head - tail;
    const uint32_t requested = static_cast<uint32_t>(env->GetArrayLength(output));
    const uint32_t capacity = decoder ? std::min(requested, 2u * env->GetArrayLength(decoder)) : requested;
    const uint32_t count = std::min(available, capacity) & ~1u;
    if (count) {
        // Both arrays wrap at the same frame. The producer cannot overwrite
        // either slice until both copies complete and we release the tail.
        const size_t index = tail & (stream.audio.size() - 1);
        const size_t first = std::min<size_t>(count, stream.audio.size() - index);
        env->SetShortArrayRegion(output, 0, first, stream.audio.data() + index);
        if (count > first) env->SetShortArrayRegion(output, first, count - first, stream.audio.data());
        if (decoder) {
            env->SetShortArrayRegion(decoder, 0, first / 2, stream.decoder_audio.data() + index / 2);
            if (count > first) env->SetShortArrayRegion(decoder, first / 2, (count - first) / 2, stream.decoder_audio.data());
        }
        stream.audio_tail.store(tail + count, std::memory_order_release);
    }
    return static_cast<jint>(count);
}

extern "C" JNIEXPORT void JNICALL
Java_com_example_sdr_NativeSdr_enableChannelIq(JNIEnv *, jobject, jboolean enabled) {
    stream.channel_iq.enable(enabled);
}

extern "C" JNIEXPORT jboolean JNICALL
Java_com_example_sdr_NativeSdr_readChannelIq(JNIEnv *env, jobject, jbyteArray output, jlongArray info) {
    constexpr auto bytes = static_cast<jsize>(ChannelIqTap::pairsPerBlock * 2 * sizeof(int16_t));
    if (!output || !info || env->GetArrayLength(output) != bytes || env->GetArrayLength(info) < 7) {
        return JNI_FALSE;
    }
    ChannelIqTap::Block block;
    if (!stream.channel_iq.read(block)) return JNI_FALSE;
    const jlong metadata[] = {DspProfiles::channelRate, block.frequencyHz, static_cast<jlong>(block.epoch),
        static_cast<jlong>(block.index), static_cast<jlong>(block.timestampNs),
        block.bandwidthHz, block.passbandOffsetHz};
    env->SetByteArrayRegion(output, 0, bytes, reinterpret_cast<const jbyte*>(block.samples.data()));
    env->SetLongArrayRegion(info, 0, 7, metadata);
    return JNI_TRUE;
}

// Called only by the audio consumer thread; drop samples from the previous tuning.
extern "C" JNIEXPORT void JNICALL
Java_com_example_sdr_NativeSdr_discardAudio(JNIEnv *, jobject) {
    const uint32_t head = stream.audio_head.load(std::memory_order_acquire);
    stream.audio_tail.store(head, std::memory_order_release);
}

extern "C" JNIEXPORT jobject JNICALL
Java_com_example_sdr_NativeSdr_spectrum(JNIEnv *env, jobject) {
    const uint64_t started = visualNowNs();
    int64_t center;
    uint64_t generation, timestamp, session;
    jfloatArray bins = env->NewFloatArray(spectrumSize);
    if (!bins) return nullptr;
    {
        std::lock_guard<std::mutex> lock(stream.spectrum_mutex);
        env->SetFloatArrayRegion(bins, 0, spectrumSize, stream.spectrum.data());
        center = stream.spectrum_center_hz;
        generation = stream.spectrum_generation.load(std::memory_order_relaxed);
        timestamp = stream.spectrum_timestamp_ns; session = stream.spectrum_frame_session;
    }
    jclass frameClass = env->FindClass("com/example/sdr/SpectrumFrame");
    if (!frameClass) return nullptr;
    jmethodID constructor = env->GetMethodID(frameClass, "<init>", "([FJJJJI)V");
    if (!constructor) return nullptr;
    jobject result = env->NewObject(frameClass, constructor, bins, static_cast<jlong>(center), static_cast<jlong>(generation), static_cast<jlong>(timestamp), static_cast<jlong>(session), static_cast<jint>(WfmDemodulator::inputSampleRate));
    stream.jni_timing.record(visualNowNs() - started);
    return result;
}

extern "C" JNIEXPORT jlong JNICALL
Java_com_example_sdr_NativeSdr_spectrumGeneration(JNIEnv *, jobject) {
    return static_cast<jlong>(stream.spectrum_generation.load(std::memory_order_relaxed));
}

extern "C" JNIEXPORT jobject JNICALL
Java_com_example_sdr_NativeSdr_rds(JNIEnv* env, jobject) {
    RdsSnapshot snapshot;
    int64_t frequency;
    {
        std::lock_guard<std::mutex> lock(stream.rds_mutex);
        snapshot = stream.rds_snapshot; frequency = stream.rds_frequency_hz;
    }
    std::array<jbyte, 76> bytes{};
    bytes[0] = snapshot.pi >> 8; bytes[1] = snapshot.pi & 255;
    bytes[2] = snapshot.pty;
    bytes[3] = (snapshot.psReady ? 1 : 0) | (snapshot.textReady ? 2 : 0) |
        (snapshot.tp ? 4 : 0) | (snapshot.ta ? 8 : 0);
    std::memcpy(bytes.data() + 4, snapshot.ps.data(), 8);
    std::memcpy(bytes.data() + 12, snapshot.text.data(), 64);
    jbyteArray data = env->NewByteArray(bytes.size());
    if (!data) return nullptr;
    env->SetByteArrayRegion(data, 0, bytes.size(), bytes.data());
    jclass cls = env->FindClass("com/example/sdr/RdsFrame");
    if (!cls) return nullptr;
    jmethodID constructor = env->GetMethodID(cls, "<init>", "([BJIJ)V");
    if (!constructor) return nullptr;
    return env->NewObject(cls, constructor, data, static_cast<jlong>(frequency), snapshot.ageMs, static_cast<jlong>(snapshot.groups));
}

extern "C" JNIEXPORT void JNICALL
Java_com_example_sdr_NativeSdr_stopStream(JNIEnv *, jobject) {
    std::lock_guard<std::mutex> lock(stream_mutex);
    if (stream.fd < 0) return;
    if (stream.tcp) { stream.running = 0; shutdown(stream.fd, SHUT_RDWR); }
    for (int attempt = 0; !stream.tcp && attempt < 100 && stream.running.load(); ++attempt) {
        rtlsdr_cancel_async(stream.device);
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    if (stream.worker.joinable()) stream.worker.join();
    stream.spectrum_running = false;
    stream.spectrum_mailbox.stop();
    if (stream.spectrum_worker.joinable()) stream.spectrum_worker.join();
    if (stream.device) { rtlsdr_set_bias_tee(stream.device, 0); rtlsdr_close(stream.device); }
    stream.device = nullptr;
    stream.rf_gain_controller.reset();
    close(stream.fd);
    stream.fd = -1;
    stream.tcp = false;
    stream.running = 0;
}

extern "C" JNIEXPORT jlongArray JNICALL
Java_com_example_sdr_NativeSdr_streamStats(JNIEnv *env, jobject) {
    const auto plan = stream.tuning.load();
    jlong values[] = {
        static_cast<jlong>(stream.bytes.load()),
        static_cast<jlong>(stream.blocks.load()),
        static_cast<jlong>(stream.running.load()),
        static_cast<jlong>(stream.last_error.load()),
        static_cast<jlong>(stream.audio_produced.load()),
        static_cast<jlong>(stream.audio_dropped.load()),
        plan.centerHz,
        plan.offsetHz,
        static_cast<jlong>(stream.hardware_tunes.load()),
        static_cast<jlong>(stream.digital_tunes.load()),
        static_cast<jlong>(stream.audio_trimmed.load()),
        static_cast<jlong>(std::min<uint32_t>(stream.audio_head.load() - stream.audio_tail.load(), stream.audio.size()) / 2)
    };
    jlongArray result = env->NewLongArray(12);
    if (result) env->SetLongArrayRegion(result, 0, 12, values);
    return result;
}

extern "C" JNIEXPORT jlongArray JNICALL
Java_com_example_sdr_NativeSdr_tcpStats(JNIEnv* env, jobject) {
    auto& m = stream.tcp_metrics;
    const jlong values[] = {static_cast<jlong>(m.bytes.load()), static_cast<jlong>(m.reads.load()),
        static_cast<jlong>(m.blocks.load()), static_cast<jlong>(m.started.load()), static_cast<jlong>(m.lastBlock.load()),
        static_cast<jlong>(m.maxGap.load()), static_cast<jlong>(m.gaps20.load()), static_cast<jlong>(m.gaps50.load()),
        static_cast<jlong>(m.maxQueued.load()), static_cast<jlong>(m.queued.load())};
    auto result = env->NewLongArray(10);
    if (result) env->SetLongArrayRegion(result, 0, 10, values);
    return result;
}

extern "C" JNIEXPORT jint JNICALL
Java_com_example_sdr_NativeSdr_openUsbServer(JNIEnv*, jobject, jint fd) {
    std::lock_guard<std::mutex> lock(stream_mutex);
    return stream.fd >= 0 ? -100 : usb_server.open(fd);
}
extern "C" JNIEXPORT jint JNICALL
Java_com_example_sdr_NativeSdr_beginUsbServer(JNIEnv*, jobject) {
    std::lock_guard<std::mutex> lock(stream_mutex); return usb_server.begin();
}
extern "C" JNIEXPORT void JNICALL
Java_com_example_sdr_NativeSdr_cancelUsbServer(JNIEnv*, jobject) {
    std::lock_guard<std::mutex> lock(stream_mutex); usb_server.cancel();
}
extern "C" JNIEXPORT void JNICALL
Java_com_example_sdr_NativeSdr_endUsbServer(JNIEnv*, jobject) {
    std::lock_guard<std::mutex> lock(stream_mutex); usb_server.end();
}
extern "C" JNIEXPORT void JNICALL
Java_com_example_sdr_NativeSdr_closeUsbServer(JNIEnv*, jobject) {
    std::lock_guard<std::mutex> lock(stream_mutex); usb_server.close();
}
extern "C" JNIEXPORT jint JNICALL
Java_com_example_sdr_NativeSdr_readUsbServer(JNIEnv* env, jobject, jobject buffer) {
    auto* output = env->GetDirectBufferAddress(buffer);
    const auto capacity = env->GetDirectBufferCapacity(buffer);
    return output && capacity >= 32768 ? usb_server.read(output, capacity) : -122;
}
extern "C" JNIEXPORT jint JNICALL
Java_com_example_sdr_NativeSdr_commandUsbServer(JNIEnv*, jobject, jint command, jlong value) {
    std::lock_guard<std::mutex> lock(stream_mutex);
    return usb_server.command(command, static_cast<uint32_t>(value));
}
extern "C" JNIEXPORT jlongArray JNICALL
Java_com_example_sdr_NativeSdr_usbServerStats(JNIEnv* env, jobject) {
    std::lock_guard<std::mutex> lock(stream_mutex);
    const jlong values[] = {usb_server.tuner(), usb_server.gains(), static_cast<jlong>(usb_server.receivedBytes()),
        usb_server.queuedBlocks(), usb_server.lastError(), usb_server.sampleRate(), usb_server.gainTenths(),
        usb_server.rfAgc(), usb_server.biasT(), static_cast<jlong>(usb_server.pendingBytes()),
        static_cast<jlong>(usb_server.droppedBytes()), static_cast<jlong>(usb_server.droppedBlocks())};
    auto result = env->NewLongArray(12);
    if (result) env->SetLongArrayRegion(result, 0, 12, values);
    return result;
}

extern "C" JNIEXPORT jlongArray JNICALL
Java_com_example_sdr_NativeSdr_visualStats(JNIEnv *env, jobject) {
    jlong values[11]{};
    VisualTiming* stages[] = {&stream.demod_timing, &stream.fft_timing, &stream.jni_timing};
    for (int i = 0; i < 3; ++i) {
        values[3*i] = stages[i]->total.load(); values[3*i+1] = stages[i]->count.load(); values[3*i+2] = stages[i]->maximum.load();
    }
    values[9] = stream.spectrum_submitted.load(); values[10] = stream.spectrum_mailbox.replaced();
    jlongArray result = env->NewLongArray(11);
    if (result) env->SetLongArrayRegion(result, 0, 11, values);
    return result;
}

extern "C" JNIEXPORT jintArray JNICALL
Java_com_example_sdr_NativeSdr_receiverRates(JNIEnv *env, jobject) {
    const jint values[] = {
        WfmDemodulator::inputSampleRate,
        WfmDemodulator::channelBandwidthHz
    };
    jintArray result = env->NewIntArray(2);
    if (result) env->SetIntArrayRegion(result, 0, 2, values);
    return result;
}

extern "C" JNIEXPORT void JNICALL
Java_com_example_sdr_NativeSdr_setSquelch(JNIEnv *, jobject, jboolean enabled, jfloat threshold) {
    const int db = static_cast<int>(std::lround(std::clamp(threshold, -90.f, 34.f)));
    stream.squelch_setting.store(SquelchSetting::encode(enabled, db), std::memory_order_relaxed);
}

extern "C" JNIEXPORT jboolean JNICALL
Java_com_example_sdr_NativeSdr_squelchOpen(JNIEnv *, jobject) {
    return stream.squelch_open.load(std::memory_order_relaxed);
}

extern "C" JNIEXPORT void JNICALL
Java_com_example_sdr_NativeSdr_setWfmStereo(JNIEnv *, jobject, jboolean enabled) {
    stream.wfm_stereo_enabled.store(enabled, std::memory_order_relaxed);
}
extern "C" JNIEXPORT jboolean JNICALL
Java_com_example_sdr_NativeSdr_wfmStereoLocked(JNIEnv *, jobject) {
    return stream.wfm_stereo_locked.load(std::memory_order_relaxed);
}

extern "C" JNIEXPORT jfloat JNICALL
Java_com_example_sdr_NativeSdr_channelSignal(JNIEnv*, jobject) {
    return stream.channel_signal.load(std::memory_order_relaxed);
}

extern "C" JNIEXPORT void JNICALL
Java_com_example_sdr_NativeSdr_setMeterOnly(JNIEnv*, jobject, jboolean value) {
    stream.meter_only.store(value, std::memory_order_relaxed);
}

extern "C" JNIEXPORT void JNICALL
Java_com_example_sdr_NativeSdr_selectLora(JNIEnv*, jobject, jint sf, jint bandwidth, jint sync) {
    stream.lora.select(sf, bandwidth, sync);
}

extern "C" JNIEXPORT jbyteArray JNICALL
Java_com_example_sdr_NativeSdr_loraPacket(JNIEnv* env, jobject, jlong hz, jint known) {
    const auto tuning = stream.tuning.load().packed();
    if (static_cast<int64_t>(tuning >> 32) != hz) return nullptr;
    lora::Packet packet;
    int64_t timeMs;
    const auto count = stream.lora.read(stream.spectrum_session.load(), tuning, known, packet, timeMs);
    if (!count) return nullptr;
    auto result = env->NewByteArray(16 + packet.size);
    if (!result) return nullptr;
    const jbyte header[] = {jbyte(count), jbyte(count >> 8), jbyte(count >> 16), jbyte(count >> 24), jbyte(packet.cr)};
    env->SetByteArrayRegion(result, 0, 5, header);
    // Android ABIs are little-endian.
    env->SetByteArrayRegion(result, 5, sizeof(timeMs), reinterpret_cast<const jbyte*>(&timeMs));
    const jbyte radio[] = {jbyte(packet.sf), jbyte(packet.bandwidth / 62500), jbyte(packet.sync)};
    env->SetByteArrayRegion(result, 13, sizeof(radio), radio);
    env->SetByteArrayRegion(result, 16, packet.size, reinterpret_cast<const jbyte*>(packet.bytes.data()));
    return result;
}

extern "C" JNIEXPORT void JNICALL
Java_com_example_sdr_NativeSdr_enableDmr(JNIEnv*, jobject, jboolean enabled) {
    stream.dmr.enable(enabled);
}

extern "C" JNIEXPORT void JNICALL
Java_com_example_sdr_NativeSdr_selectDmrSlot(JNIEnv*, jobject, jint slot) {
    stream.dmr.selectSlot(slot);
}

extern "C" JNIEXPORT void JNICALL
Java_com_example_sdr_NativeSdr_clearDmrHistory(JNIEnv*, jobject) {
    stream.dmr.clearHistory();
}

extern "C" JNIEXPORT jlongArray JNICALL
Java_com_example_sdr_NativeSdr_dmrSnapshot(JNIEnv* env, jobject, jlong hz, jlong knownHistory) {
    const auto copy = stream.dmr.read();
    if (copy.frequency != hz) return env->NewLongArray(0);
    const auto& s = copy.state;
    // Always send live slots. A changed version includes the full log, possibly empty.
    constexpr dmr::Snapshot layout{};
    std::array<jlong,3+8*(layout.slots.size()+layout.history.size())> values{};
    int pos = 0;
    values[pos++] = s.frames;
    values[pos++] = s.playing-1;
    values[pos++] = s.historyVersion;
    auto append = [&](const dmr::Status& value) {
        values[pos++] = value.slot;
        values[pos++] = value.kind;
        values[pos++] = value.color;
        values[pos++] = value.call.from;
        values[pos++] = value.call.to;
        values[pos++] = value.call.group;
        values[pos++] = static_cast<jlong>(value.audio);
        values[pos++] = copy.wallMs-(copy.clock-value.at)/48;
    };
    for (const auto& slot : s.slots) append(slot);
    if (knownHistory != s.historyVersion) {
        for (int i = 0; i < s.historySize; ++i) append(s.history[i]);
    }
    auto result = env->NewLongArray(pos);
    if (result) env->SetLongArrayRegion(result,0,pos,values.data());
    return result;
}
