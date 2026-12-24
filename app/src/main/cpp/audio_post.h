#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <vector>

#include "audio_nr.h"
#include "dsp_profiles.h"

// 4th-order Butterworth high-pass at 300 Hz (two cascaded biquads), removes
// 50/60 Hz mains hum and its first harmonics while leaving voice untouched.
class HumFilter {
public:
    HumFilter() {
        // The two pole pairs of a 4th-order Butterworth.
        stages_ = {highPass(300.0, 0.541196100146197), highPass(300.0, 1.3065629648763766)};
    }

    void reset() {
        for (auto& stage : stages_) stage.reset();
    }

    float process(float sample) {
        double value = static_cast<double>(sample);
        for (auto& stage : stages_) value = stage.step(value);
        return static_cast<float>(value);
    }

private:
    struct Biquad {
        double b0 = 1.0, b1 = 0.0, b2 = 0.0, a1 = 0.0, a2 = 0.0;
        double x1 = 0.0, x2 = 0.0, y1 = 0.0, y2 = 0.0;

        void reset() { x1 = x2 = y1 = y2 = 0.0; }

        double step(double x) {
            const double y = b0 * x + b1 * x1 + b2 * x2 - a1 * y1 - a2 * y2;
            x2 = x1;
            x1 = x;
            y2 = y1;
            y1 = y;
            return y;
        }
    };

    static Biquad highPass(double cornerHz, double q) {
        constexpr double pi = 3.14159265358979323846;
        const double w0 = 2.0 * pi * cornerHz / DspProfiles::audioRate;
        const double sinW = std::sin(w0);
        const double cosW = std::cos(w0);
        const double alpha = sinW / (2.0 * q);
        const double a0 = 1.0 + alpha;
        Biquad stage;
        stage.b0 = (1.0 + cosW) / 2.0 / a0;
        stage.b1 = -(1.0 + cosW) / a0;
        stage.b2 = (1.0 + cosW) / 2.0 / a0;
        stage.a1 = -2.0 * cosW / a0;
        stage.a2 = (1.0 - alpha) / a0;
        return stage;
    }

    std::array<Biquad, 2> stages_;
};

// Adaptive auto-notch: normalised-LMS line canceller that predicts the current
// audio sample from a delayed copy of the input. Persistent tones (heterodynes,
// carriers) are predictable and cancel; broadband speech and noise pass.
class AutoNotch {
public:
    AutoNotch() : AutoNotch(static_cast<float>(DspProfiles::audioRate)) {}
    explicit AutoNotch(float rate) {
        constexpr float designRate = 12000.f;
        const float scale = std::max(rate / designRate, 0.25f);
        taps_ = std::max(16, static_cast<int>(std::lround(64.f * scale)));
        delay_ = std::max(4, static_cast<int>(std::lround(24.f * scale)));
        weights_.assign(static_cast<size_t>(taps_), 0.f);
        // Mirrored delay line: the newest `delay + taps` samples are always
        // contiguous, so the inner NLMS loops are simple positive-stride loops.
        history_.assign(static_cast<size_t>(2 * (delay_ + taps_)), 0.f);
        frameCount_ = delay_ + taps_;
        // Converge in ~0.5 s so syllables are gone before the filter learns them.
        mu_ = std::min(static_cast<float>(taps_) / (0.5f * rate), 0.1f);
        leak_ = 1.e-5f / scale;
    }

    void reset() {
        std::fill(weights_.begin(), weights_.end(), 0.f);
        std::fill(history_.begin(), history_.end(), 0.f);
        position_ = 0;
    }

    float process(float x) {
        history_[position_] = x;
        history_[position_ + frameCount_] = x;
        const float* h = history_.data() + position_ + frameCount_ - delay_ - taps_ + 1;
        float predicted = 0.f;
        float energy = 0.f;
        for (int j = 0; j < taps_; ++j) {
            const float u = h[j];
            predicted += weights_[j] * u;
            energy += u * u;
        }
        const float residual = x - predicted;
        const float step = (mu_ / (1.e-6f + energy)) * residual;
        const float decay = 1.f - leak_;
        float* w = weights_.data();
        for (int j = 0; j < taps_; ++j) {
            w[j] = w[j] * decay + step * h[j];
        }
        if (++position_ == frameCount_) position_ = 0;
        return residual;
    }

private:
    float mu_;
    float leak_;
    int taps_;
    int delay_;
    int frameCount_ = 0;
    int position_ = 0;
    std::vector<float> weights_;
    std::vector<float> history_;
};

// Listener audio post-processing applied to demodulated interleaved int16 PCM.
// Runs on the IQ producer thread only; controls arrive as plain bools read from
// atomics by the caller. Filter state resets when a stage is switched on.
class AudioPost {
public:
    void reset() {
        for (auto& filter : hum_) filter.reset();
        for (auto& filter : notch_) filter.reset();
        for (auto& filter : nr_) filter.reset();
        humActive_ = false;
        notchActive_ = false;
        nrMode_ = 0;
    }

    void process(int16_t* pcm, size_t count, size_t channels, bool hum, bool notch, int nrMode = 0) {
        if (!pcm || channels == 0 || channels > 2) return;
        if (nrMode < 0 || nrMode > 3) nrMode = 0;
        if (!hum && !notch && nrMode == 0) {
            humActive_ = false;
            notchActive_ = false;
            nrMode_ = 0;
            return;
        }
        if (hum && !humActive_) {
            for (auto& filter : hum_) filter.reset();
        }
        humActive_ = hum;
        if (notch && !notchActive_) {
            for (auto& filter : notch_) filter.reset();
        }
        notchActive_ = notch;
        if (nrMode != nrMode_) {
            nrMode_ = nrMode;
            for (auto& filter : nr_) {
                filter.reset();
                if (nrMode_ == 1) filter.setParams(1.0f, 0.30f);
                else if (nrMode_ == 2) filter.setParams(1.4f, 0.14f);
                else if (nrMode_ == 3) filter.setParams(2.0f, 0.07f);
            }
        }
        const size_t frames = count / channels;
        for (size_t frame = 0; frame < frames; ++frame) {
            const size_t base = frame * channels;
            for (size_t c = 0; c < channels; ++c) {
                float value = static_cast<float>(pcm[base + c]) / 32768.f;
                if (hum) value = hum_[c].process(value);
                if (notch) value = notch_[c].process(value);
                if (nrMode > 0) value = nr_[c].step(value);
                const float scaled = std::clamp(value * 32768.f, -32767.f, 32767.f);
                pcm[base + c] = static_cast<int16_t>(std::lround(scaled));
            }
        }
    }

private:
    std::array<HumFilter, 2> hum_{};
    std::array<AutoNotch, 2> notch_{};
    std::array<SpectralNr, 2> nr_{};
    bool humActive_ = false;
    bool notchActive_ = false;
    int nrMode_ = 0;
};
