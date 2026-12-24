#pragma once
#include <array>
#include <algorithm>
#include <cmath>
#include <cstdint>
#include "dsp_profiles.h"

// ITU-R BS.450 pilot-tone multiplex at 240 kHz -> interleaved L/R at 48 kHz.
class FmStereoDecoder {
public:
    void reset() {
        const int us = deemphasisUs_;
        const bool dc = dcEnabled_;
        *this = FmStereoDecoder();
        setDeemphasisUs(us);
        setDcRemoval(dc);
    }
    void setDeemphasisUs(int us) {
        deemphasisUs_ = std::clamp(us, 0, 1000);
        if (deemphasisUs_ <= 0) {
            deemphasisAlpha_ = 1.f;
        } else {
            deemphasisAlpha_ = 1.f - std::exp(-1.f / (static_cast<float>(DspProfiles::audioRate)
                * static_cast<float>(deemphasisUs_) * 1.e-6f));
        }
    }
    void setDcRemoval(bool enabled) { dcEnabled_ = enabled; }
    bool locked() const { return locked_; }
    bool process(float multiplex, bool enabled, int16_t& left, int16_t& right) {
        constexpr float pi = 3.14159265358979323846f;
        constexpr float nominal = 2.f * pi * 19000.f / DspProfiles::channelRate;
        const float sine = std::sin(phase_), cosine = std::cos(phase_);
        // Two low-pass stages isolate the pilot in a quadrature downconverter.
        constexpr float pilotRate = 0.00392f; // 150 Hz per stage.
        pilotI1_ += pilotRate * (multiplex * cosine - pilotI1_);
        pilotQ1_ += pilotRate * (multiplex * sine - pilotQ1_);
        pilotI_ += pilotRate * (pilotI1_ - pilotI_);
        pilotQ_ += pilotRate * (pilotQ1_ - pilotQ_);
        const float amplitude = std::hypot(pilotI_, pilotQ_);
        // Track pilot strength and phase coherence over ~20 ms; uncorrelated
        // noise averages to zero coherence and is blended out as mono.
        constexpr float meterRate = 1.f / (static_cast<float>(DspProfiles::channelRate) * 0.02f);
        const bool hasPilot = amplitude > 0.005f;
        const float error = hasPilot ? std::atan2(pilotI_, pilotQ_) : 0.f;
        pilotLevel_ += meterRate * (amplitude - pilotLevel_);
        coherence_ += meterRate * ((hasPilot ? std::cos(error) : 0.f) - coherence_);
        frequency_ = std::clamp(frequency_ + 1.e-8f * error, -0.000393f, 0.000393f); // +/-15 Hz.
        phase_ += nominal + frequency_ + 0.0004f * error;
        if (phase_ >= 2.f * pi) phase_ -= 2.f * pi;
        const bool good = amplitude > 0.025f && std::abs(error) < 0.25f;
        if (good) {
            if (goodSamples_ < 24000) ++goodSamples_;
            if (goodSamples_ >= 24000) locked_ = true;
            badSamples_ = 0;
        } else {
            goodSamples_ = 0;
            if (++badSamples_ >= 4800) { locked_ = false; badSamples_ = 4800; }
        }
        // The subcarrier is sin(2*pilot phase), with positive crossings at pilot zeros.
        mono_[position_] = multiplex;
        difference_[position_] = multiplex * (4.f * sine * cosine);
        position_ = (position_ + 1) % taps;
        if (++decimation_ != DspProfiles::channelRate / DspProfiles::audioRate) return false;
        decimation_ = 0;
        float sum = 0.f, difference = 0.f;
        int pos = position_;
        const auto& coefficients = filter();
        for (float coefficient : coefficients) {
            pos = pos == 0 ? taps - 1 : pos - 1;
            sum += coefficient * mono_[pos];
            difference += coefficient * difference_[pos];
        }
        float target = 0.f;
        if (enabled && locked_) {
            // Soft pilot gates: full stereo for a strong coherent pilot, mono
            // blend-out over the 0.015..0.04 amplitude / 0.85..0.97 coherence ramp.
            const float levelGate = std::clamp((pilotLevel_ - 0.015f) / 0.025f, 0.f, 1.f);
            const float coherenceGate = std::clamp((coherence_ - 0.85f) / 0.12f, 0.f, 1.f);
            target = levelGate * coherenceGate;
        }
        // Slower engage (50 ms) than release (20 ms) to avoid stereo pumping.
        const float blendRate = target > blend_ ? 0.00042f : 0.00104f;
        blend_ += blendRate * (target - blend_);
        const float channels[2] = {sum + blend_ * difference, sum - blend_ * difference};
        int16_t* output[2] = {&left, &right};
        for (int c = 0; c < 2; ++c) {
            dc_[c] += 0.001f * (channels[c] - dc_[c]);
            const float input = dcEnabled_ ? (channels[c] - dc_[c]) : channels[c];
            deemphasis_[c] += deemphasisAlpha_ * (input - deemphasis_[c]);
            *output[c] = static_cast<int16_t>(std::clamp(deemphasis_[c] * 13000.f, -32767.f, 32767.f));
        }
        return true;
    }
private:
    static constexpr int taps = 129;
    static const std::array<float, taps>& filter() {
        static const auto coefficients = [] {
            std::array<float, taps> values{};
            constexpr float pi = 3.14159265358979323846f;
            constexpr float cutoff = 15000.f / DspProfiles::channelRate;
            float total = 0.f;
            for (int i = 0; i < taps; ++i) {
                const int x = i - (taps - 1) / 2;
                const float sinc = x == 0 ? 2.f * cutoff : std::sin(2.f * pi * cutoff * x) / (pi * x);
                // Blackman window suppresses pilot and stereo aliases before decimation.
                values[i] = sinc * (0.42f - 0.5f * std::cos(2.f * pi * i / (taps - 1))
                    + 0.08f * std::cos(4.f * pi * i / (taps - 1)));
                total += values[i];
            }
            for (float& value : values) value /= total;
            return values;
        }();
        return coefficients;
    }
    float phase_ = 0.f, frequency_ = 0.f;
    float pilotI1_ = 0.f, pilotQ1_ = 0.f, pilotI_ = 0.f, pilotQ_ = 0.f;
    float pilotLevel_ = 0.f, coherence_ = 0.f;
    int goodSamples_ = 0, badSamples_ = 0;
    bool locked_ = false;
    std::array<float, taps> mono_{}, difference_{};
    int position_ = 0, decimation_ = 0;
    float blend_ = 0.f;
    int deemphasisUs_ = 50;
    float deemphasisAlpha_ = 1.f - std::exp(-1.f / (static_cast<float>(DspProfiles::audioRate) * 50.e-6f));
    bool dcEnabled_ = true;
    std::array<float, 2> dc_{}, deemphasis_{};
};
