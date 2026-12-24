#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>

#include "dsp_profiles.h"

// Hang AGC with lookahead delay: fast attack, configurable hang, slow recovery
// and a capped maximum gain. One shared gain trajectory and delay line for all
// channels, so a stereo image survives. While switched off the fixed manual
// gain is applied, seeded from the tracker at the moment it is turned off, and
// the envelope tracker keeps running so re-enabling is glitch-free.
class AudioAgc {
public:
    void reset() {
        level_ = 0.f;
        gain_ = 1.f;
        manualGain_ = 1.f;
        hangLeft_ = 0;
        wasEnabled_ = true;
        delayPos_ = 0;
        for (auto& line : delay_) line.fill(0.f);
    }

    void setSpeed(int speed) {
        const int index = std::clamp(speed, 0, 2);
        const float rate = static_cast<float>(DspProfiles::audioRate);
        const Preset& preset = kPresets[index];
        attackAlpha_ = 1.f - std::exp(-1.f / (rate * preset.attackTc));
        recoveryAlpha_ = 1.f - std::exp(-1.f / (rate * preset.recoveryTc));
        envelopeDecay_ = std::exp(-1.f / (rate * preset.envelopeTc));
        hangFrames_ = static_cast<int>(rate * preset.hangSeconds);
        speedIndex_ = index;
    }

    void process(int16_t* pcm, size_t count, bool enabled, size_t channels = 1, int speed = 1) {
        if (!pcm || channels == 0 || channels > delay_.size()) return;
        if (speed != speedIndex_) setSpeed(speed);
        if (wasEnabled_ && !enabled) {
            // Switching off keeps the level the tracker had reached.
            manualGain_ = std::clamp(gain_, 1.e-3f, kMaxGain);
        }
        wasEnabled_ = enabled;
        const size_t frames = count / channels;
        for (size_t frame = 0; frame < frames; ++frame) {
            const size_t base = frame * channels;
            float input[2] = {0.f, 0.f};
            float envelope = 0.f;
            for (size_t c = 0; c < channels; ++c) {
                const float x = static_cast<float>(pcm[base + c]) / 32768.f;
                input[c] = std::isfinite(x) ? std::clamp(x, -kEnvelopeCeiling, kEnvelopeCeiling) : 0.f;
                envelope = std::max(envelope, std::abs(input[c]));
            }
            const float gain = step(envelope, enabled);
            for (size_t c = 0; c < delay_.size(); ++c) {
                const float x = c < channels ? input[c] : 0.f;
                float& slot = delay_[c][delayPos_];
                const float delayed = slot;
                slot = x;
                if (c < channels) {
                    const float out = std::clamp(delayed * gain * 32768.f, -32767.f, 32767.f);
                    pcm[base + c] = static_cast<int16_t>(std::lround(out));
                }
            }
            delayPos_ = (delayPos_ + 1) % kDelayFrames;
        }
    }

    float gain() const { return gain_; }

private:
    static constexpr float kTarget = 0.35f;
    static constexpr float kEnvelopeCeiling = 1000.f; // 60 dB above full scale.
    static constexpr float kMaxGain = 31622.7766f; // +90 dB.
    static constexpr int kDelayFrames = DspProfiles::audioRate / 50; // 20 ms.

    struct Preset {
        float attackTc;
        float recoveryTc;
        float hangSeconds;
        float envelopeTc;
    };
    static constexpr Preset kPresets[3] = {
        {0.001f, 0.080f, 0.050f, 0.020f}, // Fast.
        {0.002f, 0.250f, 0.200f, 0.050f}, // Medium (default).
        {0.005f, 0.600f, 0.500f, 0.100f}, // Slow.
    };

    float attackAlpha_ = 1.f - std::exp(-1.f / (DspProfiles::audioRate * 0.002f));
    float recoveryAlpha_ = 1.f - std::exp(-1.f / (DspProfiles::audioRate * 0.250f));
    float envelopeDecay_ = std::exp(-1.f / (DspProfiles::audioRate * 0.050f));
    int hangFrames_ = DspProfiles::audioRate / 5;
    int speedIndex_ = -1;

    float level_ = 0.f;
    float gain_ = 1.f;
    float manualGain_ = 1.f;
    int hangLeft_ = 0;
    bool wasEnabled_ = true;
    int delayPos_ = 0;
    std::array<std::array<float, kDelayFrames>, 2> delay_{};

    float step(float amplitude, bool enabled) {
        const float a = std::isfinite(amplitude)
            ? std::min(std::max(amplitude, 0.f), kEnvelopeCeiling)
            : level_;
        level_ = a > level_ ? a : level_ * envelopeDecay_;
        const float desired = std::min(kTarget / std::max(level_, 1.e-9f), kMaxGain);
        if (desired < gain_) {
            gain_ += (desired - gain_) * attackAlpha_;
            hangLeft_ = hangFrames_;
        } else if (hangLeft_ > 0) {
            --hangLeft_;
        } else {
            gain_ += (desired - gain_) * recoveryAlpha_;
        }
        return enabled ? gain_ : manualGain_;
    }
};
