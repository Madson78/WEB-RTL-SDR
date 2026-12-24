#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>

#include "dsp_profiles.h"

// Impulse noise limiter for raw 8-bit IQ (ignition noise, power-line crackle).
// Tracks the running complex amplitude and scales down any sample whose
// amplitude exceeds the average by `level` times, instead of zeroing it.
class IqNoiseBlanker {
public:
    explicit IqNoiseBlanker(float rate = static_cast<float>(DspProfiles::iqRate))
        : rate_(1.f / (rate * 0.0005f)), invRate_(1.f - rate_) {
        reset();
    }

    void reset() { amplitude_ = 1.f; }

    void process(uint8_t* samples, uint32_t length) {
        if (!samples || length < 2) return;
        for (uint32_t index = 0; index + 1 < length; index += 2) {
            const float i = static_cast<float>(samples[index]) - 127.5f;
            const float q = static_cast<float>(samples[index + 1]) - 127.5f;
            const float inAmp = std::hypot(i, q);
            float gain = 1.f;
            if (inAmp > 0.f) {
                amplitude_ = amplitude_ * invRate_ + inAmp * rate_;
                const float excess = inAmp / std::max(amplitude_, 1.e-6f);
                if (excess > kLevel) gain = 1.f / excess;
            }
            if (gain < 1.f) {
                const long newI = std::lround(127.5f + i * gain);
                const long newQ = std::lround(127.5f + q * gain);
                samples[index] = static_cast<uint8_t>(std::clamp(newI, 0L, 255L));
                samples[index + 1] = static_cast<uint8_t>(std::clamp(newQ, 0L, 255L));
            }
        }
    }

private:
    static constexpr float kLevel = 3.0f;
    float rate_;
    float invRate_;
    float amplitude_ = 1.f;
};
