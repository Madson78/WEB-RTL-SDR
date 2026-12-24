#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include "dsp_profiles.h"

// AM and product detectors preserve RF amplitude. Apply gain to their float
// samples before rounding to PCM16. No lookahead or extra audio buffering.
class MonoAudioLevel {
public:
    void reset() { gain_ = 1.f; peak_ = 0.f; hold_ = settling_ = 0; }
    // Keep audio gain continuous across RF gain changes and retunes. The first blocks may still
    // contain the previous station, especially over TCP.
    void setAutomatic(bool enabled, bool rfChanged = false) {
        if (rfChanged && enabled) {
            settling_ = settleFrames;
            hold_ = 0;
        }
        if (enabled != automatic_) {
            peak_ = 0.f;
            hold_ = 0;
            if (!enabled) settling_ = 0;
            automatic_ = enabled;
        }
    }

    static int16_t fixedPcm(float sample) {
        return static_cast<int16_t>(std::clamp(sample * 256.f, -30000.f, 30000.f));
    }

    int16_t render(float sample) {
        // One ADC count corresponds to 256 PCM16 counts at unity gain.
        const float pcm = sample * 256.f;
        if (automatic_) {
            const float amplitude = std::abs(pcm);
            const bool settling = settling_ > 0;
            if (settling) --settling_;
            if (amplitude >= peak_) {
                peak_ = amplitude;
                hold_ = settling ? fastHoldFrames : holdFrames;
            } else if (hold_) {
                --hold_;
            } else {
                peak_ *= settling ? fastRelease : release;
            }
            // Aim for -14 dBFS peaks. Below -50 dBFS, keep a fixed gain
            // instead of continuing to raise the noise floor during silence.
            const float desired = target / std::max(peak_, target / maxGain);
            const float rise = settling ? fastRecovery : recovery;
            gain_ += (desired < gain_ ? attack : rise) * (desired - gain_);
            // A strong station can arrive in one sample on a retune. Reduce
            // gain immediately if the attack would otherwise overload PCM.
            if (gain_ * amplitude > ceiling) gain_ = ceiling / amplitude;
        } else if (gain_ != 1.f) {
            gain_ += bypass * (1.f - gain_);
            if (gain_ > 1.f && std::abs(pcm) * gain_ > ceiling)
                gain_ = std::max(1.f, ceiling / std::abs(pcm));
            if (std::abs(gain_ - 1.f) < 0.0001f) gain_ = 1.f;
        }
        return static_cast<int16_t>(std::clamp(pcm * gain_, -30000.f, 30000.f));
    }

private:
    static_assert(DspProfiles::audioRate == 48000);
    static constexpr int holdFrames = DspProfiles::audioRate * 150 / 1000;
    static constexpr int settleFrames = DspProfiles::audioRate * 400 / 1000;
    static constexpr int fastHoldFrames = DspProfiles::audioRate / 100;
    static constexpr float fastRelease = 0.9992807f; // 300 dB/s
    static constexpr float fastRecovery = 0.0010411f; // 20 ms
    static constexpr float target = 6500.f, maxGain = 64.f, ceiling = 18000.f;
    // 48 kHz time constants: 2 ms attack, 120 ms recovery, 5 ms bypass.
    static constexpr float attack = 0.010363f, recovery = 0.0001736f, bypass = 0.004158f;
    static constexpr float release = 0.99994244f; // 24 dB/s after hold
    float gain_ = 1.f, peak_ = 0.f;
    int hold_ = 0, settling_ = 0;
    bool automatic_ = false;
};
