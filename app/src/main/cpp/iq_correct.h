#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>

#include "dsp_profiles.h"

// Front-end IQ correction for a zero-IF receiver: removes the DC spike and the
// mirror image caused by amplitude/phase imbalance between the I and Q paths.
// Operates in place on raw 8-bit interleaved samples centred on 127.5.
class IqCorrect {
public:
    IqCorrect() {
        constexpr double pi = 3.14159265358979323846;
        const double rate = static_cast<double>(DspProfiles::iqRate);
        dcAlpha_ = 1.0 - std::exp(-2.0 * pi * kDcCornerHz / rate);
        mu_ = std::clamp(static_cast<double>(kBlock) / rate / kTauSeconds, kMuMin, kMuMax);
        reset();
    }

    void reset() {
        meanI_ = 0.0;
        meanQ_ = 0.0;
        alpha_ = 0.0;
        gain_ = 1.0;
        count_ = 0;
        sumII_ = 0.0;
        sumQQ_ = 0.0;
        sumIQ_ = 0.0;
    }

    void process(uint8_t* samples, uint32_t length) {
        if (!samples || length < 2) return;
        for (uint32_t index = 0; index + 1 < length; index += 2) {
            const double rawI = static_cast<double>(samples[index]) - 127.5;
            const double rawQ = static_cast<double>(samples[index + 1]) - 127.5;
            meanI_ += dcAlpha_ * (rawI - meanI_);
            meanQ_ += dcAlpha_ * (rawQ - meanQ_);
            const double i = rawI - meanI_;
            const double q = gain_ * ((rawQ - meanQ_) - alpha_ * i);
            sumII_ += i * i;
            sumQQ_ += q * q;
            sumIQ_ += i * q;
            if (++count_ >= kBlock) update();
            samples[index] = toByte(127.5 + i);
            samples[index + 1] = toByte(127.5 + q);
        }
    }

    double alpha() const { return alpha_; }
    double gain() const { return gain_; }

private:
    static constexpr double kDcCornerHz = 20.0;
    static constexpr int kBlock = 16384;
    static constexpr double kTauSeconds = 0.35;
    static constexpr double kMuMin = 0.005;
    static constexpr double kMuMax = 0.25;
    static constexpr double kMaxAlpha = 0.2;
    static constexpr double kMaxGain = 1.25;
    static constexpr double kImplausibleAlpha = 0.5;
    static constexpr double kImplausibleRatio = 3.0;

    static uint8_t toByte(float value) {
        const long rounded = std::lround(value);
        return static_cast<uint8_t>(std::clamp(rounded, 0L, 255L));
    }

    void update() {
        const double ii = sumII_;
        const double qq = sumQQ_;
        const double iq = sumIQ_;
        count_ = 0;
        sumII_ = 0.0;
        sumQQ_ = 0.0;
        sumIQ_ = 0.0;
        if (ii <= 1.e-12 || qq <= 1.e-12) return;
        const double rho = iq / ii;
        if (std::abs(rho) <= kImplausibleAlpha) {
            alpha_ = std::clamp(alpha_ + mu_ * rho / gain_, -kMaxAlpha, kMaxAlpha);
        }
        const double ratio = std::sqrt(ii / qq);
        if (ratio >= 1.0 / kImplausibleRatio && ratio <= kImplausibleRatio) {
            gain_ = std::clamp(gain_ * std::pow(ratio, mu_), 1.0 / kMaxGain, kMaxGain);
        }
    }

    double dcAlpha_ = 0.0;
    double mu_ = 0.0;
    double meanI_ = 0.0;
    double meanQ_ = 0.0;
    double alpha_ = 0.0;
    double gain_ = 1.0;
    int count_ = 0;
    double sumII_ = 0.0;
    double sumQQ_ = 0.0;
    double sumIQ_ = 0.0;
};
