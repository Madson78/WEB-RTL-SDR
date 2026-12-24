#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <complex>
#include <cstddef>
#include <cstdint>

// Spectral audio noise reduction: streaming STFT (Hann window, 75 % overlap,
// weighted overlap-add) with an MCRA noise estimate, decision-directed
// a-priori SNR and a log-MMSE gain plus SNR-weighted frequency smoothing.
// Fixed latency: one 512-sample frame (~10.7 ms at 48 kHz).
class SpectralNr {
public:
    SpectralNr() {
        constexpr double pi = 3.14159265358979323846;
        for (int i = 0; i < kSize; ++i) {
            window_[i] = static_cast<float>(0.5 - 0.5 * std::cos(2.0 * pi * i / kSize));
        }
        setParams(1.0f, 0.30f);
    }

    void setParams(float over, float floor) {
        over_ = over;
        floor_ = floor;
    }

    void reset() {
        inRing_.fill(0.f);
        olaSig_.fill(0.f);
        olaWin_.fill(0.f);
        outRing_.fill(0.f);
        frame_.fill(std::complex<float>(0.f, 0.f));
        mag_.fill(0.f);
        gain_.fill(0.f);
        weight_.fill(0.f);
        noisePow_.fill(0.f);
        sSmooth_.fill(0.f);
        sMin_.fill(0.f);
        sPrev_.fill(0.f);
        pPresent_.fill(0.f);
        prevClean_.fill(0.f);
        write_ = 0;
        filled_ = 0;
        sinceHop_ = 0;
        outHead_ = 0;
        outSize_ = 0;
        learned_ = false;
    }

    float step(float sample) {
        inRing_[write_] = sample;
        if (++write_ == kSize) write_ = 0;
        if (filled_ < kSize) ++filled_;
        ++sinceHop_;
        if (filled_ >= kSize && sinceHop_ >= kHop) {
            sinceHop_ = 0;
            processFrame();
        }
        if (outSize_ > 0) {
            const float value = outRing_[outHead_];
            if (++outHead_ == kSize) outHead_ = 0;
            --outSize_;
            return value;
        }
        return 0.f;
    }

private:
    static constexpr int kSize = 512;
    static constexpr int kHop = 128;
    static constexpr int kHalf = kSize / 2;
    static constexpr int kBins = kHalf + 1;
    static constexpr float kAlphaDd = 0.98f;
    static constexpr float kXiMin = 1.e-3f;
    static constexpr float kAlphaS = 0.8f;
    static constexpr float kGammaMin = 0.998f;
    static constexpr float kBetaMin = 0.96f;
    static constexpr float kDeltaSpp = 5.0f;
    static constexpr float kAlphaP = 0.2f;
    static constexpr float kAlphaN = 0.85f;
    static constexpr float kGammaMax = 1000.f;

    static const std::array<std::complex<float>, kHalf>& twiddles() {
        static const auto table = [] {
            std::array<std::complex<float>, kHalf> values{};
            constexpr double pi = 3.14159265358979323846;
            for (int i = 0; i < kHalf; ++i) {
                const double angle = -2.0 * pi * i / kSize;
                values[i] = {static_cast<float>(std::cos(angle)), static_cast<float>(std::sin(angle))};
            }
            return values;
        }();
        return table;
    }

    static float expIntE1(float x) {
        const float v = std::max(x, 1.e-8f);
        constexpr float kEuler = 0.5772156649f;
        if (v < 1.f) {
            return -std::log(v) - kEuler + v * (0.99999193f + v * (-0.24991055f + v * (0.05519968f + v * (-0.00976004f + v * 0.00107857f))));
        }
        const float num = v * v + 2.334733f * v + 0.250621f;
        const float den = v * v + 3.330657f * v + 1.681534f;
        return std::exp(-v) / v * (num / den);
    }

    void fft(std::array<std::complex<float>, kSize>& data, bool inverse) const {
        for (int i = 1, j = 0; i < kSize; ++i) {
            int bit = kSize >> 1;
            for (; j & bit; bit >>= 1) j ^= bit;
            j ^= bit;
            if (i < j) std::swap(data[i], data[j]);
        }
        const auto& tw = twiddles();
        for (int len = 2; len <= kSize; len <<= 1) {
            const int half = len >> 1;
            const int stride = kSize / len;
            for (int base = 0; base < kSize; base += len) {
                for (int j = 0; j < half; ++j) {
                    const auto w = inverse ? std::conj(tw[j * stride]) : tw[j * stride];
                    const auto even = data[base + j];
                    const auto odd = data[base + j + half] * w;
                    data[base + j] = even + odd;
                    data[base + j + half] = even - odd;
                }
            }
        }
    }

    void pushOut(float value) {
        int index = outHead_ + outSize_;
        if (index >= kSize) index -= kSize;
        outRing_[index] = value;
        ++outSize_;
    }

    void processFrame() {
        for (int i = 0; i < kSize; ++i) {
            int index = write_ + i;
            if (index >= kSize) index -= kSize;
            frame_[i] = {inRing_[index] * window_[i], 0.f};
        }
        fft(frame_, false);
        for (int k = 0; k < kBins; ++k) mag_[k] = std::abs(frame_[k]);

        // Noise estimate (MCRA): smoothed power, Doblinger minimum tracking,
        // speech-presence probability and noise averaging in speech absence.
        for (int k = 0; k < kBins; ++k) {
            const float power = mag_[k] * mag_[k];
            float pf;
            if (k == 0) {
                pf = 0.5f * (mag_[0] * mag_[0] + mag_[1] * mag_[1]);
            } else if (k == kHalf) {
                pf = 0.5f * (mag_[kHalf] * mag_[kHalf] + mag_[kHalf - 1] * mag_[kHalf - 1]);
            } else {
                pf = 0.25f * mag_[k - 1] * mag_[k - 1] + 0.5f * power + 0.25f * mag_[k + 1] * mag_[k + 1];
            }
            if (!learned_) {
                sSmooth_[k] = pf;
                sMin_[k] = pf;
                sPrev_[k] = pf;
                noisePow_[k] = pf;
                pPresent_[k] = 0.f;
                continue;
            }
            sSmooth_[k] = kAlphaS * sSmooth_[k] + (1.f - kAlphaS) * pf;
            if (sMin_[k] < sSmooth_[k]) {
                sMin_[k] = kGammaMin * sMin_[k]
                    + ((1.f - kGammaMin) / (1.f - kBetaMin)) * (sSmooth_[k] - kBetaMin * sPrev_[k]);
            } else {
                sMin_[k] = sSmooth_[k];
            }
            sPrev_[k] = sSmooth_[k];
            const float sr = sSmooth_[k] / std::max(sMin_[k], 1.e-12f);
            const float indicator = sr > kDeltaSpp ? 1.f : 0.f;
            pPresent_[k] = kAlphaP * pPresent_[k] + (1.f - kAlphaP) * indicator;
            const float a = kAlphaN + (1.f - kAlphaN) * pPresent_[k];
            noisePow_[k] = a * noisePow_[k] + (1.f - a) * power;
        }

        // Decision-directed a-priori SNR and log-MMSE gain.
        for (int k = 0; k < kBins; ++k) {
            const float noise = std::max(noisePow_[k] * over_, 1.e-12f);
            const float power = mag_[k] * mag_[k];
            const float gamma = std::min(power / noise, kGammaMax);
            float xi = kAlphaDd * (prevClean_[k] / noise) + (1.f - kAlphaDd) * std::max(gamma - 1.f, 0.f);
            xi = std::max(xi, kXiMin);
            const float ratio = xi / (1.f + xi);
            const float nu = ratio * gamma;
            const float g = ratio * std::exp(0.5f * expIntE1(nu));
            gain_[k] = std::clamp(g, floor_, 1.f);
            weight_[k] = ratio;
        }

        for (int k = 0; k < kBins; ++k) {
            const float smoothed = (k == 0 || k == kHalf)
                ? gain_[k]
                : 0.25f * gain_[k - 1] + 0.5f * gain_[k] + 0.25f * gain_[k + 1];
            const float g = weight_[k] * gain_[k] + (1.f - weight_[k]) * smoothed;
            const float clean = g * mag_[k];
            prevClean_[k] = clean * clean;
            frame_[k] *= g;
            if (k > 0 && k < kHalf) frame_[kSize - k] = std::conj(frame_[k]);
        }
        learned_ = true;

        fft(frame_, true);
        constexpr float inv = 1.f / static_cast<float>(kSize);
        for (int i = 0; i < kSize; ++i) {
            const float y = frame_[i].real() * inv;
            olaSig_[i] += window_[i] * y;
            olaWin_[i] += window_[i] * window_[i];
        }
        for (int i = 0; i < kHop; ++i) {
            const float d = olaWin_[i];
            pushOut(d > 1.e-6f ? olaSig_[i] / d : 0.f);
        }
        for (int i = 0; i < kSize - kHop; ++i) {
            olaSig_[i] = olaSig_[i + kHop];
            olaWin_[i] = olaWin_[i + kHop];
        }
        for (int i = kSize - kHop; i < kSize; ++i) {
            olaSig_[i] = 0.f;
            olaWin_[i] = 0.f;
        }
    }

    std::array<float, kSize> window_{};
    std::array<float, kSize> inRing_{};
    std::array<float, kSize> olaSig_{};
    std::array<float, kSize> olaWin_{};
    std::array<float, kSize> outRing_{};
    std::array<std::complex<float>, kSize> frame_{};
    std::array<float, kBins> mag_{};
    std::array<float, kBins> gain_{};
    std::array<float, kBins> weight_{};
    std::array<float, kBins> noisePow_{};
    std::array<float, kBins> sSmooth_{};
    std::array<float, kBins> sMin_{};
    std::array<float, kBins> sPrev_{};
    std::array<float, kBins> pPresent_{};
    std::array<float, kBins> prevClean_{};
    int write_ = 0;
    int filled_ = 0;
    int sinceHop_ = 0;
    int outHead_ = 0;
    int outSize_ = 0;
    bool learned_ = false;
    float over_ = 1.f;
    float floor_ = 0.30f;
};
