#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <complex>
#include <cstddef>
#include <cstdint>
#include <vector>

#include "dsp_profiles.h"

// CTCSS and DCS detector for the NFM discriminator output.
// Input is normalized deviation (1.0 = 5 kHz). A long windowed-sinc FIR
// decimates 48 kHz to 1 kHz (anti-alias fall from 300 Hz to 500 Hz Nyquist),
// then 50 standard CTCSS tones are measured with a 1024-sample Hann-windowed
// Goertzel bank (hop 128) and checked for frequency accuracy from the phase
// advance between windows. A parallel integrate-and-dump DCS receiver clocks
// 134.4 bps bits and looks for a repeating 23-bit Golay codeword.
class CtcssDecoder {
public:
    explicit CtcssDecoder(float rate = static_cast<float>(DspProfiles::audioRate)) {
        factor_ = std::max(1, static_cast<int>(std::lround(rate / kWorkRate)));
        workRate_ = static_cast<double>(rate) / factor_;
        const double dcW = 2.0 * kPi * kDcHz / workRate_;
        dcAlpha_ = 1.0 - std::exp(-dcW);
        dcsInc_ = kDcsBitRate / workRate_;
        constexpr double pi = 3.14159265358979323846;
        for (int i = 0; i < kWindow; ++i) {
            window_[i] = static_cast<float>(0.5 - 0.5 * std::cos(2.0 * pi * i / kWindow));
        }
        buildFilter(rate);
        reset();
    }

    void reset() {
        std::fill(history_.begin(), history_.end(), 0.f);
        writePos_ = 0;
        decimCount_ = 0;
        mean_ = 0.0;
        toneHist_.fill(0.f);
        tonePos_ = 0;
        filled_ = 0;
        sinceEval_ = 0;
        prevBins_.fill({0.f, 0.f});
        havePrev_ = false;
        candidate_ = 0;
        hits_ = 0;
        misses_ = 0;
        lockedTone_ = 0;
        dcsPhase_ = 0.0;
        dcsAcc_ = 0.f;
        dcsPrev_ = 0.f;
        dcsReg_ = 0;
        dcsBits_ = 0;
        dcsPeriodRun_ = 0;
        dcsIdle_ = 0;
        dcsLocked_ = false;
    }

    void process(float discriminator) {
        history_[writePos_] = discriminator;
        history_[writePos_ + kTaps] = discriminator;
        const float* window = history_.data() + writePos_ + 1;
        if (++writePos_ == kTaps) writePos_ = 0;
        if (++decimCount_ < factor_) return;
        decimCount_ = 0;
        double sum = 0.0;
        for (int i = 0; i < kTaps; ++i) sum += static_cast<double>(window[i]) * coeff_[i];
        mean_ += dcAlpha_ * (sum - mean_);
        const float x = static_cast<float>(sum - mean_);
        pushDcs(x);
        toneHist_[tonePos_] = x;
        if (++tonePos_ == kWindow) tonePos_ = 0;
        if (filled_ < kWindow) ++filled_;
        if (++sinceEval_ >= kHop && filled_ >= kWindow) {
            sinceEval_ = 0;
            evaluate();
        }
    }

    // Locked CTCSS tone in tenths of a Hz, or 0 when none is locked.
    int toneTenths() const { return lockedTone_; }
    bool dcsLocked() const { return dcsLocked_; }

private:
    static constexpr int kTaps = 1401;
    static constexpr double kWorkRate = 1000.0;
    static constexpr double kDecimCutoffHz = 300.0;
    static constexpr double kDcHz = 3.0;
    static constexpr int kWindow = 1024;
    static constexpr int kHop = 128;
    static constexpr float kPeakOverMedian = 6.0f;
    static constexpr float kPeakOverRunnerUp = 2.5f;
    static constexpr float kMinAmplitude = 0.015f;
    static constexpr double kToleranceFrac = 0.005;
    static constexpr double kToleranceMinHz = 1.0;
    static constexpr int kLockHits = 2;
    static constexpr int kDropMisses = 4;
    static constexpr double kDcsBitRate = 134.4;
    static constexpr double kDcsClockGain = 0.05;
    static constexpr uint32_t kDcsPeriodBits = 69;
    static constexpr uint32_t kDcsHoldBits = 69;
    static constexpr uint32_t kDcsMinWeight = 7;
    static constexpr uint32_t kDcsMaxWeight = 16;
    static constexpr uint32_t kGolayGen = 0xC75;
    static constexpr uint32_t kGolayGenAlt = 0xAE3;
    static constexpr double kPi = 3.14159265358979323846;

    static constexpr std::array<uint16_t, 50> kTones = {
        670, 693, 719, 744, 770, 797, 825, 854, 885, 915, 948, 974, 1000, 1035, 1072,
        1109, 1148, 1188, 1230, 1273, 1318, 1365, 1413, 1462, 1514, 1567, 1598, 1622,
        1655, 1679, 1713, 1738, 1773, 1799, 1835, 1862, 1899, 1928, 1966, 1995, 2035,
        2065, 2107, 2181, 2257, 2291, 2336, 2418, 2503, 2541,
    };

    void buildFilter(float rate) {
        coeff_.assign(kTaps, 0.f);
        const double fc = kDecimCutoffHz / static_cast<double>(rate);
        const double center = (kTaps - 1) / 2.0;
        double total = 0.0;
        for (int i = 0; i < kTaps; ++i) {
            const double t = i - center;
            const double x = 2.0 * fc * t;
            const double sinc = std::abs(x) < 1.e-9 ? 1.0 : std::sin(kPi * x) / (kPi * x);
            const double u = static_cast<double>(i) / (kTaps - 1);
            const double window = 0.35875 - 0.48829 * std::cos(2.0 * kPi * u)
                + 0.14128 * std::cos(4.0 * kPi * u) - 0.01168 * std::cos(6.0 * kPi * u);
            const double value = 2.0 * fc * sinc * window;
            coeff_[i] = static_cast<float>(value);
            total += value;
        }
        const double norm = total != 0.0 ? 1.0 / total : 1.0;
        for (float& c : coeff_) c = static_cast<float>(c * norm);
        history_.assign(kTaps * 2, 0.f);
    }

    static std::complex<float> goertzel(const std::array<float, kWindow>& samples, double hz, double rate) {
        const double w = 2.0 * kPi * hz / rate;
        const double sinW = std::sin(w);
        const double cosW = std::cos(w);
        const double coeff = 2.0 * cosW;
        double s1 = 0.0;
        double s2 = 0.0;
        for (float sample : samples) {
            const double s = static_cast<double>(sample) + coeff * s1 - s2;
            s2 = s1;
            s1 = s;
        }
        return {static_cast<float>(s1 - cosW * s2), static_cast<float>(sinW * s2)};
    }

    bool onFrequency(int index) const {
        if (!havePrev_) return false;
        const double hz = static_cast<double>(kTones[index]) / 10.0;
        const double perHz = 2.0 * kPi * kHop / workRate_;
        const auto turned = std::arg(bins_[index] * std::conj(prevBins_[index]));
        const double residual = static_cast<double>(turned) - hz * perHz;
        const double wrapped = residual - 2.0 * kPi * std::round(residual / (2.0 * kPi));
        return std::abs(wrapped / perHz) <= std::max(hz * kToleranceFrac, kToleranceMinHz);
    }

    void evaluate() {
        for (int i = 0; i < kWindow; ++i) {
            int index = tonePos_ + i;
            if (index >= kWindow) index -= kWindow;
            scratch_[i] = toneHist_[index] * window_[i];
        }
        constexpr float norm = 4.f / static_cast<float>(kWindow);
        int best = 0;
        for (int i = 0; i < static_cast<int>(kTones.size()); ++i) {
            bins_[i] = goertzel(scratch_, static_cast<double>(kTones[i]) / 10.0, workRate_);
            mags_[i] = std::abs(bins_[i]) * norm;
            if (mags_[i] > mags_[best]) best = i;
        }
        const float peak = mags_[best];
        float runnerUp = 0.f;
        for (int i = 0; i < static_cast<int>(kTones.size()); ++i) {
            if (i != best) runnerUp = std::max(runnerUp, mags_[i]);
        }
        sorted_ = mags_;
        std::sort(sorted_.begin(), sorted_.end());
        const float median = std::max(sorted_[sorted_.size() / 2], 1.e-12f);
        int seen = 0;
        if (peak >= kMinAmplitude && peak >= median * kPeakOverMedian
            && peak >= runnerUp * kPeakOverRunnerUp && onFrequency(best)) {
            seen = kTones[best];
        }
        prevBins_ = bins_;
        havePrev_ = true;
        // Lock hysteresis: a run of windows agreeing on a tone to lock, a run
        // of misses to drop it.
        if (seen != 0 && seen == candidate_) {
            ++hits_;
        } else {
            candidate_ = seen;
            hits_ = 1;
        }
        if (candidate_ != 0 && hits_ >= kLockHits) {
            lockedTone_ = candidate_;
            misses_ = 0;
        }
        if (lockedTone_ != 0) {
            if (seen == lockedTone_) {
                misses_ = 0;
            } else if (++misses_ >= kDropMisses) {
                lockedTone_ = 0;
                misses_ = 0;
            }
        }
    }

    static uint32_t syndromeWith(uint32_t word, uint32_t generator) {
        uint32_t remainder = word & 0x7FFFFFu;
        for (int i = 22; i >= 11; --i) {
            if (remainder & (1u << i)) remainder ^= generator << (i - 11);
        }
        return remainder & 0x7FFu;
    }

    static bool plausibleDcsWord(uint32_t word) {
        const uint32_t weight = static_cast<uint32_t>(__builtin_popcount(word));
        return weight >= kDcsMinWeight && weight <= kDcsMaxWeight
            && (syndromeWith(word, kGolayGen) == 0 || syndromeWith(word, kGolayGenAlt) == 0);
    }

    void pushDcs(float x) {
        dcsAcc_ += x;
        dcsPhase_ += dcsInc_;
        if ((x > 0.f) != (dcsPrev_ > 0.f)) {
            const double err = dcsPhase_ < 0.5 ? dcsPhase_ : dcsPhase_ - 1.0;
            dcsPhase_ -= kDcsClockGain * err;
        }
        dcsPrev_ = x;
        if (dcsPhase_ < 1.0) return;
        dcsPhase_ -= 1.0;
        const bool bit = dcsAcc_ > 0.f;
        dcsAcc_ = 0.f;
        const bool aWordAgo = (dcsReg_ & 1u) != 0;
        dcsReg_ = (dcsReg_ >> 1) | (bit ? (1u << 22) : 0u);
        if (++dcsBits_ <= 23) return;
        if (bit == aWordAgo) {
            ++dcsPeriodRun_;
        } else {
            dcsPeriodRun_ = 0;
        }
        ++dcsIdle_;
        if (dcsPeriodRun_ >= kDcsPeriodBits && plausibleDcsWord(dcsReg_)) {
            dcsLocked_ = true;
            dcsIdle_ = 0;
        }
        if (dcsIdle_ > kDcsHoldBits) dcsLocked_ = false;
    }

    int factor_ = 48;
    double workRate_ = 1000.0;
    double dcAlpha_ = 0.0;
    double dcsInc_ = 0.1344;
    std::vector<float> coeff_;
    std::vector<float> history_;
    int writePos_ = 0;
    int decimCount_ = 0;
    double mean_ = 0.0;

    std::array<float, kWindow> window_{};
    std::array<float, kWindow> toneHist_{};
    std::array<float, kWindow> scratch_{};
    std::array<std::complex<float>, 50> bins_{};
    std::array<std::complex<float>, 50> prevBins_{};
    std::array<float, 50> mags_{};
    std::array<float, 50> sorted_{};
    int tonePos_ = 0;
    int filled_ = 0;
    int sinceEval_ = 0;
    bool havePrev_ = false;
    int candidate_ = 0;
    int hits_ = 0;
    int misses_ = 0;
    int lockedTone_ = 0;

    double dcsPhase_ = 0.0;
    float dcsAcc_ = 0.f;
    float dcsPrev_ = 0.f;
    uint32_t dcsReg_ = 0;
    uint32_t dcsBits_ = 0;
    uint32_t dcsPeriodRun_ = 0;
    uint32_t dcsIdle_ = 0;
    bool dcsLocked_ = false;
};

// Smooth audio gate for CTCSS tone squelch (5 ms ramp, like the main squelch).
class ToneGate {
public:
    void reset() { gain_ = 0.f; }

    void process(int16_t* pcm, size_t count, bool open, size_t channels = 1) {
        if (!pcm || channels == 0) return;
        const float target = open ? 1.f : 0.f;
        for (size_t i = 0; i + channels <= count; i += channels) {
            gain_ += std::clamp(target - gain_, -1.f / 240.f, 1.f / 240.f);
            for (size_t c = 0; c < channels; ++c) {
                pcm[i + c] = static_cast<int16_t>(std::lround(pcm[i + c] * gain_));
            }
        }
    }

private:
    float gain_ = 0.f;
};
