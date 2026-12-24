#pragma once
#include <algorithm>
#include <array>
#include <atomic>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <mutex>
#include <string>
#include <vector>
#include "dsp_profiles.h"
// CW (Morse) decoder for product-detector audio where CW is heard as a keyed
// audio tone (700 Hz native RTL-TDM, ~750 Hz WebSDR). It combines:
//  - a lightweight automatic tone finder (450..1050 Hz) so stations that are
//    off-centre in the WebSDR CW passband are still copied cleanly;
//  - quadrature mixing plus a narrow two-pole low-pass for the keying envelope;
//  - an audio-RMS-referenced squelch gate so band noise is never decoded as
//    endless E/T pulses;
//  - adaptive peak/floor hysteresis with debounce and an adaptive dot-length
//    estimator converting marks/spaces into letters, digits and punctuation.
class CwDecoder {
public:
    CwDecoder() {
        for (int i = 0; i < kToneBlockSize; ++i) {
            toneWindow_[i] = 0.5f * (1.f - std::cos(kTwoPi * static_cast<float>(i) /
                                                   static_cast<float>(kToneBlockSize - 1)));
        }
        toneHz_ = kDefaultToneHz;
        baseToneHz_ = kDefaultToneHz;
        reportedToneHz_.store(toneHz_, std::memory_order_relaxed);
        phaseStep_ = kTwoPi * toneHz_ / static_cast<float>(DspProfiles::audioRate);
    }

    void setToneHz(float hz) {
        std::lock_guard<std::mutex> processLock(processMutex_);
        baseToneHz_ = std::clamp(hz, 200.f, 2000.f);
        toneHz_ = baseToneHz_;
        reportedToneHz_.store(toneHz_, std::memory_order_relaxed);
        phaseStep_ = kTwoPi * toneHz_ / static_cast<float>(DspProfiles::audioRate);
        phase_ = 0.f;
        i1_ = q1_ = i2_ = q2_ = 0.f;
    }

    float toneHz() const { return reportedToneHz_.load(std::memory_order_relaxed); }

    void reset() {
        std::lock_guard<std::mutex> processLock(processMutex_);
        toneHz_ = baseToneHz_;
        reportedToneHz_.store(toneHz_, std::memory_order_relaxed);
        phaseStep_ = kTwoPi * toneHz_ / static_cast<float>(DspProfiles::audioRate);
        phase_ = 0.f;
        i1_ = q1_ = i2_ = q2_ = 0.f;
        decimCount_ = 0;
        floor_ = 0.f;
        peak_ = 0.f;
        audioRmsSq_ = 0.f;
        gateOpen_ = false;
        gateHang_ = 0;
        gateCondTicks_ = 0;
        contrastOk_ = false;
        squelchRing_.fill(0.f);
        sqPos_ = 0;
        sqCount_ = 0;
        sqEvalTicks_ = 0;
        keyDown_ = false;
        pressPending_ = false;
        releasePending_ = false;
        pressStartMs_ = 0.0;
        releaseCandidateMs_ = 0.0;
        lastReleaseMs_ = -1.0;
        nowMs_ = 0.0;
        dotMs_ = 60.0;
        symbols_.clear();
        symbolGaps_.clear();
        pendingSpace_ = false;
        toneAccum_ = 0.f;
        toneDecimCount_ = 0;
        toneWritePos_ = 0;
        tonePushCount_ = 0;
        std::lock_guard<std::mutex> lock(mutex_);
        text_.clear();
        chars_ = 0;
    }
    // Feed interleaved stereo int16 PCM at 48 kHz (left channel is decoded).
    void process(const int16_t* pcm, size_t int16Count) {
        if (!pcm) return;
        std::lock_guard<std::mutex> processLock(processMutex_);
        for (size_t i = 0; i + 1 < int16Count; i += 2) {
            const float x = static_cast<float>(pcm[i]) / 32768.f;
            updateToneEstimator(x);
            const float mix = x;
            phase_ += phaseStep_;
            if (phase_ >= kTwoPi) phase_ -= kTwoPi;
            const float lo = mix * std::cos(phase_);
            const float lq = mix * std::sin(phase_);
            // Two cascaded one-pole low-passes at ~30 Hz composite bandwidth.
            i1_ += kLpAlpha * (lo - i1_);
            q1_ += kLpAlpha * (lq - q1_);
            i2_ += kLpAlpha * (i1_ - i2_);
            q2_ += kLpAlpha * (q1_ - q2_);
            const float mag = std::hypot(i2_, q2_) * 2.f;
            // Smooth broadband RMS for the squelch gate.
            audioRmsSq_ += kRmsAlpha * (x * x - audioRmsSq_);
            if (++decimCount_ < kDecim) continue;
            decimCount_ = 0;
            processEnvelope(mag);
        }
    }
    int snapshot(char* output, int maxLen, int* wpm, int* chars) {
        std::lock_guard<std::mutex> processLock(processMutex_);
        std::lock_guard<std::mutex> lock(mutex_);
        const int count = static_cast<int>(text_.size());
        const int copied = maxLen > 1 ? std::min(count, maxLen - 1) : 0;
        if (output && maxLen > 0) {
            if (copied > 0) std::memcpy(output, text_.data(), static_cast<size_t>(copied));
            output[copied] = '\0';
        }
        if (wpm) *wpm = std::clamp(static_cast<int>(std::lround(1200.0 / dotMs_)), 0, 999);
        if (chars) *chars = chars_;
        return copied;
    }
private:
    static constexpr float kTwoPi = 6.28318530717958647692f;
    static constexpr float kDefaultToneHz = 725.f;
    static constexpr float kLpAlpha = 0.0070f; // ~53 Hz one-pole; cascade ~34 Hz.
    static constexpr int kDecim = 24; // 2 kHz envelope work rate (0.5 ms tick).
    static constexpr float kRmsAlpha = 0.001f;   // ~21 ms RMS time constant.
    static constexpr int kGateHangTicks = 1600;  // 800 ms hang keeps gaps open.
    static constexpr int kSquelchWindow = 1024;  // 512 ms at 2 kHz ticks.
    static constexpr int kSquelchMinFill = 256;  // need at least 128 ms of history.
    static constexpr int kSquelchEvalTicks = 16; // re-evaluate every 8 ms.
    static constexpr int kSquelchSamples = 128;
    static constexpr float kContrastRatio = 12.0f;
    static constexpr float kContrastToneRatio = 1.20f;
    static constexpr float kContrastMinPeak = 0.015f;
    static constexpr float kMinRange = 0.006f;
    static constexpr double kMinDotMs = 15.0;
    static constexpr double kMaxDotMs = 400.0;
    static constexpr double kDebounceMs = 9.0;

    // Automatic tone estimator: 8 kHz decimated, 1024-sample Hann window.
    static constexpr int kToneDecim = 6;
    static constexpr int kToneBlockSize = 1024;
    static constexpr int kToneEvalHop = 512;
    static constexpr int kToneBins = 61;
    static constexpr float kToneLoHz = 450.f;
    static constexpr float kToneStepHz = 10.f;
    static constexpr float kToneSampleRate = static_cast<float>(DspProfiles::audioRate) /
                                             static_cast<float>(kToneDecim);

    static const char* pattern(char c) {
        switch (c) {
            case 'A': return ".-"; case 'B': return "-..."; case 'C': return "-.-.";
            case 'D': return "-.."; case 'E': return "."; case 'F': return "..-.";
            case 'G': return "--."; case 'H': return "...."; case 'I': return "..";
            case 'J': return ".---"; case 'K': return "-.-"; case 'L': return ".-..";
            case 'M': return "--"; case 'N': return "-."; case 'O': return "---";
            case 'P': return ".--."; case 'Q': return "--.-"; case 'R': return ".-.";
            case 'S': return "..."; case 'T': return "-"; case 'U': return "..-";
            case 'V': return "...-"; case 'W': return ".--"; case 'X': return "-..-";
            case 'Y': return "-.--"; case 'Z': return "--..";
            case '0': return "-----"; case '1': return ".----"; case '2': return "..---";
            case '3': return "...--"; case '4': return "....-"; case '5': return ".....";
            case '6': return "-...."; case '7': return "--..."; case '8': return "---..";
            case '9': return "----.";
            case '.': return ".-.-.-"; case ',': return "--..--"; case '?': return "..--..";
            case '/': return "-..-."; case '=': return "-...-"; case '+': return ".-.-.";
            case '-': return "-....-"; case ':': return "---..."; case '\'': return ".----.";
            case '(': return "-.--."; case ')': return "-.--.-"; case '@': return ".--.-.";
            default: return nullptr;
        }
    }
    static char decodeExact(const std::string& symbols) {
        for (int c = 32; c < 127; ++c) {
            const char* p = pattern(static_cast<char>(c));
            if (p && symbols == p) return static_cast<char>(c);
        }
        return 0;
    }
    static char decodePattern(const std::string& symbols) {
        const char exact = decodeExact(symbols);
        return exact ? exact : '?';
    }
    void appendChar(char c) {
        std::lock_guard<std::mutex> lock(mutex_);
        text_.push_back(c);
        if (text_.size() > 240) text_.erase(0, text_.size() - 240);
        if (c != ' ') ++chars_;
    }
    void finalizeChar() {
        if (symbols_.empty()) return;
        const char exact = decodeExact(symbols_);
        if (exact) {
            appendChar(exact);
        } else if (symbols_.size() >= 6) {
            // Sloppy keying occasionally merges two letters (e.g. "O2").
            // Prefer the split at the widest internal gap when both sides
            // form valid Morse characters.
            int bestSplit = -1;
            double bestGap = -1.0;
            for (size_t split = 2; split + 1 < symbols_.size(); ++split) {
                if (split >= 5 || symbols_.size() - split < 5) continue;
                if (!decodeExact(symbols_.substr(0, split)) ||
                    !decodeExact(symbols_.substr(split))) continue;
                const double gap = split < symbolGaps_.size() ? symbolGaps_[split] : 0.0;
                if (gap > bestGap) { bestGap = gap; bestSplit = static_cast<int>(split); }
            }
            if (bestSplit > 0) {
                appendChar(decodeExact(symbols_.substr(0, static_cast<size_t>(bestSplit))));
                appendChar(decodeExact(symbols_.substr(static_cast<size_t>(bestSplit))));
            } else {
                appendChar('?');
            }
        } else {
            appendChar('?');
        }
        symbols_.clear();
        symbolGaps_.clear();
    }
    void closeGap(double endMs) {
        if (lastReleaseMs_ < 0.0) return;
        const double gap = endMs - lastReleaseMs_;
        if (!symbols_.empty() && gap > 2.0 * dotMs_) {
            finalizeChar();
            pendingSpace_ = true;
        }
        if (symbols_.empty() && pendingSpace_ && gap > 5.0 * dotMs_) {
            appendChar(' ');
            pendingSpace_ = false;
        }
    }

    void updateToneEstimator(float x) {
        toneAccum_ += x;
        if (++toneDecimCount_ < kToneDecim) return;
        // Simple boxcar decimation is adequate for the 0.5..1.0 kHz audio band.
        const float avg = toneAccum_ / static_cast<float>(kToneDecim);
        toneAccum_ = 0.f;
        toneDecimCount_ = 0;
        pushToneSample(avg);
    }

    void pushToneSample(float avg) {
        toneRing_[toneWritePos_] = avg;
        toneWritePos_ = (toneWritePos_ + 1) & (kToneBlockSize - 1);
        ++tonePushCount_;
        if (tonePushCount_ >= kToneBlockSize &&
            (tonePushCount_ % kToneEvalHop) == 0) {
            evaluateTone();
        }
    }

    void evaluateTone() {
        float block[kToneBlockSize];
        for (int n = 0; n < kToneBlockSize; ++n) {
            const int idx = (toneWritePos_ + n) & (kToneBlockSize - 1);
            block[n] = toneRing_[idx] * toneWindow_[n];
        }
        std::array<float, kToneBins> power{};
        int best = 0;
        for (int k = 0; k < kToneBins; ++k) {
            const float freq = kToneLoHz + kToneStepHz * static_cast<float>(k);
            const float w = kTwoPi * freq / kToneSampleRate;
            const float coeff = 2.f * std::cos(w);
            float s1 = 0.f, s2 = 0.f;
            for (int n = 0; n < kToneBlockSize; ++n) {
                const float s0 = block[n] + coeff * s1 - s2;
                s2 = s1;
                s1 = s0;
            }
            const float p = std::max(0.f, s1 * s1 + s2 * s2 - coeff * s1 * s2);
            power[k] = p;
            if (p > power[best]) best = k;
        }
        std::array<float, kToneBins> sorted = power;
        std::sort(sorted.begin(), sorted.end());
        const float median = sorted[kToneBins / 4]; // robust against a strong tone
        if (power[best] < 1e-9f) return;
        const float ratio = power[best] / std::max(median, 1e-9f);
        const float amp = 4.f * std::sqrt(power[best]) / static_cast<float>(kToneBlockSize);
        const float rms = std::sqrt(std::max(audioRmsSq_, 0.f));
        if (ratio < 4.5f || amp < 0.018f || amp < 1.15f * rms) return;
        float delta = 0.f;
        if (best > 0 && best + 1 < kToneBins) {
            const float denom = power[best - 1] - 2.f * power[best] + power[best + 1];
            if (std::fabs(denom) > 1e-9f) {
                delta = std::clamp(0.5f * (power[best - 1] - power[best + 1]) / denom, -0.5f, 0.5f);
            }
        }
        const float fEst = kToneLoHz + kToneStepHz * (static_cast<float>(best) + delta);
        const float diff = fEst - toneHz_;
        if (std::fabs(diff) < 2.5f) return;
        if (ratio > 10.f && amp > 0.03f) {
            toneHz_ = std::clamp(fEst, 430.f, 1070.f);
        } else {
            toneHz_ = std::clamp(toneHz_ + 0.5f * diff, 430.f, 1070.f);
        }
        reportedToneHz_.store(toneHz_, std::memory_order_relaxed);
        phaseStep_ = kTwoPi * toneHz_ / static_cast<float>(DspProfiles::audioRate);
    }

    void releaseMark(double releaseMs) {
        const double duration = releaseMs - pressStartMs_;
        if (duration >= 0.25 * dotMs_ && duration <= 8.0 * dotMs_) {
            const double gapBefore = lastReleaseMs_ >= 0.0 ? pressStartMs_ - lastReleaseMs_ : 0.0;
            symbolGaps_.push_back(gapBefore);
            if (duration < 2.0 * dotMs_) {
                symbols_.push_back('.');
                dotMs_ += 0.08 * (duration - dotMs_);
            } else {
                symbols_.push_back('-');
                dotMs_ += 0.02 * (duration / 3.0 - dotMs_);
            }
            dotMs_ = std::clamp(dotMs_, kMinDotMs, kMaxDotMs);
        }
        lastReleaseMs_ = releaseMs;
        pendingSpace_ = false;
    }

    void updateSquelchContrast(float mag, float rms) {
        squelchRing_[sqPos_] = mag;
        sqPos_ = (sqPos_ + 1) & (kSquelchWindow - 1);
        if (sqCount_ < kSquelchWindow) ++sqCount_;
        if (++sqEvalTicks_ < kSquelchEvalTicks) return;
        sqEvalTicks_ = 0;
        if (sqCount_ < kSquelchMinFill) {
            contrastOk_ = false;
            return;
        }
        const int count = sqCount_;
        std::array<float, kSquelchSamples> vals{};
        for (int i = 0; i < kSquelchSamples; ++i) {
            const int offset = (i * (count - 1)) / (kSquelchSamples - 1);
            const int idx = (sqPos_ - count + offset + kSquelchWindow * 2) & (kSquelchWindow - 1);
            vals[i] = squelchRing_[idx];
        }
        std::sort(vals.begin(), vals.end());
        const float p20 = vals[kSquelchSamples / 5];
        const float p90 = vals[(kSquelchSamples * 9) / 10];
        // Keyed CW produces a strongly bimodal envelope: high marks (p90) and
        // quiet gaps (p20). Band noise (even with a constant carrier) stays
        // close to a Rayleigh distribution with p90/p20 around 3-5.
        const float contrast = p90 / std::max(p20, 0.0015f);
        contrastOk_ = contrast >= kContrastRatio &&
                      p90 >= kContrastMinPeak &&
                      p90 >= kContrastToneRatio * std::max(rms, 0.001f);
    }

    void processEnvelope(float mag) {
        nowMs_ += 1000.0 / static_cast<double>(DspProfiles::audioRate / kDecim);
        const float rms = std::sqrt(std::max(audioRmsSq_, 0.f));
        updateSquelchContrast(mag, rms);
        const bool wasOpen = gateOpen_;
        if (contrastOk_) {
            if (gateCondTicks_ < 3) ++gateCondTicks_;
            if (gateCondTicks_ >= 3) gateHang_ = kGateHangTicks;
        } else {
            gateCondTicks_ = 0;
            if (gateHang_ > 0) --gateHang_;
        }
        gateOpen_ = gateHang_ > 0;
        if (!gateOpen_) {
            // Let the trackers follow the idle noise floor so the next over
            // starts from a sane threshold.
            if (!wasOpen) {
                peak_ += 0.004f * (mag - peak_);
                floor_ += 0.004f * (mag - floor_);
            }
            // Feed an effective zero into the hysteresis logic to close any
            // active mark and emit pending spaces after a word gap.
            feedEnvelope(0.f);
            return;
        }
        if (mag < floor_) floor_ += 0.02f * (mag - floor_);
        else floor_ += 0.0018f * (mag - floor_);
        if (mag > peak_) peak_ += 0.14f * (mag - peak_);
        else peak_ += 0.0012f * (mag - peak_);
        feedEnvelope(mag);
    }

    void feedEnvelope(float mag) {
        const float range = peak_ - floor_;
        const float high = floor_ + 0.58f * range;
        const float low = floor_ + 0.38f * range;
        if (!keyDown_) {
            if (gateOpen_ && range > kMinRange && mag > high) {
                if (!pressPending_) {
                    pressPending_ = true;
                    pressStartMs_ = nowMs_;
                } else if (nowMs_ - pressStartMs_ >= kDebounceMs) {
                    pressPending_ = false;
                    closeGap(pressStartMs_);
                    keyDown_ = true;
                    pendingSpace_ = false;
                }
            } else {
                pressPending_ = false;
                closeGap(nowMs_);
            }
        } else if (!gateOpen_ || mag < low || range <= kMinRange * 0.7f) {
            if (!releasePending_) {
                releasePending_ = true;
                releaseCandidateMs_ = nowMs_;
            } else if (nowMs_ - releaseCandidateMs_ >= kDebounceMs) {
                releasePending_ = false;
                const double releaseMs = releaseCandidateMs_;
                keyDown_ = false;
                releaseMark(releaseMs);
            }
        } else {
            releasePending_ = false;
        }
    }

    float baseToneHz_ = kDefaultToneHz;
    float toneHz_ = kDefaultToneHz;
    std::atomic<float> reportedToneHz_{kDefaultToneHz};
    float phaseStep_ = kTwoPi * kDefaultToneHz / static_cast<float>(DspProfiles::audioRate);
    float phase_ = 0.f;
    float i1_ = 0.f, q1_ = 0.f, i2_ = 0.f, q2_ = 0.f;
    int decimCount_ = 0;
    float floor_ = 0.f;
    float peak_ = 0.f;
    float audioRmsSq_ = 0.f;
    bool gateOpen_ = false;
    int gateHang_ = 0;
    int gateCondTicks_ = 0;
    bool contrastOk_ = false;
    std::array<float, kSquelchWindow> squelchRing_{};
    int sqPos_ = 0;
    int sqCount_ = 0;
    int sqEvalTicks_ = 0;
    bool keyDown_ = false;
    bool pressPending_ = false;
    bool releasePending_ = false;
    double pressStartMs_ = 0.0;
    double releaseCandidateMs_ = 0.0;
    double lastReleaseMs_ = -1.0;
    double nowMs_ = 0.0;
    double dotMs_ = 60.0;
    std::string symbols_;
    std::vector<double> symbolGaps_;
    bool pendingSpace_ = false;

    float toneAccum_ = 0.f;
    int toneDecimCount_ = 0;
    std::array<float, kToneBlockSize> toneRing_{};
    std::array<float, kToneBlockSize> toneWindow_{};
    int toneWritePos_ = 0;
    uint64_t tonePushCount_ = 0;

    std::mutex processMutex_;
    std::mutex mutex_;
    std::string text_;
    int chars_ = 0;
};
