#pragma once
#include "decoder.h"
#include <algorithm>
#include <cstdint>

namespace lora {
// At 2.88 MS/s the 24 SF/BW pairs have just nine distinct symbol
// periods. Test repetition first, then measure the slope of the chirp.
class Receiver {
    using Complex = std::complex<float>;
    static constexpr int Points = 64;
    static constexpr int Mask = 131071;
    static constexpr float Rate = 960000.f;
    struct Slope {
        Profile profile;
        Complex rotations[Points];
    };
    struct Period {
        int samples, delay, count;
        uint32_t due;
        int offsets[Points];
        Slope candidates[4];
    };
    Period periods_[9];
    int count_ = 0;
    Complex ring_[Mask + 1];
    uint32_t pos_ = 0, nextCheck_ = 0;
    Complex sum_{};
    // Symmetric half-band FIR at 960 kHz. Only the preamble detector needs
    // this filter. Keep the original IQ for symbol timing and demodulation.
    Complex previous_{}, older_{};
    int partial_ = 0;
    bool active_ = false;
    Decoder decoder_;

    Complex filter(Complex sample) {
        // 1:2:1 half-band response. Detection scores are scale invariant.
        const auto result = (sample + older_) + (previous_ + previous_);
        older_ = previous_;
        previous_ = sample;
        return result;
    }

    void restart() {
        pos_ = partial_ = 0;
        sum_ = {};
        active_ = false;
        previous_ = older_ = {};
        for (int i = 0; i < count_; ++i)
            periods_[i].due = 2 * periods_[i].samples;
        nextCheck_ = periods_[0].due;
    }

    bool detect(const Period& period) {
        Complex repeat{};
        float energy = 0;
        for (int j : period.offsets) {
            const auto a = ring_[(pos_ - j) & Mask];
            const auto b = ring_[(pos_ - j - period.samples) & Mask];
            repeat += a * std::conj(b);
            energy += std::norm(a) + std::norm(b);
        }
        if (std::norm(repeat) <= .05f * energy * energy) return false;

        // At a quarter-period delay an upchirp produces a tone near BW/4
        // for three quarters of the window. Reject carriers and harmonics.
        Complex product[Points];
        float power = 0;
        for (int i = 0; i < Points; ++i) {
            const auto j = pos_ - period.offsets[i];
            product[i] = ring_[j & Mask] * std::conj(ring_[(j - period.delay) & Mask]);
            power += std::norm(product[i]);
        }
        int best = -1;
        float score = .18f * Points * power;
        for (int k = 0; k < period.count; ++k) {
            Complex dot{};
            for (int i = 0; i < Points; ++i)
                dot += product[i] * period.candidates[k].rotations[i];
            if (std::norm(dot) > score) {
                score = std::norm(dot);
                best = k;
            }
        }
        if (best < 0) return false;
        decoder_.reset(period.candidates[best].profile);
        return true;
    }

public:
    void reset(Profile filter) {
        count_ = 0;
        if (filter.sf && filter.bandwidth) {
            decoder_.reset(filter);
            return;
        }
        for (int exponent = 0; exponent < 9; ++exponent) {
            auto& p = periods_[count_];
            const double period = (128 << exponent) * double(Rate) / 500000;
            p.samples = std::lround(period);
            p.delay = std::lround(period / 4);
            p.count = 0;
            // Stratified offsets avoid aliasing the higher SFs into DC.
            for (int i = 0; i < Points; ++i)
                p.offsets[i] = 1 + (i * 64 + ((i * 37 + i * i * 7) & 63)) * p.samples / (64 * Points);
            for (int shift = 0; shift < 4; ++shift) {
                const int sf = 7 + exponent - shift;
                const int bw = 500000 >> shift;
                if (sf < 7 || sf > 12 || (filter.sf && filter.sf != sf) ||
                    (filter.bandwidth && filter.bandwidth != bw)) continue;
                auto& slope = p.candidates[p.count++];
                slope.profile = {sf, bw, filter.sync};
                const double step = 6.283185307179586 * bw * p.delay / (period * Rate);
                for (int i = 0; i < Points; ++i)
                    slope.rotations[i] = std::polar(1.f, float(step * p.offsets[i]));
            }
            if (p.count) ++count_;
        }
        restart();
    }

    template<class Publish>
    void process(const uint8_t* iq, size_t length, int rate, Publish publish) {
        if (!count_) {
            decoder_.process(iq, length, rate, publish);
            return;
        }
        size_t i = 0;
        while (i + 1 < length) {
            if (active_) {
                const auto consumed = decoder_.process(iq + i, length - i, rate, publish, true);
                if (!consumed) return;
                i += consumed;
                restart();
                continue;
            }
            sum_ += Complex(iq[i] - 127.5f, iq[i+1] - 127.5f);
            i += 2;
            if (++partial_ != 3) continue;
            ring_[pos_ & Mask] = filter(sum_);
            ++pos_;
            sum_ = {};
            partial_ = 0;
            if (pos_ != nextCheck_) continue;
            // Only visit the bank at a scheduled boundary. Relative distances
            // remain valid when the unsigned sample counter wraps.
            uint32_t nearest = UINT32_MAX;
            for (int k = 0; k < count_; ++k) {
                auto& p = periods_[k];
                if (pos_ == p.due) {
                    if (detect(p)) {
                        active_ = true;
                        break;
                    }
                    p.due += p.samples / 2;
                }
                nearest = std::min(nearest, p.due - pos_);
            }
            nextCheck_ = pos_ + nearest;
        }
    }
};
}
