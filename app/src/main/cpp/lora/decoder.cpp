#include "decoder.h"

namespace lora {
constexpr double Tau = 6.283185307179586;

void Decoder::reset(Profile profile) {
    const bool reuseTables = profile_.sf == profile.sf;
    profile_ = profile;
    bins_ = 1 << profile.sf;
    clock_ = position_ = 0;
    previous_ = older_ = sum_ = {};
    search();
    if (reuseTables) return;
    for (int i = 0; i < bins_; ++i) {
        reference_[i] = std::polar(1.f, float(0.5 * Tau * i * (1. - double(i) / bins_)));
        if (i < bins_ / 2) roots_[i] = std::polar(1.f, float(-Tau * i / bins_));
        reverse_[i] = i ? (reverse_[i >> 1] >> 1) | ((i & 1) << (profile.sf - 1)) : 0;
    }
}

void Decoder::search() {
    state_ = State::Search;
    remaining_ = 4 * bins_;
    repeats_ = sync_ = syncDigits_ = 0;
}

Decoder::Peak Decoder::peak(bool down) {
    const auto* ref = state_ == State::Data ? corrected_ : reference_;
    float energy = 0;
    for (int i = 0; i < bins_; ++i) {
        const auto sample = ring_[(position_ + 4 * i) & (4 * bins_ - 1)];
        energy += std::norm(sample);
        fft_[reverse_[i]] = sample * (down ? std::conj(ref[i]) : ref[i]);
    }
    for (int half = 1; half < bins_; half *= 2) {
        const int stride = bins_ / (2 * half);
        for (int base = 0; base < bins_; base += 2 * half) {
            for (int j = 0; j < half; ++j) {
                auto& a = fft_[base + j];
                auto& b = fft_[base + j + half];
                const auto product = b * roots_[j * stride];
                b = a - product;
                a += product;
            }
        }
    }
    int k = 0;
    for (int i = 1; i < bins_; ++i)
        if (std::norm(fft_[i]) > std::norm(fft_[k])) k = i;
    const bool strong = std::norm(fft_[k]) > energy * (10.f + .025f * bins_);
    float bin = k >= bins_ / 2 ? k - bins_ : k;
    if (strong && state_ != State::Data) {
        // Jacobsen interpolation on the unwindowed, dechirped tone.
        const auto left = fft_[(k - 1) & (bins_ - 1)], right = fft_[(k + 1) & (bins_ - 1)];
        const auto den = 2.f * fft_[k] - left - right;
        if (std::norm(den) > 0) {
            const float delta = ((left - right) / den).real();
            if (std::abs(delta) < .6f) bin += delta;
        }
    }
    return {bin, strong};
}

bool Decoder::symbol() {
    remaining_ = 4 * bins_;
    const auto p = peak(state_ == State::Delimiter);
    switch (state_) {
    case State::Search:
        if (!p.strong) break;
        remaining_ -= std::lround(4 * p.bin);
        state_ = State::Preamble;
        break;
    case State::Preamble: {
        // The final two upchirps encode the two nibbles. A zero nibble
        // can be indistinguishable from a normal preamble upchirp.
        if (!p.strong) {
            if (repeats_ < 2 || (profile_.sync >= 0 && profile_.sync != sync_)) {
                search();
                break;
            }
            const auto down = peak(true);
            if (!down.strong) {
                search();
                break;
            }
            down_ = down.bin;
            state_ = State::Delimiter;
            break;
        }
        if (syncDigits_ == 0 && std::abs(p.bin) < 1.f) {
            up_ = p.bin;
            ++repeats_;
            break;
        }
        if (repeats_ < 2 || syncDigits_ >= 2) {
            search();
            break;
        }
        const float shift = p.bin - up_ + (p.bin < -1.f ? bins_ : 0);
        const int digit = std::lround(shift / 8);
        if (digit < 0 || digit > 15 || std::abs(shift - 8 * digit) >= 1.f) {
            search();
            break;
        }
        sync_ = (sync_ << 4) | digit;
        ++syncDigits_;
        break;
    }
    case State::Delimiter: {
        if (!p.strong || std::abs(down_ - p.bin) > 1.f) {
            search();
            break;
        }
        // Timing shifts the two slopes in opposite directions, carrier error shifts both equally.
        const float down = (p.bin + down_) * .5f;
        const float carrier = (up_ + down) * .5f;
        remaining_ += bins_ + std::lround(2 * (down - up_));
        const auto rotation = std::polar(1.f, float(-Tau * carrier / bins_));
        Complex phase(1, 0);
        for (int i = 0; i < bins_; ++i) {
            corrected_[i] = reference_[i] * phase;
            phase *= rotation;
        }
        state_ = State::Data;
        frame_.reset(profile_.sf, profile_.bandwidth, sync_);
        break;
    }
    case State::Data: {
        const auto result = frame_.push(int(p.bin) & (bins_ - 1));
        if (result != Frame::More) search();
        return result == Frame::Complete;
    }
    }
    return false;
}
}
