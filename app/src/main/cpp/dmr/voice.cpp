#include "voice.h"
#include <algorithm>
#include <cmath>

namespace dmr {
namespace {
// 4 kHz low-pass at 48 kHz. Split the Blackman-windowed sinc into six
// fractional delays and normalize each phase to preserve DC exactly.
const auto coefficients = [] {
    constexpr int phases = VoiceInterpolator::phases;
    constexpr int taps = VoiceInterpolator::taps;
    constexpr int order = phases * taps - 1;
    constexpr double pi = 3.141592653589793;
    std::array<std::array<float, taps>, phases> bank{};
    for (int phase = 0; phase < phases; ++phase) {
        double sum = 0;
        for (int i = 0; i < taps; ++i) {
            const int n = i * phases + phase;
            const double x = pi * (n - order * 0.5) / phases;
            const double a = 2 * pi * n / order;
            const double window = 0.42 - 0.5 * std::cos(a) + 0.08 * std::cos(2 * a);
            const double weight = window * std::sin(x) / x;
            bank[phase][i] = static_cast<float>(weight);
            sum += weight;
        }
        for (float& weight : bank[phase]) weight /= static_cast<float>(sum);
    }
    return bank;
}();
} // namespace

VoiceInterpolator::Block VoiceInterpolator::process(int16_t sample) {
    std::move_backward(history_.begin(), history_.end() - 1, history_.end());
    history_.front() = sample;
    Block result;
    for (int phase = 0; phase < phases; ++phase) {
        float sum = 0;
        for (int i = 0; i < taps; ++i) sum += history_[i] * coefficients[phase][i];
        result[phase] = static_cast<int16_t>(std::lround(std::clamp(sum, -32768.f, 32767.f)));
    }
    return result;
}

void VoiceOutput::reset() {
    head_ = count_ = 0;
    cursor_ = pcm_.size();
    phase_ = tail_ = 0;
    filter_.reset();
    mbe_initMbeParms(&current_, &previous_, &enhanced_);
}

void VoiceOutput::push(const Bits& burst) {
    // Keep the old limit of one burst plus one frame of timing headroom.
    if (count_ * pcm_.size() > cursor_) reset();
    for (int frame = 0; frame < 3; ++frame) {
        auto& bits = frames_[(head_ + count_) % frames_.size()];
        for (int k = 0; k < 72; ++k) {
            const int n = frame * 72 + k;
            bits[k] = burst[n < 108 ? n : n + 48];
        }
        ++count_;
    }
}

void VoiceOutput::decodeNextFrame() {
    const auto& bits = frames_[head_];
    char encoded[4][24]{}, data[49]{}, errors[64]{};
    for (int k = 0; k < 72; ++k) {
        const int index = 18 * (k % 4) + k / 4;
        const int row = index < 24 ? 0 : index < 47 ? 1 : index < 58 ? 2 : 3;
        constexpr int end[] = {23, 46, 57, 71};
        encoded[row][end[row] - index] = bits[k];
    }
    int e1 = 0, e2 = 0;
    mbe_processAmbe3600x2450Frame(pcm_.data(), &e1, &e2, errors, encoded, data,
                                  &current_, &previous_, &enhanced_, 3);
    head_ = (head_ + 1) % frames_.size();
    --count_;
    cursor_ = 0;
}

int16_t VoiceOutput::next() {
    if (phase_ == 0) {
        // Decode at the first requested sample of each 20 ms frame.
        if (cursor_ == pcm_.size() && count_) decodeNextFrame();
        if (cursor_ < pcm_.size()) {
            output_ = filter_.process(pcm_[cursor_++]);
            tail_ = VoiceInterpolator::taps - 1;
        } else {
            if (!tail_) return 0;
            output_ = filter_.process(0);
            --tail_;
        }
    }
    const auto value = output_[phase_];
    phase_ = (phase_ + 1) % VoiceInterpolator::phases;
    return value;
}
} // namespace dmr
