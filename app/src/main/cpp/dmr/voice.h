#pragma once
#include "protocol.h"
#include <cstddef>
extern "C" {
#include "third_party/mbelib/mbelib.h"
}

namespace dmr {
// Six output phases share one input history at the vocoder's 8 kHz rate.
class VoiceInterpolator {
public:
    static constexpr int phases = 6, taps = 48;
    using Block = std::array<int16_t, phases>;
    void reset() { history_.fill(0); }
    Block process(int16_t sample);
private:
    std::array<float, taps> history_{};
};

// A single selected slot delivers three 20 ms AMBE+2 frames every 60 ms.
// Keep only the current burst plus timing headroom. No unbounded audio queue.
class VoiceOutput {
public:
    void reset();
    void push(const Bits& burst);
    int16_t next();
private:
    mbe_parms current_{}, previous_{}, enhanced_{};
    using Frame = std::array<uint8_t, 72>;
    std::array<Frame, 4> frames_{};
    std::size_t head_ = 0, count_ = 0;
    std::array<short, 160> pcm_{};
    std::size_t cursor_ = pcm_.size();
    void decodeNextFrame();
    int phase_ = 0;
    VoiceInterpolator filter_;
    VoiceInterpolator::Block output_{};
    int tail_ = 0;
};
} // namespace dmr
