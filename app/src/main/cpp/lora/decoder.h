#pragma once
#include "frame.h"
#include <cmath>
#include <complex>

namespace lora {
struct Profile {
    int sf, bandwidth, sync;
};

class Decoder {
    using Complex = std::complex<float>;
    static constexpr int MaxBins = 4096;
    enum class State { Search, Preamble, Delimiter, Data };
    Profile profile_{};
    State state_{};
    int bins_, position_, remaining_, clock_, repeats_, sync_, syncDigits_;
    Complex sum_, previous_, older_;
    // Four samples per chip let the synchronizer adjust the window by 1/4 chip.
    Complex ring_[4 * MaxBins], reference_[MaxBins], corrected_[MaxBins];
    Complex fft_[MaxBins], roots_[MaxBins / 2];
    int reverse_[MaxBins];
    float up_, down_;
    Frame frame_;

    struct Peak { float bin; bool strong; };
    Peak peak(bool down);
    bool symbol();
    void search();

public:
    void reset(Profile profile);

    // In single-candidate mode return the consumed prefix on completion
    // or loss of sync. Zero means more IQ is needed for the same candidate.
    template<class Publish>
    size_t process(const uint8_t* iq, size_t length, int rate, Publish publish, bool single = false) {
        for (size_t i = 0; i + 1 < length; i += 2) {
            sum_ += Complex(iq[i] - 127.5f, iq[i+1] - 127.5f);
            clock_ += 4 * profile_.bandwidth;
            if (clock_ < rate) continue;
            clock_ -= rate;
            ring_[position_] = older_ + previous_ + sum_;
            older_ = previous_;
            previous_ = sum_;
            sum_ = {};
            position_ = (position_ + 1) & (4 * bins_ - 1);
            if (--remaining_ == 0) {
                if (symbol()) publish(frame_.packet());
                if (single && state_ == State::Search) return i + 2;
            }
        }
        return 0;
    }
};
}
