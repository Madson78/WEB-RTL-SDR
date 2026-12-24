#pragma once

#include <cmath>
#include <complex>
#include <cstdint>

// Single writer on the IQ callback. Estimate over every block, including those
// between FFT frames, so periodic signals cannot alias to DC at the display FPS.
class SpectrumDc {
    std::complex<float> estimate{};
    // ADC bias persists across RF retunes. Restarting the slow estimator on
    // every swipe step leaves an uncorrected DC trail in waterfall history.

public:
    void reset() { estimate = {}; }

    std::complex<float> update(const uint8_t* iq, uint32_t bytes, int sampleRate) {
        const auto count = bytes / 2;
        if (!count) return estimate;
        uint32_t i = 0, q = 0;
        for (uint32_t k = 0; k < count; ++k) {
            i += iq[2 * k];
            q += iq[2 * k + 1];
        }
        const std::complex<float> mean(i / float(count) - 127.5f, q / float(count) - 127.5f);
        // 0.5 Hz pole on the sample clock. The largest measured RTL V4 offset
        // was ~0.17 ADC counts. Don't track large coherent carriers as bias.
        constexpr float limit = 0.2f;
        const float alpha = -std::expm1(-3.14159265f * count / sampleRate);
        const auto next = estimate + alpha * (mean - estimate);
        if (std::norm(next) <= limit * limit) estimate = next;
        return estimate;
    }

    // A constant times the Hann window contributes to DC and its two
    // neighbours. Ignore the tiny side lobes of the symmetric (N-1) window.
    // Return the FFT contribution in the same units as the normalized IQ.
    static std::complex<float> contribution(std::complex<float> bias, int bin, int size) {
        return bias * ((bin == 0 ? 0.5f : -0.25f) * (size - 1) / 128.0f);
    }
};
