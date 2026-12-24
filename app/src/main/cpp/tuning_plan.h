#pragma once
#include <algorithm>
#include <cstdint>
#include "radio_mode.h"

// Publish mode and mixer frequency together, including when a mode change
// moves the tuner without changing the frequency shown to the user.
struct TuningPlan {
    uint32_t centerHz;
    int16_t offsetHz;
    uint8_t mode;
    bool hardwareRetune;

    int64_t frequencyHz() const { return int64_t(centerHz) + offsetHz; }
    uint64_t packed() const { return (uint64_t(centerHz) << 32) | uint32_t(offsetHz); }

    static constexpr int shiftHz(int mode) {
        switch (mode) {
            case RadioMode::AM: return 20000; // AM: up to 10 kHz either side
            case RadioMode::USB: case RadioMode::LSB: case RadioMode::CW: return 10000; // USB, LSB, CW
            default: return 0; // WFM and NFM (including raw LoRa IQ)
        }
    }

    static TuningPlan forFrequency(int64_t frequencyHz, int64_t currentCenterHz, int mode = RadioMode::WFM) {
        const int64_t hz = std::clamp<int64_t>(frequencyHz, 500000, 1766000000);
        int shift = shiftHz(mode);
        // First Hz of each new RF region. Keep the LO in the selected region
        // even when rtl_tcp does not report the dongle model. V4 notch ranges
        // end inclusively at 2.2, 112 and 242 MHz (see tuner_r82xx.c).
        constexpr int boundaries[] = {2200001, 24000000, 28800000, 85000000,
                                      112000001, 172000000, 242000001, 250000000,
                                      345000001, 1766000001};
        for (int edge : boundaries) {
            if (hz < edge && hz + shift >= edge) {
                shift = -shift;
                break;
            }
        }
        const auto center = static_cast<uint32_t>(hz + shift);
        return {center, static_cast<int16_t>(-shift), static_cast<uint8_t>(mode), currentCenterHz != center};
    }
};
static_assert(sizeof(TuningPlan) == sizeof(uint64_t));
