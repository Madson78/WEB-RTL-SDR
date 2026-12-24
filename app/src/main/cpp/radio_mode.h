#pragma once
#include "dsp_profiles.h"

// IDs shared with DemodulationMode.nativeId and the generated DSP profiles.
namespace RadioMode {
enum Id : unsigned char { WFM, AM, NFM, USB, LSB, CW };
static_assert(DspProfiles::modes.size() == CW + 1);
inline constexpr bool valid(int mode) { return mode >= WFM && mode <= CW; }
inline constexpr bool sideband(int mode) { return mode == USB || mode == LSB; }
inline constexpr bool productDetector(int mode) { return sideband(mode) || mode == CW; }
inline constexpr bool fm(int mode) { return mode == WFM || mode == NFM; }

inline int passbandOffset(int mode, int bandwidth) {
    if (!sideband(mode)) return 0;
    const auto& profile = DspProfiles::modes[mode];
    const int edge = (mode == USB ? profile.offsetHz : -profile.offsetHz) - profile.bandwidthHz / 2;
    return (mode == USB ? 1 : -1) * (edge + bandwidth / 2);
}
}
