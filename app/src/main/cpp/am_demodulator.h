#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include "frequency_mixer.h"
#include "mono_audio_level.h"
#include "iq_decimator.h"
#include "channel_iq_tap.h"
#include "channel_filter.h"

class AmDemodulator {
public:
    static constexpr int inputSampleRate = DspProfiles::iqRate;
    static constexpr int channelBandwidthHz = DspProfiles::modes[1].bandwidthHz;
    void reset();
    void setBandwidth(int hz) { channel_.configure(hz, DspProfiles::channelRate, hz == channelBandwidthHz ? 161 : 641); }
    void setAudioAgc(bool enabled, bool rfChanged = false) { level_.setAutomatic(enabled, rfChanged); }
    void setFrequencyOffset(int hz) { mixer_.setOffset(hz); }
    // Input: interleaved unsigned 8-bit IQ at the configured IQ rate. Output: mono PCM at 48 kHz.
    size_t process(const uint8_t* iq, size_t byteCount, int16_t* output, size_t capacity, ChannelIqTap* tap = nullptr);

private:
    MonoAudioLevel level_;
    FrequencyMixer mixer_;
    IqDecimator decimator_;
    static constexpr int audioDecimation = DspProfiles::channelRate / DspProfiles::audioRate;
    ChannelFilter channel_;
    int audioCount_ = 0;
    float carrier_ = 0.0f;
    int warmupSamples_ = 960;
};
