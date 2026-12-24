#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include "frequency_mixer.h"
#include "iq_decimator.h"
#include "channel_iq_tap.h"
#include "channel_filter.h"
#include "fm_stereo_decoder.h"
#include "rds_decoder.h"

class WfmDemodulator {
public:
    static constexpr int inputSampleRate = DspProfiles::iqRate;
    static constexpr int channelBandwidthHz = DspProfiles::modes[0].bandwidthHz;
    void reset();
    void setBandwidth(int hz) { bandwidth_ = hz; if (hz < channelBandwidthHz) channel_.configure(hz, DspProfiles::channelRate, 161); }
    void setFrequencyOffset(int hz) { mixer_.setOffset(hz); }
    // Keep the audio filters running; ignore only the first cross-tuning phase difference.
    void retune() { discardPhaseOnce_ = true; }
    void setStereo(bool enabled) { stereoEnabled_ = enabled; }
    void setDeemphasisUs(int us) { decoder_.setDeemphasisUs(us); }
    void setDcRemoval(bool enabled) { decoder_.setDcRemoval(enabled); }
    bool stereoLocked() const { return decoder_.locked(); }
    void resetRds() { rds_.reset(); }
    RdsSnapshot rdsSnapshot() const { return rds_.snapshot(); }
    // Input: interleaved unsigned 8-bit IQ at 2.4 Msps. Output: interleaved L/R at 48 kHz.
    // Capacity and return value are int16 sample counts (two per audio frame).
    size_t process(const uint8_t* iq, size_t byteCount, int16_t* output, size_t capacity, ChannelIqTap* tap = nullptr);

private:
    FrequencyMixer mixer_;
    IqDecimator decimator_;
    ChannelFilter channel_;
    int bandwidth_ = channelBandwidthHz;
    float previousI_ = 0.0f;
    float previousQ_ = 0.0f;
    bool havePrevious_ = false;
    bool discardPhaseOnce_ = false;
    float lastPhase_ = 0.0f;
    FmStereoDecoder decoder_;
    RdsDecoder rds_;
    bool stereoEnabled_ = false;
};
