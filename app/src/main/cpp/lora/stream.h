#pragma once
#include "receiver.h"
#include "dsp_profiles.h"
#include <atomic>
#include <mutex>
#include <chrono>

namespace lora {
class Stream {
    static_assert(DspProfiles::iqRate == 2880000);
    static constexpr uint32_t Enabled = 1u << 31;
    static Profile unpack(uint32_t config) {
        return {int(config & 15), int((config >> 13) & 15) * 62500, int((config >> 4) & 511) - 1};
    }
    Receiver decoder_;
    std::atomic<uint64_t> config_{0};
    uint64_t active_ = 0, session_ = 0, tuning_ = 0;
    size_t remainder_ = 0;
    std::mutex mutex_;
    // Keep bursts between UI polls, including short periods with the screen off.
    struct Received { Packet packet; int64_t timeMs; };
    std::array<Received, 64> history_;
    uint64_t publishedSession_ = 0, publishedTuning_ = 0;
    uint32_t count_ = 0;

public:
    void select(int sf, int bandwidth, int sync) {
        std::lock_guard<std::mutex> lock(mutex_);
        count_ = 0;
        // Generation distinguishes disable/re-enable between consecutive IQ blocks.
        uint64_t value = ((config_.load() >> 32) + 1) << 32;
        // SF/BW zero and sync -1 are wildcards. SF -1 disables reception.
        const bool validWidth = !bandwidth || bandwidth == 62500 || bandwidth == 125000 ||
            bandwidth == 250000 || bandwidth == 500000;
        if ((!sf || (sf >= 7 && sf <= 12)) && validWidth && sync >= -1 && sync <= 255)
            value |= Enabled | ((bandwidth / 62500) << 13) | ((sync + 1) << 4) | sf;
        config_.store(value);
    }

    int bandwidth() const {
        const uint32_t config = config_.load();
        if (!(config & Enabled)) return 0;
        const int width = unpack(config).bandwidth;
        return width ? width : 500000;
    }

    // The selected frequency is the center of the RTL capture (TuningPlan).
    size_t process(const uint8_t* samples, size_t length, uint64_t session, uint64_t tuning) {
        const auto config = config_.load();
        if (!(config & Enabled)) return 0;
        if (config != active_ || session != session_ || tuning != tuning_) {
            active_ = config;
            session_ = session;
            tuning_ = tuning;
            remainder_ = 0;
            decoder_.reset(unpack(config));
            std::lock_guard<std::mutex> lock(mutex_);
            count_ = 0;
        }
        decoder_.process(samples, length, DspProfiles::iqRate, [&](const Packet& packet) {
            std::lock_guard<std::mutex> lock(mutex_);
            if (config != config_.load()) return;
            publishedSession_ = session;
            publishedTuning_ = tuning;
            const auto time = std::chrono::system_clock::now().time_since_epoch();
            history_[count_ % history_.size()] = {packet, std::chrono::duration_cast<std::chrono::milliseconds>(time).count()};
            ++count_;
        });
        // Maintain the playback clock with silence, skipping FM demodulation.
        constexpr int ratio = DspProfiles::iqRate / DspProfiles::audioRate;
        remainder_ += length / 2;
        const auto frames = remainder_ / ratio;
        remainder_ %= ratio;
        return frames;
    }

    uint32_t read(uint64_t session, uint64_t tuning, uint32_t known, Packet& out, int64_t& timeMs) {
        std::lock_guard<std::mutex> lock(mutex_);
        if (!count_ || count_ == known || publishedSession_ != session || publishedTuning_ != tuning) return 0;
        const uint32_t oldest = count_ > history_.size() ? count_ - history_.size() : 0;
        const auto next = known >= oldest && known < count_ ? known : oldest;
        const auto& received = history_[next % history_.size()];
        out = received.packet;
        timeMs = received.timeMs;
        return next + 1;
    }
};
}
