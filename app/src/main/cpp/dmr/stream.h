#pragma once
#include "decoder.h"
#include <atomic>
#include <chrono>
#include <mutex>

namespace dmr {
// The IQ callback owns all mutable DSP state. UI reads a completed snapshot;
// the producer never waits for the UI and publishes only changes.
class Stream {
public:
    struct Published {
        Snapshot state{};
        int64_t frequency = 0, clock = 0, wallMs = 0;
    };

    void enable(bool on) {
        std::lock_guard<std::mutex> lock(mutex_);
        const auto old = generation_.load();
        if (bool(old & 1) == on) return;
        generation_.store(old+1);
        published_ = {};
    }

    bool enabled() const { return (generation_.load() & 1) != 0; }

    void selectSlot(int slot) { if (slot >= 0 && slot <= 2) slot_.store(slot); }
    void clearHistory() { clear_.store(true); }

    Published read() {
        std::lock_guard<std::mutex> lock(mutex_);
        return published_;
    }

    bool begin(uint64_t session, uint64_t tuning) {
        const auto current = generation_.load();
        if (!(current & 1)) return false;
        if (current != active_ || session_ != session || tuning_ != tuning) {
            active_ = current;
            session_ = session;
            tuning_ = tuning;
            decoder_.reset();
        }
        decoder_.select(slot_.load());
        if (clear_.exchange(false)) decoder_.clearHistory();
        return true;
    }

    void process(const float* discriminator, int16_t* pcm, size_t count) {
        decoder_.process(discriminator,pcm,count);
        if (revision_ == decoder_.revision()) return;
        std::unique_lock<std::mutex> lock(mutex_,std::try_to_lock);
        if (!lock || generation_.load() != active_) return;
        revision_ = decoder_.revision();
        const auto now = std::chrono::system_clock::now().time_since_epoch();
        published_ = {decoder_.snapshot(),int64_t(tuning_ >> 32)+int32_t(tuning_),
            decoder_.clock(),std::chrono::duration_cast<std::chrono::milliseconds>(now).count()};
    }

private:
    std::mutex mutex_;
    Published published_{};
    std::atomic<uint32_t> generation_{0};
    std::atomic<int> slot_{0};
    std::atomic<bool> clear_{false};
    Decoder decoder_;
    uint32_t active_ = 0;
    uint64_t session_ = 0, tuning_ = 0, revision_ = 0;
};
} // namespace dmr
