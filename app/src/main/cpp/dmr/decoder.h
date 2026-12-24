#pragma once
#include "protocol.h"
#include "voice.h"

namespace dmr {
// Wire values shared with DmrAudio in the Android snapshot.
enum class Audio { None = 0, Encrypted = 1, Unknown = 2, OtherSlot = 3, Playing = 4 };

struct Status {
    int slot = 0, kind = -1, color = -1; // slot 0 means an unnumbered mobile transmission
    Call call;
    int64_t at = 0;
    Audio audio = Audio::None;
};

struct Snapshot {
    std::array<Status,3> slots{};
    std::array<Status,24> history{};
    int historySize = 0;
    int64_t historyVersion = 0;
    int64_t frames = 0;
    int playing = 0;
};

// This object lives exclusively on the radio's IQ producer thread.
class Decoder {
public:
    Decoder();
    void reset();
    void select(int slot);
    void clearHistory();
    void process(const float* frequency, int16_t* mono, size_t count);
    const Snapshot& snapshot() const { return state_; }
    int64_t clock() const { return time_; }
    uint64_t revision() const { return revision_; }
private:
    static constexpr int rate = 48000, symbol = 10, slotSamples = 1440;
    static constexpr int filterSize = 101;
    struct Slot {
        EmbeddedLink link;
        int64_t next = 0;
        float offset = 0, deviation = 648;
        int remaining = 0;
        bool privacy = false, clearVoice = false;
    };
    struct Candidate {
        int64_t start = 0;
        const Sync* sync = nullptr;
        float score = 0, offset = 0, deviation = 648;
    };
    std::array<float,filterSize> taps_{};
    std::array<float,filterSize*2> delay_{};
    size_t pos_ = 0;
    std::array<float,2048> ring_{};
    std::array<uint32_t,symbol> signs_{};
    std::array<Slot,3> channels_{};
    Snapshot state_{};
    Candidate candidate_{};
    int64_t time_ = 0, searchAfter_ = 0;
    int selected_ = 0;
    uint64_t revision_ = 0;
    VoiceOutput voice_;

    float sample(int64_t at) const { return ring_[at & (ring_.size()-1)]; }
    void detect();
    void receive(const Candidate& hit, int continuation = -1);
    void update(int slot, int kind, int color, Call call);
    void expire(int slot);
    void stopVoice();
};
} // namespace dmr
