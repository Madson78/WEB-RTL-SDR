#include "decoder.h"
#include <algorithm>
#include <cmath>

namespace dmr {
namespace {
constexpr uint32_t syncSigns(uint64_t bits) {
    uint32_t signs = 0;
    for (int i = 47; i > 0; i -= 2) signs = (signs << 1) | ((bits >> i) & 1);
    return signs;
}
constexpr auto patterns() {
    std::array<uint32_t, std::size(syncs)> result{};
    for (size_t i = 0; i < result.size(); ++i) result[i] = syncSigns(syncs[i].bits);
    return result;
}
constexpr auto signs = patterns();
} // namespace

Decoder::Decoder() {
    // Root-raised-cosine matched filter, roll-off 0.2, 10 samples per symbol.
    constexpr double pi = 3.141592653589793, a = .2;
    double sum = 0;
    for (int i = 0; i < filterSize; ++i) {
        const double t = (i-filterSize/2)/double(symbol);
        const double h = t == 0 ? 1-a+4*a/pi :
            (std::sin(pi*t*(1-a)) + 4*a*t*std::cos(pi*t*(1+a))) /
            (pi*t*(1-16*a*a*t*t));
        taps_[i] = static_cast<float>(h);
        sum += h;
    }
    for (float& h : taps_) h /= static_cast<float>(sum);
    reset();
}

void Decoder::reset() {
    delay_.fill(0);
    ring_.fill(0);
    signs_.fill(0);
    channels_ = {};
    candidate_ = {};
    pos_ = time_ = 0;
    searchAfter_ = 0;
    // Keep event IDs unique across retunes, including resets to the same Hz.
    const auto nextVersion = state_.historyVersion + 1;
    state_ = {};
    state_.historyVersion = nextVersion;
    stopVoice();
}

void Decoder::select(int slot) {
    if (selected_ == slot) return;
    selected_ = slot;
    if (state_.playing && slot != 0 && state_.playing != slot+1) {
        state_.slots[state_.playing-1].audio = Audio::OtherSlot;
        stopVoice();
    }
}

void Decoder::stopVoice() {
    voice_.reset();
    state_.playing = 0;
    ++revision_;
}

void Decoder::clearHistory() {
    state_.historySize = 0;
    ++state_.historyVersion;
    ++revision_;
}

void Decoder::detect() {
    const auto window = signs_[time_%symbol] & 0xffffff;
    for (size_t s = 0; s < signs.size(); ++s) {
        if (__builtin_popcount(window ^ signs[s]) > 2) continue;
        // Fit both carrier offset and gain to the known outer-level symbols.
        // Compare adjacent sample phases before committing to a symbol clock.
        const int64_t start = time_-23*symbol;
        float xy = 0, y = 0, yy = 0;
        const float x = 24-2*__builtin_popcount(signs[s]);
        for (int j = 0; j < 24; ++j) {
            const float level = sample(start+j*symbol);
            y += level;
            yy += level*level;
            xy += (signs[s] & (1u << (23-j))) ? -level : level;
        }
        const float variance = 24*yy-y*y;
        const float covariance = 24*xy-x*y;
        const float norm = 24*24-x*x;
        if (variance <= 0 || covariance <= 0) continue;
        const float score = covariance*covariance/(norm*variance);
        const float peak = covariance/norm;
        const float offset = (y-peak*x)/24;
        if (score < .88f || score <= candidate_.score || peak < 1100 || peak > 2900 ||
            std::abs(offset) > 1650) continue;
        candidate_ = {start,&syncs[s],score,offset,peak/3};
    }
}

void Decoder::update(int slot, int kind, int color, Call call) {
    // Keep the playback decision with each event, including past slot selections.
    Audio audio = Audio::None;
    if (call.privacy && kind != Terminator) audio = Audio::Encrypted;
    else if (kind == Voice) {
        if (!channels_[slot].clearVoice) audio = Audio::Unknown;
        else audio = state_.playing == slot+1 ? Audio::Playing : Audio::OtherSlot;
    }
    auto& previous = state_.slots[slot];
    const bool changed = previous.kind != kind || previous.color != color || previous.audio != audio ||
        previous.call.from != call.from || previous.call.to != call.to ||
        previous.call.group != call.group || previous.call.privacy != call.privacy;
    previous = {slot,kind,color,call,time_,audio};
    if (changed) {
        auto& log = state_.history;
        state_.historySize = std::min(state_.historySize+1, static_cast<int>(log.size()));
        std::move_backward(log.begin(),log.begin()+state_.historySize-1,log.begin()+state_.historySize);
        log.front() = previous;
        ++state_.historyVersion;
    }
    ++state_.frames;
    ++revision_;
}

void Decoder::expire(int slot) {
    if (state_.playing == slot+1) stopVoice();
    channels_[slot] = {};
    state_.slots[slot] = {};
    ++revision_;
}

void Decoder::receive(const Candidate& hit, int continuation) {
    // The first sync symbol is preceded by 54 dibits and (on a downlink) a 12-dibit CACH.
    auto slice = [&](int i) {
        const float v = sample(hit.start+i*symbol)-hit.offset;
        return (v < 0 ? 2 : 0) | (std::abs(v) > 2*hit.deviation ? 1 : 0);
    };
    Bits b;
    float error = 0;
    for (int j = 0; j < 132; ++j) {
        const int d = slice(j-54);
        b[j*2] = d >> 1;
        b[j*2+1] = d & 1;
        if (continuation >= 0) {
            const float ideal = (1-2*b[j*2]) * (1+2*b[j*2+1]) * hit.deviation;
            const float delta = sample(hit.start+(j-54)*symbol)-hit.offset-ideal;
            error += delta*delta;
        }
    }
    // B–F have no sync word. QR(16,7) alone can decode random noise after a
    // carrier drop. Require RMS symbol error below half the decision margin.
    if (continuation >= 0 && error >= 132*.25f*hit.deviation*hit.deviation) {
        auto& ch = channels_[continuation];
        ch.link.reset();
        --ch.remaining;
        return;
    }
    int slot = continuation;
    if (slot < 0) {
        switch (hit.sync->source) {
            case Source::Base: {
                uint8_t cach[24];
                for (int i = 0; i < 12; ++i) {
                    const int d = slice(i-66);
                    cach[2*i] = d >> 1;
                    cach[2*i+1] = d & 1;
                }
                slot = channel(cach);
                break;
            }
            case Source::Mobile: slot = 0; break; // no CACH, no invented slot number
            case Source::Direct1: slot = 1; break;
            case Source::Direct2: slot = 2; break;
        }
    }
    auto& ch = channels_[slot];
    const auto& last = state_.slots[slot];
    if (continuation < 0 && !hit.sync->voice) {
        const int code = slotType(b);
        if (code < 0) return;
        const int kind = code & 15;
        if (state_.playing == slot+1) stopVoice();
        ch = {};
        Call call;
        if (kind == Header || kind == Terminator) {
            const bool valid = fullLink(b,kind == Terminator,call);
            ch.clearVoice = kind == Header && valid && !call.privacy;
        } else if (kind == PrivacyHeader) {
            call.privacy = true;
            call.from = last.call.from;
            call.to = last.call.to;
            call.group = last.call.group;
        }
        ch.privacy = call.privacy;
        update(slot,kind,code >> 4,call);
        return;
    }

    int color = last.color;
    Call call = last.call;
    if (continuation < 0) {
        if (last.kind != Header && last.kind != Voice && last.kind != PrivacyHeader) {
            ch = {};
            call = {};
        }
        ch.offset = hit.offset;
        ch.deviation = hit.deviation;
        ch.link.reset();
        ch.remaining = 5;
    } else {
        --ch.remaining;
        const int emb = embeddedHeader(b);
        if (emb < 0) { ch.link.reset(); return; }
        color = emb >> 3;
        if (last.color >= 0 && last.color != color) { expire(slot); return; }
        ch.privacy |= (emb & 4) != 0;
        if (ch.link.add(b,emb & 3,call)) {
            ch.privacy |= call.privacy;
            ch.clearVoice = !ch.privacy;
        }
    }
    ch.next = hit.start + 2*slotSamples;
    call.privacy = ch.privacy;
    if (ch.privacy || !ch.clearVoice) {
        if (state_.playing == slot+1) stopVoice();
    } else if ((selected_ == 0 || selected_ == slot) && (!state_.playing || state_.playing == slot+1)) {
        state_.playing = slot+1;
        voice_.push(b);
    }
    update(slot,Voice,color,call);
}

void Decoder::process(const float* frequency, int16_t* mono, size_t count) {
    for (size_t i = 0; i < count; ++i, ++time_) {
        delay_[pos_] = delay_[pos_+filterSize] = frequency[i];
        if (++pos_ == filterSize) pos_ = 0;
        const float* f = delay_.data()+pos_;
        float y = f[filterSize/2]*taps_[filterSize/2];
        for (int j = 0; j < filterSize/2; ++j)
            y += (f[j]+f[filterSize-1-j])*taps_[j];
        ring_[time_ & (ring_.size()-1)] = y;
        auto& window = signs_[time_%symbol];
        window = (window<<1) | (y < 0);
        if (time_ >= searchAfter_ && (!candidate_.sync || time_ <= candidate_.start+24*symbol))
            detect();

        if (candidate_.sync && time_ == candidate_.start+77*symbol) {
            receive(candidate_);
            searchAfter_ = candidate_.start+slotSamples;
            candidate_ = {};
        }
        for (int slot = 0; slot < 3; ++slot) {
            auto& ch = channels_[slot];
            if (ch.remaining && time_ == ch.next+77*symbol) {
                const auto start = ch.next;
                ch.next += 2*slotSamples;
                receive({start,nullptr,0,ch.offset,ch.deviation},slot);
            }
            const auto& status = state_.slots[slot];
            if (status.kind >= 0 && time_-status.at > rate*2/5) expire(slot);
        }
        mono[i] = state_.playing ? voice_.next() : 0;
    }
}
} // namespace dmr
