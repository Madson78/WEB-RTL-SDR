#pragma once
#include <array>
#include <cstdint>

namespace dmr {
using Bits = std::array<uint8_t, 264>;
enum class Source { Base, Mobile, Direct1, Direct2 };
struct Sync { uint64_t bits; Source source; bool voice; };
// ETSI TS 102 361-1, tables 9.2 and 9.22. Bits in transmission order.
inline constexpr Sync syncs[] = {
    {0xdff57d75df5d, Source::Base, false}, {0x755fd7df75f7, Source::Base, true},
    {0xd5d7f77fd757, Source::Mobile, false}, {0x7f7d5dd57dfd, Source::Mobile, true},
    {0xf7fdd5ddfd55, Source::Direct1, false}, {0x5d577f7757ff, Source::Direct1, true},
    {0xd7557f5ff7f5, Source::Direct2, false}, {0x7dffd5f55d5f, Source::Direct2, true}
};
enum Kind { PrivacyHeader = 0, Header = 1, Terminator = 2, Control = 3, Idle = 9, Voice = 16 };
struct Call {
    int from = 0, to = 0;
    bool group = false, privacy = false;
};

int slotType(const Bits& b); // CC in high nibble, type in low nibble, -1 if uncorrectable
int embeddedHeader(const Bits& b);
int channel(const uint8_t* cach);
bool fullLink(const Bits& b, bool terminator, Call& out);

class EmbeddedLink {
    std::array<uint8_t,128> matrix_{};
    int parts_ = 0;
public:
    void reset() { parts_ = 0; }
    bool add(const Bits& b, int lcss, Call& out);
};
} // namespace dmr
