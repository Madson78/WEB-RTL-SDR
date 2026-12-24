#include "protocol.h"
#include <algorithm>

namespace dmr {
namespace {
// Systematic codes. The matrices are from TS 102 361-1, annex B.
constexpr int golay[] = {0x803da,0x40d99,0x206cd,0x10367,0x8dc6,0x4a97,0x293e,0x18eb};
constexpr int qr[] = {0x804f,0x411e,0x21b7,0x11e2,0x9c9,0x4e5,0x273};
constexpr int tact[] = {0x45,0x27,0x16,0x0b};
constexpr int h13[] = {15,14,7,10,5,11,12,6,3};
constexpr int h15[] = {9,13,15,14,7,10,5,11,12,6,3};
constexpr int h16[] = {19,26,31,28,14,21,11,22,25,13,7};

int bits(const uint8_t* p, int n) {
    int result = 0;
    while (n--) result = 2 * result + *p++;
    return result;
}

template<size_t N>
int correct(int word, const int (&matrix)[N], int tolerance) {
    for (int i = 0; i < (1 << N); ++i) {
        int distance = word;
        for (size_t j = 0; j < N; ++j)
            if (i & (1 << (N-1-j))) distance ^= matrix[j];
        if (__builtin_popcount(distance) <= tolerance) return i;
    }
    return -1;
}

// Repair a single bad bit in a row or column; the subsequent end-to-end
// checksum is mandatory even when all Hamming syndromes appear clean.
template<int Parity, size_t N>
bool repair(uint8_t* p, int stride, const int (&matrix)[N]) {
    int syndrome = 0;
    for (size_t i = 0; i < N; ++i) if (p[i*stride]) syndrome ^= matrix[i];
    for (int i = 0; i < Parity; ++i)
        if (p[(N+i)*stride]) syndrome ^= 1 << (Parity-i-1);
    if (!syndrome) return false;
    for (size_t i = 0; i < N; ++i)
        if (matrix[i] == syndrome) { p[i*stride] ^= 1; return true; }
    for (int i = 0; i < Parity; ++i)
        if (syndrome == (1 << (Parity-i-1))) { p[(N+i)*stride] ^= 1; return true; }
    return false;
}

int gfMultiply(int a, int b) {
    int v = 0;
    while (b) {
        if (b & 1) v ^= a;
        a = (a << 1) ^ ((a & 128) ? 0x11d : 0);
        b >>= 1;
    }
    return v;
}

bool parseCall(const uint8_t* data, Call& out) {
    const int op = bits(data+2,6);
    // Only standard group and unit-to-unit voice LC have these address fields.
    if (data[0] || (op != 0 && op != 3) || bits(data+8,8) != 0) return false;
    out = {bits(data+48,24), bits(data+24,24), op == 0, data[17] != 0};
    return true;
}
} // namespace

int slotType(const Bits& b) {
    return correct((bits(&b[98],10)<<10) | bits(&b[156],10), golay, 3);
}

int embeddedHeader(const Bits& b) {
    return correct((bits(&b[108],8)<<8) | bits(&b[148],8), qr, 2);
}

int channel(const uint8_t* cach) {
    int word = 0;
    for (int i : {0,4,8,12,14,18,22}) word = (word<<1) | cach[i];
    return ((correct(word,tact,1) >> 2) & 1) + 1;
}

bool fullLink(const Bits& b, bool terminator, Call& out) {
    uint8_t m[196];
    for (int i = 0; i < 196; ++i) {
        const int k = (181*i)%196;
        m[i] = b[k < 98 ? k : k+68];
    }
    for (int pass = 0; pass < 4; ++pass) {
        bool changed = false;
        for (int col = 0; col < 15; ++col) changed |= repair<4>(m+1+col,15,h13);
        for (int row = 0; row < 9; ++row) changed |= repair<4>(m+1+row*15,1,h15);
        if (!changed) break;
    }
    uint8_t data[96];
    std::copy_n(m+4,8,data);
    for (int row = 1; row < 9; ++row) std::copy_n(m+1+15*row,11,data+8+(row-1)*11);
    // RS(12,9) generator x^3 + 14x^2 + 56x + 64, followed by a type-dependent mask.
    int p = 0, q = 0, r = 0;
    for (int i = 0; i < 72; i += 8) {
        const int f = p ^ bits(data+i,8);
        p = q ^ gfMultiply(f,14);
        q = r ^ gfMultiply(f,56);
        r = gfMultiply(f,64);
    }
    const int mask = terminator ? 0x999999 : 0x969696;
    if (bits(data+72,24) != (((p<<16)|(q<<8)|r) ^ mask)) return false;
    return parseCall(data,out);
}

bool EmbeddedLink::add(const Bits& b, int lcss, Call& out) {
    if (lcss == 1) parts_ = 0;
    const int expected = parts_ == 0 ? 1 : parts_ == 3 ? 2 : 3;
    if (lcss != expected) { reset(); return false; }
    for (int i = 0; i < 32; ++i) {
        const int k = parts_*32+i;
        matrix_[(k%8)*16+k/8] = b[116+i];
    }
    if (++parts_ != 4) return false;
    reset();
    uint8_t data[72];
    int checksum = 0, pos = 0;
    for (int row = 0; row < 7; ++row) {
        auto* p = matrix_.data()+row*16;
        repair<5>(p,1,h16);
        const int n = row < 2 ? 11 : 10;
        std::copy_n(p,n,data+pos);
        pos += n;
        if (row >= 2) checksum = 2*checksum + p[10];
    }
    for (int col = 0; col < 16; ++col) {
        int parity = 0;
        for (int i = col; i < 128; i += 16) parity ^= matrix_[i];
        if (parity) return false;
    }
    int sum = 0;
    for (int i = 0; i < 72; i += 8) sum += bits(data+i,8);
    return sum%31 == checksum && parseCall(data,out);
}
} // namespace dmr
