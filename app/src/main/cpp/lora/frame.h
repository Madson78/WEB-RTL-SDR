#pragma once
#include <array>
#include <cstdint>

namespace lora {
struct Packet {
    std::array<uint8_t, 257> bytes{};
    int size = 0, cr = 0;
    int sf = 0, bandwidth = 0, sync = 0;
};

// Explicit header with payload CRC and automatic low data rate optimization.
class Frame {
    Packet packet_;
    int columns_[8]{};
    int used_ = 0, nibbles_ = 0;

    static int parity(int x) { return __builtin_parity(unsigned(x)); }

    static int decodeWord(int word, int width) {
        if (width >= 7) {
            const int syndrome = 4 * parity(word & 0x4b) + 2 * parity(word & 0x17) + parity(word & 0x2e);
            constexpr int correction[] = {0, 0, 0, 4, 0, 8, 1, 2};
            word ^= correction[syndrome];
        }
        return word & 15;
    }

    bool header(const int* h) {
        packet_.size = h[0] * 16 + h[1];
        packet_.cr = h[2] >> 1;
        if (!packet_.size || !(h[2] & 1) || packet_.cr < 1 || packet_.cr > 4) return false;
        const int bits = packet_.size * 16 + h[2];
        int check = 0;
        for (int mask : {0xf00, 0x8e1, 0x49a, 0x257, 0x12f})
            check = 2 * check + parity(bits & mask);
        return check == ((h[3] & 1) * 16 + h[4]);
    }

    bool finish() {
        auto& data = packet_.bytes;
        uint16_t crc = 0;
        uint8_t reg = 0xff;
        const int len = packet_.size;
        for (int i = 0; i < len; ++i) {
            data[i] ^= reg;
            reg = (reg << 1) | parity(reg & 0xb8);
            if (i >= len - 2) continue;
            crc ^= data[i] << 8;
            for (int bit = 0; bit < 8; ++bit)
                crc = (crc << 1) ^ ((crc & 0x8000) ? 0x1021 : 0);
        }
        crc ^= data[len - 1];
        if (len > 1) crc ^= data[len - 2] << 8;
        return crc == (data[len] | (data[len + 1] << 8));
    }

public:
    enum Result { More, Invalid, Complete };
    void reset(int sf, int bandwidth, int sync) {
        used_ = nibbles_ = packet_.size = 0;
        packet_.sf = sf;
        packet_.bandwidth = bandwidth;
        packet_.sync = sync;
    }
    const Packet& packet() const { return packet_; }

    Result push(int symbol) {
        const int sf = packet_.sf;
        const bool first = !packet_.size;
        const int width = first ? 8 : 4 + packet_.cr;
        const bool reduced = first || (1 << sf) * 1000 > 16 * packet_.bandwidth;
        const int rows = reduced ? sf - 2 : sf;
        const int x = reduced ? symbol / 4 : (symbol - 1) & ((1 << sf) - 1);
        columns_[used_++] = x ^ (x >> 1);
        if (used_ != width) return More;
        used_ = 0;
        int decoded[12];
        for (int row = 0; row < rows; ++row) {
            int word = 0;
            for (int col = 0; col < width; ++col) {
                const int bit = (row + 2 * rows - col) % rows;
                word |= ((columns_[col] >> bit) & 1) << col;
            }
            decoded[row] = decodeWord(word, width);
        }
        if (first && !header(decoded)) return Invalid;
        for (int row = first ? 5 : 0; row < rows; ++row) {
            auto& byte = packet_.bytes[nibbles_ / 2];
            if (nibbles_ & 1) byte |= decoded[row] << 4;
            else byte = decoded[row];
            if (++nibbles_ == 2 * (packet_.size + 2)) return finish() ? Complete : Invalid;
        }
        return More;
    }
};
}
