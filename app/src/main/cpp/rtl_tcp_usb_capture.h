#pragma once
#include <array>
#include <atomic>
#include <cstdint>
#include <cstring>
#include <memory>
#include <thread>
#include <mutex>
#include <condition_variable>
#include <chrono>
#include <unistd.h>
#include <rtl-sdr.h>

// Exclusive raw USB owner. No demodulation, FFT, JNI arrays or network writes
// in the USB callback. Bounded ring is allocated only while server mode is open.
class RtlTcpUsbCapture {
    struct Block { std::array<uint8_t, 32768> data; uint32_t size = 0; };
    std::unique_ptr<std::array<Block, 64>> ring;
    rtlsdr_dev_t* device = nullptr;
    int fd = -1;
    std::thread worker;
    std::atomic<uint32_t> head{0}, tail{0};
    std::atomic<bool> running{false};
    std::atomic<int> error{0};
    std::atomic<uint64_t> bytes{0};
    uint64_t queuedBytes = 0; // queueMutex protects the exact byte count.
    uint64_t skippedBytes = 0, skippedBlocks = 0;
    bool rfAutomatic = true, biasEnabled = false; // Native control mutex protects settings.
    std::mutex queueMutex;
    std::condition_variable ready;
    static void receive(unsigned char* data, uint32_t size, void* context) {
        auto& self = *static_cast<RtlTcpUsbCapture*>(context);
        std::lock_guard<std::mutex> lock(self.queueMutex);
        if (!self.running.load(std::memory_order_acquire)) { rtlsdr_cancel_async(self.device); return; }
        const auto h = self.head.load(std::memory_order_relaxed);
        const auto t = self.tail.load(std::memory_order_acquire);
        if (size > 32768 || size % 2) {
            self.error = -123; self.running = false; self.ready.notify_one(); rtlsdr_cancel_async(self.device); return;
        }
        if (h - t >= 64) {
            // Live IQ must not accumulate stale seconds or disconnect on a
            // short read stall. Drop one oldest complete block under the same
            // mutex used by the consumer, preserving I/Q alignment.
            const auto discarded = (*self.ring)[t & 63].size;
            self.queuedBytes -= discarded;
            self.skippedBytes += discarded; ++self.skippedBlocks;
            self.tail.store(t + 1, std::memory_order_release);
        }
        auto& block = (*self.ring)[h & 63];
        std::memcpy(block.data.data(), data, size); block.size = size;
        self.bytes.fetch_add(size, std::memory_order_relaxed);
        self.queuedBytes += size;
        self.head.store(h + 1, std::memory_order_release);
        self.ready.notify_one();
    }
public:
    bool opened() const { return device != nullptr; }
    int open(int usbFd) {
        if (opened()) return -100;
        fd = dup(usbFd);
        if (fd < 0) return -101;
        int result = rtlsdr_open_fd(&device, fd);
        if (!result) result = rtlsdr_set_sample_rate(device, 2400000);
        if (!result) result = rtlsdr_set_center_freq(device, 100500000);
        if (!result) result = rtlsdr_set_tuner_gain_mode(device, 0);
        if (!result) result = rtlsdr_set_agc_mode(device, 0);
        if (!result) result = rtlsdr_set_bias_tee(device, 0);
        if (result) { close(); return result; }
        rfAutomatic = true; biasEnabled = false;
        ring = std::make_unique<std::array<Block, 64>>();
        return 0;
    }
    int tuner() const { return device ? rtlsdr_get_tuner_type(device) : 0; }
    int gains() const { return device ? rtlsdr_get_tuner_gains(device, nullptr) : 0; }
    int begin() {
        if (!device || worker.joinable()) return -100;
        head = 0; tail = 0; bytes = 0; error = 0; queuedBytes = 0; skippedBytes = 0; skippedBlocks = 0;
        // A previous client may have left test/direct sampling or Bias-T on.
        // New clients always start from the same baseline before their commands.
        int result = rtlsdr_set_testmode(device, 0);
        if (!result) result = rtlsdr_set_direct_sampling(device, 0);
        if (!result) result = rtlsdr_set_sample_rate(device, 2400000);
        if (!result) result = rtlsdr_set_center_freq(device, 100500000);
        if (!result) result = rtlsdr_set_tuner_gain_mode(device, 0);
        if (!result) result = rtlsdr_set_agc_mode(device, 0);
        if (!result) result = rtlsdr_set_bias_tee(device, 0);
        if (!result) result = rtlsdr_reset_buffer(device);
        if (result) return result;
        rfAutomatic = true; biasEnabled = false;
        running = true;
        worker = std::thread([this] {
            const auto result = rtlsdr_read_async(device, receive, this, 8, 32768);
            if (result && running.load()) error = result;
            std::lock_guard<std::mutex> lock(queueMutex);
            running = false; ready.notify_one();
        });
        return 0;
    }
    void cancel() {
        { std::lock_guard<std::mutex> lock(queueMutex); running = false; ready.notify_one(); }
        if (device) rtlsdr_cancel_async(device);
    }
    void end() {
        cancel(); if (worker.joinable()) worker.join();
        if (device && rtlsdr_set_bias_tee(device, 0) == 0) biasEnabled = false;
        std::lock_guard<std::mutex> lock(queueMutex);
        head = 0; tail = 0; queuedBytes = 0;
    }
    void close() {
        end();
        if (device) rtlsdr_close(device);
        device = nullptr;
        if (fd >= 0) ::close(fd);
        fd = -1; ring.reset();
    }
    int read(void* output, size_t capacity) {
        std::unique_lock<std::mutex> lock(queueMutex);
        ready.wait_for(lock, std::chrono::milliseconds(50), [this] { return !running.load() || head.load() != tail.load(); });
        if (error.load()) return error.load();
        const auto t = tail.load(std::memory_order_relaxed);
        const auto h = head.load(std::memory_order_acquire);
        if (t == h) return running.load() ? 0 : (error.load() ? error.load() : -121);
        const auto& block = (*ring)[t & 63];
        if (capacity < block.size) return -122;
        std::memcpy(output, block.data.data(), block.size);
        queuedBytes -= block.size;
        tail.store(t + 1, std::memory_order_release);
        return block.size;
    }
    uint64_t receivedBytes() const { return bytes.load(); }
    uint32_t queuedBlocks() { std::lock_guard<std::mutex> lock(queueMutex); return head.load() - tail.load(); }
    uint64_t pendingBytes() { std::lock_guard<std::mutex> lock(queueMutex); return queuedBytes; }
    uint64_t droppedBytes() { std::lock_guard<std::mutex> lock(queueMutex); return skippedBytes; }
    uint64_t droppedBlocks() { std::lock_guard<std::mutex> lock(queueMutex); return skippedBlocks; }
    uint32_t sampleRate() const { return device ? rtlsdr_get_sample_rate(device) : 0; }
    int gainTenths() const { return device ? rtlsdr_get_tuner_gain(device) : 0; }
    bool rfAgc() const { return rfAutomatic; }
    bool biasT() const { return biasEnabled; }
    int lastError() const { return error.load(); }
    int command(int command, uint32_t value) {
        if (!device) return -101;
        switch (command) {
        case 1: return value >= 500000 && value <= 1766000000 ? rtlsdr_set_center_freq(device, value) : -2;
        case 2: return value >= 225001 && value <= 3200000 ? rtlsdr_set_sample_rate(device, value) : -2;
        case 3: {
            const auto result = value <= 1 ? rtlsdr_set_tuner_gain_mode(device, value) : -2;
            if (!result) rfAutomatic = value == 0;
            return result;
        }
        case 4: return rtlsdr_set_tuner_gain(device, static_cast<int32_t>(value));
        case 5: return rtlsdr_set_freq_correction(device, static_cast<int32_t>(value));
        case 6: return rtlsdr_set_tuner_if_gain(device, value >> 16, static_cast<int16_t>(value));
        case 7: return value <= 1 ? rtlsdr_set_testmode(device, value) : -2;
        case 8: return value <= 1 ? rtlsdr_set_agc_mode(device, value) : -2;
        case 9: return value <= 2 ? rtlsdr_set_direct_sampling(device, value) : -2;
        case 10: return value <= 1 ? rtlsdr_set_offset_tuning(device, value) : -2;
        case 11: return rtlsdr_set_xtal_freq(device, value, 0);
        case 12: return rtlsdr_set_xtal_freq(device, 0, value);
        case 13: {
            const auto count = gains();
            if (value >= static_cast<uint32_t>(count) || count <= 0 || count > 256) return -2;
            std::array<int, 256> values{}; rtlsdr_get_tuner_gains(device, values.data());
            return rtlsdr_set_tuner_gain(device, values[value]);
        }
        case 14: {
            const auto result = value <= 1 ? rtlsdr_set_bias_tee(device, value) : -2;
            if (!result) biasEnabled = value != 0;
            return result;
        }
        case 0x40: return rtlsdr_set_tuner_bandwidth(device, value);
        default: return -2;
        }
    }
};
