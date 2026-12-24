#pragma once
#include <array>
#include <atomic>
#include <cerrno>
#include <chrono>
#include <cstdint>
#include <poll.h>
#include <sys/socket.h>
#include <sys/ioctl.h>
#include "visual_timings.h"

struct RtlTcpReceiveMetrics {
    std::atomic<uint64_t> bytes{0}, reads{0}, blocks{0}, started{0}, lastBlock{0};
    std::atomic<uint64_t> maxGap{0}, gaps20{0}, gaps50{0}, maxQueued{0}, queued{0};
    static void maximum(std::atomic<uint64_t>& target, uint64_t value) {
        auto old = target.load(std::memory_order_relaxed);
        while (value > old && !target.compare_exchange_weak(old, value, std::memory_order_relaxed)) {}
    }
    void reset() {
        bytes = 0; reads = 0; blocks = 0; started = visualNowNs(); lastBlock = 0;
        maxGap = 0; gaps20 = 0; gaps50 = 0; maxQueued = 0; queued = 0;
    }
    void complete(int fd) {
        const auto now = visualNowNs();
        const auto previous = lastBlock.exchange(now, std::memory_order_relaxed);
        if (previous) {
            const auto gap = now - previous;
            maximum(maxGap, gap);
            if (gap > 20'000'000) gaps20.fetch_add(1, std::memory_order_relaxed);
            if (gap > 50'000'000) gaps50.fetch_add(1, std::memory_order_relaxed);
        }
        blocks.fetch_add(1, std::memory_order_relaxed);
        int available = 0;
        if (ioctl(fd, FIONREAD, &available) == 0 && available >= 0) {
            queued.store(available, std::memory_order_relaxed); maximum(maxQueued, available);
        }
    }
};

// All commands are serialized by the existing receiver controller/stream mutex.
inline int rtl_tcp_command(int fd, uint8_t command, uint32_t value) {
    const std::array<uint8_t, 5> packet{command, static_cast<uint8_t>(value >> 24),
        static_cast<uint8_t>(value >> 16), static_cast<uint8_t>(value >> 8), static_cast<uint8_t>(value)};
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(250);
    size_t sent = 0;
    while (sent < packet.size()) {
        const auto count = send(fd, packet.data() + sent, packet.size() - sent, MSG_NOSIGNAL | MSG_DONTWAIT);
        if (count > 0) { sent += count; continue; }
        if (count < 0 && errno == EINTR) continue;
        if (count == 0 || (errno != EAGAIN && errno != EWOULDBLOCK)) return -111;
        if (std::chrono::steady_clock::now() >= deadline) return -112;
        pollfd wait{fd, POLLOUT, 0};
        poll(&wait, 1, 10);
    }
    return 0;
}

// TCP chunks have no relation to IQ blocks. Accumulate exact, even-sized blocks in one fixed buffer.
template<class Consumer>
int read_rtl_tcp(int fd, std::atomic<int>& running, RtlTcpReceiveMetrics& metrics, Consumer consume) {
    std::array<unsigned char, 32768> block{};
    size_t filled = 0;
    auto lastBlock = std::chrono::steady_clock::now();
    while (running.load(std::memory_order_acquire)) {
        if (std::chrono::steady_clock::now() - lastBlock > std::chrono::seconds(5)) return -114;
        pollfd wait{fd, POLLIN, 0};
        const int ready = poll(&wait, 1, 250);
        if (ready < 0) { if (errno == EINTR) continue; return -113; }
        if (ready == 0) continue;
        const auto count = recv(fd, block.data() + filled, block.size() - filled, MSG_DONTWAIT);
        if (count == 0) return -115;
        if (count < 0) { if (errno == EINTR || errno == EAGAIN || errno == EWOULDBLOCK) continue; return -113; }
        metrics.bytes.fetch_add(count, std::memory_order_relaxed);
        metrics.reads.fetch_add(1, std::memory_order_relaxed);
        filled += count;
        if (filled == block.size()) { metrics.complete(fd); consume(block.data(), block.size()); filled = 0; lastBlock = std::chrono::steady_clock::now(); }
    }
    return 0;
}
