// SPDX-License-Identifier: AGPL-3.0-or-later
#pragma once
// UDP transport between a host and its speakers, and the HTTP endpoint for live positions.
// POSIX only (Linux, macOS).
#include "spatial_feed.hpp"
#include "speaker_receiver.hpp"
#include "wireless_speaker_mesh.hpp"
#include <arpa/inet.h>
#include <atomic>
#include <cerrno>
#include <chrono>
#include <cstring>
#include <mutex>
#include <netdb.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <poll.h>
#include <string>
#include <sys/socket.h>
#include <thread>
#include <unistd.h>

namespace brians_surround {

inline int64_t clock_ns() {
    return std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::steady_clock::now().time_since_epoch()).count();
}
inline void sleep_until_ns(int64_t t) {
    std::this_thread::sleep_until(std::chrono::steady_clock::time_point(std::chrono::duration_cast<std::chrono::steady_clock::duration>(std::chrono::nanoseconds(t))));
}

class Socket {
public:
    explicit Socket(int type) : fd_(::socket(AF_INET, type, 0)) {
        if (fd_ < 0) throw std::runtime_error(std::string("socket: ") + std::strerror(errno));
    }
    ~Socket() { ::close(fd_); }
    Socket(const Socket&) = delete;
    Socket& operator=(const Socket&) = delete;
    void bind(const std::string& address, uint16_t port) {
        const int one = 1;
        ::setsockopt(fd_, SOL_SOCKET, SO_REUSEADDR, &one, sizeof one);
        sockaddr_in a{};
        a.sin_family = AF_INET;
        a.sin_port = htons(port);
        if (::inet_pton(AF_INET, address.c_str(), &a.sin_addr) != 1) throw std::runtime_error("bad address " + address);
        if (::bind(fd_, reinterpret_cast<sockaddr*>(&a), sizeof a) < 0)
            throw std::runtime_error("cannot use port " + std::to_string(port) + ": " + std::strerror(errno));
    }
    // Expedited Forwarding: lands in the Wi-Fi voice queue on most access points.
    void prioritise() {
        const int tos = 0xB8;
        ::setsockopt(fd_, IPPROTO_IP, IP_TOS, &tos, sizeof tos);
    }
    [[nodiscard]] bool readable(int timeout_ms) const {
        pollfd p{fd_, POLLIN, 0};
        return ::poll(&p, 1, timeout_ms) > 0;
    }
    [[nodiscard]] int fd() const { return fd_; }

private:
    int fd_;
};

inline sockaddr_in resolve(const std::string& host, uint16_t port) {
    addrinfo hints{}, *res = nullptr;
    hints.ai_family = AF_INET;
    hints.ai_socktype = SOCK_DGRAM;
    if (::getaddrinfo(host.c_str(), std::to_string(port).c_str(), &hints, &res) != 0 || !res)
        throw std::runtime_error("cannot find host " + host);
    sockaddr_in a{};
    std::memcpy(&a, res->ai_addr, sizeof a);
    ::freeaddrinfo(res);
    return a;
}

// Accepts speakers, answers their clock probes, and sends audio to whoever is present.
class MeshHost {
public:
    MeshHost(const dsp::MeshConfig& cfg, uint16_t port) : mesh_(cfg), sock_(SOCK_DGRAM) {
        sock_.bind("0.0.0.0", port);
        sock_.prioritise();
        worker_ = std::thread([this] { listen(); });
    }
    ~MeshHost() {
        stop_ = true;
        worker_.join();
    }
    void send_block(const float* mix, uint64_t sample_index, int64_t scheduled_ns) {
        const auto packets = mesh_.packetize(mix, sample_index, scheduled_ns);
        std::array<sockaddr_in, dsp::NUM_CHANNELS_9_1> to{};
        std::array<bool, dsp::NUM_CHANNELS_9_1> on{};
        {
            const std::lock_guard lock(m_);
            for (size_t c = 0; c < to.size(); ++c) on[c] = mesh_.present(c, clock_ns()), to[c] = addr_[c];
        }
        for (size_t c = 0; c < to.size(); ++c)
            if (on[c]) ::sendto(sock_.fd(), packets[c].data(), packets[c].size(), 0, reinterpret_cast<const sockaddr*>(&to[c]), sizeof to[c]);
    }
    [[nodiscard]] std::array<dsp::WirelessSpeakerNode, dsp::NUM_CHANNELS_9_1> nodes() {
        const std::lock_guard lock(m_);
        return mesh_.nodes();
    }
    [[nodiscard]] size_t present() {
        const std::lock_guard lock(m_);
        size_t n = 0;
        for (size_t c = 0; c < dsp::NUM_CHANNELS_9_1; ++c) n += mesh_.present(c, clock_ns()) && mesh_.nodes()[c].synced;
        return n;
    }

private:
    void listen() {
        std::array<uint8_t, 2048> buf{};
        while (!stop_) {
            if (!sock_.readable(50)) continue;
            sockaddr_in from{};
            socklen_t len = sizeof from;
            const auto n = ::recvfrom(sock_.fd(), buf.data(), buf.size(), 0, reinterpret_cast<sockaddr*>(&from), &len);
            const int64_t t_recv = clock_ns();
            if (n <= 0) continue;
            const auto r = dsp::parse_sync_request({buf.data(), static_cast<size_t>(n)}, mesh_.config().key);
            if (!r) continue;
            {
                const std::lock_guard lock(m_);
                auto& a = addr_[r->channel_id];
                const bool same = a.sin_port == from.sin_port && a.sin_addr.s_addr == from.sin_addr.s_addr;
                if (!mesh_.on_sync_request(*r, t_recv, same)) continue;
                a = from;
            }
            const auto reply = dsp::encode(dsp::SyncReply{r->speaker_send_ns, t_recv, clock_ns()}, mesh_.config().key);
            ::sendto(sock_.fd(), reply.data(), reply.size(), 0, reinterpret_cast<const sockaddr*>(&from), len);
        }
    }
    dsp::WirelessSpeakerMesh mesh_;
    Socket sock_;
    std::array<sockaddr_in, dsp::NUM_CHANNELS_9_1> addr_{};
    std::mutex m_;
    std::atomic<bool> stop_{false};
    std::thread worker_;
};

// The speaker end: keeps the clock disciplined and hands out audio for given local times.
class MeshSpeaker {
public:
    MeshSpeaker(uint8_t channel, const dsp::PairingKey& key, uint32_t rate, const std::string& host, uint16_t port)
        : channel_(channel), key_(key), rx_(channel, key, rate), host_(resolve(host, port)), sock_(SOCK_DGRAM) {
        sock_.prioritise();
        worker_ = std::thread([this] { run(); });
    }
    ~MeshSpeaker() {
        stop_ = true;
        worker_.join();
    }
    void render(int64_t local_ns, float* out, size_t n) {
        const std::lock_guard lock(m_);
        if (!clock_.ready()) { std::fill(out, out + n, 0.0f); return; }
        rx_.render(clock_.to_host(local_ns), 1.0 - clock_.drift_ppm() * 1e-6, out, n);
    }
    struct Status {
        bool clock_ready, playing;
        double error_ns;
        int64_t offset_ns;
        dsp::ReceiverStats rx;
    };
    [[nodiscard]] Status status() {
        const std::lock_guard lock(m_);
        return {clock_.ready(), rx_.running(), clock_.error_ns(), clock_.ready() ? clock_.offset_at(clock_ns()) : 0, rx_.stats()};
    }

private:
    void run() {
        std::array<uint8_t, 2048> buf{};
        int64_t next = 0, outstanding = -1;
        while (!stop_) {
            if (clock_ns() >= next) {
                dsp::SyncRequest r{channel_, 0, 0, UINT32_MAX, 0};
                {
                    const std::lock_guard lock(m_);
                    if (clock_.ready() && clock_.error_ns() < 4e9) {
                        r.error_ns = static_cast<uint32_t>(clock_.error_ns());
                        r.offset_ns = clock_.offset_at(clock_ns());
                    }
                    r.concealed = static_cast<uint32_t>(rx_.stats().concealed_samples);
                }
                r.speaker_send_ns = outstanding = clock_ns();
                next = r.speaker_send_ns + (r.error_ns == UINT32_MAX ? 30'000'000 : 125'000'000); // acquire fast
                const auto b = dsp::encode(r, key_);
                ::sendto(sock_.fd(), b.data(), b.size(), 0, reinterpret_cast<const sockaddr*>(&host_), sizeof host_);
            }
            if (!sock_.readable(5)) continue;
            const auto n = ::recv(sock_.fd(), buf.data(), buf.size(), 0);
            const int64_t now = clock_ns();
            if (n <= 0) continue;
            const std::span<const uint8_t> d(buf.data(), static_cast<size_t>(n));
            const std::lock_guard lock(m_);
            if (const auto s = dsp::parse_sync_reply(d, key_)) {
                if (s->speaker_send_ns != outstanding) continue; // replayed or overtaken
                outstanding = -1;
                clock_.add({s->speaker_send_ns, s->host_recv_ns, s->host_send_ns, now});
            } else if (clock_.ready()) {
                rx_.push(d, clock_.to_host(now));
            }
        }
    }
    uint8_t channel_;
    dsp::PairingKey key_;
    dsp::ClockEstimator clock_;
    dsp::SpeakerReceiver rx_;
    sockaddr_in host_;
    Socket sock_;
    std::mutex m_;
    std::atomic<bool> stop_{false};
    std::thread worker_;
};

// Accepts POST /stream/spatial, exactly as BriansGameEngine sends it.
class SpatialServer {
public:
    SpatialServer(const std::string& address, uint16_t port) : sock_(SOCK_STREAM) {
        sock_.bind(address, port);
        if (::listen(sock_.fd(), 8) < 0) throw std::runtime_error("cannot listen for positions");
        worker_ = std::thread([this] { run(); });
    }
    ~SpatialServer() {
        stop_ = true;
        worker_.join();
    }
    [[nodiscard]] Vec3 position(const std::string& actor) {
        const std::lock_guard lock(m_);
        const auto it = latest_.find(actor);
        return it == latest_.end() ? Vec3{0, 0, 1} : it->second;
    }

private:
    void run() {
        while (!stop_) {
            if (!sock_.readable(50)) continue;
            const int c = ::accept(sock_.fd(), nullptr, nullptr);
            if (c < 0) continue;
            const timeval tv{0, 250'000}; // one stalled client must not block the feed
            ::setsockopt(c, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof tv);
#ifdef SO_NOSIGPIPE
            const int one = 1;
            ::setsockopt(c, SOL_SOCKET, SO_NOSIGPIPE, &one, sizeof one);
#endif
            const std::string body = handle(c);
            const std::string head = "HTTP/1.1 " + body.substr(0, body.find('\n')) + "\r\nContent-Type: application/json\r\nContent-Length: ";
            const std::string text = body.substr(body.find('\n') + 1);
            const std::string all = head + std::to_string(text.size()) + "\r\nConnection: close\r\n\r\n" + text;
#ifdef MSG_NOSIGNAL
            constexpr int flags = MSG_NOSIGNAL; // the engine hangs up without reading the reply
#else
            constexpr int flags = 0;
#endif
            [[maybe_unused]] const auto n = ::send(c, all.data(), all.size(), flags);
            ::close(c);
        }
    }
    // Returns "<status>\n<body>".
    std::string handle(int c) {
        std::string req;
        char buf[4096];
        size_t need = std::string::npos;
        const int64_t deadline = clock_ns() + 1'000'000'000;
        while (req.size() < 65536 && (need == std::string::npos || req.size() < need) && clock_ns() < deadline) {
            const auto n = ::recv(c, buf, sizeof buf, 0);
            if (n <= 0) break;
            req.append(buf, static_cast<size_t>(n));
            const size_t end = req.find("\r\n\r\n");
            if (need == std::string::npos && end != std::string::npos) {
                std::string lower = req.substr(0, end);
                for (char& ch : lower) if (ch >= 'A' && ch <= 'Z') ch = static_cast<char>(ch + 32);
                const size_t at = lower.find("\r\ncontent-length:");
                const unsigned long len = at == std::string::npos ? 0 : std::strtoul(lower.c_str() + at + 17, nullptr, 10);
                if (len > 60000) return "413 Payload Too Large\n{\"error\":\"too large\"}";
                need = end + 4 + len;
            }
        }
        if (need == std::string::npos || req.size() < need) return "400 Bad Request\n{\"error\":\"incomplete request\"}";
        if (req.rfind("POST /stream/spatial", 0) != 0) return "404 Not Found\n{\"error\":\"POST /stream/spatial\"}";
        try {
            const auto snap = SpatialJson::parse(std::string_view(req).substr(req.find("\r\n\r\n") + 4, need - req.find("\r\n\r\n") - 4));
            const std::lock_guard lock(m_);
            for (const auto& [k, v] : snap.actors)
                if (latest_.count(k) || latest_.size() < 1024) latest_[k] = v;
            return "200 OK\n{\"status\":\"ok\"}";
        } catch (const std::exception&) {
            return "400 Bad Request\n{\"error\":\"bad JSON\"}";
        }
    }
    Socket sock_;
    std::map<std::string, Vec3> latest_;
    std::mutex m_;
    std::atomic<bool> stop_{false};
    std::thread worker_;
};

} // namespace brians_surround
