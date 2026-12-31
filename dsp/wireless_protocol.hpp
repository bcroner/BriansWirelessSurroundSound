// SPDX-License-Identifier: AGPL-3.0-or-later
#pragma once
// On-air format. All integers big-endian. Every datagram ends in an 8-byte SipHash-2-4 tag
// made with the 16-byte key shared at pairing, so strangers cannot inject audio or time.
// The tag authenticates; it does not hide. Use WPA3 on the link for confidentiality.
#include "channel_layout.hpp"
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <deque>
#include <optional>
#include <span>
#include <stdexcept>
#include <vector>

namespace brians_surround::dsp {

using PairingKey = std::array<uint8_t, 16>;
using Bytes = std::vector<uint8_t>;

[[nodiscard]] inline uint64_t siphash24(const PairingKey& key, std::span<const uint8_t> in) noexcept {
    const auto le = [](const uint8_t* p, size_t n) {
        uint64_t v = 0;
        for (size_t i = 0; i < n; ++i) v |= static_cast<uint64_t>(p[i]) << (8 * i);
        return v;
    };
    const auto rotl = [](uint64_t x, int b) { return (x << b) | (x >> (64 - b)); };
    const uint64_t k0 = le(key.data(), 8), k1 = le(key.data() + 8, 8);
    uint64_t v0 = k0 ^ 0x736f6d6570736575ULL, v1 = k1 ^ 0x646f72616e646f6dULL;
    uint64_t v2 = k0 ^ 0x6c7967656e657261ULL, v3 = k1 ^ 0x7465646279746573ULL;
    const auto rounds = [&](int n) {
        while (n-- > 0) {
            v0 += v1; v1 = rotl(v1, 13); v1 ^= v0; v0 = rotl(v0, 32);
            v2 += v3; v3 = rotl(v3, 16); v3 ^= v2;
            v0 += v3; v3 = rotl(v3, 21); v3 ^= v0;
            v2 += v1; v1 = rotl(v1, 17); v1 ^= v2; v2 = rotl(v2, 32);
        }
    };
    const size_t whole = in.size() / 8 * 8;
    for (size_t i = 0; i < whole; i += 8) {
        const uint64_t m = le(in.data() + i, 8);
        v3 ^= m; rounds(2); v0 ^= m;
    }
    const uint64_t m = le(in.data() + whole, in.size() - whole) | static_cast<uint64_t>(in.size() & 0xff) << 56;
    v3 ^= m; rounds(2); v0 ^= m;
    v2 ^= 0xff; rounds(4);
    return v0 ^ v1 ^ v2 ^ v3;
}

template <typename T>
void put(Bytes& b, T v) {
    for (size_t i = sizeof(T); i-- > 0;) b.push_back(static_cast<uint8_t>(static_cast<uint64_t>(v) >> (8 * i)));
}
template <typename T>
[[nodiscard]] T get(const uint8_t* p) noexcept {
    uint64_t v = 0;
    for (size_t i = 0; i < sizeof(T); ++i) v = v << 8 | p[i];
    return static_cast<T>(v);
}

inline constexpr size_t TAG_BYTES = 8;
inline void seal(Bytes& b, const PairingKey& key) { put<uint64_t>(b, siphash24(key, b)); }
// Returns the authenticated body, or nothing.
[[nodiscard]] inline std::optional<std::span<const uint8_t>> unseal(std::span<const uint8_t> d, const PairingKey& key) noexcept {
    if (d.size() < TAG_BYTES) return std::nullopt;
    const auto body = d.first(d.size() - TAG_BYTES);
    // Compared as one integer, so timing does not reveal how many bytes matched.
    if ((siphash24(key, body) ^ get<uint64_t>(d.data() + body.size())) != 0) return std::nullopt;
    return body;
}

// index * 1e9 / rate without overflowing.
[[nodiscard]] constexpr int64_t samples_to_ns(int64_t samples, uint32_t rate) noexcept {
    return samples / rate * 1'000'000'000 + samples % rate * 1'000'000'000 / rate;
}

struct WirelessAudioPacketHeader {
    uint32_t magic;
    uint8_t  version;
    uint8_t  channel_id;
    uint8_t  redundancy;        // 0, or k: the packet also repeats the block k packets back
    uint32_t sequence_num;
    uint32_t stream_id;         // changes whenever the host restarts
    uint64_t sample_index;      // of this block's first sample
    uint64_t ptp_playout_ns;    // host-clock time at which that sample leaves the speaker
    uint32_t sample_rate_hz;    // 32 bits: 96 kHz does not fit in 16
    uint16_t frames_per_packet;
};

inline constexpr uint32_t AUDIO_MAGIC = 0x42575353u; // "BWSS"
inline constexpr uint32_t SYNC_REQUEST_MAGIC = 0x42575351u;
inline constexpr uint32_t SYNC_REPLY_MAGIC = 0x42575341u;
inline constexpr uint8_t  PROTOCOL_VERSION = 1;
inline constexpr size_t   AUDIO_HEADER_BYTES = 40;
inline constexpr size_t   MAX_DATAGRAM_BYTES = 1472; // 1500 MTU - IPv4 - UDP
inline constexpr uint16_t MAX_FRAMES_PER_PACKET = 480;

[[nodiscard]] constexpr size_t audio_packet_bytes(size_t frames, bool redundant) noexcept {
    return AUDIO_HEADER_BYTES + frames * 3 * (redundant ? 2 : 1) + TAG_BYTES;
}

// One speaker's share of the stream: 24-bit PCM plus a delayed copy, so one lost packet (or a
// burst shorter than `redundancy` packets) costs nothing.
class ChannelPacketizer {
public:
    ChannelPacketizer(uint8_t channel, PairingKey key, uint32_t stream_id, uint32_t rate, uint16_t frames, uint8_t redundancy = 2)
        : key_(key), h_{AUDIO_MAGIC, PROTOCOL_VERSION, channel, redundancy, 0, stream_id, 0, 0, rate, frames} {
        if (channel >= NUM_CHANNELS_9_1 || frames == 0 || frames > MAX_FRAMES_PER_PACKET || rate < 8000 || rate > 192000)
            throw std::invalid_argument("bad packet format");
        if (audio_packet_bytes(frames, redundancy > 0) > MAX_DATAGRAM_BYTES)
            throw std::invalid_argument("packet would not fit one Ethernet/Wi-Fi frame: use fewer frames per packet");
    }

    // samples: frames_per_packet values, `stride` apart (10 for an interleaved mix).
    [[nodiscard]] Bytes next(const float* samples, size_t stride, uint64_t sample_index, uint64_t playout_ns) {
        Bytes block;
        block.reserve(h_.frames_per_packet * 3u);
        for (size_t i = 0; i < h_.frames_per_packet; ++i) {
            const float x = std::isfinite(samples[i * stride]) ? samples[i * stride] : 0.0f;
            const auto v = static_cast<uint32_t>(std::lround(std::clamp(x, -1.0f, 1.0f) * 8388607.0f));
            block.push_back(static_cast<uint8_t>(v >> 16));
            block.push_back(static_cast<uint8_t>(v >> 8));
            block.push_back(static_cast<uint8_t>(v));
        }
        const bool copy = h_.redundancy > 0 && history_.size() >= h_.redundancy;
        ++h_.sequence_num;
        Bytes b;
        b.reserve(audio_packet_bytes(h_.frames_per_packet, copy));
        put(b, h_.magic);
        put(b, h_.version);
        put(b, h_.channel_id);
        put<uint8_t>(b, copy ? h_.redundancy : 0);
        put<uint8_t>(b, 0);
        put(b, h_.sequence_num);
        put(b, h_.stream_id);
        put(b, sample_index);
        put(b, playout_ns);
        put(b, h_.sample_rate_hz);
        put(b, h_.frames_per_packet);
        put<uint16_t>(b, 0);
        b.insert(b.end(), block.begin(), block.end());
        if (copy) b.insert(b.end(), history_.front().begin(), history_.front().end());
        if (h_.redundancy > 0) {
            history_.push_back(std::move(block));
            if (history_.size() > h_.redundancy) history_.pop_front();
        }
        seal(b, key_);
        return b;
    }

private:
    PairingKey key_;
    WirelessAudioPacketHeader h_;
    std::deque<Bytes> history_;
};

struct ParsedAudioPacket {
    WirelessAudioPacketHeader header;
    std::span<const uint8_t> primary;
    std::span<const uint8_t> copy; // empty when header.redundancy == 0
};

[[nodiscard]] inline std::optional<ParsedAudioPacket> parse_audio_packet(std::span<const uint8_t> datagram, const PairingKey& key) noexcept {
    const auto body = unseal(datagram, key);
    if (!body || body->size() < AUDIO_HEADER_BYTES) return std::nullopt;
    const uint8_t* p = body->data();
    const WirelessAudioPacketHeader h{get<uint32_t>(p), p[4], p[5], p[6], get<uint32_t>(p + 8), get<uint32_t>(p + 12),
                                      get<uint64_t>(p + 16), get<uint64_t>(p + 24), get<uint32_t>(p + 32), get<uint16_t>(p + 36)};
    if (h.magic != AUDIO_MAGIC || h.version != PROTOCOL_VERSION || h.channel_id >= NUM_CHANNELS_9_1) return std::nullopt;
    if (h.frames_per_packet == 0 || h.frames_per_packet > MAX_FRAMES_PER_PACKET) return std::nullopt;
    if (h.sample_index >> 60 || h.ptp_playout_ns >> 63) return std::nullopt;
    const size_t block = h.frames_per_packet * 3u;
    if (body->size() != AUDIO_HEADER_BYTES + block * (h.redundancy ? 2 : 1)) return std::nullopt;
    if (h.redundancy && h.sample_index < static_cast<uint64_t>(h.redundancy) * h.frames_per_packet) return std::nullopt;
    const auto pcm = body->subspan(AUDIO_HEADER_BYTES);
    return ParsedAudioPacket{h, pcm.first(block), pcm.subspan(block)};
}

[[nodiscard]] inline float pcm24_to_float(const uint8_t* p) noexcept {
    const int32_t v = static_cast<int32_t>(static_cast<uint32_t>(p[0]) << 24 | static_cast<uint32_t>(p[1]) << 16 | static_cast<uint32_t>(p[2]) << 8) >> 8;
    return static_cast<float>(v) / 8388607.0f;
}

// Speaker -> host, several times a second: doubles as "I am here", clock probe and report.
struct SyncRequest {
    uint8_t  channel_id;
    int64_t  speaker_send_ns;
    int64_t  offset_ns;      // the speaker's current estimate
    uint32_t error_ns;       // UINT32_MAX until it has one
    uint32_t concealed;      // samples made up so far
};
struct SyncReply {
    int64_t speaker_send_ns; // echoed
    int64_t host_recv_ns;
    int64_t host_send_ns;
};

[[nodiscard]] inline Bytes encode(const SyncRequest& r, const PairingKey& key) {
    Bytes b;
    put(b, SYNC_REQUEST_MAGIC);
    put(b, PROTOCOL_VERSION);
    put(b, r.channel_id);
    put(b, r.speaker_send_ns);
    put(b, r.offset_ns);
    put(b, r.error_ns);
    put(b, r.concealed);
    seal(b, key);
    return b;
}
[[nodiscard]] inline std::optional<SyncRequest> parse_sync_request(std::span<const uint8_t> d, const PairingKey& key) noexcept {
    const auto b = unseal(d, key);
    if (!b || b->size() != 30) return std::nullopt;
    const uint8_t* p = b->data();
    if (get<uint32_t>(p) != SYNC_REQUEST_MAGIC || p[4] != PROTOCOL_VERSION || p[5] >= NUM_CHANNELS_9_1) return std::nullopt;
    return SyncRequest{p[5], get<int64_t>(p + 6), get<int64_t>(p + 14), get<uint32_t>(p + 22), get<uint32_t>(p + 26)};
}
[[nodiscard]] inline Bytes encode(const SyncReply& r, const PairingKey& key) {
    Bytes b;
    put(b, SYNC_REPLY_MAGIC);
    put(b, PROTOCOL_VERSION);
    put(b, r.speaker_send_ns);
    put(b, r.host_recv_ns);
    put(b, r.host_send_ns);
    seal(b, key);
    return b;
}
[[nodiscard]] inline std::optional<SyncReply> parse_sync_reply(std::span<const uint8_t> d, const PairingKey& key) noexcept {
    const auto b = unseal(d, key);
    if (!b || b->size() != 29) return std::nullopt;
    const uint8_t* p = b->data();
    if (get<uint32_t>(p) != SYNC_REPLY_MAGIC || p[4] != PROTOCOL_VERSION) return std::nullopt;
    return SyncReply{get<int64_t>(p + 5), get<int64_t>(p + 13), get<int64_t>(p + 21)};
}

} // namespace brians_surround::dsp
