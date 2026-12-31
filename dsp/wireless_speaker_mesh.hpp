// SPDX-License-Identifier: AGPL-3.0-or-later
#pragma once
#include "channel_layout.hpp"
#include "wireless_protocol.hpp"
#include <array>
#include <cstdint>
#include <cstdlib>
#include <optional>
#include <span>
#include <string_view>
#include <vector>

namespace brians_surround::dsp {

struct WirelessSpeakerNode {
    uint8_t          channel_id = 0;
    std::string_view label{};
    int64_t          clock_error_ns = 0; // how far this speaker's idea of host time may be off
    uint32_t         concealed = 0;
    int64_t          last_heard_ns = 0;
    int64_t          last_speaker_send_ns = 0;
    bool             paired = false;
    bool             synced = false;     // has reported an error figure at least once
};

struct MeshConfig {
    PairingKey key{};
    uint32_t   stream_id = 1;
    uint32_t   sample_rate = 48000;
    uint16_t   frames_per_packet = 48;     // 1 ms
    uint8_t    redundancy = 2;
    int64_t    buffer_ahead_ns = 4'000'000; // send-to-playout
};

// The host's side of the mesh: who is present, how well they are synchronised, and the
// packets for each of them.
class WirelessSpeakerMesh {
public:
    static constexpr int64_t STALE_NS = 3'000'000'000;

    explicit WirelessSpeakerMesh(const MeshConfig& cfg = {}) : cfg_(cfg) {
        packetizers_.reserve(NUM_CHANNELS_9_1);
        for (size_t i = 0; i < NUM_CHANNELS_9_1; ++i) {
            const auto ch = static_cast<uint8_t>(i);
            nodes_[i].channel_id = ch;
            nodes_[i].label = CHANNEL_LABELS[i];
            packetizers_.emplace_back(ch, cfg.key, cfg.stream_id, cfg.sample_rate, cfg.frames_per_packet, cfg.redundancy);
        }
        if (cfg.redundancy > 0 && samples_to_ns(static_cast<int64_t>(cfg.redundancy + 1) * cfg.frames_per_packet, cfg.sample_rate) > cfg.buffer_ahead_ns)
            throw std::invalid_argument("the redundant copy would arrive after playout: raise the buffer or lower frames/redundancy");
    }

    // Feeds in an authenticated request. False if it is a replay or another live device
    // already holds this channel (`same_sender`: it came from the address on record).
    bool on_sync_request(const SyncRequest& r, int64_t host_now_ns, bool same_sender) noexcept {
        auto& n = nodes_[r.channel_id];
        const bool live = n.paired && host_now_ns - n.last_heard_ns <= STALE_NS;
        if (live && (!same_sender || r.speaker_send_ns <= n.last_speaker_send_ns)) return false;
        n.paired = true;
        n.last_heard_ns = host_now_ns;
        n.last_speaker_send_ns = r.speaker_send_ns;
        n.concealed = r.concealed;
        n.synced = r.error_ns != UINT32_MAX;
        n.clock_error_ns = r.error_ns;
        return true;
    }

    // For radios that report sync themselves (hardware PTP or UWB).
    void update_ptp_sync(uint8_t channel_id, int64_t error_ns, int64_t host_now_ns = 0) noexcept {
        if (channel_id >= NUM_CHANNELS_9_1) return;
        auto& n = nodes_[channel_id];
        n.paired = n.synced = true;
        n.clock_error_ns = error_ns;
        n.last_heard_ns = host_now_ns;
    }

    [[nodiscard]] bool present(size_t ch, int64_t host_now_ns) const noexcept {
        return nodes_[ch].paired && host_now_ns - nodes_[ch].last_heard_ns <= STALE_NS;
    }
    // True only when all ten speakers are present, reporting, and inside the limit.
    [[nodiscard]] bool all_speakers_phase_locked(int64_t max_error_ns = 1000, int64_t host_now_ns = 0) const noexcept {
        for (size_t c = 0; c < NUM_CHANNELS_9_1; ++c) {
            const auto& n = nodes_[c];
            if (!present(c, host_now_ns) || !n.synced) return false;
            if (n.clock_error_ns > max_error_ns || n.clock_error_ns < -max_error_ns) return false;
        }
        return true;
    }

    // Packets for one block (frames_per_packet x 10, interleaved), indexed by channel.
    [[nodiscard]] std::array<Bytes, NUM_CHANNELS_9_1> packetize(const float* mix, uint64_t sample_index, int64_t send_time_ns) {
        std::array<Bytes, NUM_CHANNELS_9_1> out;
        for (size_t c = 0; c < NUM_CHANNELS_9_1; ++c)
            out[c] = packetizers_[c].next(mix + c, NUM_CHANNELS_9_1, sample_index, static_cast<uint64_t>(send_time_ns + cfg_.buffer_ahead_ns));
        return out;
    }

    [[nodiscard]] const std::array<WirelessSpeakerNode, NUM_CHANNELS_9_1>& nodes() const noexcept { return nodes_; }
    [[nodiscard]] const MeshConfig& config() const noexcept { return cfg_; }

private:
    MeshConfig cfg_;
    std::array<WirelessSpeakerNode, NUM_CHANNELS_9_1> nodes_{};
    std::vector<ChannelPacketizer> packetizers_;
};

} // namespace brians_surround::dsp
