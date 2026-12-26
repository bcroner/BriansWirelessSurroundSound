#pragma once
#include "room_calibration.hpp"
#include <array>
#include <cstdint>
#include <string_view>

namespace brians_surround::dsp {

struct WirelessSpeakerNode {
    uint8_t          channel_id;
    std::string_view label;
    int32_t          clock_offset_ns;
    int8_t           rssi_dbm;
    bool             paired;
};

struct WirelessAudioPacketHeader {
    uint32_t magic;
    uint32_t sequence_num;
    uint64_t ptp_playout_ns;
    uint16_t sample_rate_hz;
    uint16_t frames_per_packet;
};

class WirelessSpeakerMesh {
public:
    static constexpr uint32_t PACKET_MAGIC = 0x42575353u;

    WirelessSpeakerMesh() noexcept {
        constexpr std::array<std::string_view, NUM_CHANNELS_9_1> names{{
            "Front-Left (L)", "Front-Right (R)", "Center (C)", "Subwoofer (LFE)",
            "Surround-Left (Ls)", "Surround-Right (Rs)", "Rear-Left (Lrs)", "Rear-Right (Rrs)",
            "Height-Left (Lw)", "Height-Right (Rw)"
        }};
        for (size_t i = 0; i < NUM_CHANNELS_9_1; ++i) {
            nodes_[i] = WirelessSpeakerNode{static_cast<uint8_t>(i), names[i], 0, -42, true};
        }
    }

    void update_ptp_sync(uint8_t channel_id, int32_t offset_ns, int8_t rssi_dbm) noexcept {
        if (channel_id >= NUM_CHANNELS_9_1) return;
        nodes_[channel_id].clock_offset_ns = offset_ns;
        nodes_[channel_id].rssi_dbm        = rssi_dbm;
    }

    [[nodiscard]] WirelessAudioPacketHeader stamp_isochronous_packet(
        uint64_t host_now_ns,
        uint64_t buffer_ahead_ns = 4000000ULL) noexcept
    {
        seq_++;
        return WirelessAudioPacketHeader{PACKET_MAGIC, seq_, host_now_ns + buffer_ahead_ns, 48000, 48};
    }

    [[nodiscard]] bool all_speakers_phase_locked(int32_t max_jitter_ns = 5000) const noexcept {
        for (const auto& n : nodes_) {
            if (!n.paired) return false;
            int32_t abs_off = (n.clock_offset_ns < 0) ? -n.clock_offset_ns : n.clock_offset_ns;
            if (abs_off > max_jitter_ns) return false;
        }
        return true;
    }

private:
    std::array<WirelessSpeakerNode, NUM_CHANNELS_9_1> nodes_{};
    uint32_t seq_ = 0;
};

} // namespace brians_surround::dsp
