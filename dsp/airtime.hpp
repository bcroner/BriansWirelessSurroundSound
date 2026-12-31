// SPDX-License-Identifier: AGPL-3.0-or-later
#pragma once
// Will it fit on the air? A first-order 802.11ax budget. PHY rates are what the slowest
// speaker actually gets, not what is printed on the router.
#include "wireless_protocol.hpp"

namespace brians_surround::dsp {

struct AirtimeBudget {
    double unicast_fraction;  // one transmission and one ACK per speaker per packet
    double mu_ofdma_fraction; // one shared transmission to all ten speakers per packet period
};

[[nodiscard]] constexpr AirtimeBudget airtime(size_t frames, uint32_t rate, bool redundant, double phy_mbps) noexcept {
    // UDP 8 + IPv4 20 + LLC/SNAP 8 + MAC header and FCS 30 + CCMP 16 + A-MPDU delimiter 4
    const double bits = static_cast<double>(audio_packet_bytes(frames, redundant) + 86) * 8;
    const double data_us = bits / phy_mbps;
    constexpr double access_us = 34 + 13.5; // voice-priority AIFS plus mean backoff (CWmin 3)
    constexpr double preamble_us = 44, sifs_us = 16, ack_us = 32, trigger_and_mu_ack_us = 110;
    const double periods_per_s = static_cast<double>(rate) / static_cast<double>(frames);
    const double single = access_us + preamble_us + data_us + sifs_us + ack_us;
    const double shared = access_us + preamble_us + 8 + NUM_CHANNELS_9_1 * data_us + sifs_us + trigger_and_mu_ack_us;
    return {single * NUM_CHANNELS_9_1 * periods_per_s / 1e6, shared * periods_per_s / 1e6};
}

} // namespace brians_surround::dsp
