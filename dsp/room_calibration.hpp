// SPDX-License-Identifier: AGPL-3.0-or-later
#pragma once
#include "channel_layout.hpp"
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <vector>

namespace brians_surround::dsp {

constexpr float SPEED_OF_SOUND_MPS = 343.0f; // dry air, 20 C
constexpr float MIN_DISTANCE_M = 0.25f;
constexpr float MIN_TRIM_DB = -12.0f;

struct PeqBand {
    float frequency_hz;
    float gain_db;
    float q;
};

struct SpeakerCalibration {
    float distance_meters = 0;
    float delay_ms = 0;
    float trim_db = 0;
    float linear_gain = 1;
    std::vector<PeqBand> eq{}; // room-mode cuts, filled in by room_measurement.hpp
};

using RoomCalibration = std::array<SpeakerCalibration, NUM_CHANNELS_9_1>;

class RoomCalibrator {
public:
    // Delays the nearer speakers and turns them down so that every speaker arrives together
    // and equally loud at the seat, assuming free-field 1/r level.
    [[nodiscard]] static RoomCalibration calibrate(
        const std::array<float, NUM_CHANNELS_9_1>& distances_m)
    {
        std::array<float, NUM_CHANNELS_9_1> d{};
        for (size_t i = 0; i < d.size(); ++i)
            d[i] = std::isfinite(distances_m[i]) ? std::max(MIN_DISTANCE_M, distances_m[i]) : MIN_DISTANCE_M;
        const float farthest = *std::max_element(d.begin(), d.end());

        RoomCalibration out{};
        for (size_t i = 0; i < d.size(); ++i) {
            out[i].distance_meters = d[i];
            out[i].delay_ms = (farthest - d[i]) / SPEED_OF_SOUND_MPS * 1000.0f;
            set_trim(out[i], 20.0f * std::log10(d[i] / farthest));
        }
        return out;
    }

    static void set_trim(SpeakerCalibration& c, float db) noexcept {
        c.trim_db = std::clamp(db, MIN_TRIM_DB, 0.0f);
        c.linear_gain = std::pow(10.0f, c.trim_db / 20.0f);
    }
};

} // namespace brians_surround::dsp
