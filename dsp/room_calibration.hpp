#pragma once
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>

namespace brians_surround::dsp {

constexpr size_t NUM_CHANNELS_9_1 = 10;
constexpr float SPEED_OF_SOUND_MPS = 343.0f;

struct SpeakerCalibration {
    float distance_meters;
    float delay_ms;
    float trim_db;
    float linear_gain;
};

class RoomCalibrator {
public:
    [[nodiscard]] static std::array<SpeakerCalibration, NUM_CHANNELS_9_1> calibrate(
        const std::array<float, NUM_CHANNELS_9_1>& distances_m) noexcept
    {
        float max_dist = 0.0f;
        for (float d : distances_m) {
            if (d > max_dist) max_dist = d;
        }
        std::array<SpeakerCalibration, NUM_CHANNELS_9_1> out{};
        for (size_t i = 0; i < NUM_CHANNELS_9_1; ++i) {
            float d = std::max(0.25f, distances_m[i]);
            float delay_ms = ((max_dist - d) / SPEED_OF_SOUND_MPS) * 1000.0f;
            float db_diff = std::clamp(20.0f * std::log10(d / std::max(0.25f, max_dist)), -6.0f, 6.0f);
            float lin_gain = std::pow(10.0f, db_diff / 20.0f);
            out[i] = SpeakerCalibration{d, delay_ms, db_diff, lin_gain};
        }
        return out;
    }
};

} // namespace brians_surround::dsp
