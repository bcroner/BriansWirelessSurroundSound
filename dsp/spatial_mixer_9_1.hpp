#pragma once
#include "room_calibration.hpp"
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <vector>

namespace brians_surround::dsp {

struct Vec3 {
    float x;
    float y;
    float z;
};

class SpatialMixer9_1 {
public:
    explicit SpatialMixer9_1(float sample_rate = 48000.0f) noexcept : sample_rate_(sample_rate) {
        std::array<float, NUM_CHANNELS_9_1> default_dist{3.0f, 3.0f, 2.8f, 3.2f, 2.2f, 2.2f, 2.5f, 2.5f, 3.4f, 3.4f};
        cal_ = RoomCalibrator::calibrate(default_dist);
        float rc = 1.0f / (2.0f * 3.14159265f * 80.0f);
        float dt = 1.0f / sample_rate_;
        lfe_alpha_ = dt / (rc + dt);
    }

    void set_room_distances(const std::array<float, NUM_CHANNELS_9_1>& distances_m) noexcept {
        cal_ = RoomCalibrator::calibrate(distances_m);
    }

    [[nodiscard]] std::array<float, NUM_CHANNELS_9_1> compute_pan_gains(Vec3 source) const noexcept {
        float dist = std::sqrt(source.x * source.x + source.y * source.y + source.z * source.z);
        float atten = 1.0f / (1.0f + 0.15f * dist);
        float pan_x = (dist > 1e-4f) ? (source.x / dist) : 0.0f;
        float pan_z = (dist > 1e-4f) ? (source.z / dist) : 1.0f;
        float l = 0.5f * (1.0f - pan_x) * atten;
        float r = 0.5f * (1.0f + pan_x) * atten;
        float front = 0.5f * (1.0f + pan_z);
        float rear  = 0.5f * (1.0f - pan_z);

        std::array<float, NUM_CHANNELS_9_1> g{};
        g[0] = l * front * cal_[0].linear_gain;
        g[1] = r * front * cal_[1].linear_gain;
        g[2] = (1.0f - std::abs(pan_x)) * atten * cal_[2].linear_gain;
        g[3] = 0.35f * atten * cal_[3].linear_gain;
        g[4] = l * 0.5f * cal_[4].linear_gain;
        g[5] = r * 0.5f * cal_[5].linear_gain;
        g[6] = l * rear * cal_[6].linear_gain;
        g[7] = r * rear * cal_[7].linear_gain;
        g[8] = l * (source.y > 0.0f ? 0.6f : 0.1f) * cal_[8].linear_gain;
        g[9] = r * (source.y > 0.0f ? 0.6f : 0.1f) * cal_[9].linear_gain;
        return g;
    }

    void mix_object_block(const float* mono_in, size_t num_frames, Vec3 source, std::vector<float>& out) noexcept {
        auto gains = compute_pan_gains(source);
        out.resize(num_frames * NUM_CHANNELS_9_1);
        for (size_t i = 0; i < num_frames; ++i) {
            float s = mono_in[i];
            lfe_lp_state_ += lfe_alpha_ * (s - lfe_lp_state_);
            for (size_t ch = 0; ch < NUM_CHANNELS_9_1; ++ch) {
                float raw = (ch == 3) ? (lfe_lp_state_ * gains[3]) : (s * gains[ch]);
                out[i * NUM_CHANNELS_9_1 + ch] = std::tanh(raw);
            }
        }
    }

    [[nodiscard]] const std::array<SpeakerCalibration, NUM_CHANNELS_9_1>& calibration() const noexcept { return cal_; }

private:
    float sample_rate_;
    float lfe_alpha_ = 0.01f;
    float lfe_lp_state_ = 0.0f;
    std::array<SpeakerCalibration, NUM_CHANNELS_9_1> cal_{};
};

} // namespace brians_surround::dsp
