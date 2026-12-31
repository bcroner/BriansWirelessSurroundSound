// SPDX-License-Identifier: AGPL-3.0-or-later
#pragma once
#include <algorithm>
#include <cmath>
#include <cstddef>
#include <vector>

namespace brians_surround::dsp {

// Look-ahead peak limiter over a linked group of channels. Below the ceiling it is a pure
// delay; above it, output can never exceed the ceiling (the averaging window only ever sees
// gains that are already low enough for the sample leaving the delay line).
class LookaheadLimiter {
public:
    LookaheadLimiter(size_t channels, size_t lookahead, float sample_rate,
                     float ceiling = 0.98f, float release_s = 0.08f)
        : channels_(channels), look_(std::max<size_t>(1, lookahead)), ceiling_(ceiling),
          release_(1.0f - std::exp(-1.0f / (release_s * sample_rate))),
          delay_(channels_ * look_, 0.0f), target_(look_ + 1, 1.0f), box_(look_, 1.0f) {}

    // frame: `channels` samples, processed in place; output lags input by `lookahead`.
    void process(float* frame) noexcept {
        float peak = 0;
        for (size_t c = 0; c < channels_; ++c) peak = std::max(peak, std::abs(frame[c]));
        target_[t_] = peak > ceiling_ ? ceiling_ / peak : 1.0f;
        t_ = (t_ + 1) % target_.size();

        held_ += (1.0f - held_) * release_;
        for (float g : target_) held_ = std::min(held_, g);
        box_[b_] = held_;
        float sum = 0;
        for (float g : box_) sum += g;
        const float gain = std::min(1.0f, sum / static_cast<float>(look_));

        for (size_t c = 0; c < channels_; ++c) {
            float& slot = delay_[b_ * channels_ + c];
            const float x = frame[c];
            frame[c] = std::clamp(slot * gain, -ceiling_, ceiling_); // clamp only mops up rounding
            slot = x;
        }
        b_ = (b_ + 1) % look_;
        min_gain_ = std::min(min_gain_, gain);
    }

    [[nodiscard]] size_t latency() const noexcept { return look_; }
    [[nodiscard]] float deepest_gain() const noexcept { return min_gain_; }

private:
    size_t channels_, look_;
    float ceiling_, release_;
    std::vector<float> delay_, target_, box_;
    size_t t_ = 0, b_ = 0;
    float held_ = 1, min_gain_ = 1;
};

} // namespace brians_surround::dsp
