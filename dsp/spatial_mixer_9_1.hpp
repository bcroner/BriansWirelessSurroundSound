// SPDX-License-Identifier: AGPL-3.0-or-later
#pragma once
#include "biquad.hpp"
#include "limiter.hpp"
#include "room_calibration.hpp"
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <numbers>
#include <span>
#include <vector>

namespace brians_surround::dsp {

// Metres from the listener: +x right, +y up, +z front.
struct Vec3 {
    float x;
    float y;
    float z;
};

using ChannelGains = std::array<float, NUM_CHANNELS_9_1>;

// Constant-power panner: pairwise amplitude panning around the seven ear-level speakers,
// cross-faded into the height pair with elevation. The sum of squared gains is always 1.
[[nodiscard]] inline ChannelGains pan_direction(Vec3 s) noexcept {
    constexpr float deg = std::numbers::pi_v<float> / 180.0f;
    constexpr std::array<size_t, 7> ring{Lrs, Ls, L, C, R, Rs, Rrs}; // ascending azimuth
    ChannelGains g{};

    const float dist = std::sqrt(s.x * s.x + s.y * s.y + s.z * s.z);
    float focus = std::min(1.0f, dist / 0.5f); // closer than 0.5 m, spread into all speakers
    if (!std::isfinite(dist) || dist < 1e-6f) {
        s = {0, 0, 1};
        focus = 0;
    }
    const float az = std::atan2(s.x, s.z);
    const float horiz = std::hypot(s.x, s.z);
    const float el = std::max(0.0f, std::atan2(s.y, horiz)); // nothing sits below ear level

    // Ear-level pair.
    size_t hi = 0;
    while (hi < ring.size() && SPEAKER_DIRECTIONS[ring[hi]].azimuth_deg * deg < az) ++hi;
    const size_t a = ring[(hi + ring.size() - 1) % ring.size()], b = ring[hi % ring.size()];
    const float aa = SPEAKER_DIRECTIONS[a].azimuth_deg * deg, ab = SPEAKER_DIRECTIONS[b].azimuth_deg * deg;
    float ga = std::max(0.0f, std::sin(ab - az)), gb = std::max(0.0f, std::sin(az - aa));
    const float n = std::hypot(ga, gb);
    ga /= n;
    gb /= n;

    // Height share. There is only a FRONT height pair, so sources within 45 degrees of front
    // are fully in it at 45 degrees up; rear ones keep some rear level until overhead.
    constexpr float cos45 = std::numbers::sqrt2_v<float> / 2;
    const float behind = std::clamp((cos45 - std::cos(az)) / (cos45 + 1.0f), 0.0f, 1.0f);
    const float full = (45.0f + 45.0f * behind) * deg;
    const float t = std::min(1.0f, el / full) * std::numbers::pi_v<float> / 2;
    const float ear = std::cos(t), top = std::sin(t);
    const float lateral = dist > 1e-6f ? std::clamp(2.0f * s.x / dist, -1.0f, 1.0f) : 0.0f;
    const float th = (lateral + 1.0f) * std::numbers::pi_v<float> / 4;

    g[a] += ga * ear;
    g[b] += gb * ear;
    g[Lw] = std::cos(th) * top;
    g[Rw] = std::sin(th) * top;
    if (focus < 1.0f)
        for (size_t c = 0; c < g.size(); ++c)
            if (c != LFE_CHANNEL) g[c] = std::sqrt(focus * g[c] * g[c] + (1.0f - focus) / 9.0f);
    return g;
}

struct MixerConfig {
    float sample_rate = 48000.0f;
    bool  bass_management = true;   // send satellite lows to the subwoofer
    float crossover_hz = 80.0f;
    float lfe_lowpass_hz = 120.0f;
    float lfe_inband_gain_db = 10.0f; // cinema convention: LFE is recorded 10 dB low
    float object_lfe_send = 0.35f;  // only used with bass management off (else bass doubles)
    float master_gain = 1.0f;
    float limiter_lookahead_ms = 0.5f;
};

struct AudioObject {
    uint32_t     id;       // stable per source: gain ramps are tracked by id
    const float* samples;  // mono, num_frames long
    Vec3         position;
    float        gain = 1.0f;
};

class SpatialMixer9_1 {
public:
    explicit SpatialMixer9_1(float sample_rate = 48000.0f) : SpatialMixer9_1(with_rate(sample_rate)) {}

    explicit SpatialMixer9_1(const MixerConfig& cfg)
        : cfg_(cfg),
          mains_limiter_(NUM_CHANNELS_9_1 - 1, lookahead(cfg), cfg.sample_rate),
          sub_limiter_(1, lookahead(cfg), cfg.sample_rate),
          bass_lp_(cfg.sample_rate, cfg.crossover_hz, false),
          lfe_lp_(cfg.sample_rate, cfg.lfe_lowpass_hz, false),
          lfe_gain_(std::pow(10.0f, cfg.lfe_inband_gain_db / 20.0f))
    {
        for (auto& f : hp_) f = LinkwitzRiley4(cfg.sample_rate, cfg.crossover_hz, true);
        set_calibration(RoomCalibrator::calibrate({3.0f, 3.0f, 2.8f, 3.2f, 2.2f, 2.2f, 2.5f, 2.5f, 3.4f, 3.4f}));
    }

    void set_room_distances(const std::array<float, NUM_CHANNELS_9_1>& distances_m) {
        set_calibration(RoomCalibrator::calibrate(distances_m));
    }

    // Clears the alignment delay lines: call between programmes, not mid-stream.
    void set_calibration(const RoomCalibration& cal) {
        cal_ = cal;
        for (size_t c = 0; c < NUM_CHANNELS_9_1; ++c) {
            const float ms = std::clamp(cal_[c].delay_ms, 0.0f, 100.0f);
            // Nearest sample: at most 10 us (3.6 mm of air) from exact at 48 kHz.
            delay_[c].assign(static_cast<size_t>(std::lround(ms * cfg_.sample_rate / 1000.0f)), 0.0f);
            delay_pos_[c] = 0;
            eq_[c].clear();
            for (const auto& b : cal_[c].eq)
                eq_[c].push_back(Biquad::peaking(cfg_.sample_rate, b.frequency_hz, b.gain_db, b.q));
        }
    }

    // Object gains before room trims; index 3 is the LFE send used without bass management.
    [[nodiscard]] ChannelGains compute_pan_gains(Vec3 source) const noexcept {
        ChannelGains g = pan_direction(source);
        const float d = std::sqrt(source.x * source.x + source.y * source.y + source.z * source.z);
        const float atten = std::isfinite(d) ? 1.0f / (1.0f + 0.15f * d) : 0.0f;
        for (float& v : g) v *= atten;
        g[LFE_CHANNEL] = cfg_.bass_management ? 0.0f : cfg_.object_lfe_send * atten;
        return g;
    }

    // Mixes any number of objects plus an optional interleaved 10-channel bed (internal
    // channel order). `out` is resized to num_frames * 10, interleaved, |x| < 1.
    void process_block(std::span<const AudioObject> objects, const float* bed, size_t num_frames,
                       std::vector<float>& out)
    {
        constexpr size_t N = NUM_CHANNELS_9_1;
        out.assign(num_frames * N, 0.0f);
        if (num_frames == 0) return;
        if (bed)
            for (size_t i = 0; i < out.size(); ++i) out[i] = finite(bed[i]);

        for (auto& s : slots_) s.seen = false;
        for (const auto& o : objects) {
            ChannelGains to = compute_pan_gains(o.position);
            for (float& v : to) v *= finite(o.gain);
            Slot& slot = slot_for(o.id, to);
            for (size_t c = 0; c < N; ++c) {
                const float from = slot.gains[c], step = (to[c] - from) / static_cast<float>(num_frames);
                if (from == 0.0f && to[c] == 0.0f) continue;
                for (size_t i = 0; i < num_frames; ++i)
                    out[i * N + c] += finite(o.samples[i]) * (from + step * static_cast<float>(i + 1));
            }
            slot.gains = to;
            slot.seen = true;
        }
        std::erase_if(slots_, [](const Slot& s) { return !s.seen; });

        for (size_t i = 0; i < num_frames; ++i) finish_frame(&out[i * N]);
    }

    void mix_object_block(const float* mono_in, size_t num_frames, Vec3 source, std::vector<float>& out) {
        const AudioObject o{0, mono_in, source};
        process_block({&o, 1}, nullptr, num_frames, out);
    }

    void set_master_gain(float g) noexcept { cfg_.master_gain = std::max(0.0f, finite(g)); }
    [[nodiscard]] const RoomCalibration& calibration() const noexcept { return cal_; }
    [[nodiscard]] const MixerConfig& config() const noexcept { return cfg_; }
    // Added to every channel, on top of the room-alignment delays.
    [[nodiscard]] size_t latency_frames() const noexcept { return mains_limiter_.latency(); }
    [[nodiscard]] float deepest_limiter_gain() const noexcept {
        return std::min(mains_limiter_.deepest_gain(), sub_limiter_.deepest_gain());
    }

private:
    struct Slot {
        uint32_t     id;
        ChannelGains gains;
        bool         seen;
    };

    static MixerConfig with_rate(float fs) { MixerConfig c; c.sample_rate = fs; return c; }
    static size_t lookahead(const MixerConfig& c) {
        return static_cast<size_t>(std::lround(c.limiter_lookahead_ms * c.sample_rate / 1000.0f));
    }
    // One NaN would otherwise live forever in the IIR filters.
    static float finite(float x) noexcept { return std::isfinite(x) ? x : 0.0f; }

    Slot& slot_for(uint32_t id, const ChannelGains& initial) {
        for (auto& s : slots_)
            if (s.id == id) return s;
        return slots_.emplace_back(Slot{id, initial, true});
    }

    void finish_frame(float* f) noexcept {
        float sub = lfe_lp_.process(f[LFE_CHANNEL]) * lfe_gain_;
        if (cfg_.bass_management) {
            float sum = 0;
            for (size_t c = 0; c < NUM_CHANNELS_9_1; ++c) {
                if (c == LFE_CHANNEL) continue;
                sum += f[c];
                f[c] = hp_[c].process(f[c]);
            }
            sub += bass_lp_.process(sum);
        }
        f[LFE_CHANNEL] = sub;

        for (size_t c = 0; c < NUM_CHANNELS_9_1; ++c) {
            float x = f[c];
            for (auto& b : eq_[c]) x = b.process(x);
            x *= cal_[c].linear_gain * cfg_.master_gain;
            if (!delay_[c].empty()) {
                std::swap(x, delay_[c][delay_pos_[c]]);
                delay_pos_[c] = (delay_pos_[c] + 1) % delay_[c].size();
            }
            f[c] = x;
        }

        // The sub is limited on its own so that a bass hit cannot duck the dialogue.
        sub = f[LFE_CHANNEL];
        sub_limiter_.process(&sub);
        std::array<float, NUM_CHANNELS_9_1 - 1> mains{};
        for (size_t c = 0, k = 0; c < NUM_CHANNELS_9_1; ++c)
            if (c != LFE_CHANNEL) mains[k++] = f[c];
        mains_limiter_.process(mains.data());
        for (size_t c = 0, k = 0; c < NUM_CHANNELS_9_1; ++c) f[c] = c == LFE_CHANNEL ? sub : mains[k++];
    }

    MixerConfig cfg_;
    LookaheadLimiter mains_limiter_, sub_limiter_;
    LinkwitzRiley4 bass_lp_, lfe_lp_;
    float lfe_gain_;
    std::array<LinkwitzRiley4, NUM_CHANNELS_9_1> hp_{};
    std::array<std::vector<Biquad>, NUM_CHANNELS_9_1> eq_{};
    std::array<std::vector<float>, NUM_CHANNELS_9_1> delay_{};
    std::array<size_t, NUM_CHANNELS_9_1> delay_pos_{};
    RoomCalibration cal_{};
    std::vector<Slot> slots_;
};

} // namespace brians_surround::dsp
