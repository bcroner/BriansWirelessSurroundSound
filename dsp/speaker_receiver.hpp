// SPDX-License-Identifier: AGPL-3.0-or-later
#pragma once
// Runs in each speaker: collects packets, and for every DAC block works out which stream
// position belongs at that instant of host time, then resamples to exactly there. This absorbs
// the difference between the speaker's crystal and the host's without ever adding or dropping
// a whole sample.
#include "clock_sync.hpp"
#include "wireless_protocol.hpp"
#include <array>
#include <cmath>
#include <cstdint>
#include <numbers>
#include <vector>

namespace brians_surround::dsp {

struct ReceiverStats {
    uint64_t packets = 0;           // accepted
    uint64_t rejected = 0;          // bad tag, wrong channel, malformed, not playable now
    uint64_t late_packets = 0;      // primary block arrived after its playout time
    uint64_t recovered_samples = 0; // saved by the redundant copy
    uint64_t concealed_samples = 0; // missing at playout, faded over
    uint64_t resyncs = 0;           // hard jumps of the play position (1 = normal start)
};

class SpeakerReceiver {
public:
    SpeakerReceiver(uint8_t channel, PairingKey key, uint32_t sample_rate)
        : channel_(channel), key_(key), rate_(sample_rate), data_(RING, 0.0f), index_(RING, -1), concealed_(RING, 0) {
        for (size_t p = 0; p <= PHASES; ++p) {
            const double frac = static_cast<double>(p) / PHASES;
            double sum = 0;
            for (size_t t = 0; t < TAPS; ++t) {
                const double x = static_cast<double>(t) - (HALF - 1) - frac;
                const double sinc = std::abs(x) < 1e-12 ? 1.0 : std::sin(std::numbers::pi * x) / (std::numbers::pi * x);
                const double w = 0.5 + 0.5 * std::cos(std::numbers::pi * x / (HALF + 0.5)); // Hann
                sum += kernel_[p][t] = static_cast<float>(sinc * std::max(0.0, w));
            }
            for (float& v : kernel_[p]) v = static_cast<float>(v / sum);
        }
    }

    // host_now_ns: the speaker's current estimate of host time.
    bool push(std::span<const uint8_t> datagram, int64_t host_now_ns) noexcept {
        const auto p = parse_audio_packet(datagram, key_);
        // A playout time far from now is a recording of an old session, or a clock not yet set.
        const int64_t lead = p ? static_cast<int64_t>(p->header.ptp_playout_ns) - host_now_ns : 0;
        if (!p || p->header.channel_id != channel_ || p->header.sample_rate_hz != rate_ || std::llabs(lead) > 500'000'000) {
            ++stats_.rejected;
            return false;
        }
        const auto& h = p->header;
        const auto idx = static_cast<int64_t>(h.sample_index);
        if (!have_stream_ || h.stream_id != stream_id_) {
            if (have_stream_ && host_now_ns - last_packet_ns_ < 250'000'000) { ++stats_.rejected; return false; }
            have_stream_ = true;
            running_ = false;
            stream_id_ = h.stream_id;
            first_index_ = idx;
            newest_ = idx - 1;
            pending_ = 0;
            std::fill(index_.begin(), index_.end(), -1);
        } else if (std::llabs(idx - newest_) > static_cast<int64_t>(RING) / 2) {
            ++stats_.rejected;
            return false;
        }
        ++stats_.packets;
        last_packet_ns_ = host_now_ns;
        if (idx > newest_) {
            anchor_index_ = idx;
            anchor_ns_ = static_cast<int64_t>(h.ptp_playout_ns);
        }
        if (running_ && idx + h.frames_per_packet <= pos_) ++stats_.late_packets;
        store(idx, p->primary, false);
        if (h.redundancy) store(idx - static_cast<int64_t>(h.redundancy) * h.frames_per_packet, p->copy, true);
        if (idx > newest_) {
            stats_.concealed_samples += pending_;
            pending_ = 0;
        }
        newest_ = std::max(newest_, idx + h.frames_per_packet - 1);
        return true;
    }

    // Fills n DAC samples, the first of which leaves the speaker at host time `host_ns`;
    // `rate_ratio` is host seconds per speaker-clock second (1 + a few ppm).
    void render(int64_t host_ns, double rate_ratio, float* out, size_t n) noexcept {
        if (!have_stream_ || host_ns - last_packet_ns_ > 1'000'000'000) {
            running_ = false;
            std::fill(out, out + n, 0.0f);
            return;
        }
        const double want = static_cast<double>(host_ns - anchor_ns_) * rate_ / 1e9; // relative to anchor
        const double floor_want = std::floor(want);
        const int64_t want_i = anchor_index_ + static_cast<int64_t>(floor_want);
        double err = static_cast<double>(want_i - pos_) + (want - floor_want) - frac_;
        if (!running_ || std::abs(err) > 0.002 * rate_) {
            pos_ = want_i;
            frac_ = want - floor_want;
            err = 0;
            running_ = true;
            ++stats_.resyncs;
        }
        last_error_ns_ = err * 1e9 / rate_;
        // Glide, never jump: at most 300 ppm of correction is far below audible pitch change.
        const double step = rate_ratio + std::clamp(0.1 * err / static_cast<double>(n), -3e-4, 3e-4);
        for (size_t i = 0; i < n; ++i) {
            out[i] = interpolate();
            frac_ += step;
            const double whole = std::floor(frac_);
            pos_ += static_cast<int64_t>(whole);
            frac_ -= whole;
        }
    }

    [[nodiscard]] const ReceiverStats& stats() const noexcept { return stats_; }
    [[nodiscard]] bool running() const noexcept { return running_; }
    // Play position in stream samples, and the host time that position was scheduled for.
    [[nodiscard]] double scheduled_ns_of_position() const noexcept {
        return static_cast<double>(anchor_ns_) + (static_cast<double>(pos_ - anchor_index_) + frac_) * 1e9 / rate_;
    }
    [[nodiscard]] double tracking_error_ns() const noexcept { return last_error_ns_; }

private:
    static constexpr size_t RING = 1 << 16, TAPS = 32, HALF = TAPS / 2, PHASES = 256;
    static constexpr size_t slot(int64_t i) noexcept { return static_cast<size_t>(i) & (RING - 1); }

    void store(int64_t idx, std::span<const uint8_t> pcm, bool is_copy) noexcept {
        for (size_t i = 0; i * 3 < pcm.size(); ++i) {
            const int64_t k = idx + static_cast<int64_t>(i);
            const size_t s = slot(k);
            if (index_[s] == k && !concealed_[s]) continue;
            // Already played (with concealment): history must not change under the interpolator.
            if (running_ && k <= pos_ + static_cast<int64_t>(HALF)) continue;
            if (is_copy) ++stats_.recovered_samples;
            data_[s] = pcm24_to_float(&pcm[i * 3]);
            index_[s] = k;
            concealed_[s] = 0;
        }
    }

    float fetch(int64_t k) noexcept {
        if (k < first_index_) return 0;
        const size_t s = slot(k);
        if (index_[s] == k) return data_[s];
        // Missing: repeat the last 5 ms, 20% quieter each time round, so a gap fades out.
        const int64_t period = rate_ / 200;
        const size_t back = slot(k - period);
        data_[s] = index_[back] == k - period ? 0.8f * data_[back] : 0.0f;
        index_[s] = k;
        concealed_[s] = 1;
        // Beyond the newest packet this is either a gap or simply the end of the programme;
        // only a later packet can tell, so hold the count until then.
        ++(k > newest_ ? pending_ : stats_.concealed_samples);
        return data_[s];
    }

    float interpolate() noexcept {
        const double ph = frac_ * PHASES;
        const auto p = std::min(static_cast<size_t>(ph), PHASES - 1);
        const auto mix = static_cast<float>(ph - static_cast<double>(p));
        float acc = 0;
        for (size_t t = 0; t < TAPS; ++t) {
            const float k = kernel_[p][t] + mix * (kernel_[p + 1][t] - kernel_[p][t]);
            acc += k * fetch(pos_ + static_cast<int64_t>(t) - static_cast<int64_t>(HALF) + 1);
        }
        return acc;
    }

    uint8_t channel_;
    PairingKey key_;
    uint32_t rate_;
    std::vector<float> data_;
    std::vector<int64_t> index_;
    std::vector<uint8_t> concealed_;
    std::array<std::array<float, TAPS>, PHASES + 1> kernel_{};

    bool have_stream_ = false, running_ = false;
    uint32_t stream_id_ = 0;
    int64_t first_index_ = 0, newest_ = -1, anchor_index_ = 0, anchor_ns_ = 0, last_packet_ns_ = 0;
    int64_t pos_ = 0;
    uint64_t pending_ = 0;
    double frac_ = 0, last_error_ns_ = 0;
    ReceiverStats stats_;
};

} // namespace brians_surround::dsp
