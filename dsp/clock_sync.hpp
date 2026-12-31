// SPDX-License-Identifier: AGPL-3.0-or-later
#pragma once
// Two-way time transfer (the IEEE 1588 delay request-response arithmetic) and UWB
// double-sided two-way ranging. Accuracy is that of the timestamps fed in: radio/PHY hardware
// timestamps give well under a microsecond, timestamps taken by a program give tens of them.
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <deque>
#include <limits>
#include <vector>

namespace brians_surround::dsp {

struct SyncExchange {
    int64_t speaker_send_ns; // speaker clock
    int64_t host_recv_ns;    // host clock
    int64_t host_send_ns;    // host clock
    int64_t speaker_recv_ns; // speaker clock

    [[nodiscard]] int64_t round_trip_ns() const noexcept {
        return (speaker_recv_ns - speaker_send_ns) - (host_send_ns - host_recv_ns);
    }
    // Speaker clock minus host clock. Assumes both directions take equally long; any
    // asymmetry shows up as half its size in offset and cannot be observed from here.
    [[nodiscard]] int64_t offset_ns() const noexcept {
        return ((speaker_send_ns - host_recv_ns) + (speaker_recv_ns - host_send_ns)) / 2;
    }
};

// Tracks a speaker's clock offset AND drift by fitting a line through the least-delayed quarter
// of the recent exchanges (queueing only ever adds delay, so those are the honest ones).
class ClockEstimator {
public:
    static constexpr size_t WINDOW = 64, MIN_SAMPLES = 8;

    void add(const SyncExchange& x) {
        if (x.round_trip_ns() < 0 || x.speaker_recv_ns < x.speaker_send_ns) return;
        const Sample s{x.speaker_send_ns / 2 + x.speaker_recv_ns / 2, x.offset_ns(), x.round_trip_ns()};
        if (!samples_.empty() && s.local <= samples_.back().local) return;
        // Host restarted: its clock now reads something else entirely. Start again.
        if (ready() && std::llabs(s.offset - offset_at(s.local)) > 5'000'000 + s.rtt) {
            if (++jumps_ >= 3) { samples_.clear(); jumps_ = 0; error_ns_ = INFINITY; }
            else return;
        } else {
            jumps_ = 0;
        }
        samples_.push_back(s);
        if (samples_.size() > WINDOW) samples_.pop_front();
        fit();
    }

    [[nodiscard]] bool ready() const noexcept { return samples_.size() >= MIN_SAMPLES; }
    [[nodiscard]] bool locked(int64_t local_now, double max_error_ns, int64_t max_age_ns = 3'000'000'000) const noexcept {
        return ready() && error_ns_ <= max_error_ns && local_now - samples_.back().local <= max_age_ns;
    }
    [[nodiscard]] int64_t offset_at(int64_t local) const noexcept {
        return ref_offset_ + std::llround(base_ + drift_ * static_cast<double>(local - ref_local_));
    }
    [[nodiscard]] int64_t to_host(int64_t local) const noexcept { return local - offset_at(local); }
    [[nodiscard]] double drift_ppm() const noexcept { return drift_ * 1e6; }
    // One-sigma statistical error of offset_at() now. Path asymmetry is not included.
    [[nodiscard]] double error_ns() const noexcept { return error_ns_; }

private:
    struct Sample { int64_t local, offset, rtt; };

    void fit() {
        auto best = std::vector<Sample>(samples_.begin(), samples_.end());
        const size_t keep = std::max<size_t>(std::min(best.size(), MIN_SAMPLES), best.size() / 4);
        std::nth_element(best.begin(), best.begin() + static_cast<ptrdiff_t>(keep - 1), best.end(),
                         [](const Sample& a, const Sample& b) { return a.rtt < b.rtt; });
        best.resize(keep);

        ref_local_ = samples_.back().local; // differences from here stay exact in doubles
        ref_offset_ = samples_.back().offset;
        const double n = static_cast<double>(keep);
        double mx = 0, my = 0, sxx = 0, sxy = 0, ss = 0;
        const auto x = [&](const Sample& s) { return static_cast<double>(s.local - ref_local_); };
        const auto y = [&](const Sample& s) { return static_cast<double>(s.offset - ref_offset_); };
        for (const auto& s : best) mx += x(s) / n, my += y(s) / n;
        for (const auto& s : best) sxx += (x(s) - mx) * (x(s) - mx), sxy += (x(s) - mx) * (y(s) - my);
        drift_ = sxx > 0 && keep >= 3 ? std::clamp(sxy / sxx, -5e-4, 5e-4) : 0.0; // crystals are < 100 ppm
        base_ = my - drift_ * mx;
        for (const auto& s : best) {
            const double r = y(s) - base_ - drift_ * x(s);
            ss += r * r;
        }
        error_ns_ = keep >= 3 && sxx > 0 ? std::sqrt(ss / (n - 2) * (1 / n + mx * mx / sxx)) : INFINITY;
    }

    std::deque<Sample> samples_;
    int64_t ref_local_ = 0, ref_offset_ = 0;
    double base_ = 0, drift_ = 0, error_ns_ = INFINITY;
    int jumps_ = 0;
};

// Asymmetric double-sided two-way ranging, as used with IEEE 802.15.4z UWB radios. Inputs are
// durations on each device's own clock; crystal error cancels to first order.
[[nodiscard]] inline double ds_twr_distance_m(double round1_s, double reply1_s, double round2_s, double reply2_s) noexcept {
    const double tof = (round1_s * round2_s - reply1_s * reply2_s) / (round1_s + round2_s + reply1_s + reply2_s);
    return tof * 299'702'547.0; // speed of light in air
}

} // namespace brians_surround::dsp
