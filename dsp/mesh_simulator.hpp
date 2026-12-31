// SPDX-License-Identifier: AGPL-3.0-or-later
#pragma once
// Runs the real packetizer, clock estimator and receivers against simulated radios and
// crystals, where the true time is known, so sync error can be measured rather than assumed.
#include "speaker_receiver.hpp"
#include "wireless_speaker_mesh.hpp"
#include <algorithm>
#include <cmath>
#include <map>
#include <memory>
#include <numbers>
#include <random>
#include <vector>

namespace brians_surround::dsp {

struct SimulationConfig {
    MeshConfig mesh{};
    double seconds = 20;
    double loss = 0.01;                 // long-run packet loss
    double mean_burst = 1.5;            // packets lost in a row, on average
    double latency_us = 400;            // fastest delivery
    double latency_jitter_us = 250;     // mean of the exponential queueing delay on top
    // Hardware timestamps are taken at the antenna, after all queueing, and are good to tens of
    // nanoseconds. Software ones are taken before the queue and at the scheduler's mercy.
    bool   hardware_timestamps = true;
    double timestamp_noise_ns = 50;     // 1 sigma
    double max_crystal_ppm = 50;
    double thermal_ppm_per_s = 0.005;   // how fast each crystal wanders
    uint64_t seed = 1;
};

struct SimulationResult {
    double max_abs_error_ns = 0;   // worst |actual - scheduled| playout instant, any speaker
    double max_spread_ns = 0;      // worst difference between two speakers at one instant
    double rms_error_ns = 0;
    double worst_estimated_ns = 0; // what the speakers themselves reported at the end
    double loss_measured = 0;
    double concealed_fraction = 0;
    double recovered_fraction = 0;
    double snr_db = 0;             // received vs ideal, worst speaker
    uint64_t late = 0, resyncs = 0;
};

[[nodiscard]] inline SimulationResult simulate(const SimulationConfig& c) {
    constexpr size_t N = NUM_CHANNELS_9_1;
    std::mt19937_64 rng(c.seed);
    std::uniform_real_distribution<double> uni(0, 1);
    std::normal_distribution<double> noise(0, c.timestamp_noise_ns);
    std::exponential_distribution<double> queue(1.0 / std::max(1e-9, c.latency_jitter_us * 1000));

    struct Speaker {
        double ppm, phase;
        int64_t offset;
        bool burst = false;
        ClockEstimator clock;
        std::unique_ptr<SpeakerReceiver> rx;
        std::multimap<int64_t, Bytes> in_flight;
        double sig = 0, err = 0, dac_ns = 0, last_error = 0;
    };
    // Local clock as a function of true (= host) time, with a slow sinusoidal thermal wander.
    constexpr double period_s = 120;
    const double w = 2 * std::numbers::pi / period_s, amp_ppm = c.thermal_ppm_per_s / w;
    const auto drift = [&](const Speaker& s, double t) { return (s.ppm + amp_ppm * std::sin(w * t + s.phase)) * 1e-6; };
    const auto local = [&](const Speaker& s, int64_t t_ns) {
        const double t = static_cast<double>(t_ns) / 1e9;
        const double wander = amp_ppm * 1e-6 / w * (std::cos(s.phase) - std::cos(w * t + s.phase));
        return t_ns + s.offset + std::llround((s.ppm * 1e-6 * t + wander) * 1e9);
    };

    WirelessSpeakerMesh mesh(c.mesh);
    const uint32_t fs = c.mesh.sample_rate;
    const size_t F = c.mesh.frames_per_packet;
    std::vector<Speaker> sp(N);
    for (size_t i = 0; i < N; ++i) {
        sp[i].ppm = c.max_crystal_ppm * (2 * uni(rng) - 1);
        sp[i].phase = 2 * std::numbers::pi * uni(rng);
        sp[i].offset = static_cast<int64_t>(uni(rng) * 1e12);
        sp[i].rx = std::make_unique<SpeakerReceiver>(static_cast<uint8_t>(i), c.mesh.key, fs);
    }
    const auto signal = [&](double sample) { return 0.4 * std::sin(2 * std::numbers::pi * 997.0 * std::fmod(sample / fs, 1.0)); };

    // Gilbert-Elliott losses.
    const double leave = 1.0 / std::max(1.0, c.mean_burst);
    const double enter = c.loss < 1 ? leave * c.loss / (1 - c.loss) : 1;

    const double warmup_s = 10; // the sync window fills before audio starts
    const auto exchange = [&](Speaker& s, int64_t t) {
        const auto path = [&] { return c.hardware_timestamps ? int64_t{17} : static_cast<int64_t>(c.latency_us * 1000 + queue(rng)); }; // 17 ns = 5 m
        const int64_t up = path(), down = path();
        const auto stamp = [&](int64_t v) { return v + std::llround(noise(rng)); };
        s.clock.add({stamp(local(s, t)), stamp(t + up), stamp(t + up + 50'000), stamp(local(s, t + up + 50'000 + down))});
    };
    int64_t next_sync = 0;
    const auto start = static_cast<int64_t>(warmup_s * 1e9);
    for (; next_sync < start; next_sync += 125'000'000)
        for (auto& s : sp) exchange(s, next_sync);
    for (auto& s : sp) s.dac_ns = static_cast<double>(start) + uni(rng) * 1e6; // DACs are not in step

    SimulationResult r;
    double sum_sq = 0;
    uint64_t count = 0, sent = 0, lost = 0;
    std::vector<float> block(F * N), out(F);
    const auto blocks = static_cast<int64_t>(c.seconds * fs / static_cast<double>(F));
    for (int64_t b = 0; b < blocks; ++b) {
        const int64_t idx = b * static_cast<int64_t>(F), now = start + samples_to_ns(idx, fs);
        if (now >= next_sync) {
            for (auto& s : sp) if (uni(rng) >= c.loss) exchange(s, now);
            next_sync += 125'000'000;
        }
        for (size_t i = 0; i < F; ++i)
            for (size_t ch = 0; ch < N; ++ch) block[i * N + ch] = static_cast<float>(signal(static_cast<double>(idx) + static_cast<double>(i)));
        auto packets = mesh.packetize(block.data(), static_cast<uint64_t>(idx), now);
        double lo = 1e18, hi = -1e18;
        for (size_t ch = 0; ch < N; ++ch) {
            auto& s = sp[ch];
            ++sent;
            s.burst = s.burst ? uni(rng) >= leave : uni(rng) < enter;
            if (s.burst) ++lost;
            else s.in_flight.emplace(now + static_cast<int64_t>(c.latency_us * 1000 + queue(rng)), std::move(packets[ch]));
            // The DAC asks for blocks at the pace of its own crystal, not the host's.
            for (; s.dac_ns <= static_cast<double>(now); ) {
                const auto t = static_cast<int64_t>(std::llround(s.dac_ns));
                while (!s.in_flight.empty() && s.in_flight.begin()->first <= t) {
                    const int64_t at = s.in_flight.begin()->first;
                    s.rx->push(s.in_flight.begin()->second, s.clock.to_host(local(s, at)));
                    s.in_flight.erase(s.in_flight.begin());
                }
                s.rx->render(s.clock.to_host(local(s, t)), 1.0 - s.clock.drift_ppm() * 1e-6, out.data(), F);
                const double sample_ns = 1e9 / fs / (1 + drift(s, s.dac_ns / 1e9));
                const double began = s.dac_ns;
                s.dac_ns += static_cast<double>(F) * sample_ns;
                if (!s.rx->running() || b * static_cast<int64_t>(F) < fs / 2) continue;
                s.last_error = s.dac_ns - s.rx->scheduled_ns_of_position();
                r.max_abs_error_ns = std::max(r.max_abs_error_ns, std::abs(s.last_error));
                sum_sq += s.last_error * s.last_error;
                ++count;
                for (size_t i = 0; i < F; ++i) {
                    const double due = began + static_cast<double>(i) * sample_ns - static_cast<double>(start + c.mesh.buffer_ahead_ns);
                    const double ideal = signal(due * fs / 1e9);
                    s.sig += ideal * ideal;
                    s.err += (out[i] - ideal) * (out[i] - ideal);
                }
            }
            if (s.rx->running() && b * static_cast<int64_t>(F) >= fs) {
                lo = std::min(lo, s.last_error);
                hi = std::max(hi, s.last_error);
            }
        }
        if (hi >= lo) r.max_spread_ns = std::max(r.max_spread_ns, hi - lo);
    }
    r.rms_error_ns = std::sqrt(sum_sq / static_cast<double>(std::max<uint64_t>(1, count)));
    r.loss_measured = static_cast<double>(lost) / static_cast<double>(std::max<uint64_t>(1, sent));
    r.snr_db = 1e9;
    uint64_t hidden = 0, saved = 0;
    for (auto& s : sp) {
        const auto& st = s.rx->stats();
        hidden += st.concealed_samples;
        saved += st.recovered_samples;
        r.late += st.late_packets;
        r.resyncs += st.resyncs;
        r.worst_estimated_ns = std::max(r.worst_estimated_ns, s.clock.error_ns());
        r.snr_db = std::min(r.snr_db, 10 * std::log10(s.sig / std::max(1e-30, s.err)));
    }
    const double total = static_cast<double>(blocks) * static_cast<double>(F * N);
    r.concealed_fraction = static_cast<double>(hidden) / total;
    r.recovered_fraction = static_cast<double>(saved) / total;
    return r;
}

} // namespace brians_surround::dsp
