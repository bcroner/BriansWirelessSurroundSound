// SPDX-License-Identifier: AGPL-3.0-or-later
#pragma once
// Does not use assert(): Release builds define NDEBUG, which would silently remove every check.
#include "airtime.hpp"
#include "mesh_simulator.hpp"
#include "room_measurement.hpp"
#include "spatial_feed.hpp"
#include "spatial_mixer_9_1.hpp"
#include "wav_io.hpp"
#include <cmath>
#include <cstdio>
#include <functional>
#include <numbers>
#include <random>
#include <string>
#include <vector>

namespace brians_surround::self_test {
using namespace dsp;

inline int failures = 0, checks = 0;

#define BWSS_CHECK(cond) \
    (++checks, (cond) ? void() : (++failures, void(std::printf("  FAILED %s:%d  %s\n", __FILE__, __LINE__, #cond))))
#define BWSS_NEAR(a, b, tol) \
    do { \
        const double va = (a), vb = (b); \
        ++checks; \
        if (!(std::abs(va - vb) <= (tol))) ++failures, std::printf("  FAILED %s:%d  %s = %.9g, expected %.9g\n", __FILE__, __LINE__, #a, va, vb); \
    } while (0)

template <typename F>
bool throws(F&& f) {
    try { f(); } catch (const std::exception&) { return true; }
    return false;
}

inline Vec3 polar(double az_deg, double el_deg, double r = 2) {
    const double a = az_deg * std::numbers::pi / 180, e = el_deg * std::numbers::pi / 180;
    return {static_cast<float>(r * std::sin(a) * std::cos(e)), static_cast<float>(r * std::sin(e)), static_cast<float>(r * std::cos(a) * std::cos(e))};
}
inline double power(const ChannelGains& g) {
    double p = 0;
    for (const float v : g) p += static_cast<double>(v) * v;
    return p;
}
inline double rms_db(const std::vector<float>& x, size_t ch, size_t skip) {
    double e = 0;
    size_t n = 0;
    for (size_t i = skip; i * 10 + ch < x.size(); ++i, ++n) e += static_cast<double>(x[i * 10 + ch]) * x[i * 10 + ch];
    return 10 * std::log10(e / static_cast<double>(n) + 1e-30);
}
inline std::vector<float> tone(double hz, size_t n, double amp = 0.25, double fs = 48000) {
    std::vector<float> s(n);
    for (size_t i = 0; i < n; ++i) s[i] = static_cast<float>(amp * std::sin(2 * std::numbers::pi * hz * static_cast<double>(i) / fs));
    return s;
}

inline void panner() {
    // A source standing where a speaker stands plays from that speaker alone.
    for (size_t c = 0; c < NUM_CHANNELS_9_1; ++c) {
        if (c == LFE_CHANNEL) continue;
        const auto g = pan_direction(polar(SPEAKER_DIRECTIONS[c].azimuth_deg, SPEAKER_DIRECTIONS[c].elevation_deg));
        BWSS_NEAR(g[c], 1.0, 2e-3);
        BWSS_NEAR(power(g), 1.0, 1e-4);
    }
    // Constant loudness, and no jumps, everywhere on the sphere and through the listener.
    double worst_power = 0, worst_step = 0;
    const auto distance = [](const ChannelGains& a, const ChannelGains& b) {
        double d = 0;
        for (size_t c = 0; c < a.size(); ++c) d = std::max(d, static_cast<double>(std::abs(a[c] - b[c])));
        return d;
    };
    for (int el = -90; el <= 90; el += 3)
        for (int az = -180; az < 180; ++az) {
            const auto g = pan_direction(polar(az, el));
            worst_power = std::max(worst_power, std::abs(power(g) - 1));
            worst_step = std::max({worst_step, distance(g, pan_direction(polar(az + 1, el))), distance(g, pan_direction(polar(az, el + 1)))});
        }
    BWSS_NEAR(worst_power, 0, 1e-4);
    BWSS_CHECK(worst_step < 0.08);
    BWSS_NEAR(power(pan_direction({0, 0, 0})), 1.0, 1e-4);
    BWSS_NEAR(power(pan_direction({0.1f, 0.05f, 0.2f})), 1.0, 1e-4);
    BWSS_NEAR(power(pan_direction({NAN, 0, 1})), 1.0, 1e-4);
    const auto g = pan_direction({-2.5f, 1.5f, 3.0f});
    BWSS_CHECK(g[L] > g[R] && g[Lw] > g[Rw] && g[Lrs] == 0.0f);
    const SpatialMixer9_1 m;
    BWSS_CHECK(m.compute_pan_gains(polar(30, 0, 1))[R] > m.compute_pan_gains(polar(30, 0, 6))[R]);
}

inline void room_alignment() {
    const std::array<float, 10> d{4.0f, 4.0f, 3.5f, 4.0f, 2.0f, 2.0f, 2.5f, 2.5f, 4.0f, 4.0f};
    const auto cal = RoomCalibrator::calibrate(d);
    BWSS_NEAR(cal[Ls].delay_ms, 5.8309, 0.001);
    BWSS_NEAR(cal[Ls].trim_db, -6.0206, 0.001);
    BWSS_CHECK(cal[L].delay_ms == 0.0f && cal[L].linear_gain == 1.0f);
    for (const auto& c : RoomCalibrator::calibrate({0.1f, 0.1f, 0.1f, 0.1f, 0.1f, 0.1f, 0.1f, 0.1f, -1.0f, NAN}))
        BWSS_CHECK(c.delay_ms == 0.0f && c.linear_gain == 1.0f);

    // The delays reach the audio: every speaker's click lands at the seat together.
    MixerConfig cfg;
    cfg.bass_management = false;
    SpatialMixer9_1 m(cfg);
    m.set_room_distances(d);
    std::vector<float> bed(2000 * 10, 0.0f), out;
    for (size_t c = 0; c < 10; ++c) bed[100 * 10 + c] = 0.25f;
    m.process_block({}, bed.data(), 2000, out);
    double lo = 1e9, hi = 0;
    for (size_t c = 0; c < 10; ++c) {
        if (c == LFE_CHANNEL) continue;
        size_t at = 0;
        for (size_t i = 0; i < 2000; ++i) if (std::abs(out[i * 10 + c]) > std::abs(out[at * 10 + c])) at = i;
        const double seat = static_cast<double>(at) / 48000 + static_cast<double>(d[c]) / 343;
        lo = std::min(lo, seat);
        hi = std::max(hi, seat);
        BWSS_NEAR(out[at * 10 + c] / d[c], 0.25 / 4.0, 1e-3); // and equally loud
    }
    BWSS_CHECK(hi - lo < 25e-6);
}

inline void bass_and_limiter() {
    const size_t n = 48000;
    std::vector<float> out;
    { // 30 Hz from a front-left object belongs in the subwoofer, 1 kHz does not
        SpatialMixer9_1 a, b;
        a.set_calibration({});
        b.set_calibration({});
        const auto low = tone(30, n), mid = tone(1000, n);
        a.mix_object_block(low.data(), n, polar(-30, 0), out);
        BWSS_CHECK(rms_db(out, LFE, n / 2) - rms_db(out, L, n / 2) > 30);
        b.mix_object_block(mid.data(), n, polar(-30, 0), out);
        BWSS_CHECK(rms_db(out, L, n / 2) - rms_db(out, LFE, n / 2) > 60);
        BWSS_NEAR(rms_db(out, L, n / 2), 20 * std::log10(0.25 / std::numbers::sqrt2 / 1.3), 0.05);
    }
    { // the two halves of the crossover add back up to flat
        const LinkwitzRiley4 lp(48000, 80, false), hp(48000, 80, true);
        for (const double f : {20.0, 60.0, 80.0, 110.0, 400.0, 5000.0})
            BWSS_NEAR(20 * std::log10(std::abs(lp.response(48000, f) + hp.response(48000, f))), 0, 0.01);
    }
    { // LFE plays 10 dB up
        SpatialMixer9_1 m;
        m.set_calibration({});
        std::vector<float> bed(n * 10, 0.0f);
        const auto t = tone(40, n, 0.1);
        for (size_t i = 0; i < n; ++i) bed[i * 10 + LFE] = t[i];
        m.process_block({}, bed.data(), n, out);
        BWSS_NEAR(rms_db(out, LFE, n / 2), 20 * std::log10(0.1 / std::numbers::sqrt2) + 10, 0.2);
    }
    { // far too loud: never clips, and recovers
        SpatialMixer9_1 m;
        std::mt19937 rng(1);
        std::uniform_real_distribution<float> u(-1, 1);
        std::vector<float> a(n), b(n);
        for (size_t i = 0; i < n; ++i) a[i] = 8 * u(rng), b[i] = i % 997 ? 0.0f : 20.0f;
        a[500] = NAN;
        b[600] = INFINITY;
        const AudioObject o[]{{1, a.data(), {-1, 0, 1}}, {2, b.data(), {1, 1, -1}}};
        m.process_block(o, nullptr, n, out);
        float peak = 0;
        bool ok = true;
        for (const float x : out) peak = std::max(peak, std::abs(x)), ok = ok && std::isfinite(x);
        BWSS_CHECK(ok && peak <= 0.98f && peak > 0.9f);
        const auto quiet = tone(1000, n, 0.1);
        m.mix_object_block(quiet.data(), n, polar(0, 0), out);
        m.mix_object_block(quiet.data(), n, polar(0, 0), out);
        SpatialMixer9_1 fresh;
        std::vector<float> ref;
        fresh.mix_object_block(quiet.data(), n, polar(0, 0), ref);
        BWSS_NEAR(rms_db(out, C, n / 2), rms_db(ref, C, n / 2), 0.01);
    }
    { // two objects mix as the sum of each alone, whatever the block size
        const auto a = tone(700, n, 0.1), b = tone(1900, n, 0.1);
        const Vec3 pa = polar(-60, 10), pb = polar(120, 0);
        SpatialMixer9_1 both, one, two;
        const AudioObject o[]{{7, a.data(), pa}, {9, b.data(), pb}};
        std::vector<float> x, y, z;
        both.process_block(o, nullptr, n, x);
        double err = 0;
        for (size_t at = 0; at < n; at += 480) {
            one.mix_object_block(&a[at], 480, pa, y);
            two.mix_object_block(&b[at], 480, pb, z);
            for (size_t i = 0; i < y.size(); ++i) err = std::max(err, static_cast<double>(std::abs(x[at * 10 + i] - y[i] - z[i])));
        }
        BWSS_CHECK(err < 1e-5);
    }
    { // a jump in position is ramped, not clicked
        SpatialMixer9_1 m;
        std::vector<float> dc(480, 0.5f), x;
        MixerConfig cfg;
        cfg.bass_management = false;
        SpatialMixer9_1 q(cfg);
        q.mix_object_block(dc.data(), 480, polar(-30, 0), x);
        q.mix_object_block(dc.data(), 480, polar(30, 0), x);
        float step = 0;
        for (size_t i = 200; i < 480; ++i) step = std::max(step, std::abs(x[i * 10 + L] - x[(i - 1) * 10 + L]));
        BWSS_CHECK(step < 0.002f);
    }
}

inline void room_measurement() {
    SweepPlan plan;
    plan.sweep_s = 1.0;
    plan.gap_s = 0.6;
    const auto sweep = make_sweep(plan);
    std::mt19937 rng(3);
    std::normal_distribution<float> noise(0, 0.0005f);
    const std::array<int, 10> arrive{400, 410, 380, 420, 250, 260, 300, 310, 450, 440};
    const std::array<double, 10> gain{0.5, 0.5, 0.55, 0.5, 1.0, 1.0, 0.8, 0.8, 0.4, 0.4};
    const size_t rec_start = 9000; // the recorder was started late, mid lead-in
    std::vector<float> mic(plan.total_frames(), 0.0f);
    for (size_t c = 0; c < 10; ++c) {
        std::vector<float> s(sweep.begin(), sweep.end());
        s.resize(sweep.size() + 20000, 0.0f);
        if (c == L) { // a 9 dB room mode at 120 Hz
            auto mode = Biquad::peaking(48000, 120, 9, 4);
            for (float& v : s) v = mode.process(v);
        }
        if (c == LFE) { // a real subwoofer stops at about 150 Hz
            auto lp = Biquad::low_pass(48000, 150, 0.7);
            for (float& v : s) v = lp.process(v);
        }
        const size_t at = plan.lead_frames() + c * plan.slot_frames() + static_cast<size_t>(arrive[c]) - rec_start;
        for (size_t i = 0; i < s.size() && at + i < mic.size(); ++i) {
            mic[at + i] += static_cast<float>(gain[c]) * s[i];
            // A reflection louder than the direct sound must not be mistaken for it.
            if (c == Rs && at + i + 300 < mic.size()) mic[at + i + 300] += static_cast<float>(1.3 * gain[c]) * s[i];
        }
    }
    for (float& v : mic) v += noise(rng);
    const auto m = RoomAnalyzer(plan).analyze(mic);
    for (size_t c = 0; c < 10; ++c) {
        if (c == LFE_CHANNEL) continue;
        BWSS_NEAR(m.speakers[c].arrival_ms, (arrive[c] - 250) / 48.0, 0.045);
        if (c != Rs) BWSS_NEAR(m.speakers[c].level_db - m.speakers[Lw].level_db, 20 * std::log10(gain[c] / 0.4), 0.3);
    }
    BWSS_NEAR(m.calibration[Lw].trim_db, 0, 0.01);
    bool found = false;
    for (const auto& b : m.speakers[L].eq) found = found || (std::abs(b.frequency_hz - 120) < 8 && b.gain_db < -6);
    BWSS_CHECK(found);
    BWSS_CHECK(m.speakers[C].eq.empty());

    const size_t gone = plan.lead_frames() + Rrs * plan.slot_frames() - rec_start; // unplug one speaker
    for (size_t i = 0; i < plan.slot_frames(); ++i) mic[gone + i] = noise(rng);
    BWSS_CHECK(throws([&] { (void)RoomAnalyzer(plan).analyze(mic); }));
    BWSS_CHECK(throws([&] { (void)RoomAnalyzer(plan).analyze(std::vector<float>(1000)); }));
}

inline void protocol() {
    { // published SipHash-2-4 test vector
        PairingKey k{};
        Bytes in;
        for (uint8_t i = 0; i < 16; ++i) k[i] = i;
        for (uint8_t i = 0; i < 15; ++i) in.push_back(i);
        BWSS_CHECK(siphash24(k, in) == 0xa129ca6149be45e5ULL);
    }
    PairingKey key{}, other{};
    other[3] = 1;
    ChannelPacketizer p(Rs, key, 77, 96000, 48);
    std::vector<float> s(480);
    for (size_t i = 0; i < s.size(); ++i) s[i] = static_cast<float>(i) / 480 - 0.5f;
    (void)p.next(s.data(), 10, 0, 1000);
    (void)p.next(s.data() + 1, 10, 48, 2000);
    const Bytes b = p.next(s.data() + 2, 10, 96, 3000);
    const auto q = parse_audio_packet(b, key);
    BWSS_CHECK(q.has_value());
    if (q) {
        BWSS_CHECK(q->header.sample_rate_hz == 96000 && q->header.sample_index == 96 && q->header.ptp_playout_ns == 3000);
        BWSS_CHECK(q->header.channel_id == Rs && q->header.stream_id == 77 && q->header.sequence_num == 3 && q->header.redundancy == 2);
        BWSS_NEAR(pcm24_to_float(&q->primary[3]), s[12], 1e-6);
        BWSS_NEAR(pcm24_to_float(&q->copy[3]), s[10], 1e-6);
    }
    BWSS_CHECK(!parse_audio_packet(b, other));
    bool caught = true;
    for (size_t i = 0; i < b.size(); ++i) {
        Bytes bad = b;
        bad[i] ^= 0x10;
        caught = caught && !parse_audio_packet(bad, key);
        caught = caught && !parse_audio_packet({b.data(), i}, key);
    }
    BWSS_CHECK(caught);
    { // correctly signed nonsense must not crash either
        std::mt19937 rng(5);
        for (int i = 0; i < 20000; ++i) {
            Bytes junk(rng() % 400);
            for (auto& v : junk) v = static_cast<uint8_t>(rng());
            if (junk.size() > 6) put<uint32_t>(junk, 0), std::copy_n(b.begin(), 7, junk.begin());
            seal(junk, key);
            (void)parse_audio_packet(junk, key);
            (void)parse_sync_request(junk, key);
            (void)parse_sync_reply(junk, key);
        }
    }
    BWSS_CHECK(throws([&] { ChannelPacketizer(0, key, 1, 48000, 480, 2); })); // over the MTU
    const auto r = parse_sync_request(encode(SyncRequest{4, -5, 6, 7, 8}, key), key);
    BWSS_CHECK(r && r->channel_id == 4 && r->speaker_send_ns == -5 && r->offset_ns == 6 && r->error_ns == 7 && r->concealed == 8);
    const auto y = parse_sync_reply(encode(SyncReply{1, 2, 3}, key), key);
    BWSS_CHECK(y && y->speaker_send_ns == 1 && y->host_recv_ns == 2 && y->host_send_ns == 3);
    BWSS_CHECK(samples_to_ns(48000LL * 86400 * 3650, 48000) == 86400LL * 3650 * 1'000'000'000);
}

inline void clocks() {
    const SyncExchange x{1'000'500, 900, 1'400, 1'001'800}; // speaker 1 ms ahead, 400 ns each way
    BWSS_CHECK(x.round_trip_ns() == 800 && x.offset_ns() == 1'000'000);

    ClockEstimator e;
    std::mt19937_64 rng(2);
    std::normal_distribution<double> n(0, 50);
    std::exponential_distribution<double> q(1.0 / 200000);
    const auto speaker = [](int64_t t) { return t + 5'000'000'000 + std::llround(static_cast<double>(t) * 40e-6); };
    int64_t t = 0;
    BWSS_CHECK(!e.locked(0, 1e9));
    for (int i = 0; i < 100; ++i, t += 125'000'000) {
        const auto up = 300000 + static_cast<int64_t>(q(rng)), down = 300000 + static_cast<int64_t>(q(rng));
        const auto j = [&] { return static_cast<int64_t>(n(rng)); };
        // Clean paths half the time, so that the filter has to pick them out.
        const bool clean = i % 2 == 0;
        const int64_t u = clean ? 300000 : up, d = clean ? 300000 : down;
        e.add({speaker(t) + j(), t + u + j(), t + u + 1000 + j(), speaker(t + u + 1000 + d) + j()});
    }
    BWSS_NEAR(e.drift_ppm(), 40, 0.05);
    BWSS_NEAR(static_cast<double>(e.to_host(speaker(t)) - t), 0, 200);
    BWSS_CHECK(e.locked(speaker(t), 1000) && !e.locked(speaker(t) + 4'000'000'000, 1000));
    for (int i = 0; i < 40; ++i, t += 125'000'000) // the host restarts with a new clock
        e.add({speaker(t), t + 7'000'300'000, t + 7'000'301'000, speaker(t + 601000)});
    BWSS_NEAR(static_cast<double>(e.to_host(speaker(t)) - (t + 7'000'000'000)), 0, 100);

    const double tof = 5.0 / 299'702'547.0, k1 = 1 + 20e-6, k2 = 1 - 20e-6; // 5 m, crystals 40 ppm apart
    BWSS_NEAR(ds_twr_distance_m((2 * tof + 300e-6) * k1, 300e-6 * k2, (2 * tof + 500e-6) * k2, 500e-6 * k1), 5.0, 0.005);
}

inline void mesh_state() {
    WirelessSpeakerMesh m;
    BWSS_CHECK(!m.all_speakers_phase_locked()); // nobody has joined yet
    for (uint8_t c = 0; c < 9; ++c) m.update_ptp_sync(c, 200);
    BWSS_CHECK(!m.all_speakers_phase_locked());
    m.update_ptp_sync(9, 200);
    BWSS_CHECK(m.all_speakers_phase_locked());
    BWSS_CHECK(!m.all_speakers_phase_locked(1000, 10'000'000'000)); // gone quiet
    m.update_ptp_sync(9, INT64_MIN);
    BWSS_CHECK(!m.all_speakers_phase_locked());

    WirelessSpeakerMesh h;
    BWSS_CHECK(h.on_sync_request({3, 100, 0, 50, 0}, 1, false));
    BWSS_CHECK(!h.on_sync_request({3, 100, 0, 50, 0}, 2, true));  // replay
    BWSS_CHECK(!h.on_sync_request({3, 200, 0, 50, 0}, 3, false)); // second device claiming the channel
    BWSS_CHECK(h.on_sync_request({3, 5, 0, 50, 0}, 4'000'000'000, false)); // replaced after silence
    BWSS_CHECK(throws([] { MeshConfig c; c.redundancy = 5; WirelessSpeakerMesh bad(c); }));
}

inline void wireless_simulation() {
    SimulationConfig c; // hardware timestamps, 1% loss
    const auto r = simulate(c);
    std::printf("    hardware timestamps: rms %.0f ns, worst %.0f ns, spread %.0f ns, SNR %.1f dB, concealed %.4f%%\n",
                r.rms_error_ns, r.max_abs_error_ns, r.max_spread_ns, r.snr_db, 100 * r.concealed_fraction);
    BWSS_CHECK(r.max_abs_error_ns < 1000 && r.max_spread_ns < 1000);
    BWSS_CHECK(r.loss_measured > 0.005 && r.concealed_fraction < r.loss_measured / 4 && r.recovered_fraction > 0);
    BWSS_CHECK(r.resyncs == NUM_CHANNELS_9_1);

    c.loss = 0;
    c.latency_jitter_us = 50;
    const auto clean = simulate(c);
    BWSS_CHECK(clean.concealed_fraction == 0 && clean.snr_db > 55);

    c.latency_jitter_us = 250;
    c.hardware_timestamps = false;
    c.timestamp_noise_ns = 20000; // timestamps taken in software cannot do it
    const auto soft = simulate(c);
    std::printf("    software timestamps: rms %.0f ns, worst %.0f ns\n", soft.rms_error_ns, soft.max_abs_error_ns);
    BWSS_CHECK(soft.max_abs_error_ns > 1000 && soft.max_abs_error_ns < 300000);

    c = {};
    c.mesh.frames_per_packet = 192; // the ordinary-Wi-Fi settings, with heavy bursty loss
    c.mesh.buffer_ahead_ns = 20'000'000;
    c.loss = 0.05;
    c.latency_jitter_us = 1500;
    const auto wifi = simulate(c);
    BWSS_CHECK(wifi.concealed_fraction < 0.02 && wifi.resyncs == NUM_CHANNELS_9_1);
}

inline void files_and_feed() {
    const auto s = SpatialJson::parse(R"({"actors":{"protagonist":{"pan_x":-0.6,"depth_z":0.8,"elev_y":0},"antagonist":{"pan_x":0,"depth_z":0,"elev_y":1}}})");
    BWSS_CHECK(s.actors.size() == 2);
    BWSS_NEAR(s.actors.at("protagonist").x, -0.6, 1e-5);
    BWSS_NEAR(s.actors.at("protagonist").z, 0.8, 1e-5);
    BWSS_NEAR(s.actors.at("antagonist").y, 1.0, 1e-5);
    BWSS_CHECK(SpatialJson::parse(R"( {"extra":[1,{"a":null}],"t":2.5,"actors":{"x":{"x":1,"y":2,"z":-3,"note":"hi"}}} )").actors.at("x").z == -3.0f);
    for (const char* bad : {"", "{", "{\"t\":}", "{\"actors\":{\"a\":1}}", "{} x", "{\"t\":nan}", "{\"t\":1e999}"})
        BWSS_CHECK(throws([&] { (void)SpatialJson::parse(bad); }));
    BWSS_CHECK(throws([] { (void)SpatialJson::parse("{\"q\":" + std::string(100000, '[')); }));
    Scene sc;
    sc.add({0, {{"a", {0, 0, 1}}}});
    sc.add({2, {{"a", {4, 0, 1}}}});
    BWSS_NEAR(sc.at("a", 0.5).x, 1, 1e-6);
    BWSS_NEAR(sc.at("a", 9).x, 4, 1e-6);

    uint32_t mask = 0;
    for (size_t k = 0; k < 10; ++k) { // file slots must run in ascending mask-bit order
        BWSS_CHECK(CHANNEL_MASK_BITS[FILE_ORDER[k]] > mask);
        mask |= CHANNEL_MASK_BITS[FILE_ORDER[k]];
    }
    BWSS_CHECK(mask == CHANNEL_MASK_9_1);
    std::vector<float> v(20);
    for (size_t i = 0; i < v.size(); ++i) v[i] = static_cast<float>(i);
    BWSS_CHECK(file_to_internal(internal_to_file(v)) == v && internal_to_file(v)[4] == 6.0f);
    BWSS_CHECK(airtime(48, 48000, true, 100).unicast_fraction > 1.0);
}

inline int run() {
    const std::pair<const char*, void (*)()> tests[]{
        {"spatial panner", panner},           {"room alignment", room_alignment}, {"bass management and limiter", bass_and_limiter},
        {"room measurement", room_measurement}, {"packet format", protocol},      {"clock sync and ranging", clocks},
        {"mesh state", mesh_state},           {"wireless simulation", wireless_simulation}, {"files and position feed", files_and_feed}};
    for (const auto& [name, f] : tests) {
        const int before = failures;
        f();
        std::printf("%s %s\n", failures == before ? "[ ok ]" : "[FAIL]", name);
    }
    std::printf("%s BriansWirelessSurroundSound: %d checks, %d failed\n", failures ? "[FAIL]" : "[PASS]", checks, failures);
    return failures ? 1 : 0;
}

#undef BWSS_CHECK
#undef BWSS_NEAR
} // namespace brians_surround::self_test
