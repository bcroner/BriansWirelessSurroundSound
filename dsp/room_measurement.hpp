// SPDX-License-Identifier: AGPL-3.0-or-later
#pragma once
// Measures the room with one microphone at the seat: each speaker in turn plays a logarithmic
// sine sweep; the recording is deconvolved into impulse responses, which give relative arrival
// time, level, decay time and room-mode peaks.
#include "biquad.hpp"
#include "room_calibration.hpp"
#include <algorithm>
#include <cmath>
#include <complex>
#include <numbers>
#include <stdexcept>
#include <string>
#include <vector>

namespace brians_surround::dsp {

inline void fft(std::vector<std::complex<double>>& a, bool inverse) {
    const size_t n = a.size();
    if (n == 0 || (n & (n - 1))) throw std::invalid_argument("fft size must be a power of two");
    for (size_t i = 1, j = 0; i < n; ++i) {
        size_t bit = n >> 1;
        for (; j & bit; bit >>= 1) j ^= bit;
        j ^= bit;
        if (i < j) std::swap(a[i], a[j]);
    }
    std::vector<std::complex<double>> tw(n / 2);
    for (size_t i = 0; i < n / 2; ++i)
        tw[i] = std::polar(1.0, (inverse ? 2.0 : -2.0) * std::numbers::pi * static_cast<double>(i) / static_cast<double>(n));
    for (size_t len = 2; len <= n; len <<= 1)
        for (size_t i = 0; i < n; i += len)
            for (size_t k = 0; k < len / 2; ++k) {
                const auto u = a[i + k], v = a[i + k + len / 2] * tw[k * (n / len)];
                a[i + k] = u + v;
                a[i + k + len / 2] = u - v;
            }
    if (inverse)
        for (auto& v : a) v /= static_cast<double>(n);
}

struct SweepPlan {
    double sample_rate = 48000;
    double sweep_s = 3.0;
    double gap_s = 1.0;     // must exceed the room's decay
    double lead_in_s = 0.5;
    double level = 0.25;    // -12 dBFS

    [[nodiscard]] size_t sweep_frames() const { return static_cast<size_t>(sweep_s * sample_rate); }
    [[nodiscard]] size_t slot_frames() const { return static_cast<size_t>((sweep_s + gap_s) * sample_rate); }
    [[nodiscard]] size_t lead_frames() const { return static_cast<size_t>(lead_in_s * sample_rate); }
    [[nodiscard]] size_t total_frames() const { return lead_frames() + slot_frames() * NUM_CHANNELS_9_1; }
};

[[nodiscard]] inline std::vector<float> make_sweep(const SweepPlan& p) {
    const double f1 = 15, f2 = std::min(22000.0, 0.46 * p.sample_rate), k = std::log(f2 / f1);
    const size_t n = p.sweep_frames();
    const double fade = 0.02 * p.sample_rate;
    std::vector<float> s(n);
    for (size_t i = 0; i < n; ++i) {
        const double t = static_cast<double>(i) / p.sample_rate;
        const double phase = 2 * std::numbers::pi * f1 * p.sweep_s / k * (std::exp(t / p.sweep_s * k) - 1);
        const double edge = std::min({1.0, static_cast<double>(i) / fade, static_cast<double>(n - 1 - i) / fade});
        s[i] = static_cast<float>(p.level * std::sin(phase) * 0.5 * (1 - std::cos(std::numbers::pi * edge)));
    }
    return s;
}

// 10-channel interleaved programme (internal order): speaker 0's sweep, gap, speaker 1's, ...
[[nodiscard]] inline std::vector<float> make_sweep_programme(const SweepPlan& p) {
    const auto s = make_sweep(p);
    std::vector<float> out(p.total_frames() * NUM_CHANNELS_9_1, 0.0f);
    for (size_t c = 0; c < NUM_CHANNELS_9_1; ++c)
        for (size_t i = 0; i < s.size(); ++i)
            out[(p.lead_frames() + c * p.slot_frames() + i) * NUM_CHANNELS_9_1 + c] = s[i];
    return out;
}

struct SpeakerMeasurement {
    double arrival_ms = 0; // relative to the earliest speaker
    double level_db = 0;   // in the band the speaker is levelled in
    double rt60_s = 0;     // 0 when the decay is too noisy to read
    std::vector<PeqBand> eq;
};

struct RoomMeasurement {
    std::array<SpeakerMeasurement, NUM_CHANNELS_9_1> speakers;
    RoomCalibration calibration;
};

class RoomAnalyzer {
public:
    explicit RoomAnalyzer(SweepPlan plan) : p_(plan) {}

    // `mic`: one continuous mono recording of the whole programme. It may start at any moment
    // before the first sweep; only the differences between speakers matter.
    [[nodiscard]] RoomMeasurement analyze(const std::vector<float>& mic) const {
        const auto h = deconvolve(mic);
        const size_t slot = p_.slot_frames(), tol = static_cast<size_t>(0.06 * p_.sample_rate);
        const double origin = find_origin(h, slot, tol);

        RoomMeasurement m;
        std::array<double, NUM_CHANNELS_9_1> arrival{};
        std::array<ptrdiff_t, NUM_CHANNELS_9_1> onset_at{};
        std::array<double, NUM_CHANNELS_9_1> peaks{};
        for (size_t c = 0; c < NUM_CHANNELS_9_1; ++c) {
            const auto centre = static_cast<ptrdiff_t>(origin) + static_cast<ptrdiff_t>(c * slot);
            const auto [pos, peak] = window_peak(h, centre, tol);
            peaks[c] = peak;
            // First crossing of 40% of the peak: the direct sound, not a stronger reflection.
            ptrdiff_t onset = pos;
            for (ptrdiff_t i = std::max<ptrdiff_t>(1, centre - static_cast<ptrdiff_t>(tol)); i <= pos; ++i)
                if (std::abs(h[static_cast<size_t>(i)]) >= 0.4 * peak) { onset = i; break; }
            onset_at[c] = onset;
            arrival[c] = static_cast<double>(onset - static_cast<ptrdiff_t>(c * slot)); // within its own slot
        }
        auto sorted = peaks;
        std::sort(sorted.begin(), sorted.end());
        const double typical = sorted[NUM_CHANNELS_9_1 / 2];
        for (size_t c = 0; c < NUM_CHANNELS_9_1; ++c) {
            // A subwoofer's band-limited impulse is legitimately far smaller.
            const double floor_db = c == LFE_CHANNEL ? -70 : -30;
            if (peaks[c] < typical * std::pow(10.0, floor_db / 20))
                throw std::runtime_error("speaker " + std::string(CHANNEL_LABELS[c]) + " was not heard in the recording");
        }
        const double first = *std::min_element(arrival.begin(), arrival.end());
        const double last = *std::max_element(arrival.begin(), arrival.end());

        double quietest = 1e9;
        for (size_t c = 0; c < NUM_CHANNELS_9_1; ++c) {
            auto& s = m.speakers[c];
            s.arrival_ms = (arrival[c] - first) / p_.sample_rate * 1000;
            const auto ir = extract(h, static_cast<size_t>(onset_at[c]));
            const auto spec = spectrum_db(ir);
            const bool sub = c == LFE_CHANNEL;
            s.level_db = sub ? band_level(spec, 30, 80) : band_level(spec, 500, 2000);
            quietest = std::min(quietest, s.level_db);
            s.rt60_s = rt60(ir);
            s.eq = fit_modes(spec, sub ? 25 : 80, sub ? 100 : 300);
        }
        for (size_t c = 0; c < NUM_CHANNELS_9_1; ++c) {
            auto& out = m.calibration[c];
            out.delay_ms = static_cast<float>((last - arrival[c]) / p_.sample_rate * 1000);
            RoomCalibrator::set_trim(out, static_cast<float>(quietest - m.speakers[c].level_db));
            out.eq = m.speakers[c].eq;
        }
        return m;
    }

private:
    [[nodiscard]] std::vector<double> deconvolve(const std::vector<float>& mic) const {
        const auto s = make_sweep(p_);
        if (mic.size() < p_.slot_frames() * (NUM_CHANNELS_9_1 - 1) + s.size())
            throw std::runtime_error("recording is shorter than the sweep programme");
        size_t n = 1;
        while (n < mic.size() + s.size()) n <<= 1;
        std::vector<std::complex<double>> x(n), y(n);
        for (size_t i = 0; i < s.size(); ++i) x[i] = s[i];
        for (size_t i = 0; i < mic.size(); ++i) y[i] = std::isfinite(mic[i]) ? mic[i] : 0.0f;
        fft(x, false);
        fft(y, false);
        double peak = 0;
        for (const auto& v : x) peak = std::max(peak, std::norm(v));
        for (size_t i = 0; i < n; ++i) y[i] *= std::conj(x[i]) / (std::norm(x[i]) + 1e-6 * peak);
        fft(y, true);
        std::vector<double> h(mic.size());
        for (size_t i = 0; i < h.size(); ++i) h[i] = y[i].real();
        return h;
    }

    static std::pair<ptrdiff_t, double> window_peak(const std::vector<double>& h, ptrdiff_t centre, size_t tol) {
        const ptrdiff_t lo = std::max<ptrdiff_t>(0, centre - static_cast<ptrdiff_t>(tol));
        const ptrdiff_t hi = std::min<ptrdiff_t>(static_cast<ptrdiff_t>(h.size()), centre + static_cast<ptrdiff_t>(tol));
        ptrdiff_t at = std::max<ptrdiff_t>(0, std::min(centre, static_cast<ptrdiff_t>(h.size()) - 1));
        double best = 0;
        for (ptrdiff_t i = lo; i < hi; ++i)
            if (std::abs(h[static_cast<size_t>(i)]) > best) best = std::abs(h[static_cast<size_t>(i)]), at = i;
        return {at, best};
    }

    // The strongest peak belongs to some speaker k; try every k and keep the comb of ten
    // equally spaced peaks that explains the recording best.
    static double find_origin(const std::vector<double>& h, size_t slot, size_t tol) {
        const auto at = std::max_element(h.begin(), h.end(), [](double a, double b) { return std::abs(a) < std::abs(b); }) - h.begin();
        double best = -1;
        ptrdiff_t origin = 0;
        for (size_t k = 0; k < NUM_CHANNELS_9_1; ++k) {
            const ptrdiff_t o = at - static_cast<ptrdiff_t>(k * slot);
            double score = 0;
            for (size_t c = 0; c < NUM_CHANNELS_9_1; ++c) score += window_peak(h, o + static_cast<ptrdiff_t>(c * slot), tol).second;
            if (score > best) best = score, origin = o;
        }
        return static_cast<double>(origin);
    }

    [[nodiscard]] std::vector<double> extract(const std::vector<double>& h, size_t onset) const {
        const auto pre = std::min(onset, static_cast<size_t>(0.002 * p_.sample_rate));
        const auto len = static_cast<size_t>(0.8 * p_.gap_s * p_.sample_rate);
        std::vector<double> ir;
        for (size_t i = onset - pre; i < std::min(h.size(), onset + len); ++i) ir.push_back(h[i]);
        return ir;
    }

    // 1/6-octave power average on a 1/24-octave grid from 20 Hz to 20 kHz.
    struct Spectrum { std::vector<double> hz, db; };
    [[nodiscard]] Spectrum spectrum_db(const std::vector<double>& ir) const {
        size_t n = 1;
        while (n < std::max<size_t>(ir.size(), 65536)) n <<= 1;
        std::vector<std::complex<double>> x(n);
        for (size_t i = 0; i < ir.size(); ++i) x[i] = ir[i];
        fft(x, false);
        Spectrum s;
        for (double f = 20; f < std::min(20000.0, 0.45 * p_.sample_rate); f *= std::exp2(1.0 / 24)) {
            const auto bin = [&](double v) { return static_cast<size_t>(v * static_cast<double>(n) / p_.sample_rate); };
            const size_t lo = bin(f * std::exp2(-1.0 / 12)), hi = std::max(lo + 1, bin(f * std::exp2(1.0 / 12)) + 1);
            double e = 0;
            for (size_t i = lo; i < hi; ++i) e += std::norm(x[i]);
            s.hz.push_back(f);
            s.db.push_back(10 * std::log10(e / static_cast<double>(hi - lo) + 1e-20));
        }
        return s;
    }

    static double band_level(const Spectrum& s, double lo, double hi) {
        double e = 0;
        int n = 0;
        for (size_t i = 0; i < s.hz.size(); ++i)
            if (s.hz[i] >= lo && s.hz[i] <= hi) e += std::pow(10, s.db[i] / 10), ++n;
        return 10 * std::log10(e / std::max(1, n) + 1e-20);
    }

    // Cuts only: boosting a room null wastes headroom and cannot fill it.
    [[nodiscard]] std::vector<PeqBand> fit_modes(Spectrum s, double lo, double hi) const {
        std::vector<double> in_band;
        for (size_t i = 0; i < s.hz.size(); ++i)
            if (s.hz[i] >= lo && s.hz[i] <= hi) in_band.push_back(s.db[i]);
        std::nth_element(in_band.begin(), in_band.begin() + static_cast<ptrdiff_t>(in_band.size() / 2), in_band.end());
        const double target = in_band[in_band.size() / 2];

        std::vector<PeqBand> bands;
        for (int pass = 0; pass < 5; ++pass) {
            size_t top = 0;
            double excess = 3.0; // ignore ripples below 3 dB
            for (size_t i = 0; i < s.hz.size(); ++i)
                if (s.hz[i] >= lo && s.hz[i] <= hi && s.db[i] - target > excess) excess = s.db[i] - target, top = i;
            if (top == 0) break;
            size_t l = top, r = top;
            while (l > 0 && s.db[l] - target > excess / 2) --l;
            while (r + 1 < s.hz.size() && s.db[r] - target > excess / 2) ++r;
            const double q = std::clamp(s.hz[top] / std::max(1.0, s.hz[r] - s.hz[l]), 0.7, 10.0);
            const double cut = -std::min(excess, 12.0);
            bands.push_back({static_cast<float>(s.hz[top]), static_cast<float>(cut), static_cast<float>(q)});
            const auto f = Biquad::peaking(p_.sample_rate, s.hz[top], cut, q);
            for (size_t i = 0; i < s.hz.size(); ++i) s.db[i] += 20 * std::log10(std::abs(f.response(p_.sample_rate, s.hz[i])));
        }
        return bands;
    }

    // Schroeder backward integration, slope between -5 and -25 dB extrapolated to 60 dB.
    [[nodiscard]] double rt60(const std::vector<double>& ir) const {
        std::vector<double> e(ir.size() + 1, 0.0);
        for (size_t i = ir.size(); i-- > 0;) e[i] = e[i + 1] + ir[i] * ir[i];
        size_t a = 0, b = 0;
        for (size_t i = 0; i < ir.size(); ++i) {
            const double db = 10 * std::log10(e[i] / e[0] + 1e-30);
            if (!a && db <= -5) a = i;
            if (db <= -25) { b = i; break; }
        }
        // Reaching -25 dB only in the last tenth means we are reading the noise floor.
        if (b <= a || b > ir.size() * 9 / 10) return 0;
        return 3.0 * static_cast<double>(b - a) / p_.sample_rate;
    }

    SweepPlan p_;
};

} // namespace brians_surround::dsp
