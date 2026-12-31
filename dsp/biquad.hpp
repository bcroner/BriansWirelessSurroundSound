// SPDX-License-Identifier: AGPL-3.0-or-later
#pragma once
#include <algorithm>
#include <cmath>
#include <complex>
#include <numbers>

namespace brians_surround::dsp {

// Transposed direct form II, RBJ cookbook designs.
class Biquad {
public:
    static Biquad low_pass(double fs, double hz, double q) { return pass(fs, hz, q, false); }
    static Biquad high_pass(double fs, double hz, double q) { return pass(fs, hz, q, true); }
    static Biquad peaking(double fs, double hz, double gain_db, double q) {
        const double a = std::pow(10.0, gain_db / 40.0), w = omega(fs, hz);
        const double al = std::sin(w) / (2.0 * q), c = std::cos(w);
        return Biquad(1 + al * a, -2 * c, 1 - al * a, 1 + al / a, -2 * c, 1 - al / a);
    }

    Biquad() = default;

    [[nodiscard]] float process(float x) noexcept {
        const double y = b0_ * x + z1_;
        z1_ = b1_ * x - a1_ * y + z2_;
        z2_ = b2_ * x - a2_ * y;
        // Flush decaying tails before they become denormals (very slow on some CPUs).
        if (std::abs(z1_) < 1e-30) z1_ = 0;
        if (std::abs(z2_) < 1e-30) z2_ = 0;
        return static_cast<float>(y);
    }
    void reset() noexcept { z1_ = z2_ = 0; }

    [[nodiscard]] std::complex<double> response(double fs, double hz) const {
        const auto z = std::polar(1.0, -2.0 * std::numbers::pi * hz / fs);
        return (b0_ + b1_ * z + b2_ * z * z) / (1.0 + a1_ * z + a2_ * z * z);
    }

private:
    Biquad(double b0, double b1, double b2, double a0, double a1, double a2)
        : b0_(b0 / a0), b1_(b1 / a0), b2_(b2 / a0), a1_(a1 / a0), a2_(a2 / a0) {}
    static double omega(double fs, double hz) {
        return 2.0 * std::numbers::pi * std::clamp(hz, 1.0, 0.49 * fs) / fs;
    }
    static Biquad pass(double fs, double hz, double q, bool high) {
        const double w = omega(fs, hz), al = std::sin(w) / (2.0 * q), c = std::cos(w);
        const double b1 = high ? -(1 + c) : (1 - c), b0 = std::abs(b1) / 2;
        return Biquad(b0, b1, b0, 1 + al, -2 * c, 1 - al);
    }
    double b0_ = 1, b1_ = 0, b2_ = 0, a1_ = 0, a2_ = 0, z1_ = 0, z2_ = 0;
};

// 4th-order Linkwitz-Riley: low + high halves sum to a flat (all-pass) response.
class LinkwitzRiley4 {
public:
    LinkwitzRiley4() = default;
    LinkwitzRiley4(double fs, double hz, bool high) {
        const double q = std::numbers::sqrt2 / 2;
        a_ = b_ = high ? Biquad::high_pass(fs, hz, q) : Biquad::low_pass(fs, hz, q);
    }
    [[nodiscard]] float process(float x) noexcept { return b_.process(a_.process(x)); }
    [[nodiscard]] std::complex<double> response(double fs, double hz) const {
        return a_.response(fs, hz) * b_.response(fs, hz);
    }

private:
    Biquad a_, b_;
};

} // namespace brians_surround::dsp
