// SPDX-License-Identifier: AGPL-3.0-or-later
#pragma once
// Reads object positions in the JSON that BriansGameEngine's SpatialAudioBridge posts to
// /stream/spatial:  {"actors":{"protagonist":{"pan_x":0,"depth_z":0.8,"elev_y":0.1}, ...}}
// An actor may instead give metres: {"x":-2,"y":0,"z":3}. A scene file is one such object per
// line with a "t" in seconds.
#include "spatial_mixer_9_1.hpp"
#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <fstream>
#include <map>
#include <optional>
#include <stdexcept>
#include <string>
#include <string_view>
#include <vector>

namespace brians_surround {

using dsp::Vec3;

struct SpatialSnapshot {
    double t = 0;
    std::map<std::string, Vec3> actors;
};

class SpatialJson {
public:
    static SpatialSnapshot parse(std::string_view text) {
        SpatialJson p(text);
        SpatialSnapshot s;
        p.object([&](const std::string& key) {
            if (key == "t") s.t = p.number();
            else if (key == "actors") p.object([&](const std::string& name) { s.actors[name] = p.actor(); });
            else p.skip(0);
        });
        p.space();
        if (p.i_ != text.size()) p.fail("trailing text");
        return s;
    }

    // The engine sends a camera-relative unit vector, with height scaled by 1.5 and clipped
    // to 0..1. Undo that.
    static Vec3 from_telemetry(double pan_x, double depth_z, double elev_y) {
        const double x = std::clamp(pan_x, -1.0, 1.0), z = std::clamp(depth_z, -1.0, 1.0);
        double y = std::clamp(elev_y, 0.0, 1.0) / 1.5;
        if (elev_y >= 1.0) y = std::max(y, std::sqrt(std::max(0.0, 1.0 - x * x - z * z)));
        const double n = std::sqrt(x * x + y * y + z * z);
        if (n < 1e-6) return {0, 0, 1};
        return {static_cast<float>(x / n), static_cast<float>(y / n), static_cast<float>(z / n)};
    }

private:
    explicit SpatialJson(std::string_view s) : s_(s) {}

    [[noreturn]] void fail(const char* why) const {
        throw std::runtime_error("bad spatial JSON at character " + std::to_string(i_) + ": " + why);
    }
    void space() { while (i_ < s_.size() && std::string_view(" \t\r\n").find(s_[i_]) != std::string_view::npos) ++i_; }
    char peek() { space(); return i_ < s_.size() ? s_[i_] : '\0'; }
    void expect(char c) { if (peek() != c) fail("unexpected character"); ++i_; }

    std::string string() {
        expect('"');
        std::string out;
        while (i_ < s_.size() && s_[i_] != '"') {
            if (s_[i_] == '\\' && ++i_ >= s_.size()) break;
            out.push_back(s_[i_++]);
        }
        expect('"');
        return out;
    }
    double number() {
        space();
        size_t e = i_;
        while (e < s_.size() && std::string_view("+-.0123456789eE").find(s_[e]) != std::string_view::npos) ++e;
        const std::string n(s_.substr(i_, e - i_));
        char* end = nullptr;
        const double v = std::strtod(n.c_str(), &end);
        if (n.empty() || *end || !std::isfinite(v)) fail("expected a number");
        i_ = e;
        return v;
    }
    template <typename F>
    void object(F&& member) {
        expect('{');
        if (peek() == '}') { ++i_; return; }
        for (;;) {
            const std::string key = string();
            expect(':');
            member(key);
            if (peek() == ',') { ++i_; continue; }
            expect('}');
            return;
        }
    }
    void skip(int depth) {
        if (depth > 32) fail("nested too deeply");
        const char c = peek();
        if (c == '{') object([&](const std::string&) { skip(depth + 1); });
        else if (c == '[') {
            ++i_;
            if (peek() == ']') { ++i_; return; }
            for (;;) {
                skip(depth + 1);
                if (peek() == ',') { ++i_; continue; }
                expect(']');
                return;
            }
        } else if (c == '"') string();
        else if (c == 't' || c == 'f' || c == 'n') {
            for (std::string_view w : {"true", "false", "null"})
                if (s_.substr(i_, w.size()) == w) { i_ += w.size(); return; }
            fail("unknown word");
        } else number();
    }
    Vec3 actor() {
        std::map<std::string, double> v;
        object([&](const std::string& k) {
            const char c = peek();
            if (c == '-' || (c >= '0' && c <= '9')) v[k] = number();
            else skip(0);
        });
        const auto get = [&](const char* k, double fallback) { const auto it = v.find(k); return it == v.end() ? fallback : it->second; };
        if (v.count("x") || v.count("y") || v.count("z"))
            return {static_cast<float>(get("x", 0)), static_cast<float>(get("y", 0)), static_cast<float>(get("z", 0))};
        return from_telemetry(get("pan_x", 0), get("depth_z", 0.8), get("elev_y", 0.1));
    }

    std::string_view s_;
    size_t i_ = 0;
};

// Keyframed positions, linearly interpolated.
class Scene {
public:
    static Scene load(const std::string& path) {
        std::ifstream f(path);
        if (!f) throw std::runtime_error("cannot open " + path);
        Scene s;
        std::string line;
        for (int n = 1; std::getline(f, line); ++n) {
            if (line.find_first_not_of(" \t\r") == std::string::npos) continue;
            try { s.add(SpatialJson::parse(line)); }
            catch (const std::exception& e) { throw std::runtime_error(path + " line " + std::to_string(n) + ": " + e.what()); }
        }
        return s;
    }
    void add(const SpatialSnapshot& snap) {
        for (const auto& [name, pos] : snap.actors) {
            auto& track = tracks_[name];
            if (!track.empty() && snap.t < track.back().first) throw std::runtime_error("times must not go backwards");
            track.emplace_back(snap.t, pos);
        }
    }
    [[nodiscard]] bool has(const std::string& name) const { return tracks_.count(name) != 0; }
    [[nodiscard]] Vec3 at(const std::string& name, double t) const {
        const auto it = tracks_.find(name);
        if (it == tracks_.end()) return {0, 0, 1};
        const auto& k = it->second;
        const auto hi = std::upper_bound(k.begin(), k.end(), t, [](double v, const auto& e) { return v < e.first; });
        if (hi == k.begin()) return hi->second;
        if (hi == k.end()) return k.back().second;
        const auto lo = hi - 1;
        const auto u = static_cast<float>((t - lo->first) / (hi->first - lo->first));
        const Vec3 a = lo->second, b = hi->second;
        return {a.x + (b.x - a.x) * u, a.y + (b.y - a.y) * u, a.z + (b.z - a.z) * u};
    }

private:
    std::map<std::string, std::vector<std::pair<double, Vec3>>> tracks_;
};

} // namespace brians_surround
