// SPDX-License-Identifier: AGPL-3.0-or-later
#pragma once
// Plain-text room file, one line per speaker:  <channel> <delay ms> <trim dB> [<Hz> <dB> <Q>]...
#include "room_calibration.hpp"
#include <cmath>
#include <fstream>
#include <sstream>
#include <stdexcept>
#include <string>

namespace brians_surround {

inline void save_room(const std::string& path, const dsp::RoomCalibration& cal) {
    std::ofstream f(path);
    f << "# channel  delay_ms  trim_db  then any number of: eq_hz eq_db eq_q\n";
    for (size_t c = 0; c < dsp::NUM_CHANNELS_9_1; ++c) {
        f << dsp::CHANNEL_SHORT_NAMES[c] << ' ' << cal[c].delay_ms << ' ' << cal[c].trim_db;
        for (const auto& b : cal[c].eq) f << "  " << b.frequency_hz << ' ' << b.gain_db << ' ' << b.q;
        f << '\n';
    }
    f.close();
    if (!f) throw std::runtime_error("cannot write " + path);
}

inline dsp::RoomCalibration load_room(const std::string& path) {
    std::ifstream f(path);
    if (!f) throw std::runtime_error("cannot open " + path);
    dsp::RoomCalibration cal{};
    std::string line;
    unsigned seen = 0;
    for (int n = 1; std::getline(f, line); ++n) {
        line = line.substr(0, line.find('#'));
        std::istringstream in(line);
        std::string name;
        if (!(in >> name)) continue;
        const auto bad = [&](const char* why) { return std::runtime_error(path + " line " + std::to_string(n) + ": " + why); };
        const int c = dsp::channel_from_name(name);
        float delay = 0, trim = 0;
        if (c < 0) throw bad("unknown channel");
        if (!(in >> delay >> trim) || !(delay >= 0 && delay <= 100)) throw bad("expected delay (0-100 ms) and trim");
        auto& out = cal[static_cast<size_t>(c)];
        out.delay_ms = delay;
        dsp::RoomCalibrator::set_trim(out, trim);
        dsp::PeqBand b{};
        while (in >> b.frequency_hz) {
            if (!(in >> b.gain_db >> b.q) || !(b.frequency_hz >= 10) || !(b.q >= 0.1f) || !(std::abs(b.gain_db) <= 24))
                throw bad("each EQ band needs Hz, dB (within 24) and Q (at least 0.1)");
            out.eq.push_back(b);
        }
        if (!in.eof()) throw bad("unexpected text");
        seen |= 1u << c;
    }
    if (seen != (1u << dsp::NUM_CHANNELS_9_1) - 1) throw std::runtime_error(path + " must have one line for each of the ten speakers");
    return cal;
}

} // namespace brians_surround
