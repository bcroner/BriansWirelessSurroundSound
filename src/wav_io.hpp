// SPDX-License-Identifier: AGPL-3.0-or-later
#pragma once
#include "channel_layout.hpp"
#include <algorithm>
#include <bit>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <fstream>
#include <stdexcept>
#include <string>
#include <vector>

namespace brians_surround {

struct Wav {
    uint32_t sample_rate = 48000;
    uint32_t channels = 1;
    uint32_t mask = 0;
    std::vector<float> samples; // interleaved, file order
    [[nodiscard]] size_t frames() const { return channels ? samples.size() / channels : 0; }
};

namespace detail {
inline uint32_t le(const uint8_t* p, int n) {
    uint32_t v = 0;
    for (int i = 0; i < n; ++i) v |= static_cast<uint32_t>(p[i]) << (8 * i);
    return v;
}
inline void put_le(std::string& s, uint32_t v, int n) {
    for (int i = 0; i < n; ++i) s.push_back(static_cast<char>(v >> (8 * i)));
}
} // namespace detail

inline Wav read_wav(const std::string& path) {
    using detail::le;
    std::ifstream f(path, std::ios::binary);
    if (!f) throw std::runtime_error("cannot open " + path);
    const std::vector<uint8_t> d((std::istreambuf_iterator<char>(f)), {});
    if (d.size() < 12 || std::memcmp(d.data(), "RIFF", 4) || std::memcmp(&d[8], "WAVE", 4))
        throw std::runtime_error(path + " is not a WAV file");
    Wav w;
    uint32_t format = 0, bits = 0;
    for (size_t p = 12; p + 8 <= d.size();) {
        const size_t len = le(&d[p + 4], 4), body = p + 8, avail = std::min(len, d.size() - body);
        if (!std::memcmp(&d[p], "fmt ", 4) && avail >= 16) {
            format = le(&d[body], 2);
            w.channels = le(&d[body + 2], 2);
            w.sample_rate = le(&d[body + 4], 4);
            bits = le(&d[body + 14], 2);
            if (format == 0xFFFE && avail >= 40) {
                w.mask = le(&d[body + 20], 4);
                format = le(&d[body + 24], 2);
            }
        } else if (!std::memcmp(&d[p], "data", 4)) {
            const bool pcm = format == 1 && (bits == 16 || bits == 24 || bits == 32);
            if (!(pcm || (format == 3 && bits == 32)) || w.channels == 0)
                throw std::runtime_error(path + ": only 16/24/32-bit PCM and 32-bit float WAV are supported");
            const size_t bytes = bits / 8, n = avail / bytes / w.channels * w.channels;
            w.samples.resize(n);
            for (size_t i = 0; i < n; ++i) {
                const uint32_t raw = le(&d[body + i * bytes], static_cast<int>(bytes));
                w.samples[i] = format == 3 ? std::bit_cast<float>(raw)
                                           : static_cast<float>(static_cast<int32_t>(raw << (32 - bits))) / 2147483648.0f;
            }
            return w;
        }
        p = body + len + (len & 1);
    }
    throw std::runtime_error(path + " has no audio data");
}

// 24-bit PCM. Header sizes can be rewritten later with finish(), so output can be streamed.
class WavWriter {
public:
    WavWriter(const std::string& path, uint32_t rate, uint32_t channels, uint32_t mask = 0)
        : path_(path), f_(path, std::ios::binary), rate_(rate), channels_(channels), mask_(mask) {
        if (!f_) throw std::runtime_error("cannot write " + path);
        header();
    }
    ~WavWriter() { try { finish(); } catch (...) {} }
    void write(const float* s, size_t n) {
        std::string b;
        b.reserve(n * 3);
        for (size_t i = 0; i < n; ++i) {
            const float x = std::isfinite(s[i]) ? std::clamp(s[i], -1.0f, 1.0f) : 0.0f;
            detail::put_le(b, static_cast<uint32_t>(std::lround(x * 8388607.0f)), 3);
        }
        bytes_ += b.size();
        if (bytes_ > 0xFFFFFF00ull) throw std::runtime_error(path_ + ": WAV files stop at 4 GB");
        f_.write(b.data(), static_cast<std::streamsize>(b.size()));
    }
    void finish() {
        if (done_) return;
        done_ = true;
        if (bytes_ & 1) f_.put(0);
        f_.seekp(0);
        header();
        f_.close();
        if (!f_) throw std::runtime_error("failed writing " + path_ + " (disk full?)");
    }

private:
    void header() {
        std::string h = "RIFF";
        const auto put = [&](uint32_t v, int n) { detail::put_le(h, v, n); };
        const bool ext = mask_ != 0;
        const uint32_t fmt = ext ? 40 : 16, data = static_cast<uint32_t>(bytes_);
        put(4 + 8 + fmt + 8 + data + (data & 1), 4);
        h += "WAVEfmt ";
        put(fmt, 4);
        put(ext ? 0xFFFE : 1, 2);
        put(channels_, 2);
        put(rate_, 4);
        put(rate_ * channels_ * 3, 4);
        put(channels_ * 3, 2);
        put(24, 2);
        if (ext) {
            put(22, 2);
            put(24, 2);
            put(mask_, 4);
            put(1, 2);
            h.append("\x00\x00\x00\x00\x10\x00\x80\x00\x00\xaa\x00\x38\x9b\x71", 14);
        }
        h += "data";
        put(data, 4);
        f_.write(h.data(), static_cast<std::streamsize>(h.size()));
    }
    std::string path_;
    std::ofstream f_;
    uint32_t rate_, channels_, mask_;
    uint64_t bytes_ = 0;
    bool done_ = false;
};

// 9.1 file order (rears before sides) <-> internal order (sides before rears).
inline std::vector<float> file_to_internal(const std::vector<float>& in) {
    using namespace dsp;
    std::vector<float> out(in.size());
    for (size_t i = 0; i + NUM_CHANNELS_9_1 <= in.size(); i += NUM_CHANNELS_9_1)
        for (size_t k = 0; k < NUM_CHANNELS_9_1; ++k) out[i + FILE_ORDER[k]] = in[i + k];
    return out;
}
inline std::vector<float> internal_to_file(const std::vector<float>& in) {
    using namespace dsp;
    std::vector<float> out(in.size());
    for (size_t i = 0; i + NUM_CHANNELS_9_1 <= in.size(); i += NUM_CHANNELS_9_1)
        for (size_t k = 0; k < NUM_CHANNELS_9_1; ++k) out[i + k] = in[i + FILE_ORDER[k]];
    return out;
}

} // namespace brians_surround
