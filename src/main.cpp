// SPDX-License-Identifier: AGPL-3.0-or-later
#include "airtime.hpp"
#include "mesh_simulator.hpp"
#include "room_file.hpp"
#include "room_measurement.hpp"
#include "spatial_feed.hpp"
#include "spatial_mixer_9_1.hpp"
#include "wav_io.hpp"
#include "../tests/self_test.hpp"
#ifndef _WIN32
#include "network.hpp"
#endif
#include <algorithm>
#include <cstdio>
#include <iostream>
#include <map>
#include <memory>
#include <random>
#include <set>
#include <sstream>
#include <string>
#include <vector>

using namespace brians_surround;
using namespace brians_surround::dsp;

namespace {

constexpr const char* USAGE = R"(BriansWirelessSurroundSound: 9.1 spatial mixer and synchronised wireless speakers

  render     mix to a 10-channel WAV
               --out mix.wav  [sources] [--room room.txt]
  serve      mix live and stream to wireless speakers
               --key pair.key  [sources] [--room room.txt] [--port 47900] [--wait 10]
               [--frames 48] [--buffer-ms 4] [--redundancy 2]
               [--spatial-port 8080 [--spatial-address 127.0.0.1]]
               [--raw]   play --bed exactly as is (for calibration sweeps)
  speaker    be one speaker
               --key pair.key --channel L --host 192.168.1.10 [--port 47900]
               --out file.wav | --out -   (- writes raw 32-bit float mono to stdout)
               [--seconds 60] [--rate 48000]
  keygen     --out pair.key     make the secret that host and speakers share
  sweep      --out sweep.wav    make the calibration signal
  calibrate  --out room.txt  (--recording mic.wav | --distances L,R,C,LFE,Ls,Rs,Lrs,Rrs,Lw,Rw)
  simulate   [--loss 0.01] [--software-timestamps] [--seconds 20] [--frames N] [--buffer-ms N]
  airtime    [--phy-mbps 100]   how much of the Wi-Fi channel each setting uses
  --self-test

sources: --bed ten_channel.wav, and/or any number of --object name=mono.wav
         positions come from --scene scene.jsonl (or live from --spatial-port)
channels: L R C LFE Ls Rs Lrs Rrs Lw Rw   (Lw and Rw are the front height pair)
)";

class Args {
public:
    Args(int argc, char** argv, std::set<std::string> flags, std::set<std::string> options) {
        for (int i = 2; i < argc; ++i) {
            const std::string a = argv[i];
            if (flags.count(a)) values_[a].push_back("1");
            else if (options.count(a)) {
                if (i + 1 >= argc) throw std::runtime_error(a + " needs a value");
                values_[a].push_back(argv[++i]);
            } else throw std::runtime_error("unknown option " + a);
        }
    }
    [[nodiscard]] bool has(const std::string& k) const { return values_.count(k) != 0; }
    [[nodiscard]] std::string text(const std::string& k) const {
        if (!has(k)) throw std::runtime_error(k + " is required");
        return values_.at(k).back();
    }
    [[nodiscard]] std::string text(const std::string& k, const std::string& fallback) const { return has(k) ? text(k) : fallback; }
    [[nodiscard]] double number(const std::string& k, double fallback, double lo, double hi) const {
        if (!has(k)) return fallback;
        const std::string s = text(k);
        size_t used = 0;
        double v = 0;
        try { v = std::stod(s, &used); } catch (const std::exception&) { used = 0; }
        if (used != s.size() || s.empty() || !(v >= lo && v <= hi)) {
            std::ostringstream m;
            m << k << " must be a number from " << lo << " to " << hi;
            throw std::runtime_error(m.str());
        }
        return v;
    }
    [[nodiscard]] std::vector<std::string> all(const std::string& k) const { return has(k) ? values_.at(k) : std::vector<std::string>{}; }

private:
    std::map<std::string, std::vector<std::string>> values_;
};

struct Programme {
    struct Object { std::string name; std::vector<float> samples; };
    uint32_t rate = 0;
    std::vector<float> bed; // internal order
    std::vector<Object> objects;
    Scene scene;
    size_t frames = 0;

    static Programme load(const Args& a) {
        Programme p;
        const auto check_rate = [&](const Wav& w, const std::string& path) {
            if (w.sample_rate < 44100 || w.sample_rate > 192000) throw std::runtime_error(path + ": sample rate must be 44.1 to 192 kHz");
            if (p.rate && p.rate != w.sample_rate) throw std::runtime_error(path + " has a different sample rate from the other inputs");
            p.rate = w.sample_rate;
        };
        if (a.has("--bed")) {
            const Wav w = read_wav(a.text("--bed"));
            if (w.channels != NUM_CHANNELS_9_1) throw std::runtime_error("--bed must have 10 channels, this has " + std::to_string(w.channels));
            if (w.mask != 0 && w.mask != CHANNEL_MASK_9_1) throw std::runtime_error("--bed has a different 10-channel layout from FL FR FC LFE BL BR SL SR TFL TFR");
            check_rate(w, "--bed");
            p.bed = file_to_internal(w.samples);
            p.frames = w.frames();
        }
        for (const auto& spec : a.all("--object")) {
            const size_t eq = spec.find('=');
            if (eq == std::string::npos || eq == 0) throw std::runtime_error("--object looks like name=file.wav");
            const Wav w = read_wav(spec.substr(eq + 1));
            if (w.channels != 1) throw std::runtime_error(spec.substr(eq + 1) + " must be mono");
            check_rate(w, spec.substr(eq + 1));
            p.objects.push_back({spec.substr(0, eq), w.samples});
            p.frames = std::max(p.frames, w.frames());
        }
        if (p.frames == 0) throw std::runtime_error("nothing to play: give --bed and/or --object");
        if (a.has("--scene")) {
            p.scene = Scene::load(a.text("--scene"));
            for (const auto& o : p.objects)
                if (!p.scene.has(o.name)) throw std::runtime_error("the scene never places object \"" + o.name + "\"");
        }
        return p;
    }

    // One block through the mixer. position(name, seconds) -> where the object is.
    template <typename F>
    void mix(SpatialMixer9_1& mixer, size_t at, size_t n, F&& position, std::vector<float>& out) const {
        std::vector<float> bed_block(bed.empty() ? 0 : n * NUM_CHANNELS_9_1, 0.0f);
        for (size_t i = 0; i < bed_block.size() && at * NUM_CHANNELS_9_1 + i < bed.size(); ++i) bed_block[i] = bed[at * NUM_CHANNELS_9_1 + i];
        std::vector<std::vector<float>> mono(objects.size(), std::vector<float>(n, 0.0f));
        std::vector<AudioObject> list;
        for (size_t k = 0; k < objects.size(); ++k) {
            const auto& s = objects[k].samples;
            for (size_t i = 0; i < n && at + i < s.size(); ++i) mono[k][i] = s[at + i];
            list.push_back({static_cast<uint32_t>(k), mono[k].data(), position(objects[k].name, static_cast<double>(at + n) / rate)});
        }
        mixer.process_block(list, bed_block.empty() ? nullptr : bed_block.data(), n, out);
    }
};

SpatialMixer9_1 make_mixer(const Args& a, uint32_t rate) {
    MixerConfig c;
    c.sample_rate = static_cast<float>(rate);
    SpatialMixer9_1 m(c);
    if (a.has("--room")) m.set_calibration(load_room(a.text("--room")));
    else m.set_calibration(RoomCalibration{}); // no measurement: do not invent a room
    return m;
}

size_t tail_frames(const SpatialMixer9_1& m) {
    float ms = 0;
    for (const auto& s : m.calibration()) ms = std::max(ms, s.delay_ms);
    return m.latency_frames() + static_cast<size_t>(ms * m.config().sample_rate / 1000.0f) + 1;
}

int cmd_render(const Args& a) {
    const auto p = Programme::load(a);
    auto mixer = make_mixer(a, p.rate);
    WavWriter w(a.text("--out"), p.rate, NUM_CHANNELS_9_1, CHANNEL_MASK_9_1);
    std::vector<float> out;
    const size_t total = p.frames + tail_frames(mixer), block = 256;
    for (size_t at = 0; at < total; at += block) {
        p.mix(mixer, at, std::min(block, total - at), [&](const std::string& n, double t) { return p.scene.at(n, t); }, out);
        const auto f = internal_to_file(out);
        w.write(f.data(), f.size());
    }
    w.finish();
    std::printf("%s: %.2f s, 10 channels at %u Hz\n", a.text("--out").c_str(), static_cast<double>(total) / p.rate, p.rate);
    if (mixer.deepest_limiter_gain() < 0.999f)
        std::printf("limiter worked, up to %.1f dB: lower the inputs for a cleaner mix\n", -20 * std::log10(mixer.deepest_limiter_gain()));
    return 0;
}

int cmd_keygen(const Args& a) {
    std::random_device rd;
    const std::string path = a.text("--out");
    if (std::ifstream(path)) throw std::runtime_error(path + " already exists; speakers paired with it would stop working");
    std::ofstream f(path);
    for (int i = 0; i < 16; ++i) {
        char hex[3];
        std::snprintf(hex, sizeof hex, "%02x", static_cast<unsigned>(rd() & 0xff));
        f << hex;
    }
    f << '\n';
    f.close();
    if (!f) throw std::runtime_error("cannot write " + path);
    std::printf("%s written. Copy it to every speaker, and nowhere else.\n", path.c_str());
    return 0;
}

int cmd_sweep(const Args& a) {
    const SweepPlan plan;
    const auto prog = internal_to_file(make_sweep_programme(plan));
    WavWriter w(a.text("--out"), static_cast<uint32_t>(plan.sample_rate), NUM_CHANNELS_9_1, CHANNEL_MASK_9_1);
    w.write(prog.data(), prog.size());
    w.finish();
    std::printf("%s: play with `serve --raw --bed`, recording one mono 48 kHz WAV at the seat throughout.\n", a.text("--out").c_str());
    return 0;
}

int cmd_calibrate(const Args& a) {
    RoomCalibration cal;
    if (a.has("--recording") == a.has("--distances")) throw std::runtime_error("give either --recording or --distances");
    if (a.has("--distances")) {
        std::array<float, NUM_CHANNELS_9_1> d{};
        std::istringstream in(a.text("--distances"));
        std::string part;
        size_t n = 0;
        while (std::getline(in, part, ',')) {
            size_t used = 0;
            float v = 0;
            try { v = std::stof(part, &used); } catch (const std::exception&) {}
            if (n >= d.size() || used == 0 || used != part.size() || !(v > 0 && v <= 30)) { n = 0; break; }
            d[n++] = v;
        }
        if (n != d.size()) throw std::runtime_error("--distances needs ten comma-separated distances in metres, up to 30");
        cal = RoomCalibrator::calibrate(d);
    } else {
        const Wav w = read_wav(a.text("--recording"));
        const SweepPlan plan;
        if (w.channels != 1 || w.sample_rate != static_cast<uint32_t>(plan.sample_rate)) throw std::runtime_error("the recording must be mono, 48 kHz");
        const auto m = RoomAnalyzer(plan).analyze(w.samples);
        std::printf("%-22s %10s %9s %8s %s\n", "speaker", "arrival", "level", "RT60", "EQ cuts");
        for (size_t c = 0; c < NUM_CHANNELS_9_1; ++c) {
            const auto& s = m.speakers[c];
            std::printf("%-22s %7.2f ms %6.1f dB ", CHANNEL_LABELS[c].data(), s.arrival_ms, s.level_db);
            if (s.rt60_s > 0) std::printf("%6.2f s", s.rt60_s); else std::printf("%8s", "-");
            for (const auto& b : s.eq) std::printf("  %.0f Hz %.1f dB", static_cast<double>(b.frequency_hz), static_cast<double>(b.gain_db));
            std::printf("\n");
        }
        cal = m.calibration;
    }
    save_room(a.text("--out"), cal);
    std::printf("saved %s\n", a.text("--out").c_str());
    return 0;
}

void set_timing(MeshConfig& m, const Args& a) {
    m.frames_per_packet = static_cast<uint16_t>(a.number("--frames", 48, 16, 480));
    m.redundancy = static_cast<uint8_t>(a.number("--redundancy", 2, 0, 16));
    m.buffer_ahead_ns = static_cast<int64_t>(a.number("--buffer-ms", 4, 1, 400) * 1e6);
}

int cmd_simulate(const Args& a) {
    SimulationConfig c;
    set_timing(c.mesh, a);
    c.loss = a.number("--loss", c.loss, 0, 0.9);
    if (a.has("--software-timestamps")) c.hardware_timestamps = false, c.timestamp_noise_ns = 20000;
    c.seconds = a.number("--seconds", c.seconds, 2, 3600);
    const auto r = simulate(c);
    std::printf("speaker timing error   rms %.0f ns, worst %.0f ns\n", r.rms_error_ns, r.max_abs_error_ns);
    std::printf("speaker-to-speaker     worst %.0f ns\n", r.max_spread_ns);
    std::printf("packets lost           %.2f%%  (%.2f%% of audio saved by the redundant copy)\n", 100 * r.loss_measured, 100 * r.recovered_fraction);
    std::printf("audio concealed        %.4f%%\n", 100 * r.concealed_fraction);
    std::printf("worst speaker SNR      %.1f dB\n", r.snr_db);
    return 0;
}

int cmd_airtime(const Args& a) {
    const double phy = a.number("--phy-mbps", 100, 6, 10000);
    std::printf("Share of one Wi-Fi channel for ten speakers at %.0f Mbit/s, 48 kHz, 24-bit, with redundancy\n", phy);
    std::printf("%8s %10s %18s %22s\n", "frames", "packet", "ordinary unicast", "scheduled MU-OFDMA");
    for (const size_t f : {48, 96, 192, 224}) {
        const auto b = airtime(f, 48000, true, phy);
        std::printf("%8zu %7.2f ms %17.0f%% %21.0f%%\n", f, static_cast<double>(f) / 48.0, 100 * b.unicast_fraction, 100 * b.mu_ofdma_fraction);
    }
    std::printf("Above roughly 60%% it will not work in practice.\n");
    return 0;
}

#ifndef _WIN32
PairingKey load_key(const std::string& path) {
    std::ifstream f(path);
    std::string hex;
    PairingKey k{};
    if (!(f >> hex) || hex.size() != 32 || hex.find_first_not_of("0123456789abcdefABCDEF") != std::string::npos)
        throw std::runtime_error(path + " is not a pairing key (make one with keygen)");
    for (size_t i = 0; i < 16; ++i) k[i] = static_cast<uint8_t>(std::stoul(hex.substr(2 * i, 2), nullptr, 16));
    return k;
}

int cmd_serve(const Args& a) {
    const auto p = Programme::load(a);
    if (a.has("--raw") && (p.bed.empty() || !p.objects.empty() || a.has("--room")))
        throw std::runtime_error("--raw plays a --bed only, without --object or --room");
    MeshConfig cfg;
    cfg.key = load_key(a.text("--key"));
    cfg.stream_id = std::random_device{}();
    cfg.sample_rate = p.rate;
    set_timing(cfg, a);
    auto mixer = make_mixer(a, p.rate);
    std::unique_ptr<SpatialServer> live;
    if (a.has("--spatial-port")) {
        if (a.has("--scene")) throw std::runtime_error("give --scene or --spatial-port, not both");
        live = std::make_unique<SpatialServer>(a.text("--spatial-address", "127.0.0.1"), static_cast<uint16_t>(a.number("--spatial-port", 8080, 1, 65535)));
    }
    MeshHost host(cfg, static_cast<uint16_t>(a.number("--port", 47900, 1, 65535)));
    const auto want = static_cast<size_t>(a.number("--wait", 10, 0, 10));
    std::printf("waiting for %zu speaker(s)\n", want);
    std::fflush(stdout);
    while (host.present() < want) std::this_thread::sleep_for(std::chrono::milliseconds(50));

    const size_t F = cfg.frames_per_packet;
    const size_t total = p.frames + (a.has("--raw") ? 0 : tail_frames(mixer));
    const int64_t start = clock_ns() + 20'000'000;
    std::printf("playing %.1f s, stream starts at host time %lld\n", static_cast<double>(total) / p.rate, static_cast<long long>(start + cfg.buffer_ahead_ns));
    std::fflush(stdout);
    std::vector<float> out;
    size_t overruns = 0;
    for (size_t at = 0; at < total; at += F) {
        if (a.has("--raw")) {
            out.assign(F * NUM_CHANNELS_9_1, 0.0f);
            for (size_t i = 0; i < out.size() && at * NUM_CHANNELS_9_1 + i < p.bed.size(); ++i) out[i] = p.bed[at * NUM_CHANNELS_9_1 + i];
        } else {
            p.mix(mixer, at, F, [&](const std::string& n, double t) { return live ? live->position(n) : p.scene.at(n, t); }, out);
        }
        const int64_t due = start + samples_to_ns(static_cast<int64_t>(at), p.rate);
        sleep_until_ns(due);
        if (clock_ns() - due > cfg.buffer_ahead_ns / 2) ++overruns;
        host.send_block(out.data(), at, due);
    }
    std::this_thread::sleep_for(std::chrono::nanoseconds(cfg.buffer_ahead_ns + 200'000'000));
    if (overruns) std::printf("%zu block(s) went out late: this computer is too busy for this buffer size\n", overruns);
    for (const auto& n : host.nodes()) {
        if (!n.paired) continue;
        std::printf("%-22s ", n.label.data());
        if (n.synced) std::printf("clock uncertainty %lld ns, ", static_cast<long long>(n.clock_error_ns));
        std::printf("%u samples concealed\n", n.concealed);
    }
    return 0;
}

int cmd_speaker(const Args& a) {
    const int ch = channel_from_name(a.text("--channel"));
    if (ch < 0) throw std::runtime_error("--channel must be one of L R C LFE Ls Rs Lrs Rrs Lw Rw");
    const auto rate = static_cast<uint32_t>(a.number("--rate", 48000, 44100, 192000));
    const double seconds = a.number("--seconds", 0, 0, 1e7);
    const std::string path = a.text("--out");
    MeshSpeaker s(static_cast<uint8_t>(ch), load_key(a.text("--key")), rate, a.text("--host"), static_cast<uint16_t>(a.number("--port", 47900, 1, 65535)));
    std::unique_ptr<WavWriter> wav;
    if (path != "-") wav = std::make_unique<WavWriter>(path, rate, 1);

    const size_t F = rate / 1000;
    std::vector<float> out(F);
    const int64_t start = clock_ns() + 5'000'000;
    for (int64_t k = 0; seconds == 0 || static_cast<double>(k) * static_cast<double>(F) < seconds * rate; ++k) {
        const int64_t t = start + samples_to_ns(k * static_cast<int64_t>(F), rate);
        sleep_until_ns(t);
        s.render(t, out.data(), F);
        if (wav) wav->write(out.data(), F);
        else if (std::fwrite(out.data(), sizeof(float), F, stdout) != F || std::fflush(stdout) != 0) break;
    }
    if (wav) wav->finish();
    const auto st = s.status();
    std::fprintf(stderr, "%s: first sample at host time %lld; clock uncertainty %.0f ns; %llu packets, %llu rejected, %llu late, %llu samples recovered, %llu concealed\n",
                 CHANNEL_SHORT_NAMES[static_cast<size_t>(ch)].data(), static_cast<long long>(start - st.offset_ns), st.error_ns,
                 static_cast<unsigned long long>(st.rx.packets), static_cast<unsigned long long>(st.rx.rejected), static_cast<unsigned long long>(st.rx.late_packets),
                 static_cast<unsigned long long>(st.rx.recovered_samples), static_cast<unsigned long long>(st.rx.concealed_samples));
    return st.clock_ready ? 0 : 3;
}
#endif

} // namespace

int main(int argc, char** argv) {
    const std::string cmd = argc > 1 ? argv[1] : "help";
    const std::set<std::string> timing{"--frames", "--buffer-ms", "--redundancy"};
    const auto with = [](std::set<std::string> a, const std::set<std::string>& b) { a.insert(b.begin(), b.end()); return a; };
    try {
        if (cmd == "--self-test") return self_test::run();
        if (cmd == "render") return cmd_render(Args(argc, argv, {}, {"--bed", "--object", "--scene", "--room", "--out"}));
        if (cmd == "keygen") return cmd_keygen(Args(argc, argv, {}, {"--out"}));
        if (cmd == "sweep") return cmd_sweep(Args(argc, argv, {}, {"--out"}));
        if (cmd == "calibrate") return cmd_calibrate(Args(argc, argv, {}, {"--recording", "--distances", "--out"}));
        if (cmd == "simulate") return cmd_simulate(Args(argc, argv, {"--software-timestamps"}, with({"--loss", "--seconds"}, timing)));
        if (cmd == "airtime") return cmd_airtime(Args(argc, argv, {}, {"--phy-mbps"}));
#ifndef _WIN32
        if (cmd == "serve") return cmd_serve(Args(argc, argv, {"--raw"}, with({"--bed", "--object", "--scene", "--room", "--key", "--port", "--wait", "--spatial-port", "--spatial-address"}, timing)));
        if (cmd == "speaker") return cmd_speaker(Args(argc, argv, {}, {"--key", "--channel", "--host", "--port", "--out", "--seconds", "--rate"}));
#endif
        std::cout << USAGE;
        return cmd == "help" || cmd == "--help" || cmd == "-h" ? 0 : 2;
    } catch (const std::exception& e) {
        std::cerr << "error: " << e.what() << '\n';
        return 1;
    }
}
