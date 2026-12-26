#include "spatial_mixer_9_1.hpp"
#include "wireless_speaker_mesh.hpp"
#include <cassert>
#include <cmath>
#include <iostream>
#include <string_view>
#include <vector>

using namespace brians_surround::dsp;

int main(int argc, char** argv) {
    SpatialMixer9_1 mixer(48000.0f);
    WirelessSpeakerMesh mesh;

    std::array<float, NUM_CHANNELS_9_1> distances{
        4.0f, 4.0f, 3.5f, 4.0f, 2.0f, 2.0f, 2.5f, 2.5f, 4.0f, 4.0f
    };
    mixer.set_room_distances(distances);
    assert(std::fabs(mixer.calibration()[4].delay_ms - 5.8309f) < 0.05f);
    assert(mixer.calibration()[0].delay_ms == 0.0f);

    mesh.update_ptp_sync(6, 420, -45);
    assert(mesh.all_speakers_phase_locked(5000));
    auto pkt = mesh.stamp_isochronous_packet(1000000000ULL);
    assert(pkt.magic == WirelessSpeakerMesh::PACKET_MAGIC && pkt.sequence_num == 1);

    std::vector<float> mono(256, 0.5f);
    std::vector<float> out_9_1;
    mixer.mix_object_block(mono.data(), mono.size(), {-2.5f, 1.5f, 3.0f}, out_9_1);
    assert(out_9_1.size() == 256 * NUM_CHANNELS_9_1);
    assert(out_9_1[0] > out_9_1[1]);

    if (argc > 1 && std::string_view(argv[1]) == "--self-test") {
        std::cout << "[PASS] BriansWirelessSurroundSound: 9.1 spatial DSP, room calibration & UWB/PTP wireless mesh verified.\n";
    } else {
        std::cout << "BriansWirelessSurroundSound 9.1 Wireless DSP Engine Ready (48kHz / 4.0ms Latency)\n";
    }
    return 0;
}
