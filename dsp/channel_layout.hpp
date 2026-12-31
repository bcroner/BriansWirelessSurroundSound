// SPDX-License-Identifier: AGPL-3.0-or-later
#pragma once
#include <array>
#include <cstddef>
#include <cstdint>
#include <string_view>

namespace brians_surround::dsp {

constexpr size_t NUM_CHANNELS_9_1 = 10;
constexpr size_t LFE_CHANNEL = 3;

// Internal channel order, shared with GenerativeCinema's GeometryAudioRenderer and
// BriansSmartTV's build_9_1_frame_gains. Lw/Rw are the front HEIGHT pair in all of them.
enum Channel : uint8_t { L = 0, R, C, LFE, Ls, Rs, Lrs, Rrs, Lw, Rw };

constexpr std::array<std::string_view, NUM_CHANNELS_9_1> CHANNEL_SHORT_NAMES{
    "L", "R", "C", "LFE", "Ls", "Rs", "Lrs", "Rrs", "Lw", "Rw"};

constexpr std::array<std::string_view, NUM_CHANNELS_9_1> CHANNEL_LABELS{
    "Front-Left (L)",     "Front-Right (R)",     "Center (C)",       "Subwoofer (LFE)",
    "Surround-Left (Ls)", "Surround-Right (Rs)", "Rear-Left (Lrs)",  "Rear-Right (Rrs)",
    "Height-Left (Lw)",   "Height-Right (Rw)"};

// WAV / FFmpeg speaker-mask bit of each internal channel. Files (and GenerativeCinema's
// FL+FR+FC+LFE+BL+BR+SL+SR+TFL+TFR stream) are stored in ascending bit order, which puts
// the REAR pair before the SIDE pair: the opposite of the internal order.
constexpr std::array<uint32_t, NUM_CHANNELS_9_1> CHANNEL_MASK_BITS{
    0x1, 0x2, 0x4, 0x8, 0x200, 0x400, 0x10, 0x20, 0x1000, 0x4000};
constexpr uint32_t CHANNEL_MASK_9_1 = 0x563F;

// FILE_ORDER[k] = internal channel stored in file slot k.
constexpr std::array<size_t, NUM_CHANNELS_9_1> FILE_ORDER{L, R, C, LFE, Lrs, Rrs, Ls, Rs, Lw, Rw};

// Nominal directions. Azimuth: 0 = front, positive = right. Heights are top-front.
struct SpeakerDirection {
    float azimuth_deg;
    float elevation_deg;
};
constexpr std::array<SpeakerDirection, NUM_CHANNELS_9_1> SPEAKER_DIRECTIONS{{
    {-30, 0}, {30, 0}, {0, 0}, {0, 0}, {-100, 0}, {100, 0}, {-145, 0}, {145, 0}, {-45, 45}, {45, 45}}};

[[nodiscard]] constexpr int channel_from_name(std::string_view name) noexcept {
    for (size_t i = 0; i < NUM_CHANNELS_9_1; ++i)
        if (CHANNEL_SHORT_NAMES[i] == name) return static_cast<int>(i);
    if (name.size() == 1 && name[0] >= '0' && name[0] <= '9') return name[0] - '0';
    return -1;
}

} // namespace brians_surround::dsp
