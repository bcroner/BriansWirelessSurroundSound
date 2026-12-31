# BriansWirelessSurroundSound

**9.1 spatial audio mixer, room calibration, and synchronised wireless speakers**

One computer mixes objects and beds into ten channels and streams each channel to its own
speaker. Every speaker tracks the host's clock and plays each sample at the instant it was
scheduled for. C++20, no third-party libraries.

Works with `GenerativeCinema`, `BriansGameEngine` and `BriansSmartTV`.

## Build and check

```bash
cmake -S . -B build
cmake --build build --parallel
ctest --test-dir build --output-on-failure
```

`./build/brians_wireless_surround --self-test` runs the built-in checks alone. Streaming
(`serve`, `speaker`) needs Linux or macOS; everything else also builds on Windows.

## Use

**Mix to a file**

```bash
brians_wireless_surround render --object protagonist=voice.wav --scene scene.jsonl --out mix.wav
```

`scene.jsonl` holds one keyframe per line, in metres from the listener (+x right, +y up, +z front):

```json
{"t":0,"actors":{"protagonist":{"x":-2,"y":0,"z":2}}}
{"t":3,"actors":{"protagonist":{"x":2,"y":1.5,"z":2}}}
```

**Stream to speakers**

```bash
brians_wireless_surround keygen --out pair.key          # once; copy it to every speaker

# on each speaker
brians_wireless_surround speaker --key pair.key --channel Ls --host 192.168.1.10 --out -

# on the host
brians_wireless_surround serve --key pair.key --bed film.wav --room room.txt --frames 192 --buffer-ms 20
```

`--out -` writes raw 32-bit float mono to standard output for an audio player. The player adds
its own delay, which this program cannot see; for tight sync, call `MeshSpeaker::render()` from
the audio driver's callback with the time at which the block will reach the DAC.

**Live positions from BriansGameEngine.** Add `--object protagonist=voice.wav --spatial-port 8080`
to `serve`. It accepts the engine's `POST /stream/spatial` as is. GenerativeCinema uses port 8080
too, so give one of them another port if both run on the same machine.

**Calibrate the room**

```bash
brians_wireless_surround sweep --out sweep.wav
brians_wireless_surround serve --raw --bed sweep.wav --key pair.key     # record at the seat meanwhile
brians_wireless_surround calibrate --recording mic.wav --out room.txt
```

Record one unbroken mono 48 kHz WAV. This sets each speaker's delay and level, and cuts bass
peaks caused by the room. Without a microphone, use `calibrate --distances` with ten distances in
metres. That sets delay and level only.

## Channels

| Index | 0 | 1 | 2 | 3 | 4 | 5 | 6 | 7 | 8 | 9 |
|---|---|---|---|---|---|---|---|---|---|---|
| Channel | L | R | C | LFE | Ls | Rs | Lrs | Rrs | Lw | Rw |

`Lw`/`Rw` are the **front height** pair, as in the sibling projects. FFmpeg and most equipment call
this layout 7.1.2.

WAV files, and GenerativeCinema's stream, store the rears *before* the sides
(`FL FR FC LFE BL BR SL SR TFL TFR`). This program converts when it reads and writes files. Code
that passes decoded audio straight to the mixer must call `file_to_internal()`, or the side and
rear speakers swap.

## Timing

Total delay = one packet + send-to-playout buffer + 0.5 ms limiter + room alignment.
The default is 1 ms packets with a 4 ms buffer.

| How packets are timestamped | Speaker timing error, simulated | |
|---|---|---|
| Hardware, at the antenna (50 ns noise) | 57 ns rms, 0.22 us worst | meets the sub-microsecond goal |
| Software (what this program does today) | 29 us rms, 98 us worst | does not |

The simulation runs the real packet, clock and playback code with ten crystals up to 50 ppm off,
temperature drift, and 1% packet loss. Repeat it with `simulate` and
`simulate --software-timestamps`. For scale, 100 us is 3.4 cm of air.

**Wi-Fi capacity limits the 4 ms setting.** Ten speakers taking a packet each every millisecond need
about 173% of a channel at 100 Mbit/s, so ordinary Wi-Fi cannot carry it. Two options:

- Ordinary router: `--frames 192 --buffer-ms 20`, about 61% of a channel at 100 Mbit/s and less at
  higher rates. That is borderline at 100 Mbit/s.
- 4 ms: an access point that schedules all ten speakers in one shared transmission (MU-OFDMA),
  about 56%, or wired speakers.

These are estimates; `airtime --phy-mbps N` shows them for your link.

## How it works

| Part | File |
|---|---|
| Constant-power panner, bass management (80 Hz), limiter, delays, EQ | `dsp/spatial_mixer_9_1.hpp`, `limiter.hpp`, `biquad.hpp` |
| Alignment from distances; sweep measurement | `dsp/room_calibration.hpp`, `room_measurement.hpp` |
| Packets: 24-bit audio, a repeat of an earlier block, authentication | `dsp/wireless_protocol.hpp` |
| Two-way clock sync with drift tracking; UWB ranging arithmetic | `dsp/clock_sync.hpp` |
| Speaker playback: resampling to host time, loss recovery, concealment | `dsp/speaker_receiver.hpp` |
| Simulator and Wi-Fi budget | `dsp/mesh_simulator.hpp`, `airtime.hpp` |

Packets are authenticated with the pairing key, so a stranger cannot inject audio or shift the
clock. They are **not encrypted**; use WPA3 if the audio is private.

## Not done

- **No speaker hardware or firmware.** The speaker program runs on a computer.
- **No radio drivers.** Hardware timestamps and UWB ranging need a chosen chip. The arithmetic is
  here (`ClockEstimator::add`, `ds_twr_distance_m`); the code that reads a chip is not.
- **Not tested over real Wi-Fi or in a real room.** Tests use simulated radios, a synthetic room,
  and real UDP between processes on one machine.
- Compressed input (E-AC-3, HLS) must be decoded to WAV first, for example with FFmpeg.

## Licence

GNU AGPL v3.0 or later. See `LICENSE`.
