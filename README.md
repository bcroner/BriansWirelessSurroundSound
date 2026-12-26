# BriansWirelessSurroundSound

**Cable-Free 9.1-Channel Spatial Audio DSP Mixer, Acoustic Room Calibration & UWB/Wi-Fi 7 Isochronous Speaker Mesh**

`BriansWirelessSurroundSound` renders 10-channel (`9.1`: `L, R, C, LFE, Ls, Rs, Lrs, Rrs, Lw, Rw`) spatial audio beds from 3D coordinates streamed by `GenerativeCinema`, `BriansGameEngine`, and `BriansSmartTV`—delivering 4.0 ms ultra-low-latency wireless transport with sub-microsecond IEEE 1588 PTP / UWB speaker synchronization.

## Build & Verify

```bash
mkdir -p build && cd build
cmake .. -DCMAKE_BUILD_TYPE=Release
cmake --build . -j
./brians_wireless_surround --self-test
```
