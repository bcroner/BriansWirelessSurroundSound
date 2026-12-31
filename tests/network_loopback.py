#!/usr/bin/env python3
# SPDX-License-Identifier: AGPL-3.0-or-later
"""Runs one real host and ten real speaker processes over UDP on this machine, moves an object
through BriansGameEngine's HTTP feed, and checks what each speaker actually played."""
import json, math, random, re, struct, subprocess, sys, tempfile, time, urllib.request, wave
from pathlib import Path

EXE = str(Path(sys.argv[1]).resolve())
CH = ["L", "R", "C", "LFE", "Ls", "Rs", "Lrs", "Rrs", "Lw", "Rw"]
FS, SECONDS = 48000, 4
PORT, HTTP = random.randint(40000, 49000), random.randint(50000, 59000)
# Shared CI machines pause processes for many milliseconds, so this uses a roomy buffer; tight
# timing is covered by the simulator in --self-test.
TIMING = ["--frames", "192", "--buffer-ms", "120", "--redundancy", "2"]


def samples(path):
    with wave.open(str(path)) as w:
        raw = w.readframes(w.getnframes())
    return [int.from_bytes(raw[i:i + 3], "little", signed=True) / 8388607 for i in range(0, len(raw), 3)]


def main():
    d = Path(tempfile.mkdtemp())
    rng = random.Random(1)
    # The same noise from every speaker, so arrival times can be compared by correlation.
    # Smoothed, because raw white noise stops matching itself half a sample away.
    noise = [rng.uniform(-1, 1) for _ in range(FS * SECONDS)]
    for _ in range(2):
        noise = [sum(noise[max(0, i - 7):i + 1]) / 8 for i in range(len(noise))]
    bed = bytearray()
    for x in noise:
        bed += struct.pack("<h", int(x * 32767)) * 10
    with wave.open(str(d / "bed.wav"), "wb") as w:
        w.setnchannels(10); w.setsampwidth(2); w.setframerate(FS); w.writeframes(bytes(bed))
    key = str(d / "pair.key")
    subprocess.run([EXE, "keygen", "--out", key], check=True, stdout=subprocess.DEVNULL)
    wrong = str(d / "wrong.key")
    subprocess.run([EXE, "keygen", "--out", wrong], check=True, stdout=subprocess.DEVNULL)

    def session(source, seconds, tag, during=None):
        spk = [subprocess.Popen([EXE, "speaker", "--key", key, "--channel", c, "--host", "127.0.0.1", "--port", str(PORT),
                                 "--out", str(d / f"{tag}_{c}.wav"), "--seconds", str(seconds + 5)], stderr=subprocess.PIPE, text=True) for c in CH]
        # An impostor with the wrong key asks for a channel; it must get nothing.
        bad = subprocess.Popen([EXE, "speaker", "--key", wrong, "--channel", "C", "--host", "127.0.0.1", "--port", str(PORT),
                                "--out", str(d / "bad.wav"), "--seconds", "3"], stderr=subprocess.PIPE, text=True)
        host = subprocess.Popen([EXE, "serve", "--key", key, "--port", str(PORT), *TIMING, *source], stdout=subprocess.PIPE, text=True)
        if during:
            during()
        out, _ = host.communicate(timeout=60)
        assert host.returncode == 0, out
        logs = [p.communicate(timeout=60)[1] for p in spk]
        assert "0 packets" in bad.communicate(timeout=60)[1]
        assert not any(samples(d / "bad.wav")), "audio leaked to an unpaired speaker"
        stream_start = int(re.search(r"host time (\d+)", out).group(1))
        res = {}
        for c, log in zip(CH, logs):
            first = int(re.search(r"host time (-?\d+)", log).group(1))
            res[c] = (samples(d / f"{tag}_{c}.wav"), (stream_start - first) * FS / 1e9, log.strip())
        return res

    # 1. Raw bed: every speaker plays the same thing at the same moment.
    res = session(["--raw", "--bed", str(d / "bed.wav")], SECONDS, "raw")
    lags, concealed = [], 0
    for c, (x, start, log) in res.items():
        base = round(start) + FS  # one second in
        ref = noise[FS:FS + 6000]
        score = {k: sum(a * b for a, b in zip(ref, x[base + k:base + k + 6000])) for k in range(-96, 97, 1)}
        k = max(score, key=score.get)
        num = score[k] / math.sqrt(sum(a * a for a in ref) * sum(b * b for b in x[base + k:base + k + 6000]))
        # Parabolic peak refinement, plus the part of a sample lost to rounding `start`.
        a, b, e = score.get(k - 1, 0), score[k], score.get(k + 1, 0)
        frac = k + 0.5 * (a - e) / (a - 2 * b + e) + base - FS - start
        lags.append(frac / FS * 1e6)
        print(f"{c:4s} played {lags[-1]:+7.1f} us from schedule, match {num:.3f}   {log}")
        concealed += int(re.search(r"(\d+) concealed", log).group(1))
        assert num > 0.95, "speaker did not play the programme"
    print(f"spread between speakers {max(lags) - min(lags):.1f} us (software timestamps, shared machine)")
    assert concealed < 0.05 * 10 * FS * SECONDS
    # Generous: busy shared runners stamp packets late. Real figures are printed above.
    assert max(lags) - min(lags) < 1500 and max(map(abs, lags)) < 1500

    # 2. A live object, moved from hard left to hard right by the game engine's feed.
    with wave.open(str(d / "voice.wav"), "wb") as w:
        w.setnchannels(1); w.setsampwidth(2); w.setframerate(FS)
        w.writeframes(b"".join(struct.pack("<h", int(8000 * math.sin(2 * math.pi * 1000 * i / FS))) for i in range(FS * SECONDS)))

    def post(pan, path="/stream/spatial"):
        body = json.dumps({"actors": {"protagonist": {"pan_x": pan, "depth_z": 0.2, "elev_y": 0.0}}}).encode()
        for _ in range(100):
            try:
                return urllib.request.urlopen(urllib.request.Request(f"http://127.0.0.1:{HTTP}{path}", body), timeout=2).status
            except (urllib.error.URLError, ConnectionError) as e:
                if isinstance(e, urllib.error.HTTPError):
                    return e.code
                time.sleep(0.05)

    def move():
        assert post(-0.98) == 200
        assert post(0, "/nope") == 404
        time.sleep(3.5)
        assert post(0.98) == 200

    res = session(["--object", f"protagonist={d / 'voice.wav'}", "--spatial-port", str(HTTP)], SECONDS, "obj", move)

    def level(c, t0, t1):
        x, start, _ = res[c]
        s = x[int(start + t0 * FS):int(start + t1 * FS)]
        return math.sqrt(sum(v * v for v in s) / len(s))

    left = (level("Ls", 0.2, 0.7), level("Rs", 0.2, 0.7))
    right = (level("Ls", 3.4, 3.9), level("Rs", 3.4, 3.9))
    print("object left  (Ls, Rs) = %.4f %.4f\nobject right (Ls, Rs) = %.4f %.4f" % (*left, *right))
    assert left[0] > 0.02 and left[0] > 20 * left[1] and right[1] > 0.02 and right[1] > 20 * right[0]
    print("[PASS] network loopback")


main()
