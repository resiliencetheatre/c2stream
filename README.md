# c2streamer / c2receiver

Small experimental C programs demonstrating real-time voice streaming using **Codec2** over UDP with ALSA audio I/O.

⚠️ This is a development and testing project.  
It is **not production ready**, secure, or network-hardened.

---

## Overview

- `c2streamer`  
  Captures 8 kHz mono audio from microphone via ALSA, encodes with Codec2, sends frames over UDP.

- `c2receiver`  
  Receives UDP packets, decodes Codec2 frames, plays audio via ALSA.

Designed for:
- codec2 experimentation
- embedded Linux testing
- low-bitrate voice research
- ALSA / PulseAudio compatibility testing

---

## Features

- 8 kHz mono S16_LE
- Multiple Codec2 modes (3200–700 bps)
- Minimal latency
- Works with ALSA `default` or `pulse` device
- Clean Ctrl+C termination

---

## Build (Debian)

```bash
sudo apt install build-essential libasound2-dev libcodec2-dev
make
```

Or manually:

```bash
gcc -O2 -Wall c2streamer.c -o c2streamer -lasound -lcodec2
gcc -O2 -Wall c2receiver.c -o c2receiver -lasound -lcodec2
```

---

## Test (localhost)

Terminal 1:
```bash
./c2receiver -p 5000
```

Terminal 2:
```bash
./c2streamer -a 127.0.0.1 -p 5000
```

Speak into microphone.

---

## Limitations

- No encryption
- No authentication
- No FEC
- No jitter buffer
- No packet loss handling
- No resampling (expects 8 kHz device or ALSA resample)
- No network negotiation
- UDP only

This is intentionally minimal to keep code small and readable.

---

## Intended Use

- Development
- Lab testing
- Codec2 experiments
- Embedded prototyping

Not intended for:
- Secure communications
- Production deployment
- Hostile networks

---

## License

GPLV3
