# retina-spectrum

Passive radar spectrum analyser for the SDRplay RSPduo. Used to identify RF illuminators — FM broadcast stations and TV transmitters — and measure their signal quality as candidate reference signals for passive radar.

The system sweeps FM (88–108 MHz), VHF (174–216 MHz), and UHF (468–608 MHz) and computes per-transmitter metrics: signal strength (dBFS), SNR, and occupied bandwidth. These metrics are intended to be consumed by an external API to rank and select illuminators — the analyser surfaces the data, it does not make the ranking decision itself. The "Send RF profile" button in the wizard UI exports the full signal profile for handoff.

## Interfaces

The server runs on port 3020 and serves two UIs:

| Route | Purpose |
|-------|---------|
| `http://<ip>:3020/` | **Setup wizard** — scan, signal summary, ranked illuminator list. This is the production view. |
| `http://<ip>:3020/debug` | **Debug spectrum** — full interactive Chart.js chart, FM/VHF/UHF tabs, focus mode, rank overlay. |

Use `/` for a site survey. Use `/debug` for development and signal investigation.

The server listens on `0.0.0.0` by default. `RETINA_SPECTRUM_HOST` sets the listen address. The retina-node desktop compose sets it to `127.0.0.1`, so the analyser is reachable only from the computer itself.

## Docker image

The image is built for linux/arm64 (Raspberry Pi) and linux/amd64 (x86_64 desktops).
The SDRplay API 3.15.2 library and service are vendored per architecture in `lib/arm64/` and `lib/amd64/`.
They are byte-identical copies of blah2-arm `lib/sdrplay-3.15.2/<arch>/`, and the Dockerfile picks them by `TARGETARCH`.

## Running on hardware (Raspberry Pi)

**Hardware required:**
- SDRplay RSPduo with the SDRplay API service running on the host
- Reference antenna connected to **SMA1 (Tuner A)** — this is the default input

The container uses Tuner A (SMA1) by default. To use Tuner B (SMA2), pass `--tuner B` in the compose command.

```bash
docker compose up --build
```

Open `http://<pi-ip>:3020`.

## Running on Mac (mock mode)

No SDR hardware needed. Generates synthetic IQ data with mock FM and TV transmitters.

**Prerequisites (one-time):**
```bash
brew install fftw
```

**Build:**
```bash
cmake -B build-mac -DCMAKE_BUILD_TYPE=Release -DMOCK_ONLY=ON
cmake --build build-mac --parallel
```

**Run:**
```bash
./build-mac/retina-spectrum --mock --web-dir web
```

Open `http://localhost:3020` for the wizard or `http://localhost:3020/debug` for the full spectrum view.

## Running tests

Tests require a `MOCK_ONLY` build (same as above).

```bash
cmake -B build-mac -DCMAKE_BUILD_TYPE=Release -DMOCK_ONLY=ON
cmake --build build-mac --parallel
./build-mac/test_dsp
```

The test suite (`tests/test_dsp.cpp`) covers:
- Frequency axis spacing and span
- Band stitching continuity
- Noise floor level (validates `/2048` ADC normalisation)
- Tone bin placement at multiple frequency offsets
- Measured dBFS vs Blackman window theory
- SNR (tone vs noise floor)
- Peak-max decimation (not bin averaging)
- End-to-end: frequency in → correct frequency + level out
- Sidelobe suppression

## Running a public demo via Cloudflare Tunnel

This exposes the spectrum analyser at `spectrumx.retnode.com` through a Cloudflare Tunnel, without opening any firewall ports.

### Prerequisites

The node must already have `cloudflared` installed and the tunnel token configured (see owl-os README — Cloudflare Tunnel section). The tunnel token is stored at `/data/cloudflared/tunnel-token` and the service is managed by systemd.

In the Cloudflare dashboard, add a public hostname route for the tunnel:

- **Subdomain:** `spectrumx`
- **Domain:** `retnode.com`
- **Service:** `http://<pi-ip>:3020`

### Bring down radar services

The RSPduo can only be claimed by one process at a time. Stop the main radar stack first — this brings down blah2 and all associated services (blah2-web, blah2-api, blah2-host):

```bash
cd /data/mender-docker-compose/current/manifests
docker compose -p retina-node down
```

### Start the spectrum analyser

Clone or pull the repo to `/data/dev/retina-spectrum` (recommended path), then bring it up:

```bash
cd /data/dev/retina-spectrum
docker compose up --build
```

The container automatically kills any stale `sdrplay_apiService` on the host before starting.

The analyser is now accessible at `https://spectrumx.retnode.com`.

### Teardown

```bash
# In /data/dev/retina-spectrum
docker compose down

# Restore the main radar stack
cd /data/mender-docker-compose/current/manifests
docker compose -p retina-node up -d
```

### Troubleshooting: web UI not loading / no data

The SDRplay API runs a background daemon (`sdrplay_apiService`) that persists on the host even after Docker containers are stopped. If the web UI is unreachable or the spectrum shows no data, a stale daemon is likely holding the hardware.

Kill it before starting either stack:

```bash
sudo pkill -9 -f sdrplay_apiService
```

Note: `-f` is required — the process name exceeds Linux's 15-character comm limit so `-x` silently matches nothing.

### Runtime base image

The runtime stage is pinned to `debian:bookworm-20261123-slim`, by tag and digest, and the build
fails if its glibc is not `2.36-9+deb12u14`.

The SDRplay client library in this image talks to the host's `sdrplay_apiService` through
process-shared condition variables in `/dev/shm`. Debian's glibc `2.36-9+deb12u15` changed how
condition variables work inside (the fix for upstream glibc bug 25847), and when the client and
the service run different glibc builds the service's wakeups are lost. The client then only reads
samples when its timed wait expires. Measured on a node (owl-ded9, 2026-12-31): sweep passes took
27.9 s with a deb12u15 service against this image's deb12u14 client, and 1.9 s with both on
deb12u14. blah2 hit the same problem (about 10% of its samples) and is pinned the same way; see
blah2-arm's `docs/runtime-base-image.md`.

The nodes' hosts run `2.36-9+rpt2+deb12u14`. Move this pin only in the same release that moves
the hosts' glibc, and check a sweep on a node afterwards: passes should take about 2 s.

Check an image's glibc:

```bash
docker run --rm --entrypoint sh <image> -c '/lib/$(uname -m)-linux-gnu/libc.so.6 | head -1'
```

## Architecture

- `src/main.cpp` — sweep thread, SSE broadcast, HTTP API (cpp-httplib)
- `src/dsp.cpp` — FFT pipeline (FFTW3 float, Blackman window, peak-max decimation)
- `src/config.h` — DSP and server constants
- `web/wizard.html` — setup wizard, SVG spectrum chart, illuminator ranking
- `web/index.html` — Chart.js debug frontend, SSE client, focus/sweep navigation

## License

Copyright (C) 2026 Offworld Labs

This program is free software: you can redistribute it and/or modify it
under the terms of the GNU Affero General Public License as published by
the Free Software Foundation, either version 3 of the License, or (at your
option) any later version.

This program is distributed in the hope that it will be useful, but
WITHOUT ANY WARRANTY; without even the implied warranty of
MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the GNU Affero
General Public License for more details.

The full licence text is in [LICENSE](LICENSE).

### Third-party code

Parts of this repository are derived from software released under the MIT
License. Those parts remain available under the MIT License, and their
copyright and permission notices are reproduced in [LICENSE-MIT](LICENSE-MIT),
as that licence requires. The combined work is distributed under the
GNU Affero General Public License, version 3 or later.
