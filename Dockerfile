# ── Stage 1: build ────────────────────────────────────────────────────────────
FROM debian:bookworm AS build

RUN apt-get update && apt-get install -y --no-install-recommends \
    cmake \
    make \
    g++ \
    git \
    libfftw3-dev \
    libssl-dev \
    pkg-config \
    ca-certificates \
    && rm -rf /var/lib/apt/lists/*

# SDRplay API — same install pattern as blah2-arm Dockerfile
# Binaries copied byte-identical from blah2-arm/lib/sdrplay-3.15.2/<arch>/ and picked by TARGETARCH
ARG TARGETARCH
COPY lib/*.h /usr/local/include/
COPY lib/${TARGETARCH}/libsdrplay_api.so.3.15 /usr/local/lib/libsdrplay_api.so.3.15
COPY lib/${TARGETARCH}/sdrplay_apiService /usr/local/bin/sdrplay_apiService
RUN chmod 644 /usr/local/lib/libsdrplay_api.so.3.15 && \
    ln -s libsdrplay_api.so.3.15 /usr/local/lib/libsdrplay_api.so.3 && \
    ln -s libsdrplay_api.so.3.15 /usr/local/lib/libsdrplay_api.so && \
    chmod +x /usr/local/bin/sdrplay_apiService && \
    ldconfig

WORKDIR /app
COPY CMakeLists.txt .
COPY src/ src/
COPY web/ web/

RUN cmake -B build -DCMAKE_BUILD_TYPE=Release && \
    cmake --build build --parallel 4

# ── Stage 2: runtime ──────────────────────────────────────────────────────────
# Pinned, tag and digest: the SDRplay client in this image and the host's sdrplay_apiService share
# condition variables, which break when their glibc builds differ (deb12u14 against deb12u15).
# Move this pin only together with the hosts' glibc; see "Runtime base image" in README.md.
FROM debian:bookworm-20261123-slim@sha256:e67eeead736ff7bbe258ef088bff683635c561b1fcfefad0806c1df4ab49ce0e AS runtime

RUN apt-get update && apt-get install -y --no-install-recommends \
    libfftw3-single3 \
    libssl3 \
    ca-certificates \
    && rm -rf /var/lib/apt/lists/*

# Fail the build if anything above moved glibc off the pinned release (an apt dependency could).
RUN /lib/$(uname -m)-linux-gnu/libc.so.6 | head -1 | grep -q "2.36-9+deb12u14" \
    || { echo "runtime glibc is not 2.36-9+deb12u14: see README.md, Runtime base image"; exit 1; }

COPY --from=build /app/build/retina-spectrum        /usr/local/bin/retina-spectrum
COPY --from=build /app/web/                         /web/
COPY --from=build /usr/local/lib/libsdrplay_api.so.3.15  /usr/local/lib/libsdrplay_api.so.3.15
COPY --from=build /usr/local/lib/libsdrplay_api.so.3     /usr/local/lib/libsdrplay_api.so.3
COPY --from=build /usr/local/bin/sdrplay_apiService      /usr/local/bin/sdrplay_apiService
RUN ldconfig

EXPOSE 3020
CMD ["retina-spectrum"]
