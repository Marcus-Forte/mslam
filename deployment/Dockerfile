FROM mdnf1992/cpp-dev AS build

WORKDIR /tmp
COPY . .

# GCC build (the presets set the compiler). For a given machine use e.g.
# --build-arg PRESET=jetson-orin-nano or pi5.
ARG PRESET=gcc
# The commit a saved run records (the context has no .git); empty: unknown.
ARG MSLAM_COMMIT
RUN cmake --preset ${PRESET} -DBUILD_TESTING=OFF -DMSLAM_COMMIT="${MSLAM_COMMIT}" && \
    cmake --build --preset build-${PRESET} && \
    cmake --install build/${PRESET}

# Keep the runtime glibc compatible with the sid-based build image.
FROM debian:sid-slim AS runtime

WORKDIR /app

RUN apt-get update && apt-get install -y --no-install-recommends \
    libstdc++6 \
        libfmt12 libjsoncpp26 libspdlog1.17 \
    libtbb12 \
    && rm -rf /var/lib/apt/lists/*

ARG PRESET=gcc
COPY --from=build /tmp/build/${PRESET}/install/ /usr/local/

RUN ldconfig
