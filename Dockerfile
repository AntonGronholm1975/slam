# Builds and tests the SDK with the ORB-SLAM3 plugin, and installs it in /opt/slam.
#   docker build --build-arg UBUNTU=24.04 -t slam .
#   docker buildx build --platform linux/arm64 --build-arg UBUNTU=22.04 -t slam:arm64 --load .
# The resulting image contains the GPL-3.0 plugin.
ARG UBUNTU=24.04
FROM ubuntu:${UBUNTU}

RUN apt-get update && DEBIAN_FRONTEND=noninteractive apt-get install -y --no-install-recommends \
    ca-certificates cmake g++ ninja-build libeigen3-dev nlohmann-json3-dev libgtest-dev \
    libopencv-dev libboost-serialization-dev libssl-dev \
  && rm -rf /var/lib/apt/lists/*

COPY . /src
ARG JOBS=4
RUN cmake -S /src -B /build -G Ninja -DSLAM_BUILD_TOOLS=ON -DSLAM_BUILD_ORBSLAM3=ON \
  && cmake --build /build -j ${JOBS} \
  && ctest --test-dir /build --output-on-failure \
  && cmake --install /build --prefix /opt/slam \
  && rm -rf /build

ENV PATH=/opt/slam/bin:$PATH
CMD ["slam", "--help"]
