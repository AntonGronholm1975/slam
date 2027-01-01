# Building

Works on Ubuntu 22.04, 24.04 and 26.04, on x86_64 and arm64. For Jetson and Qualcomm boards (not
tested on real hardware yet) and Docker, see [platforms](platforms.md).

## Dependencies

```sh
sudo apt install git cmake ninja-build g++ libeigen3-dev nlohmann-json3-dev libgtest-dev \
  libopencv-dev libboost-serialization-dev libssl-dev
```

## Build

```sh
git clone --recurse-submodules https://github.com/AntonGronholm1975/slam.git
cd slam
cmake -S . -B build -G Ninja
cmake --build build -j4
ctest --test-dir build --output-on-failure
```

For an existing clone without the engine, run `git submodule update --init`.

The ORB-SLAM3 sources need a lot of memory to compile. On boards with 8 GB or less, lower the
job count (`-j2`).

There are also presets: `release`, `debug` and `sanitize` (address and
undefined behaviour checks, without the engine). For example:

```sh
cmake --preset sanitize && cmake --build --preset sanitize && ctest --preset sanitize
```

## Options

| CMake option          | Default | Meaning |
|-----------------------|---------|---------|
| `SLAM_BUILD_TOOLS`    | ON if OpenCV is found | The `slam` command line program |
| `SLAM_BUILD_ORBSLAM3` | ON if OpenCV and the submodule are present | The ORB-SLAM3 plugin (GPL-3.0) |
| `SLAM_BUILD_VIEWER`   | OFF | The [viewer](viewer.md) in `slam`; downloads Rerun and Apache Arrow |
| `SLAM_BUILD_TESTS`    | ON | Unit tests |
| `SLAM_IGNORE_CONDA`   | ON | Keeps Anaconda libraries out of the build |

## Install

```sh
cmake --install build --prefix ~/slam-install
```

The engine plugin is installed alongside the `slam` executable and finds the ORB vocabulary in
`../share/slam` relative to itself. Set
`SLAM_ORB_VOCABULARY` to use another file, and `SLAM_PLUGIN_PATH` to add plugin directories.
