# slam

A C++ SDK for mapping with SLAM, planning routes and driving small robots, with a replaceable SLAM engine.

The project is under initial development. Mapping, localization, floor plans, route
planning and driving are implemented, but no real robot has been driven yet. The robot **does not see
obstacles** that are missing from the floor plan, and this software is **not certified for
safety-critical use**. See the [design](docs/design.md).

## Quick start

Requires CMake 3.22 or later (Ubuntu 22.04 or newer).

```sh
sudo apt install git cmake ninja-build g++ libeigen3-dev nlohmann-json3-dev libgtest-dev \
  libopencv-dev libboost-serialization-dev libssl-dev
git clone --recurse-submodules https://github.com/AntonGronholm1975/slam.git
cd slam
cmake -S . -B build -G Ninja
cmake --build build -j4

build/bin/slam calibrate --out camera.json --camera 0
build/bin/slam map --calib camera.json --camera 0 --out maps/home
build/bin/slam localize --map maps/home --camera 0
```

## Documentation

- [Building](docs/building.md)
- [Platforms: Jetson, Qualcomm, Docker](docs/platforms.md)
- [Camera calibration](docs/calibration.md)
- [Mapping and localization](docs/mapping.md)
- [Floor plans, and moving maps between computers](docs/floorplans.md)
- [Planning and driving](docs/navigation.md)
- [Viewer, and replaying test recordings](docs/viewer.md)
- [Design](docs/design.md)
- [Adding an engine](docs/adding-an-engine.md)
- [ORB-SLAM3 engine](plugins/orbslam3/README.md)

## License

The SDK is licensed under [Apache-2.0](LICENSE). The ORB-SLAM3 engine plugin in
[plugins/orbslam3](plugins/orbslam3/README.md) is **GPL-3.0**; see its README before distributing it.
