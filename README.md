# slam

A C++ SDK for mapping with SLAM, planning routes and driving small robots, with a replaceable SLAM engine.

The project is under initial development. See the [design](docs/design.md).

## Build and test

Requires CMake 3.23 or later.

```sh
sudo apt install cmake ninja-build g++ libeigen3-dev nlohmann-json3-dev libgtest-dev
cmake -S . -B build -G Ninja
cmake --build build
ctest --test-dir build --output-on-failure
```

## License

The SDK is licensed under [Apache-2.0](LICENSE).
