# Adding a SLAM engine

An engine is a shared library named `libslam_engine_<name>.so`.

1. Implement `slam::ISlamEngine` from [engine.hpp](../include/slam/core/engine.hpp).
2. Export it: `SLAM_EXPORT_ENGINE("<name>", MyEngine)`.
3. Build it as a CMake `MODULE` library that links `slam::core`.
4. Run a program with `--engine <name>`, with `SLAM_PLUGIN_PATH` pointing to the library's directory.

[fake_engine.cpp](../tests/fake_engine.cpp) is a small complete example.

## Contract

| Call | Behaviour |
|------|-----------|
| `info` | Name, version and the sensor modes that work |
| `start` | Creates a new map, or loads `loadMapDir`. With `localizationOnly` the map must not grow. Throws `slam::Error` |
| `process` | Takes one frame, returns the state and, while tracking, `T_map_camera` |
| `snapshot` | Keyframes and points of the current map. Keyframe ids stay stable and are never reused for a different keyframe within a map, even after culling |
| `saveMap` | Writes everything needed to reload the map into the given directory. Called after the last frame |
| `stop` | Joins all threads. `start` may be called again |

- Image memory is only valid during `process`; copy it if it is needed later.
- Never terminate the process; report errors by throwing `slam::Error`.
- Do not expose engine types outside the plugin.
- Use a compiler and standard library compatible with the SDK's: the boundary is C++, not C.

If the interface changes incompatibly, increase `kEngineApiVersion`.
