# ORB-SLAM3 engine

`ORB_SLAM3/` is a git submodule pointing to the `slam-sdk` branch of
[AntonGronholm1975/ORB_SLAM3](https://github.com/AntonGronholm1975/ORB_SLAM3). It contains upstream
ORB-SLAM3 plus community bug fixes and the changes needed to build it headless on x86_64 and arm64.
See [SLAM_SDK_CHANGES.md](https://github.com/AntonGronholm1975/ORB_SLAM3/blob/slam-sdk/SLAM_SDK_CHANGES.md)
for the list and credits.

```sh
git submodule update --init
```

## The plugin

`orbslam3_engine.cpp` adapts ORB-SLAM3 to the SDK's engine interface and is built as
`libslam_engine_orbslam3.so`. Saved maps are stored as `engine/atlas.osa` (Boost text archive, so it
does not depend on the CPU architecture) and can only be loaded with the same ORB vocabulary.
Engine options are listed in [mapping](../../docs/mapping.md#engine-options).

If mapping produced several maps that were never connected, only the largest is exported.
Pinhole RGB-D images with lens distortion are rectified together with their aligned depth images
before tracking. Fisheye RGB-D is not supported; fisheye cameras can be used in monocular modes.

## License

ORB-SLAM3 and the engine plugin are **GPL-3.0** (see `ORB_SLAM3/LICENSE`). Bundled third-party code
retains its own licenses and notice requirements; for example, Sophus is MIT-licensed and requires
retaining its copyright and permission notices. The rest of the SDK is Apache-2.0 and never links
against ORB-SLAM3; it loads the plugin at run time. If you distribute a product with this plugin, the
GPL applies. For a closed product, use another engine or obtain a commercial license and confirm it
covers the fork-specific contributions; otherwise, obtain the necessary permissions separately.

## Updating the fork

Commit changes on the `slam-sdk` branch of the fork, push them, then commit the new submodule
revision in this repository.
