# Platforms

| Platform | Ubuntu | How it is checked |
|----------|--------|-------------------|
| Desktop x86_64 | 26.04 | Developed here; CI builds it in a container |
| Desktop x86_64 | 22.04, 24.04 | CI |
| Jetson Orin, JetPack 6.x | 22.04 arm64 | CI on a generic arm64 server, **not on a Jetson** |
| Jetson Orin, JetPack 7.2 | 24.04 arm64 | CI on a generic arm64 server, **not on a Jetson** |
| Qualcomm RB3 Gen 2, IQ-9075 | 24.04 arm64 | CI on a generic arm64 server, **not on a Qualcomm board** |

ORB-SLAM3 runs on the CPU only. It does not use CUDA, the Jetson GPU or the Qualcomm DSP.

Maps are portable: a map made on a PC can be copied to an arm64 robot, also if the robot runs an older
Ubuntu. This was checked with a map from Ubuntu 26.04 x86_64 on 22.04 x86_64 and on 24.04 arm64
(emulated). Both must use the same ORB vocabulary, which is the case unless you changed it.
Maps saved on Ubuntu 26.04 before the archive-version fix must first be loaded and saved again
with the fixed engine on 26.04; otherwise they cannot be loaded on Ubuntu 22.04 or 24.04.

## On the board

Follow [building](building.md). The boards have less memory than a PC, so build with `-j2` and watch
`free -h`. If the compiler is killed, use `-j1` or add swap.

Leave out the preview window on a robot without a screen: `--no-preview`.

For a build that only runs on the same type of board, CPU specific code can be enabled. It has not
been measured here whether that helps:

```sh
cmake -S . -B build -G Ninja -DORBSLAM3_ARCH_FLAGS=-mcpu=native
```

### Jetson Orin

- Check the release with `cat /etc/nv_tegra_release`: R36 is JetPack 6, R39 is JetPack 7.2.
- NVIDIA's package repository can offer its own OpenCV next to Ubuntu's. If `apt` reports conflicts
  between OpenCV packages, see which versions exist with `apt policy libopencv-dev` and install all
  OpenCV packages from one of the two sources. The build accepts OpenCV 4.4 and later 4.x versions.
- `sudo nvpmodel -q` shows the power mode. A low power mode limits the CPU and so the frame rate.

### Qualcomm

- Use the Ubuntu 24.04 image that Canonical publishes for the board. Qualcomm Linux (Yocto based)
  has not been tried.

### Cameras

`--camera N` opens a V4L2 device, which is how USB cameras appear. CSI (ribbon cable) cameras usually
need the vendor's camera stack and are **not supported by the command line program**. Use the library
and pass the images to `ISlamEngine::process`.

## Docker

```sh
docker build --build-arg UBUNTU=24.04 -t slam .
docker run --rm -v "$PWD:/work" -w /work slam slam info --map maps/home
docker run --rm -i --device /dev/video0 -v "$PWD:/work" -w /work slam \
  slam localize --map maps/home --camera 0
```

Initialize the submodule before building. To build for arm64 on a PC, install `docker-buildx` and
`qemu-user-binfmt`:

```sh
docker buildx build --platform linux/arm64 --build-arg UBUNTU=24.04 -t slam:arm64 --load .
```

The image contains the GPL-3.0 engine plugin; see the [licensing notes](../plugins/orbslam3/README.md).
