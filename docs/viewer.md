# Viewer

`slam` can show what it sees in the [Rerun](https://rerun.io) viewer: the camera image, the camera
pose, the 3D points and keyframes of the map, the marks, and on a map with a
[floor plan](floorplans.md) also the robot and its route on the plan. While driving, the velocities
are plotted.

## Install

The viewer is a build option, off by default so that robot builds stay small:

```sh
cmake -S . -B build -G Ninja -DSLAM_BUILD_VIEWER=ON
cmake --build build -j4
scripts/install_viewer.sh
```

The first build downloads the Rerun SDK and Apache Arrow and compiles Arrow, which takes several
minutes. `install_viewer.sh` puts the viewer program in `~/.local/bin`.

The viewer program **collects anonymous usage data** unless you turn that off, once:

```sh
~/.local/bin/rerun analytics disable
```

## Replay a recording

```sh
scripts/replay.sh freiburg3_long_office_household
scripts/replay.sh freiburg2_pioneer_slam --mode rgbd
```

This downloads a [TUM RGB-D](https://cvg.cit.tum.de/data/datasets/rgbd-dataset) sequence (CC BY 4.0)
into `data/`, maps it with one camera and shows it while it runs. Extra options go to `slam map`.

| Sequence | Size | What it shows |
|----------|------|---------------|
| `freiburg1_xyz` | 0.5 GB | Small movements over a desk, the quickest test |
| `freiburg1_room` | 0.8 GB | A hand-held round through an office, with fast turns |
| `freiburg3_long_office_household` | 1.5 GB | A long loop around desks |
| `freiburg2_pioneer_360` | 0.7 GB | A wheeled robot turning |
| `freiburg2_pioneer_slam` | 1.7 GB | A wheeled robot driving around a hall |

To map your own recordings, see [mapping](mapping.md#sources).

## Commands

`map`, `localize` and `navigate` take one of these; without one, nothing is shown:

| Option | Effect |
|--------|--------|
| `--view` | Opens the viewer and shows the data as it comes |
| `--view-save FILE.rrd` | Writes it to a file; open it later with `rerun FILE.rrd` |
| `--view-connect URL` | Sends it to a viewer that already runs |

To look at a saved map:

```sh
build/bin/slam show --map maps/home
```

In the viewer, drag in the 3D view to turn it, scroll to zoom, and use the timeline at the bottom to
pause and step back through a run. Select `time` as the timeline if another one is shown.

## Watch a robot from your PC

Build the robot's `slam` with the viewer option; the viewer program is only needed on the PC. Start
`rerun` on the PC, then log in to the robot with a tunnel back to it:

```sh
ssh -R 9876:127.0.0.1:9876 user@robot
build/bin/slam localize --map maps/home --camera 0 --no-preview \
  --view-connect rerun+http://127.0.0.1:9876/proxy
```

The viewer only accepts connections from its own computer, and the tunnel keeps it that way. This
has not been tried on a real robot.

## What to expect

ORB-SLAM3 gives a different map on every run, above all with one camera. In our runs on a desktop PC
(keyframe position error after alignment, one camera unless noted):

| Sequence | Error |
|----------|-------|
| `freiburg3_long_office_household` | about 1 cm (one run) |
| `freiburg1_room` | 9 cm (one run), tracking was lost several times |
| `freiburg2_pioneer_slam` | 5 cm to 1.2 m over many runs, tracking was lost in all of them |
| `freiburg2_pioneer_slam --mode rgbd` | 7 cm (one run) |

The error is that of the largest connected map only, so also look at how much was tracked. With the
machine otherwise idle, showing the viewer made no measurable difference. With a heavily loaded
machine, it lost tracking somewhat more often.

## Limits

- The map on screen is updated twice per second. If tracking is lost and ORB-SLAM3 starts a new map,
  only the new one is shown until the two are joined.
- Images are sent as JPEG, without lens distortion.
- A saved file grows by a few megabytes for every 100 frames.
- If no viewer answers at `--view-connect`, the command runs on and prints an error.
