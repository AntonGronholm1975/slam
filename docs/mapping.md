# Mapping and localization

First [calibrate the camera](calibration.md).

## Make a map

```sh
build/bin/slam map --calib camera.json --camera 0 --out maps/home
```

Type `mark kitchen` and Enter to remember the current place (or press `m` in the preview), and
`stop` (or `q`, or Ctrl-C) to save. `--mark-at 12.5:dock` adds a mark on the first tracked frame
at or after that time; a warning reports how late it was placed if tracking was unavailable then.
The output path must not already exist, so a failed run cannot destroy an existing map.

Tips for one camera:

- Start by moving **sideways**, a few tens of centimetres, looking at a textured scene. Turning on
  the spot gives no depth, so mapping cannot start.
- Move slowly and turn gently, while driving forward in an arc rather than rotating in place.
- Blank walls, darkness, glare and motion blur lose tracking.
- Return to the starting point at the end, so accumulated drift can be corrected.

A map from one camera has **no real-world scale**: its distances are not metres. RGB-D maps are
metric.

## Extend a map

```sh
build/bin/slam map --load maps/home --camera 0 --out maps/home-2
```

Start in, or drive through, a place the old map knows. The two parts are then joined. If they never
connect, nothing is saved. The old map is never changed, and its mark names are reserved when
adding marks to the extended map. If `--mode` is specified, it must match the loaded map's sensor
mode.

## Localize

```sh
build/bin/slam localize --map maps/home --camera 0
```

Each frame gives one JSON line on standard output (log messages go to standard error):

```json
{"state":"tracking","time_ns":123,"position":[0.1,0.0,0.3],"orientation_xyzw":[0,0,0,1]}
```

`state` is `initializing`, `tracking` or `lost`; the pose is only present while the camera is
located. The exit status is 2 if it never was.

On a map with a [floor plan](floorplans.md), each line also has the position on the plan in metres.

## Inspect

```sh
build/bin/slam info --map maps/home
```

`points.ply` in the map directory opens in MeshLab or CloudCompare.

## Sources

| Option | Input |
|--------|-------|
| `--camera N` | `/dev/videoN` |
| `--video FILE` | Video file |
| `--dataset DIR` | Recording: `rgb.txt` (`timestamp filename`), optionally `depth.txt` |

Recorded input is played at its original pace; `--fast` removes the pause. Record once and replay
to repeat experiments or to re-map with another engine:

```sh
build/bin/slam record --camera 0 --out recordings/home
build/bin/slam map --calib camera.json --dataset recordings/home --out maps/home
```

RGB-D (`--mode rgbd`) currently works from datasets only. `--depth-factor` is the number of depth
units per metre (1000 by default, 5000 for TUM). IMU modes are available in the library API but
not in the command line program, and have not been verified.

## Engine options

Given as `--option key=value`:

| Key | Default | Meaning |
|-----|---------|---------|
| `features` | 1250 | ORB features per image; fewer is faster, more is more robust |
| `fast_threshold`, `min_fast_threshold` | 20, 7 | Corner detector thresholds; lower for low contrast |
| `depth_threshold` | 40 | RGB-D: depth range treated as close, in baselines |
| `baseline` | 0.08 | RGB-D: virtual stereo baseline in metres |
| `vocabulary` | installed file | Path of the ORB vocabulary |

## Check accuracy

With the [TUM RGB-D benchmark](https://cvg.cit.tum.de/data/datasets/rgbd-dataset) (CC BY 4.0):

```sh
scripts/download_dataset.sh freiburg1_xyz data      # about 430 MB
build/bin/slam map --calib examples/calibration/tum_freiburg1.json \
  --dataset data/rgbd_dataset_freiburg1_xyz --out maps/tum --no-preview
scripts/evaluate_ate.py maps/tum data/rgbd_dataset_freiburg1_xyz/groundtruth.txt   # needs numpy
```

Measured on a desktop PC (keyframe position error after alignment): about 1 cm RMSE in both mono
and RGB-D mode. This is a small, easy scene; expect more error in large rooms.
