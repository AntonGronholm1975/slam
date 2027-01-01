# Camera calibration

SLAM needs to know the focal length, image centre and lens distortion of the camera. Calibrate each
camera once, at the resolution used for mapping.

1. Print a chessboard pattern and glue it to something flat. Count the **inner** corners: a board
   of 10 by 7 squares is `9x6`. Measure the side of one square.
2. Run:

   ```sh
   build/bin/slam calibrate --out camera.json --camera 0 --board 9x6 --square 0.025
   ```

3. Show the board from different angles and distances, including near the image edges and corners.
   A view is taken automatically when it differs enough from the earlier ones. Press `q` to finish
   early; at least 8 views are needed and 30 are collected by default (`--views`).

A reprojection error below about 0.5 px is good. Above 1 px, repeat it.

Other options: `--width`, `--height`, `--fps`, `--fisheye` (for very wide lenses), and `--video` or
`--dataset` instead of `--camera`.

Turn off autofocus if the camera has it, or the calibration stops being valid:

```sh
v4l2-ctl -d /dev/video0 --set-ctrl=focus_automatic_continuous=0
```

## File format

```json
{
  "model": "pinhole",
  "width": 640, "height": 480, "fps": 30,
  "fx": 600.0, "fy": 600.0, "cx": 320.0, "cy": 240.0,
  "distortion": [0.0, 0.0, 0.0, 0.0, 0.0]
}
```

`pinhole` takes 0, 4 or 5 distortion values (OpenCV order `k1 k2 p1 p2 k3`); `fisheye` takes 4.
