# Floor plans

A map from one camera has no real-world scale. Attaching a floor plan gives it metres, and gives
positions that mean something: *x* metres right and *y* metres up from the bottom-left corner of the
plan.

## What you need

- An image of the floor plan (PNG, JPEG, PGM, ...), not mirrored, with dark walls on a bright
  background. Crop away text and legends.
- Its scale: metres per pixel, or one distance that you know, such as the length of a wall.
- A map with at least two **marks** at places you can point out on the plan. Use three or more, far
  apart: two always fit exactly, so they cannot reveal a mistake.

## Steps

1. Map as described in [mapping](mapping.md), typing `mark kitchen-door` and so on when the **camera**
   is exactly above a spot you can find on the plan. Marks a few centimetres off move the whole map by
   about as much.
2. Find the same spots in the image. Most image editors, such as GIMP, show the pixel under the mouse.
   Pixels count from the top-left corner.
3. Align:

   ```sh
   build/bin/slam align --map maps/home --plan plan.png --measure 120,80,920,80,6.4 \
     --point kitchen-door=310,442 --point sofa=705,160 --point hall=150,120 \
     --overlay check.png
   ```

   `--measure X1,Y1,X2,Y2,METRES` is a known distance between two pixels. Use
   `--resolution METRES_PER_PIXEL` instead if you know that.

4. Read the reported error of each mark and **look at `check.png`**. It shows the driven route in blue,
   the marks in red and the given points as green circles. The route must not cross walls.

Running `align` again replaces the plan. `slam localize` now adds a `world` entry to each line, with the
heading in radians counter-clockwise from the plan's x axis:

```json
{"world":{"x":4.28,"y":1.72,"heading":1.57}, "...": "..."}
```

It is the position of the camera, not of the robot's centre.

Extending a map with `map --load` keeps the floor plan and recomputes the alignment.

## Conditions

The direction of the floor is found from the camera. This works if the camera is mounted level, or if the
robot drove on a flat floor along a route that is not one straight line. In the second case the camera
may be tilted by up to about 30 degrees.

If the errors are large, check in this order: swapped marks, the scale, a mirrored image, and whether
the map itself is distorted (drive a closed loop and return to the start).

RGB-D maps are metric already, so their scale is kept and only position and rotation are fitted.

## Accuracy

Measured with the recording of a real wheeled robot (TUM `freiburg2_pioneer_360`, about 4 x 4 m, three
marks), replayed against the map made from the same recording. ORB-SLAM3 gives a **different map each
time**, so this was repeated:

| Mode | Runs | Typical position error of a run (median) | Failed |
|------|------|------------------------------------------|--------|
| one camera | 15 | 3 to 38 cm, below 10 cm in 6 runs | 1: a mark was in a part that was never connected |
| RGB-D | 7 | 3 to 6 cm | 0 |

Single positions were up to 0.9 m off in the worst runs. The robot turns quickly in this recording, which
is hard for one camera; slow driving should do better. Marks were placed without human error.

**Use the mark errors to judge a map.** In these runs they were about as large as the real position
errors. If they are above 10 to 20 cm with carefully placed marks, map again and keep the better map.

# Moving maps between computers

```sh
build/bin/slam export --map maps/home --out home.tar.gz      # on the PC
scp home.tar.gz robot:
build/bin/slam import --in home.tar.gz --out maps/home       # on the robot
```

`import` checks the map before putting it in place, and never overwrites one. Only import maps from
people you trust: the engine's own files are read by ORB-SLAM3, which was not written to withstand
manipulated files.

Export destinations must be outside the map directory.

Import, export, and replacing a floor plan require filesystem support for atomic rename operations;
they fail without modifying the destination if that support is unavailable.

The robot must use the same camera model. If it is another unit, calibrate it and pass its file with
`localize --calib camera.json`.
