# Design

This document describes the intended design. Sections are updated as each phase lands.

## Goals

1. Build a map from a camera, optionally with an IMU or depth sensor.
2. Localize in an existing map, including maps created earlier or on another computer.
3. Use floor plans to give the map real-world scale and to plan routes.
4. Plan a route from A to B and produce velocity commands for a robot.
5. Allow the SLAM engine (ORB-SLAM3 first) to be replaced without changing application code.
6. Build on desktop Ubuntu and on arm64 robot computers (Jetson Orin, Qualcomm).

Not in the first version: live obstacle avoidance from depth, ROS 2, Python bindings, multi-robot mapping,
cloud map storage.

## Layers

```
 sensors: camera | video | recorded session | dataset
        |
 slam::core     neutral types, ISlamEngine, plugin loader
        |             ^
        |             +-- plugins: orbslam3 (GPL) | fake (tests) | future engines
 slam::map      map bundle, floor plan, alignment
        |
 slam::nav      occupancy grid, planner, path follower, IRobotDrive
        |
 tools: command line program, optional viewer
```

Dependencies only point upwards in this picture. `slam::core`, `slam::map` and `slam::nav` depend on
Eigen and nlohmann/json only. OpenCV is used by the tools and engine plugins, never by public headers.

## The engine boundary

An engine is a shared library that exports one C symbol returning a descriptor: API version, name and
create/destroy functions. The application loads it at run time.

- The SDK never links against an engine.
- Public headers contain no engine types.
- Engines report which sensor modes they support.
- The API version is checked at load time. Engine and SDK must be built with the same C++ toolchain.

To add an engine, implement `ISlamEngine` and export the descriptor.

## Coordinate frames

| Frame  | Definition |
|--------|------------|
| camera | OpenCV convention: x right, y down, z forward |
| map    | Defined by the engine, usually the first camera pose. Monocular maps have arbitrary scale |
| world  | Floor plan frame in metres: x right, y up, origin at the bottom-left corner of the image |

A pose is `T_map_camera`: it maps points from the camera frame into the map frame.

## Map bundle

A map is a directory:

```
my-map/
  manifest.json    format version, engine, sensor mode, camera, scale, marks
  keyframes.json   engine-neutral keyframe poses
  points.ply       engine-neutral sparse points
  engine/          opaque files owned by the engine
  floorplan/       floor plan image, its resolution and alignment, if one is attached
```

Everything outside `engine/` is readable by any engine or tool. The files in `engine/` are only usable by
the engine that wrote them, so **replacing the engine means re-mapping**. To make that cheap, mapping
sessions can be recorded (images and timestamps) and replayed into another engine.

## Scale and alignment

One camera cannot measure distance. The scale, rotation and position of a map are found by aligning it
with a floor plan:

1. While mapping, the operator *marks* places that can be identified on the floor plan.
2. The ground plane is estimated from the keyframes. The camera is assumed to be mounted level, so the
   average camera "down" axis gives the direction of gravity. A wide-spread trajectory refines it.
3. A 2D similarity transform is fitted from the projected marks to the floor plan points. Two marks are
   the minimum; three or more reveal mistakes through the residual error.

The marks' positions on the plan are stored, so the alignment is computed again when a map is extended.
See [floor plans](floorplans.md) for use and measured accuracy.

## Routing and driving

The floor plan becomes an occupancy grid. Obstacles are inflated by the robot radius, A* finds a path
with a preference for clearance, and the path is shortened where there is line of sight.

A pure-pursuit follower turns the path and the current pose into linear and angular velocity. It prefers
driving arcs, since pure rotation is hard for monocular tracking, and turns on the spot only when facing
another way.

The robot is connected by implementing `IRobotDrive`. Commands are sent from a separate thread, so the
robot also stops when the camera or the engine hangs. See [planning and driving](navigation.md).

## Viewer

The viewer is optional and engine independent: it only sees the neutral types of the SDK. It is part of
the `slam` tool, built with `SLAM_BUILD_VIEWER`, and uses [Rerun](https://rerun.io) (MIT or Apache-2.0),
which can also receive data from another computer. See [the viewer](viewer.md).

## Safety

This software is **not certified for safety-critical use**.

- With one camera and a floor plan there is **no obstacle avoidance**: furniture, people and stairs that
  are not on the floor plan are invisible.
- The follower stops when tracking is lost, the pose is old, the robot is far from the path, or a stop is
  requested. Speed and turn rate are limited.
- A robot needs its own independent stop: a watchdog that stops the motors when commands cease, bumpers
  or cliff sensors, and a physical switch.

For uses such as fire prevention, further work is required: redundant sensing, thermal sensors, depth
based obstacle avoidance, testing in smoke and darkness (visual SLAM degrades badly in both), and the
relevant certification.

## Licensing

The SDK is Apache-2.0. ORB-SLAM3 is GPL-3.0, so its plugin is also GPL-3.0. Distributing a product that
includes and loads that plugin means complying with the GPL for the combined work. Commercial products
can use the plugin if they comply with the GPL; otherwise, they need a different engine or a separate
license from the ORB-SLAM3 authors. This is not legal advice.

## Roadmap

1. Foundation
2. Core API, plugin loader, map bundle
3. ORB-SLAM3 port
4. ORB-SLAM3 plugin and command line tools
5. Platform builds
6. Floor plans and map import
7. Planning and driving
8. Viewer

Later: depth obstacle layer, IMU on the robot, a second engine, Python bindings, ROS 2.
