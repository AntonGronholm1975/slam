# Planning and driving

> **The robot only knows the walls on the floor plan.** It does not see people, pets, furniture, closed
> doors or stairs, and will drive into them. Keep the speed low, stay next to it, and be able to cut the
> motor power by hand. This software is not certified for safety-critical use.

You need a map with a [floor plan](floorplans.md).

## Plan a route

```sh
build/bin/slam plan --map maps/home --from hall --to kitchen --robot-radius 0.15 --overlay route.png
```

Places are marks of the map, or `X,Y` in metres on the floor plan. The route is printed as JSON. In
`route.png`, walls are red and places where the robot does not fit are pink.

| Option | Default | Meaning |
|--------|---------|---------|
| `--robot-radius` | 0.15 | Metres from the turning centre to the farthest corner of the robot |
| `--comfort` | 0.25 | Extra distance to walls, kept where there is room |
| `--wall-below` | 128 | Gray level below which a pixel is a wall, 1 to 255 |

5 cm are always added because the robot does not follow a route exactly. Add the position error of your
map yourself: with errors of 10 cm, a robot of 15 cm needs
`--robot-radius 0.25`. Doors drawn closed on the plan are walls; erase them in the image. Draw furniture
that does not move as black boxes.

## Drive

```sh
build/bin/slam navigate --map maps/home --to kitchen --camera 0 --camera-forward 0.08 \
  | examples/robot/motor_bridge.py
```

`navigate` finds the robot, plans a route and prints velocities for every new position and at least 20
times per second:

```json
{"angular":0.12,"linear":0.15}
```

`linear` is in m/s forward and `angular` in rad/s counter-clockwise.
[motor_bridge.py](../examples/robot/motor_bridge.py) converts them to wheel speeds; put the code for your
motors in `set_wheels()`. Run it first with the wheels off the ground.

| Option | Default | Meaning |
|--------|---------|---------|
| `--max-speed` | 0.15 | m/s |
| `--max-turn-rate` | 0.6 | rad/s; turning fast loses tracking with one camera |
| `--lookahead` | 0.3 | Metres; larger is smoother |
| `--goal-tolerance` | 0.1 | Metres |
| `--camera-forward`, `--camera-left` | 0 | Metres from the turning centre to the camera |
| `--camera-yaw` | 0 | Degrees the camera points left of straight ahead |
| `--motor-delay` | 0.2 | Seconds at most until the wheels act on a command, see below |

The exit status is 0 on arrival, 2 if it was ended earlier and 1 after an error.

## Motor delay

Commands take a while to reach the motors. Near walls, `navigate` assumes that each command takes
effect at any time up to 0.2 s after it was sent, and drives slowly enough for the worst of that.
**Measure your robot.** If the wheels can react later than that, give the longest delay with
`--motor-delay SECONDS` (`FollowerOptions::motorDelay` in C++); longer delays are not covered. The
motor side must also keep the order: never act on an older command after a newer one.

## When it stops

| Situation | Behaviour |
|-----------|-----------|
| Position unknown, or no camera image for 0.5 s | Stops, continues when the position is known again |
| More than 0.4 m from the route, or blocked by a wall for a second | Stops, plans a new route, up to 10 in total |
| Closer to a wall than the robot radius when planning | Stops and ends with an error; move the robot away |
| Arrived, `stop`, Ctrl-C, or an error | Stops and ends |

The robot does not search for its position: if it stays lost, move it to a place the map knows. Starting
where it is lost also means it waits there.

If the program is killed or the computer crashes, **no stop command can be sent**. The motor side must
therefore stop by itself when commands cease, as `motor_bridge.py` does. Put this watchdog in the motor
controller if you can, so that it also works when the computer hangs.

## In C++

Implement `IRobotDrive` and give a `DriveLoop` the route and the positions:

```cpp
#include <slam/nav/follower.hpp>

class MyRobot : public slam::IRobotDrive {
    void drive(const slam::VelocityCommand& command) override { /* set motor speeds */ }
    void stop() override { /* stop the motors */ }
};

const auto aligned = slam::AlignedPlan::load("maps/home").value();
const auto grid = std::make_shared<const slam::OccupancyGrid>(slam::OccupancyGrid::fromPlan(aligned.plan));
const slam::PlannerOptions options;  // the size of the robot

MyRobot robot;
slam::DriveLoop loop(robot, {});
loop.follow(slam::planRoute(*grid, start, goal, options), {grid, options.robotRadius});
// For every camera frame. Take the time before the slow processing, so that old positions are noticed:
const auto received = slam::DriveLoop::now();
const auto result = engine->process(frame);
std::optional<slam::Pose2d> pose;
if (result.pose) pose = slam::robotFromCamera(aligned.alignment.toWorld(*result.pose), mount);
loop.setPose(pose, received);
```

`DriveLoop` has its own thread, so it also stops the robot when the camera or the SLAM engine hangs. Link
with `slam::nav`.

## What has been tested

- Simulated robots with noisy positions reach the goal and keep their distance to walls.
- With a recording of a real robot: planning, commands, new routes, arrival and every way of stopping.
- **No real robot has been driven yet.**
