# moveit-bamboo-grasp

Planning a robot's bamboo grasp with ROS 2, MoveIt 2 and the MoveIt Task
Constructor (MTC): a staged pick-and-place, a wider grasp search, allowed hand
contact, a task-level reachability map, and a trajectory executor that checks
whether the arm actually arrived.

Project write-up: **[Planning a Panda Robot's Bamboo Grasp with MoveIt 2](TODO-WEBSITE-URL/posts/post_12/)**
<!-- TODO: replace TODO-WEBSITE-URL once the portfolio site is live. -->

This is a trimmed, runnable version of the grasping work for the panda robot.
Everything runs in simulation on a **simplified robot model**. Like the
original work, it is a planning result, not a hardware success rate.

## What the code shows

| Idea from the post | Where |
| --- | --- |
| A plan is not a movement: smooth the plan, apply speed limits, stream commands, then check the arm **arrived** or report a **timeout** | [`grasp_core/src/trajectory_player.cpp`](grasp_core/src/trajectory_player.cpp), [`grasp_core/src/arrival_monitor.cpp`](grasp_core/src/arrival_monitor.cpp), [`bamboo_grasp/src/trajectory_executor_node.cpp`](bamboo_grasp/src/trajectory_executor_node.cpp) |
| Staged pick-and-place with MTC, so a failure names its stage | [`bamboo_grasp/src/bamboo_task.cpp`](bamboo_grasp/src/bamboo_task.cpp) |
| Wider grasp search: 32 grasp angles around the bamboo, up to 32 IK solutions each, near-duplicates removed, plus a flipped-palm alternative | `grasp_ik()` and the `grasp candidates` stage in `bamboo_task.cpp` |
| Contact the planner should allow: the gripper and last arm links may touch the bamboo; once picked, the bamboo is attached to the robot | `allow hand contact` and `attach bamboo` stages |
| Planning with the whole upper body: both arms and hands, torso, head | [`panda_upper_body_description/urdf/panda_upper_body.xacro`](panda_upper_body_description/urdf/panda_upper_body.xacro), [`panda_upper_body_moveit_config/`](panda_upper_body_moveit_config/) |
| Task-level reachability map: the full pick-and-place at every point of a 5 cm grid | [`bamboo_grasp/src/reachability_node.cpp`](bamboo_grasp/src/reachability_node.cpp), [`grasp_core/src/reachability_grid.cpp`](grasp_core/src/reachability_grid.cpp), [`bamboo_grasp/scripts/plot_reachability.py`](bamboo_grasp/scripts/plot_reachability.py) |
| MoveIt setup: planning groups, KDL IK, OMPL RRTConnect, named poses, joint speed **and acceleration** limits, controller action names | [`panda_upper_body_moveit_config/config/`](panda_upper_body_moveit_config/config/) |

### The pick-and-place stages

1. **object pose received**: a fixed start scene with the bamboo standing upright
2. **move to pick**: free-space motion (OMPL RRTConnect)
3. **pick bamboo**: allow hand contact → approach along the hand's axis →
   grasp candidates (normal palm | flipped palm) → close hand → attach bamboo
4. **lift**: straight up
5. **move to place**: free-space motion carrying the bamboo
6. **place bamboo**: place pose IK → open hand
7. **release bamboo**: detach → retreat → forbid contact again

When planning fails, the reachability test records the first stage that
failed, and RViz's *Motion Planning Tasks* panel shows every stage's failures.

## Repository layout

```
grasp_core/                      Plain C++17, no ROS. Builds and tests anywhere.
  trajectory_player              Hermite smoothing, time scaling, speed-limited steps, blending
  arrival_monitor                reached / timed out, with the remaining joint error
  fake_arm                       first-order-lag arm; a joint can be "stuck"
  reachability_grid              grid, run the planner per cell, success box, CSV
panda_upper_body_description/    Simplified URDF (boxes and cylinders)
panda_upper_body_moveit_config/  SRDF, kinematics, limits, controllers, RViz demo launch
bamboo_grasp/                    ROS 2 nodes: MTC pick-and-place, reachability, executor, fake arm
docker/Dockerfile                ROS 2 Jazzy + MoveIt 2 + MTC image with this repo built
```

## Quick start: the core, on any machine

Needs CMake 3.16+ and a C++17 compiler (macOS or Linux). GoogleTest is
downloaded at configure time.

```sh
cmake -S grasp_core -B build
cmake --build build --parallel
ctest --test-dir build --output-on-failure
./build/fake_arm_demo
```

`fake_arm_demo` plays a too-fast move on the fake arm (so it gets stretched to
respect the speed limit), waits for arrival, then repeats with one joint stuck:

```
== normal move
time scale 1.60, scaled duration 0.83 s
reached after 0.92 s, max joint error 0.047 rad
== joint 3 stuck
time scale 1.60, scaled duration 0.83 s
timed out after 1.84 s, max joint error 1.200 rad
```

## The MoveIt part: ROS 2 Jazzy on Linux

The ROS 2 packages need **Ubuntu 24.04 with ROS 2 Jazzy**, MoveIt 2 and the
MoveIt Task Constructor (`ros-jazzy-moveit-task-constructor-core`). macOS is
not supported for this part; use Docker or a Linux machine.

### Build in a ROS 2 workspace

```sh
mkdir -p ~/bamboo_ws/src && cd ~/bamboo_ws/src
git clone https://github.com/andresgaona7/moveit-bamboo-grasp.git
cd ~/bamboo_ws
rosdep install --from-paths src --ignore-src -y
colcon build
source install/setup.bash
```

### Or build the Docker image

```sh
docker build -f docker/Dockerfile -t moveit-bamboo-grasp .
docker run --rm -it moveit-bamboo-grasp \
  ros2 launch bamboo_grasp reachability.launch.py step:=0.10 exit_when_done:=true
```

For RViz from Docker on Linux, allow X access and pass the display:
`xhost +local:docker` then add `-e DISPLAY=$DISPLAY -v /tmp/.X11-unix:/tmp/.X11-unix`
to `docker run`.

### Run

```sh
# 1. MoveIt, mock controllers ("fake controllers") and RViz
ros2 launch panda_upper_body_moveit_config demo.launch.py

# 2. In a second terminal: plan the pick-and-place and execute it on the mock controllers
ros2 launch bamboo_grasp pick_place.launch.py bamboo_x:=0.28 bamboo_y:=-0.15 bamboo_z:=0.25

# 3. The reachability map (watch it fill in RViz under "Reachability map")
ros2 launch bamboo_grasp reachability.launch.py output_csv:=$PWD/reachability.csv
python3 src/moveit-bamboo-grasp/bamboo_grasp/scripts/plot_reachability.py reachability.csv -o map.png
```

The reachability node plans in-process (it does not need `move_group`), so it
also runs headless; CI runs it on a 10 cm grid. The full 5 cm grid has 495
points and each one runs the whole task with up to 2 × 32 × 32 grasp/IK
candidates, so expect it to take a while: that cost is the trade-off the post
describes.

### The executor on a fake arm

```sh
ros2 launch bamboo_grasp executor_demo.launch.py                      # arrives
ros2 launch bamboo_grasp executor_demo.launch.py stuck_joint:=RF_J3   # times out
# in another terminal
ros2 topic echo /trajectory_executor/status
ros2 run bamboo_grasp send_test_trajectory.py
```

The executor listens on `/joint_trajectory`, streams `/joint_commands`, reads
`/joint_states` and reports `reached`, `timeout` or `rejected: …` on
`/trajectory_executor/status`.

## Tests

- `grasp_core` (GoogleTest, 23 tests): trajectory validation, Hermite sampling,
  time scaling, speed clamping, blending a new plan from the last command,
  arrival and timeout (including the executor closed-loop on the fake arm with
  a stuck joint), the post's 495-point grid, the success box, and CSV output.
- CI (GitHub Actions): the core on Ubuntu and macOS; the full ROS 2 Jazzy
  workspace build in the `ros:jazzy` container, `check_urdf` on the model, and
  a headless reachability run on a 10 cm grid (the CSV is uploaded as a build
  artifact).

## What was changed from the original, and why

- **Robot model.** The real CAD, meshes and URDF were made by the mechanical
  team and are not published. `panda_upper_body_description` is a new
  box-and-cylinder model with the same joint names and structure (two 6-joint
  arms with a flange and a one-finger gripper, a 3-joint head, the torso);
  link lengths, shapes and limits are approximate, and the legs are left out.
  The reachability map it produces **will not match** the post's numbers
  (successes around x = 0.20–0.35 m, y = −0.30–0.15 m, z = 0.15–0.40 m on the
  real model).
- **Pick-and-place pipeline, grasp search and reachability test.** These are
  new implementations of the approach described in the post, written for
  this repo; the original code for them was not among the files available. The trajectory executor's
  smoothing, time scaling, blending and speed limit, and the arrival/timeout
  check, come from the original code, moved into the ROS-free `grasp_core`
  library so they can be unit-tested.
- **Hardware.** The robot's own low-level control system is replaced by
  `fake_arm_node` (and `ros2_control` mock hardware for MoveIt).
- **Collision setup.** The SRDF's disabled collision pairs were written by
  hand for the simplified model (adjacent links and a few pairs that cannot
  meet), not generated by the MoveIt Setup Assistant.

## License

MIT, see [LICENSE](LICENSE).
