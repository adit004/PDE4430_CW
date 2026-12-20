# PDE4430 Mobile Robotics: a pushing robot for the loading bay
PDE4430 Mobile Robotics coursework, 2026–27. ROS 2 Jazzy, Gazebo Harmonic, Ubuntu 24.04.

`bot` is a small differential-drive robot that delivers the three objects of the
`assessment_bay` world (a 0.6 m sphere, a 0.2 m sphere and a 0.4 m tall cylinder) through the
1.0 m bay opening. It moves objects only by contact: a fixed V pusher at the front and a folding
claw (an arm and a hook on each side) that boxes the object in while the robot drives.

It can be driven by hand with a keyboard teleop, or it can do the whole task on its own: it
localises itself on a saved map, finds and names the objects with its LiDAR and camera, and
delivers them one by one, using only its own sensors.

At spawn the claw is folded and the whole robot is **0.42 m × 0.43 m**, inside the 0.5 m × 0.5 m limit.

**Video (5 minutes, presentation and demonstration):** https://youtu.be/jOrOjRyjVC8

**Full runtime video without editing** : https://drive.google.com/file/d/1YvINPXmHESBDixLacXRsU1S3cwZuMjpT/view?usp=sharing

![The bot's claw modes, top view](docs/claw_modes.png)

---

## Contents

1. [Project status](#1-project-status)
2. [Build](#2-build)
3. [Run](#3-run)
4. [Approach: robot design](#4-approach-robot-design)
5. [How to deliver each object](#5-how-to-deliver-each-object)
6. [Approach: autonomy](#6-approach-autonomy)
7. [Architecture: nodes, topics and messages](#7-architecture-nodes-topics-and-messages)
8. [Third-party nodes and why they are used](#8-third-party-nodes-and-why-they-are-used)
9. [Testing and results](#9-testing-and-results)
10. [Design history](#10-design-history)
11. [Assessment rules: how they are met](#11-assessment-rules-how-they-are-met)
12. [Known limitations](#12-known-limitations)
13. [Next steps](#13-next-steps)
14. [Repository layout](#14-repository-layout)
15. [Credits](#15-credits)

---

## 1. Project status

| Part                                                                     | State |
| ------------------------------------------------------------------------ | ----- |
| Robot model (URDF/xacro) with V pusher and 4-joint claw                  | Done  |
| Spawn in the `assessment_bay` world on the start pad                     | Done  |
| `ros2_control`: diff drive for the wheels, position control for the claw | Done  |
| Keyboard teleop with 5 claw modes                                        | Done  |
| Delivery of all three objects by teleop                                  | Done (see [Testing](#9-testing-and-results)) |
| LiDAR and camera in Gazebo, bridged to ROS, shown in RViz                | Done  |
| SLAM map of the empty arena (`slam_toolbox`)                             | Done (`bot_navigation/maps/arena`) |
| Localisation on the map (AMCL) and navigation to goals (Nav2)            | Done  |
| Object detection: LiDAR finds, camera names (no ground truth)            | Done  |
| Autonomous delivery of all three objects (`mission` node)                | Done, with the limitations in [section 12](#12-known-limitations) |

Each part was built on its own git branch (`redesign-v2`, `sensors-slam`, `navigation`,
`autonomy`) and merged into `main` once it worked.

---

## 2. Build

Needs Ubuntu 24.04, ROS 2 Jazzy and Gazebo Harmonic. The robot packages and the supplied
`assessment_bay` world package go in the same workspace (`~/ros2/ros2_ws/src`).

### Step 1: system packages

```bash
sudo apt update
sudo apt install ros-jazzy-desktop ros-jazzy-ros-gz ros-jazzy-xacro \
  ros-jazzy-gz-ros2-control ros-jazzy-ros2-controllers ros-jazzy-joint-state-publisher-gui \
  ros-jazzy-slam-toolbox ros-jazzy-navigation2 ros-jazzy-cv-bridge \
  python3-opencv python3-numpy git
```

`ros-jazzy-ros-gz` also installs Gazebo Harmonic, which the world needs.

### Step 2: the assessment_bay world (supplied with the coursework)

```bash
mkdir -p ~/ros2/ros2_ws/src
cd ~/ros2/ros2_ws/src
git clone https://github.com/sameerkishore/ros2_assessment_world.git
```

The folder is `ros2_assessment_world`, but the ROS package inside it is called
`assessment_bay`; launch commands use that name. The world is used exactly as supplied:
nothing in this folder is changed (rule 5).

### Step 3: the robot packages (this repository)

```bash
cd ~/ros2/ros2_ws/src
git clone https://github.com/adit004/PDE4430_CW.git pde4430_bot
```

`src/` should now hold two folders: `ros2_assessment_world` and `pde4430_bot`.

### Step 4: build

```bash
cd ~/ros2/ros2_ws
source /opt/ros/jazzy/setup.bash
colcon build
source install/setup.bash
```

Every new terminal needs `source ~/ros2/ros2_ws/install/setup.bash` first.

### Step 5: check the install

```bash
ros2 pkg list | grep -E "^(assessment_bay|bot_)"
```

This should list `assessment_bay`, `bot_autonomy`, `bot_control`, `bot_description`,
`bot_gazebo`, `bot_navigation` and `bot_teleop`. To check the world on its own (no robot):

```bash
ros2 launch assessment_bay assessment_bay.launch.py
```

Gazebo opens the arena and spawns the three objects after about 5 seconds. The default
renderer (`ogre`) works in virtual machines; on native Ubuntu `render_engine:=ogre2` gives
nicer graphics. Close it (Ctrl+C) before running the robot: `sim.launch.py` starts the world
itself.

---

## 3. Run

### Autonomous delivery (the whole task, three terminals)

```bash
ros2 launch bot_gazebo sim.launch.py                       # 1: world, robot, controllers, sensors
ros2 launch bot_navigation navigation.launch.py rviz:=false  # 2: map, AMCL, Nav2
ros2 launch bot_autonomy autonomy.launch.py                # 3: object detector + mission, RViz
```

Start each one when the one before it has finished starting (Gazebo shows the robot; terminal 2
prints that the lifecycle nodes are active). The mission then runs on its own: it scouts for the
objects, delivers the small sphere, the cylinder and the large sphere, drives back to the start,
prints the total runtime and exits.

What to watch:

| Where | What it shows |
|---|---|
| RViz (from terminal 3) | map, robot, LiDAR scan, the objects found (coloured markers), the planned routes, the camera view with the colour blobs boxed |
| `ros2 topic echo /mission/state` | the mission's current step, e.g. `TRAVEL cylinder claw open: ...` |
| `ros2 topic echo /mission/checklist` | which objects are delivered |
| terminal 3 | every step with its reason, and `total runtime: X min Y s` at the end |

Other object layouts: start terminal 1 with `layout:=random seed:=372` (any seed). Do not run the
keyboard teleop at the same time as the mission: both drive the robot.

### Simulation only (world + robot + controllers + sensors)

```bash
ros2 launch bot_gazebo sim.launch.py
```

This starts the world exactly as supplied, spawns the bot on the start pad at (0, −2.6) facing
the bay, starts the controllers and bridges the LiDAR and camera. The claw is folded as soon as
its controller is active.

Launch options:

| Option | Default | Use |
|---|---|---|
| `spawn_objects` | `true` | `false` = empty arena, for building a SLAM map |
| `layout` | `fixed` | `random` places the objects somewhere new |
| `seed` | `-1` | repeat a random layout, e.g. `seed:=42` |
| `render_engine` | `ogre` | `ogre2` on native Ubuntu (nicer graphics) |
| `headless` | `false` | `true` = no Gazebo window |
| `rviz` | `false` | `true` = also open RViz with the model, LiDAR scan and camera image |

### Keyboard teleop (in a second terminal)

```bash
ros2 run bot_teleop teleop_keyboard --ros-args -p use_sim_time:=true
```

| Key | Action |
|---|---|
| `w` / `s` | forward / backward (hold the key to move, let go to stop) |
| `a` / `d` | turn left / right on the spot |
| `q` / `e` | forward while turning left / right |
| `space` or `x` | stop |
| `1` | claw FOLDED |
| `2` / `3` | OPEN SMALL / HOLD SMALL (small sphere, cylinder) |
| `4` / `5` | OPEN LARGE / HOLD LARGE (large sphere) |
| `f` | fine mode on/off (30 % speed, for lining up) |
| `+` / `-` | faster / slower in 10 % steps |
| `Ctrl+C` | quit (the robot is stopped first) |

Arrow keys are deliberately ignored, so a stray key press never moves the robot.
The status line shows the commanded speed, the claw mode and the **measured** arm and hook
angles from `/joint_states`, so you can see when the claw has actually reached a mode.

Teleop parameters (set with `-p name:=value`): `linear_speed` (0.25 m/s), `angular_speed`
(0.8 rad/s), `max_linear_speed` (0.5), `max_angular_speed` (1.5), `fine_factor` (0.3),
`rate` (20 Hz), `hold_to_move` (true), and one parameter per claw mode, e.g.
`-p hold_large:="[2.76, 3.14]"` (arm angle, hook angle in radians).

### Building the map (already done once; only needed if the world changes)

```bash
ros2 launch bot_gazebo sim.launch.py spawn_objects:=false   # empty arena
ros2 launch bot_navigation slam.launch.py
ros2 run bot_teleop teleop_keyboard --ros-args -p use_sim_time:=true
# drive round the whole arena, then save:
ros2 run nav2_map_server map_saver_cli -f ~/ros2/ros2_ws/src/pde4430_bot/bot_navigation/maps/arena
```

The map is made **without the objects**, so they are not baked in as walls: anything the LiDAR
sees that is not on the map is a candidate object.

### Localisation or navigation on their own

```bash
ros2 launch bot_navigation localization.launch.py   # AMCL only: drive with the teleop, the scan stays on the walls
ros2 launch bot_navigation navigation.launch.py     # AMCL + Nav2: click "2D Goal Pose" in RViz
ros2 launch bot_autonomy detector.launch.py         # object detector only (with navigation running)
```

### Robot model only (RViz, no Gazebo)

```bash
ros2 launch bot_description display.launch.py
```

Use the joint sliders to move the arms and hooks and check the claw poses.

### Checking results (testing only)

```bash
ros2 launch assessment_bay bay_checker.launch.py      # reports which objects are in the bay
ros2 topic echo /assessment/bay_status
ros2 launch assessment_bay spawn_objects.launch.py    # put the objects back
```

`bay_checker` uses ground-truth poses. It is only used to measure results, never by the robot.

---

## 4. Approach: robot design

### What the design has to handle

| Requirement | Why it matters |
|---|---|
| Fit 0.5 m × 0.5 m at spawn | Rule 3 |
| Move a **0.6 m sphere**, wider than the robot | A gripper cannot close around it without opening out after spawn |
| Move a **0.2 m sphere** and a **0.2 m wide, 0.4 m tall cylinder** | The design must work for more than one shape and size |
| Push the cylinder **below 0.20 m** (its centre of mass) | Pushed higher, it tips over |
| Spheres roll freely | Pushed by a flat plate, a sphere rolls off sideways |
| Get through a **1.0 m opening** | With the 0.6 m sphere that leaves 0.2 m per side |
| See all three objects with the sensors | The small sphere is only 0.2 m tall; the large one blocks the view ahead while pushed |

### The parts and why

| Part | Size | Why |
|---|---|---|
| Chassis | 0.30 × 0.28 × 0.08 m, 3.0 kg | Heavy and low compared with the objects (0.3–1.0 kg), so pushing does not lift or tip it |
| Drive wheels | 2 × r 0.05 m, 0.32 m apart, in the middle | Differential drive turns on the spot, which helps lining up at the opening |
| Casters | 2 frictionless spheres, front and rear | Keep the chassis level without resisting turns |
| **V pusher** | Tips 0.40 m apart, apex 6 cm behind the tips, **0.02–0.14 m high** | The V centres a round object on the robot's centre line. Its top is below the cylinder's centre of mass, so the cylinder slides instead of tipping |
| **Claw arms** | 2 × 0.40 m, hinged at the pusher tips, **0.02–0.12 m high** | Fold along the sides at spawn, swing forward to guide the object from the sides |
| **Claw hooks** | 2 × 0.18 m, at the arm ends | Close in front of the object, so it is boxed in on all four sides |
| LiDAR | scan plane at **0.17 m**, 360 rays (1°), 10 Hz, 0.12–10 m | Above everything at the front (max 0.14 m), so the robot never sees itself, but low enough to see the small sphere (top at 0.20 m). Anything between the arms in the scan is the held object |
| Camera | on a mast at **0.70 m**, pitched down 0.45 rad, 640 × 480, 75° wide, 15 Hz | Sees over the large sphere (0.60 m) while the robot is pushing it, and gives each object's colour |

All dimensions are xacro properties at the top of
[`bot.urdf.xacro`](bot_description/urdf/bot.urdf.xacro) and
[`bot_sensors.xacro`](bot_description/urdf/bot_sensors.xacro), and every link has mass and inertia
from [`inertial_macros.xacro`](bot_description/urdf/inertial_macros.xacro), so Gazebo's physics
behaves sensibly.

### Claw modes

Each side has two revolute joints: the **arm** joint at the pusher tip and the **hook** joint at
the arm's far end. Both sides always mirror each other, so a mode is just two angles.

| Mode | Arm (rad) | Hook (rad) | Size (long × wide) | Use |
|---|---|---|---|---|
| FOLDED | 0.00 | 0.00 | 0.42 × 0.43 m | Spawn and driving: arms along the sides, hooks across the back |
| OPEN_SMALL | 3.14 | 1.57 | 0.96 × 0.43 m | Drive onto the small sphere or cylinder, and let go of it |
| HOLD_SMALL | 3.14 | 3.14 | 0.79 × 0.43 m | Small object boxed in, the robot can turn and drive anywhere |
| OPEN_LARGE | 2.76 | 2.20 | 0.93 × 0.73 m | Drive onto the large sphere, and let go of it |
| HOLD_LARGE | 2.76 | 3.14 | 0.83 × 0.73 m | Large sphere boxed in: straight lines and gentle curves only (see [limitations](#12-known-limitations)) |

**A cage, not a squeeze.** The hooks do not press on the object; they only stop it from
leaving. Squeezing a round object with stiff simulated joints makes it jitter or shoot out, and a
cage works for any object smaller than the box, so one claw serves all three objects.

**Why OPEN_LARGE hooks are half open (2.20 rad, not 1.57).** With straight hooks the claw is
0.87 m wide. Releasing the sphere inside the bay, the hooks touched the bay walls and dragged the
sphere back out as the robot reversed. At 2.20 rad the claw is 0.73 m wide and clears the walls.

### Drive settings

The diff drive controller is limited to 0.5 m/s and 1.5 rad/s, with gentle acceleration
limits (1.0 m/s², 3.0 rad/s²). Slow, smooth starts and stops keep a pushed object against the
pusher instead of knocking it away. If no command arrives for 0.5 s the wheels stop
(`cmd_vel_timeout`), so a crashed or closed teleop or mission cannot leave the robot driving.

---

## 5. How to deliver each object

The bay opening is at y = 1.6 m, from x = −0.5 to +0.5, and the back wall is at y = 2.8 m.
An object counts as delivered when its whole footprint is past the inner edge of the yellow strip
(y = 1.65 m) and between the walls.

**Order: small sphere and cylinder first, pushed deep and to the sides; large sphere last, in
the middle.** The large sphere needs most of the bay's width, and it rolls, so it is best left
resting against the objects already inside. The autonomous mission uses the same order and the
same steps (section 6).

### Small sphere and cylinder (by teleop)

1. Drive near the object and line up so it is straight ahead.
2. Press `2` (OPEN SMALL) and creep forward until the object touches the V.
3. Press `3` (HOLD SMALL). The object is now boxed in: drive and turn freely.
4. Line up in front of the opening, a little to the left or right of the centre, and drive
   straight in.
5. Stop while the hooks are still clear of the back wall (robot centre around y = 1.95 m).
   If the hooks touch the wall they cannot open.
6. Press `2` to release, reverse straight out, then press `1` once clear of the bay.

### Large sphere (by teleop)

The hooks hold the large sphere reliably only while driving straight or on gentle curves (see
[limitations](#12-known-limitations)), so by hand it is delivered with **straight pushes**:

1. Line up behind the sphere on the line from the sphere to where you want it to go.
2. Press `4` (OPEN LARGE) and creep forward until the sphere touches the V.
3. Press `5` (HOLD LARGE) and drive **straight**.
4. When the sphere needs to change direction: press `4`, reverse about 0.5 m, press `1`, drive
   round to the new line behind the sphere, and repeat from step 2.
5. Last push: straight up the middle of the opening (x ≈ 0), until the sphere is well inside
   (centre past y ≈ 2.1 m).
6. Press `4`, reverse straight out, and check the sphere has come to rest against the other
   objects or a wall. A sphere left loose in the middle keeps rolling.

From the fixed layout this takes two pushes: one west to the centre line, ending near (0, 0.4),
then one north into the bay. That is one repositioning move. The mission does better: it plans
one route with a gentle curve and pushes the sphere into the bay without letting go.

---

## 6. Approach: autonomy

The autonomous system is built in layers, each one usable and testable on its own:

| Layer | Package / node | Gives |
|---|---|---|
| Sensors | `bot_description` (`bot_sensors.xacro`), `bot_gazebo` (bridge) | `/scan`, `/camera/image`, `/camera/camera_info` in ROS |
| Map | `bot_navigation` (`slam_toolbox`, done once) | `maps/arena.pgm/.yaml`: the walls and the 9 pillars, without the objects |
| Where is the robot | `bot_navigation` (AMCL) | `map → odom` transform, so the robot's map pose is in TF |
| Driving to a point | `bot_navigation` (Nav2) | `navigate_to_pose` action: plans round the walls and pillars and drives there |
| Where are the objects | `bot_autonomy` / `object_detector` | `/objects/<name>`: each object's position on the map, from LiDAR and camera only |
| What to do | `bot_autonomy` / `mission` | the delivery, as a state machine |

### Finding the objects: LiDAR says where, camera says what

The map is of the **empty** arena, so anything the LiDAR sees that is not on the map can only be
an object (or a person or robot, in a real building). `object_detector`:

1. Cuts each scan into segments of neighbouring points. A segment is a candidate when it stands
   in front of what is behind it, is no wider than the large sphere (0.70 m), and most of its
   points are away from the mapped walls and pillars.
2. Moves it into the map frame using AMCL's pose for that exact scan time, and keeps it as a
   **track**. A track must be seen again (4 hits within 1.5 s) or it is dropped as noise.
3. Splits the camera image into red, green and blue blobs (HSV thresholds). Each blob gives a
   direction and a rough distance, and votes for the track in that direction:
   blue = large sphere, red = small sphere, green = cylinder. Three votes name the track.
4. Publishes each named object's position (`geometry_msgs/PointStamped`, map frame), stamped
   with the time it was last seen, so the mission can tell a fresh sighting from a memory.
   Tracks with no name yet are published on `/objects/unknown`, so the mission knows where to
   point the camera: the LiDAR sees all round, the camera only ahead.

Nothing is measured while the robot turns quickly, because AMCL's heading lags during fast turns
and would put points in the wrong place.

### Finding the bay

The mission finds the bay in the saved map at start-up, not from the world file: it slides the
bay's U shape (three walls, 1.0 m × 1.2 m inside, open on one side) over the map and takes the
best match. That gives the opening, its centre line and the way in.

### The mission: one state machine

`mission` follows the same steps as the teleop delivery in section 5. Its main steps:

| Step | What happens |
|---|---|
| SCOUT | Standing at the start, the LiDAR already shows everything not on the map. The robot turns the camera to each unknown object, nearest first, until all three are named. One too far for the camera gets a Nav2 drive to 1.4 m from it. Only if an object is still missing (hidden behind a pillar) does the robot drive to lookout points, stopping as soon as the LiDAR shows something new. A LiDAR object the camera cannot name from close by is ignored |
| GO_HOME_OPEN | Back to the start, which is open space, and open the claw there (OPEN_SMALL), if the claw's swing is clear |
| TRAVEL | With the claw open: turn on the spot, drive straight, turn (or two such drives through a spot with room to turn) to a point facing the object. Every move is checked first against the map and the objects still to deliver, using the open claw's whole outline, and the robot stops if the LiDAR sees something in its way |
| fallback: FOLD_FIRST, GO_STAGE | When no open-claw moves fit: fold the claw, Nav2 to an opening point 0.75–1.5 m from the object, open there |
| AIM, APPROACH | Wait for a fresh sighting, face the object within 3°, then creep forward steering at the LiDAR points between the arms until the object touches the V |
| GRAB, NUDGE | Close the claw (HOLD_SMALL), drive 12 cm: if the points in the claw move with the robot, the object is held; otherwise open, back off and try again |
| GO_LINEUP, PUSH_IN | Nav2 to a point in front of the opening (Nav2's robot outline now includes the claw and object), then straight in along the bay's centre line, small sphere to the left, cylinder to the right |
| RELEASE, BACK_OUT | Open the claw, cross the object off if the LiDAR still sees it in the claw, reverse straight out until the claw can fold or turn without touching anything |
| READY | Next object small: keep OPEN_SMALL. Next is the large sphere: first check there is an open-claw way to behind it; if so switch to OPEN_LARGE, otherwise fold straight away and use Nav2 |
| Large sphere: PUSH_BALL, BALL_SETTLE | One route from where the sphere lies into the bay: a straight line, a curve of at least 1.0 m radius, and a straight run up the middle of the opening. The robot holds the sphere (HOLD_LARGE) and steers so it stays on the route, stops with the hooks closed until it is still, then lets go and backs out slowly so it does not follow |
| GO_HOME, DONE | Fold, Nav2 back to the start pose, print the total runtime, exit |

Safety checks built in:

- **Objects not delivered yet are never touched** while going for another one: every check
  (open-claw moves, opening points, the line in, the sphere's route) keeps clear of them, and
  Nav2 sees them as obstacles. Objects already in the bay may be touched.
- The claw only opens or folds where its swing (each arm sweeps 0.58 m round its hinge) hits
  nothing on the map and no object, with a 15 cm margin; otherwise the robot reverses first,
  and stops if something is behind it.
- Every step has a time limit, and a failed approach is retried from a new opening point a few
  times; after that the mission reports `FAILED` with the reason, stops the robot and exits.
- The mission publishes `/cmd_vel` only while Nav2 is not driving, so the two never fight.

All the distances and speeds are parameters in
[`config/mission.yaml`](bot_autonomy/config/mission.yaml) and
[`config/object_detector.yaml`](bot_autonomy/config/object_detector.yaml), each with a comment.

---

## 7. Architecture: nodes, topics and messages

![RQT graph of the running system](docs/rqt_graph.png)

### Information flow

1. **Sensors to ROS.** Gazebo simulates the LiDAR and camera on the robot. `ros_gz_bridge`
   copies `/scan`, `/camera/image`, `/camera/camera_info` and `/clock` into ROS (and nothing
   else: no pose topics). Every node runs on simulation time.
2. **Joints and odometry.** Inside Gazebo, `gz_ros2_control` runs the `controller_manager`.
   `diff_drive_controller` turns `/cmd_vel` into wheel speeds and integrates them into odometry
   (`/odom`, `odom → base_footprint`). `arm_controller` moves the four claw joints.
   `joint_state_broadcaster` publishes `/joint_states`, and `robot_state_publisher` turns them
   into the TF tree.
3. **Where the robot is.** `map_server` publishes the saved map on `/map`. `amcl` matches
   `/scan` against it and publishes `map → odom`, so `map → base_footprint` is the robot's pose.
4. **Where the objects are.** `object_detector` reads `/scan`, the camera and `/map`, and
   publishes `/objects/<name>` and `/objects/unknown`.
5. **Deciding and driving.** `mission` reads `/map` (to find the bay and check moves),
   `/scan` (what is in the claw and in the way), `/objects/*` and TF. For long drives it sends
   `navigate_to_pose` goals to Nav2 (`bt_navigator` → `planner_server` → `controller_server` →
   `velocity_smoother` → `/cmd_vel`). For short, exact moves (lining up, approaching, pushing) it
   publishes `/cmd_vel` itself. It moves the claw on `/arm_controller/commands`, and tells Nav2
   the robot's current outline (folded, or with the claw and object) on the costmap footprint
   topics.
6. **Feedback.** `mission` publishes its step on `/mission/state`, the checklist on
   `/mission/checklist` and its plans on `/mission/markers`; `object_detector` publishes markers
   and a camera image with the blobs boxed. RViz shows all of it.

With the teleop instead of the mission, `teleop_keyboard` publishes `/cmd_vel` and
`/arm_controller/commands` directly (steps 1 and 2 only).

### Nodes written for this project

| Node | Package | Subscribes | Publishes |
|---|---|---|---|
| `teleop_keyboard` | `bot_teleop` | `/joint_states` | `/cmd_vel`, `/arm_controller/commands`, `/bot/arm_mode` |
| `object_detector` | `bot_autonomy` | `/scan`, `/camera/image`, `/camera/camera_info`, `/map`, TF | `/objects/large_sphere`, `/objects/small_sphere`, `/objects/cylinder`, `/objects/unknown`, `/objects/markers`, `/objects/debug_image` |
| `mission` | `bot_autonomy` | `/map`, `/scan`, `/objects/*`, TF; action client `navigate_to_pose` | `/cmd_vel`, `/arm_controller/commands`, `/bot/arm_mode`, `/local_costmap/footprint`, `/global_costmap/footprint`, `/mission/state`, `/mission/checklist`, `/mission/markers` |

### Topics

| Topic | Type | Publisher | Subscribers |
|---|---|---|---|
| `/cmd_vel` | `geometry_msgs/TwistStamped` | velocity_smoother (Nav2), mission, or teleop_keyboard | diff_drive_controller |
| `/arm_controller/commands` | `std_msgs/Float64MultiArray` `[left_arm, right_arm, left_hook, right_hook]` | mission or teleop_keyboard (and the start-up fold) | arm_controller |
| `/bot/arm_mode` | `std_msgs/String` (transient local) | mission or teleop_keyboard | monitoring |
| `/joint_states` | `sensor_msgs/JointState` | joint_state_broadcaster | robot_state_publisher, teleop_keyboard |
| `/odom` | `nav_msgs/Odometry` | diff_drive_controller | Nav2 |
| `/tf`, `/tf_static` | `tf2_msgs/TFMessage` | robot_state_publisher, diff_drive_controller, amcl | all |
| `/robot_description` | `std_msgs/String` | robot_state_publisher | ros_gz_sim create, RViz |
| `/clock` | `rosgraph_msgs/Clock` | ros_gz_bridge | all nodes |
| `/scan` | `sensor_msgs/LaserScan` | ros_gz_bridge | amcl, Nav2 costmaps, object_detector, mission |
| `/camera/image`, `/camera/camera_info` | `sensor_msgs/Image`, `sensor_msgs/CameraInfo` | ros_gz_bridge | object_detector |
| `/map` | `nav_msgs/OccupancyGrid` | map_server | amcl, Nav2 global costmap, object_detector, mission |
| `/objects/<name>` | `geometry_msgs/PointStamped` (map frame, stamp = last seen) | object_detector | mission |
| `/objects/unknown` | `geometry_msgs/PoseArray` | object_detector | mission |
| `/objects/markers`, `/mission/markers` | `visualization_msgs/MarkerArray` | object_detector, mission | RViz |
| `/objects/debug_image` | `sensor_msgs/Image` | object_detector | RViz |
| `/mission/state`, `/mission/checklist` | `std_msgs/String` (transient local) | mission | user, RViz |
| `/local_costmap/footprint`, `/global_costmap/footprint` | `geometry_msgs/Polygon` | mission | Nav2 costmaps |
| `navigate_to_pose` (action) | `nav2_msgs/NavigateToPose` | mission (client) | bt_navigator (server) |

### Frames

`map → odom` (AMCL) `→ base_footprint` (diff drive odometry) `→ base_link → lidar_link,
camera_link, claw links` (robot_state_publisher). The map frame is the robot's spawn pose: map
+x points into the arena towards the bay (world +y).

### Packages

| Package | Type | Contents |
|---|---|---|
| `bot_description` | ament_cmake | Robot model: `bot.urdf.xacro` (links, joints, claw), `bot_ros2_control.xacro` (hardware interfaces), `bot_sensors.xacro` (LiDAR and camera plugins), `inertial_macros.xacro`, RViz display launch |
| `bot_control` | ament_cmake | `bot_controllers.yaml` (diff drive, arm controller, joint state broadcaster) and `controllers.launch.py` |
| `bot_gazebo` | ament_cmake | `sim.launch.py` (world + spawn + bridge + controllers) and `bridge.yaml` |
| `bot_teleop` | ament_python | `teleop_keyboard` node and `keyboard.py` (raw terminal key reader) |
| `bot_navigation` | ament_cmake | SLAM, AMCL and Nav2 launch files and settings, the saved map, RViz views |
| `bot_autonomy` | ament_python | `object_detector` and `mission` nodes, their settings, launch files and RViz view |

### Launch order

`sim.launch.py` starts the world, `robot_state_publisher`, the bridge and the spawner.
**Only after the spawner exits** (the robot exists in Gazebo) does it start the controllers, and
**only after `arm_controller` is active** does `controllers.launch.py` send the fold command.
Event handlers (`OnProcessExit`) enforce this order, so nothing is commanded before it exists.
`navigation.launch.py` brings its nodes up through lifecycle managers, which configure and
activate them in order. The mission waits for the map, the bay, the robot's pose and the Nav2
action server before it moves.

---

## 8. Third-party nodes and why they are used

| Node / plugin | Package | What it does here | Why it is a good fit |
|---|---|---|---|
| `gz_ros2_control` system plugin | `gz_ros2_control` | Connects the URDF's `<ros2_control>` joints to Gazebo and runs the controller manager inside the simulation | The standard bridge between ros2_control and Gazebo: the same controllers would run on a real robot with a different hardware plugin |
| `diff_drive_controller` | `ros2_controllers` | `/cmd_vel` → wheel speeds; wheel speeds → `/odom` and TF | Standard, tested kinematics, with velocity/acceleration limits and a command timeout built in. Its odometry is what AMCL and Nav2 build on |
| `JointGroupPositionController` (`arm_controller`) | `ros2_controllers` (`position_controllers`) | Moves the 4 claw joints to commanded angles | One message sets the whole claw at once, so both sides always move together |
| `joint_state_broadcaster` | `ros2_controllers` | Publishes `/joint_states` | Needed by robot_state_publisher, and gives teleop real joint feedback |
| `controller_manager spawner` | `controller_manager` | Loads and activates each controller at start-up | Standard way to start controllers from a launch file |
| `robot_state_publisher` | `robot_state_publisher` | URDF + joint states → TF, and publishes `/robot_description` | Standard: keeps TF consistent with the model |
| `create` | `ros_gz_sim` | Spawns the robot from `/robot_description` at the start pad | Spawns from the same URDF that RViz and ros2_control use |
| `parameter_bridge` | `ros_gz_bridge` | Copies `/clock`, `/scan`, `/camera/image` and `/camera/camera_info` from Gazebo to ROS | Configured with a YAML file, so it is clear exactly which topics cross over. **No pose topics are bridged** |
| Gazebo `gpu_lidar` and `camera` sensors | Gazebo Harmonic | Simulate the LiDAR and camera on the robot | Behave like real sensors (limited range, field of view, occlusion), so the code would work on real data |
| `async_slam_toolbox_node` | `slam_toolbox` | Builds the map of the empty arena from `/scan` and odometry while the robot is driven by teleop (done once) | The standard ROS 2 SLAM package (as in the module worksheet); its 5 cm map is fine enough for the 0.2 m objects and pillars |
| `map_saver_cli`, `map_server` | `nav2_map_server` | Save the map to `arena.pgm/.yaml`; load it and publish `/map` | Standard map format that AMCL, Nav2 and our own nodes all read |
| `amcl` | `nav2_amcl` | Localises the robot on the map with a particle filter: `/scan` + odometry → `map → odom` | Works on a known map with a 2D LiDAR, copes with the unmapped objects (likelihood-field model), and is the standard Nav2 localiser. Measured error: mean 6.5 cm |
| `planner_server` (NavFn) | `nav2_planner` | Plans a path on the global costmap | Simple and reliable in an open arena with a few pillars |
| `controller_server` (Regulated Pure Pursuit) | `nav2_controller` | Follows the path at up to 0.22 m/s, turning on the spot to the path's heading first | Slows down in tight turns (regulated velocity scaling), which keeps a held object in the claw |
| `behavior_server`, `bt_navigator`, `velocity_smoother` | `nav2_behaviors`, `nav2_bt_navigator`, `nav2_velocity_smoother` | Recovery moves; the `navigate_to_pose` action (plan → follow → recover); smooth `/cmd_vel` | Give the mission one simple action call for "drive there"; the smoother keeps accelerations gentle |
| `lifecycle_manager` | `nav2_lifecycle_manager` | Configures and activates the map server, AMCL and the Nav2 servers in order | Standard Nav2 start-up, so nothing runs before what it needs |
| `cv_bridge`, OpenCV, NumPy | `cv_bridge`, `python3-opencv`, `python3-numpy` | Convert camera images; colour thresholds and blobs; fast scan and map maths | Standard, well-tested libraries; HSV colour thresholds are enough for three objects of clearly different colours |
| `tf2_ros` buffer and listener | `tf2_ros` | Robot pose and sensor poses at a given time | The standard way to ask "where was the robot when this scan was taken" |
| `rviz2` | `rviz2` | Shows the robot, map, scan, camera, objects and plans | Standard visualisation, used for teleop and for watching the mission |
| `joint_state_publisher_gui` | `joint_state_publisher_gui` | Joint sliders, in the RViz-only view | Checking claw poses without running Gazebo |
| `assessment_bay` launches, `bay_checker` | `assessment_bay` (supplied) | World, objects, and the in-bay check | Supplied with the coursework. `bay_checker` is used **only for testing** |

Written for this project: `teleop_keyboard`, `object_detector` and `mission`, and all the
launch files and settings.

---

## 9. Testing and results

### Footprint and heights

Checked by forward kinematics on the generated URDF, using the collision shapes:

| Check | Result | Limit |
|---|---|---|
| Footprint, FOLDED | 0.42 × 0.43 m | 0.5 × 0.5 m |
| Highest point of pusher, arms and hooks | 0.14 m | below the 0.17 m LiDAR, below the cylinder's 0.20 m centre of mass |
| LiDAR scan plane | 0.17 m | below the small sphere's top (0.20 m) |
| Camera height | 0.70 m | above the large sphere (0.60 m) |

All four claw joints reach every mode in Gazebo (checked on `/joint_states`).

### Teleop delivery trials

Six full runs from the start pad with the fixed layout, all three objects in each run, following
the method in [section 5](#5-how-to-deliver-each-object). To make the runs repeatable they were
driven by a test script that repeats that sequence; like `bay_checker`, it is a test harness
only and not part of the robot's software. Results were read from `bay_checker`.

| Object | Delivered and in the bay at the end of the run |
|---|---|
| Small sphere | 6 / 6 |
| Cylinder | 6 / 6 (never tipped) |
| Large sphere (straight pushes) | 3 / 6 |

All three large-sphere failures happened in the last push or the release, not on the way to
the bay:

- the straight hooks dragged the sphere back out as the robot reversed after letting go. This
  led to OPEN_LARGE using half-open hooks (2.20 rad), and it did not happen again;
- an experimental steering change in the final push sent the sphere off line (reverted);
- the sphere followed the robot out while it backed away.

In one successful run the sphere rolled back over the line about two minutes after the robot
left, because spheres never stop rolling here (see [limitations](#12-known-limitations)).

### The large-sphere hold test

Holding the large sphere in HOLD_LARGE was tested driving straight, stopping hard, reversing,
turning on the spot and driving curves. Straight driving, hard stops and reversing all held.
**Turning on the spot did not**: the sphere repeatedly passed through the hooks. A Gazebo
contact sensor on the hooks showed the contact between the low hooks and the large sphere being
lost and the sphere then moving straight through them. Thicker hooks, rounded rails, a squeeze
instead of a cage, taller hooks and slower turns were all tried; none made it reliable.
**Gentle curves did hold**: down to 0.7 m radius and through 90°. This is why the teleop method
uses straight pushes, and the mission's route for the sphere uses curves of at least 1.0 m radius
and never turns on the spot while holding it.

### Sensors, map and localisation

| Test | Result |
|---|---|
| LiDAR sees the robot itself | never (claw and pusher are below the scan plane) |
| LiDAR sees the small sphere | yes (scan plane 0.17 m, sphere top 0.20 m) |
| SLAM map of the empty arena | all walls, the bay and the 9 pillars, 5 cm cells (`maps/arena.pgm`) |
| AMCL, driving round with the objects present | position error mean 6.5 cm, max 17 cm; heading error mean 1.4° |
| AMCL during full autonomous runs | largest error 6.8–11.4 cm |
| Nav2, 8 goals across the arena and inside the bay | 8 / 8 reached; closest approach to a wall 24.6 cm; stop error 3.6–11.8 cm; objects not touched |

### Object detection

The positions were compared with ground truth by a test script (testing only).

| Layout | Result |
|---|---|
| Fixed | all three found and named correctly; position error 3–12 cm |
| Random, seed 42 | all three named within 7 s of starting; position error 8–20 cm |

### Autonomous delivery

Full runs of the `mission` from the start pad, with no help. Results from `bay_checker` at the
end of each run, after the robot had driven home. "Touches" counts every time any part of the
robot (body, arms or hooks) came within 5 mm of a wall or pillar, worked out by a test script from
ground-truth poses (testing only).

| Run | Layout | Large sphere | Cylinder | Small sphere | Touches | Runtime |
|---|---|---|---|---|---|---|
| 1 | fixed | in | in | in | 0 | 5 min 54 s |
| 2 | random, seed 372 | in | in | rolled out after release | 0 | 6 min 51 s |
| 3 | fixed | in | in | rolled out after release | 0 | 6 min 0 s |
| 4 | fixed | in | in | rolled out after release | 0 | 5 min 43 s |
| 5 | random, seed 372 | in | in | in | 0 | 6 min 58 s |
| 6 | fixed | in | in | rolled out after release | 0 | 5 min 34 s |

Runs 4–6 are with exactly the code in this repository. Every object was carried into the bay and
let go inside it in every run (18 / 18), and the robot never touched a wall or a pillar. The **large sphere and the cylinder stayed in the bay in 6 / 6 runs**. The
small sphere stayed in only 2 / 6: let go about 0.35 m inside, it keeps rolling (this world has
almost no rolling resistance), bounces off the back wall and can roll back out over the line,
sometimes a minute or more after the robot has left (see [limitations](#12-known-limitations)).

In the fixed layout the robot finds all three objects in about 30 s (45 s in run 1): the large
sphere starts hidden behind a pillar and the cylinder beyond the detector's 5 m range, so it
drives a short way out. In runs 4 and 6 it then needed no retries: each object was grabbed at
the first approach, and the large sphere went from where it lay into the bay in one push.

---

## 10. Design history

### Robot: v1 to v2

The first design (v1, in the git history before the `redesign-v2` branch) had the same chassis
and V pusher, with two plain arms (one joint each, 0.05–0.30 m high) and the LiDAR at 0.36 m.

| v1 problem | v2 change |
|---|---|
| The V is only 6 cm deep and the arms were open at the front, so nothing stopped a rolling sphere leaving forward or sideways when the robot turned or stopped | A hook on each arm closes in front of the object, so it is boxed in on all four sides |
| The arms swept almost 190° and the wide mode was 0.79 m, leaving little room in the 1.0 m opening | Arms open only to 2.76 rad for the large sphere; the claw is 0.73 m wide when holding it |
| The arms reached 0.30 m high, so the LiDAR had to sit at 0.36 m, above the small sphere (top 0.20 m): the robot could not see the small sphere | Claw lowered to 0.02–0.12 m and pusher to 0.14 m, so the LiDAR drops to 0.17 m and sees all three objects |

The redesign was done on its own branch (`redesign-v2`) and merged once it was tested.

### Autonomy: how the mission changed

| Version | How it worked | Why it changed |
|---|---|---|
| First mission | Drove a tour of lookout points to find the objects with the camera, then folded the claw and used Nav2 between every step | Many unnecessary moves: the tour drove round the whole arena even when the LiDAR already showed every object from the start |
| LiDAR-first scouting | The camera is only turned to what the LiDAR sees that is not on the map; lookout points only for objects hidden behind something | Most layouts are scouted without leaving the start |
| Claw kept open | After scouting the claw opens once in open space and stays open between objects, with checked open-claw moves; Nav2 with the claw folded is kept as the fallback | Fewer fold/unfold cycles and fewer Nav2 drives |
| Large-sphere check first | At the safe point after a drop, the robot checks for an open-claw way to the large sphere **before** opening the claw wide; no turning and watching on the first approach | Saved about 15 s per run where the open way does not fit |

---

## 11. Assessment rules: how they are met

| Rule | How |
|---|---|
| No ground-truth positions in the robot's nodes | The bridge copies only `/clock`, `/scan`, `/camera/image` and `/camera/camera_info`. No `/pose/info`, `/dynamic_pose/info` or `/model/<object>/pose` topic is bridged or subscribed to by any robot node. The robot knows where it is from AMCL, where the objects are from its LiDAR and camera, and where the bay is from its own SLAM map. `bay_checker` and the test scripts are used only to measure results |
| Objects moved only by contact | The pusher, arms and hooks are ordinary collision shapes. No attach joints, no set-pose services, no plugins acting on the objects |
| 0.5 m × 0.5 m at spawn | 0.42 × 0.43 m folded; the claw unfolds only after spawn |
| Third-party nodes explained | [Section 8](#8-third-party-nodes-and-why-they-are-used) |
| World not modified | `sim.launch.py` includes the supplied `assessment_bay.launch.py` unchanged |

---

## 12. Known limitations

- **The small sphere can roll back out of the bay.** It is let go about 0.35 m inside the
  opening. The spheres have almost no rolling resistance in this world, so it keeps rolling,
  bounces off the back wall and can cross the line again, sometimes a minute after the robot
  left. It counts as delivered on the mission's checklist when let go inside. Driving in deeper
  was tried, but then the open hooks (0.81 m ahead of the robot) touch the back wall.
- **The large sphere can only be held on straight lines and gentle curves.** On on-the-spot
  turns it slips through the hooks in Gazebo (see [section 9](#the-large-sphere-hold-test)). By
  teleop this costs one extra repositioning move per change of direction; the mission plans
  routes with curves of at least 1.0 m radius instead.
- **Objects never stop rolling.** A sphere released in the open drifts by a few centimetres per
  minute. The mission waits for the large sphere to be still before planning after a push, and
  normally lets go of it only inside the bay.
- **Open-claw moves do not always fit.** When an object lies close to a wall or pillar (the large
  sphere in the fixed layout, 0.8 m from the south wall) there is no checked way to it with the
  claw open, so the mission folds the claw and uses Nav2 (the fallback). The claw also stays
  folded at the start if its swing would come within 15 cm of the pillar behind the start pad.
- **Hooks against the back wall.** If the robot drives so far in that the hooks touch the back
  wall, they cannot open. The mission stops with the robot's centre 0.35 m past the opening; by
  teleop, stop around y = 1.95 m.
- **Colour identifies the objects.** The detector names objects by colour (blue, red, green), as
  in this world. Objects of other colours would need new thresholds.
- **Thin pillars can look like objects** to the LiDAR from some angles. The mission ignores
  LiDAR objects within 0.25 m of a mapped wall or pillar, and ones the camera cannot name from
  close by.

---

## 13. Next steps

- Let the small sphere settle before releasing it (for example, wait with the claw closed and
  back out more slowly), so it stays in the bay.
- Plan the open-claw opening point near home instead of exactly at home, so the claw can always
  open at the start.
- Detect the objects by shape as well as colour (LiDAR segment width and curvature), so other
  colours would also work.
- Run the mission over many random layouts automatically and report the success rate per object.

---

## 14. Repository layout

```
pde4430_bot/
├── README.md
├── docs/
│   ├── claw_modes.png              top view of the claw modes (from the URDF)
│   └── rqt_graph.png               RQT graph of the running system
├── bot_description/
│   ├── urdf/bot.urdf.xacro         robot model: chassis, wheels, casters, pusher, claw, sensor bodies
│   ├── urdf/bot_sensors.xacro      LiDAR and camera Gazebo sensors
│   ├── urdf/bot_ros2_control.xacro wheel (velocity) and claw (position) interfaces, gz_ros2_control plugin
│   ├── urdf/inertial_macros.xacro  mass/inertia macros for boxes, cylinders, spheres
│   ├── launch/display.launch.py    model in RViz with joint sliders
│   └── rviz/display.rviz
├── bot_control/
│   ├── config/bot_controllers.yaml diff drive, arm controller, joint state broadcaster
│   └── launch/controllers.launch.py start controllers, then fold the claw
├── bot_gazebo/
│   ├── launch/sim.launch.py        world + spawn + bridge + controllers (+ RViz with rviz:=true)
│   ├── config/bridge.yaml          Gazebo → ROS topics: /clock, /scan, /camera/image, /camera/camera_info
│   └── rviz/sim.rviz
├── bot_teleop/
│   └── bot_teleop/
│       ├── teleop_keyboard.py      keyboard teleop node
│       └── keyboard.py             raw terminal key reader
├── bot_navigation/
│   ├── launch/slam.launch.py       slam_toolbox mapping
│   ├── launch/localization.launch.py map_server + AMCL
│   ├── launch/navigation.launch.py localisation + Nav2
│   ├── config/slam_mapping.yaml, localization.yaml, navigation.yaml
│   ├── maps/arena.pgm, arena.yaml  the saved map of the empty arena
│   └── rviz/slam.rviz, localization.rviz, navigation.rviz
└── bot_autonomy/
    ├── bot_autonomy/object_detector.py  LiDAR + camera object detector node
    ├── bot_autonomy/mission.py          delivery state machine node
    ├── config/object_detector.yaml, mission.yaml
    ├── launch/detector.launch.py, autonomy.launch.py
    └── rviz/autonomy.rviz
```

---

## 15. Credits

- `inertial_macros.xacro` is taken from the PDE4430 lab example robot (`pushbot_description`),
  used unchanged apart from its header comment.
- The `assessment_bay` world, object spawner and `bay_checker` are supplied with the coursework
  and are not modified.
- Standard ROS 2 packages used are listed in [section 8](#8-third-party-nodes-and-why-they-are-used).
