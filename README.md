# bot: a pushing robot for the PDE4430 loading bay

PDE4430 Mobile Robotics coursework, 2026–27. ROS 2 Jazzy, Gazebo Harmonic, Ubuntu 24.04.

`bot` is a small differential-drive robot that delivers the three objects of the
`assessment_bay` world (a 0.6 m sphere, a 0.2 m sphere and a 0.4 m tall cylinder) through the
1.0 m bay opening. It moves objects only by contact: a fixed V pusher at the front and a folding
claw (an arm and a hook on each side) that boxes the object in while the robot drives.

At spawn the claw is folded and the whole robot is **0.42 m × 0.43 m**, inside the 0.5 m × 0.5 m limit.

![The bot's claw modes, top view](docs/claw_modes.png)

---

## Contents

1. [Project status](#1-project-status)
2. [Build](#2-build)
3. [Run](#3-run)
4. [Approach: robot design](#4-approach-robot-design)
5. [How to deliver each object](#5-how-to-deliver-each-object)
6. [Architecture: nodes, topics and messages](#6-architecture-nodes-topics-and-messages)
7. [Third-party nodes and why they are used](#7-third-party-nodes-and-why-they-are-used)
8. [Testing and results](#8-testing-and-results)
9. [Design history: v1 to v2](#9-design-history-v1-to-v2)
10. [Assessment rules: how they are met](#10-assessment-rules-how-they-are-met)
11. [Known limitations](#11-known-limitations)
12. [Next steps](#12-next-steps)
13. [Repository layout](#13-repository-layout)
14. [Credits](#14-credits)

---

## 1. Project status

| Part                                                                     | State                                        |
| ------------------------------------------------------------------------ | -------------------------------------------- |
| Robot model (URDF/xacro) with V pusher and 4-joint claw                  | Done                                         |
| Spawn in the `assessment_bay` world on the start pad                     | Done                                         |
| `ros2_control`: diff drive for the wheels, position control for the claw | Done                                         |
| Keyboard teleop with 5 claw modes                                        | Done                                         |
| Delivery of all three objects by teleop                                  | Done (see [Testing](#8-testing-and-results)) |
| LiDAR and camera sensors in Gazebo, shown in RViz                        | Next                                         |
| SLAM map, navigation, autonomous delivery                                | Planned, on separate branches                |

---

## 2. Build

Needs ROS 2 Jazzy, Gazebo Harmonic and the `assessment_bay` world package in the same workspace.

```bash
sudo apt install ros-jazzy-desktop ros-jazzy-ros-gz ros-jazzy-xacro \
  ros-jazzy-gz-ros2-control ros-jazzy-ros2-controllers ros-jazzy-joint-state-publisher-gui

cd ~/ros2/ros2_ws/src
git clone https://github.com/adit004/PDE4430_CW.git pde4430_bot
# the world package (assessment_bay) must also be in src/

cd ~/ros2/ros2_ws
source /opt/ros/jazzy/setup.bash
colcon build
source install/setup.bash
```

---

## 3. Run

### Simulation (world + robot + controllers)

```bash
ros2 launch bot_gazebo sim.launch.py
```

This starts the world exactly as supplied, spawns the bot on the start pad at (0, −2.6) facing
the bay, and starts the controllers. The claw is folded as soon as its controller is active.

Launch options (passed straight to the world launch):

| Option | Default | Use |
|---|---|---|
| `spawn_objects` | `true` | `false` = empty arena, for building a SLAM map |
| `layout` | `fixed` | `random` places the objects somewhere new |
| `seed` | `-1` | repeat a random layout, e.g. `seed:=42` |
| `render_engine` | `ogre` | `ogre2` on native Ubuntu (nicer graphics) |
| `headless` | `false` | `true` = no Gazebo window |

### Keyboard teleop (in a second terminal)

```bash
source ~/ros2/ros2_ws/install/setup.bash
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

### The parts and why

| Part | Size | Why |
|---|---|---|
| Chassis | 0.30 × 0.28 × 0.08 m, 3.0 kg | Heavy and low compared with the objects (0.3–1.0 kg), so pushing does not lift or tip it |
| Drive wheels | 2 × r 0.05 m, 0.32 m apart, in the middle | Differential drive turns on the spot, which helps lining up at the opening |
| Casters | 2 frictionless spheres, front and rear | Keep the chassis level without resisting turns |
| **V pusher** | Tips 0.40 m apart, apex 6 cm behind the tips, **0.02–0.14 m high** | The V centres a round object on the robot's centre line. Its top is below the cylinder's centre of mass, so the cylinder slides instead of tipping |
| **Claw arms** | 2 × 0.40 m, hinged at the pusher tips, **0.02–0.12 m high** | Fold along the sides at spawn, swing forward to guide the object from the sides |
| **Claw hooks** | 2 × 0.18 m, at the arm ends | Close in front of the object, so it is boxed in on all four sides |
| LiDAR | scan plane at **0.17 m** | Above everything at the front (max 0.14 m), so the robot never sees itself, but low enough to see the small sphere (top at 0.20 m) |
| Camera | on a mast at **0.70 m**, pitched down 0.45 rad | Sees over the large sphere (0.60 m) while the robot is pushing it |

All dimensions are xacro properties at the top of
[`bot.urdf.xacro`](bot_description/urdf/bot.urdf.xacro), and every link has mass and inertia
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
| HOLD_LARGE | 2.76 | 3.14 | 0.83 × 0.73 m | Large sphere boxed in, **straight driving only** (see [limitations](#11-known-limitations)) |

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
(`cmd_vel_timeout`), so a crashed or closed teleop cannot leave the robot driving.

---

## 5. How to deliver each object

The bay opening is at y = 1.6 m, from x = −0.5 to +0.5, and the back wall is at y = 2.8 m.
An object counts as delivered when its whole footprint is past the inner edge of the yellow strip
(y = 1.65 m) and between the walls.

**Order: small sphere and cylinder first, pushed deep and to the sides; large sphere last, in
the middle.** The large sphere needs most of the bay's width, and it rolls, so it is best left
resting against the objects already inside.

### Small sphere and cylinder

1. Drive near the object and line up so it is straight ahead.
2. Press `2` (OPEN SMALL) and creep forward until the object touches the V.
3. Press `3` (HOLD SMALL). The object is now boxed in: drive and turn freely.
4. Line up in front of the opening, a little to the left or right of the centre, and drive
   straight in.
5. Stop while the hooks are still clear of the back wall (robot centre around y = 1.95 m).
   If the hooks touch the wall they cannot open.
6. Press `2` to release, reverse straight out, then press `1` once clear of the bay.

### Large sphere

The hooks hold the large sphere reliably only while driving straight (see
[limitations](#11-known-limitations)), so it is delivered with **straight pushes**:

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
then one north into the bay. That is one repositioning move.

---

## 6. Architecture: nodes, topics and messages

![RQT graph of the running system](docs/rqt_graph.png)

### Information flow

1. **Keys to commands.** `teleop_keyboard` reads the keyboard and publishes a velocity on
   `/cmd_vel` 20 times a second while a drive key is held, and an arm/hook target on
   `/arm_controller/commands` when a claw key is pressed.
2. **Commands to joints.** Inside Gazebo, the `gz_ros2_control` plugin runs the
   `controller_manager`. `diff_drive_controller` turns `/cmd_vel` into left and right wheel
   speeds. `arm_controller` sends the four claw joints to their target angles.
3. **Joints back to ROS.** `joint_state_broadcaster` publishes every joint angle on
   `/joint_states`. `robot_state_publisher` turns these into the TF tree, so RViz shows the claw
   as it really is. `diff_drive_controller` integrates the wheel speeds into odometry (`/odom`
   and the `odom → base_footprint` transform).
4. **Feedback to the user.** `teleop_keyboard` reads `/joint_states` to show the measured arm
   and hook angles, and publishes the current claw mode on `/bot/arm_mode` (latched, so a node
   that starts later still gets it).
5. **Time.** `ros_gz_bridge` copies Gazebo's `/clock` into ROS, and every node runs on
   simulation time (`use_sim_time`).

### Topics

| Topic | Type | Publisher | Subscribers |
|---|---|---|---|
| `/cmd_vel` | `geometry_msgs/TwistStamped` | teleop_keyboard | diff_drive_controller |
| `/arm_controller/commands` | `std_msgs/Float64MultiArray` `[left_arm, right_arm, left_hook, right_hook]` | teleop_keyboard (and the start-up fold) | arm_controller |
| `/bot/arm_mode` | `std_msgs/String` (transient local) | teleop_keyboard | none yet (for monitoring and logging) |
| `/joint_states` | `sensor_msgs/JointState` | joint_state_broadcaster | robot_state_publisher, teleop_keyboard |
| `/odom` | `nav_msgs/Odometry` | diff_drive_controller | (RViz, navigation later) |
| `/tf`, `/tf_static` | `tf2_msgs/TFMessage` | robot_state_publisher, diff_drive_controller | RViz |
| `/robot_description` | `std_msgs/String` | robot_state_publisher | ros_gz_sim create, RViz |
| `/clock` | `rosgraph_msgs/Clock` | ros_gz_bridge | all nodes |

### Packages

| Package | Type | Contents |
|---|---|---|
| `bot_description` | ament_cmake | Robot model: `bot.urdf.xacro` (links, joints, claw), `bot_ros2_control.xacro` (hardware interfaces), `inertial_macros.xacro`, RViz display launch |
| `bot_control` | ament_cmake | `bot_controllers.yaml` (diff drive, arm controller, joint state broadcaster) and `controllers.launch.py` |
| `bot_gazebo` | ament_cmake | `sim.launch.py` (world + spawn + bridge + controllers) and `bridge.yaml` |
| `bot_teleop` | ament_python | `teleop_keyboard` node and `keyboard.py` (raw terminal key reader) |

### Launch order

`sim.launch.py` starts the world, `robot_state_publisher`, the bridge and the spawner.
**Only after the spawner exits** (the robot exists in Gazebo) does it start the controllers, and
**only after `arm_controller` is active** does `controllers.launch.py` send the fold command.
Event handlers (`OnProcessExit`) enforce this order, so nothing is commanded before it exists.

---

## 7. Third-party nodes and why they are used

| Node / plugin | Package | What it does here | Why it is a good fit |
|---|---|---|---|
| `gz_ros2_control` system plugin | `gz_ros2_control` | Connects the URDF's `<ros2_control>` joints to Gazebo and runs the controller manager inside the simulation | The standard bridge between ros2_control and Gazebo: the same controllers would run on a real robot with a different hardware plugin |
| `diff_drive_controller` | `ros2_controllers` | `/cmd_vel` → wheel speeds; wheel speeds → `/odom` and TF | Standard, tested kinematics, with velocity/acceleration limits and a command timeout built in. Its odometry is what navigation will use later |
| `JointGroupPositionController` (`arm_controller`) | `ros2_controllers` (`position_controllers`) | Moves the 4 claw joints to commanded angles | One message sets the whole claw at once, so both sides always move together |
| `joint_state_broadcaster` | `ros2_controllers` | Publishes `/joint_states` | Needed by robot_state_publisher, and gives teleop real joint feedback |
| `controller_manager spawner` | `controller_manager` | Loads and activates each controller at start-up | Standard way to start controllers from a launch file |
| `robot_state_publisher` | `robot_state_publisher` | URDF + joint states → TF, and publishes `/robot_description` | Standard: keeps TF consistent with the model |
| `create` | `ros_gz_sim` | Spawns the robot from `/robot_description` at the start pad | Spawns from the same URDF that RViz and ros2_control use |
| `parameter_bridge` | `ros_gz_bridge` | Copies `/clock` (and the sensors, later) from Gazebo to ROS | Configured with a YAML file, so it is clear exactly which topics cross over. **No pose topics are bridged** |
| `joint_state_publisher_gui` | `joint_state_publisher_gui` | Joint sliders, in the RViz-only view | Checking claw poses without running Gazebo |
| `assessment_bay` launches, `bay_checker` | `assessment_bay` (supplied) | World, objects, and the in-bay check | Supplied with the coursework. `bay_checker` is used **only for testing** |

The only node written for this project so far is `teleop_keyboard`. Autonomy nodes will
follow (see [Next steps](#12-next-steps)).

---

## 8. Testing and results

### Footprint and heights

Checked by forward kinematics on the generated URDF, using the collision shapes:

| Check | Result | Limit |
|---|---|---|
| Footprint, FOLDED | 0.42 × 0.43 m | 0.5 × 0.5 m |
| Highest point of pusher, arms and hooks | 0.14 m | below the 0.17 m LiDAR, below the cylinder's 0.20 m centre of mass |
| LiDAR scan plane | 0.17 m | below the small sphere's top (0.20 m) |
| Camera height | 0.70 m | above the large sphere (0.60 m) |

All four claw joints reach every mode in Gazebo (checked on `/joint_states`).

### Delivery trials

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
left, because spheres never stop rolling here (see [limitations](#11-known-limitations)).

### The large-sphere hold test

Holding the large sphere in HOLD_LARGE was tested driving straight, stopping hard, reversing,
and turning on the spot. Straight driving, hard stops and reversing all held. **Turning on the
spot did not**: the sphere repeatedly passed through the hooks. A Gazebo contact sensor on the
hooks showed the contact between the low hooks and the large sphere being lost and the sphere
then moving straight through them. Thicker hooks, rounded rails, a squeeze instead of a cage,
taller hooks and slower turns were all tried; none made it reliable. This is why the large
sphere is delivered with straight pushes and released before every turn.

---

## 9. Design history: v1 to v2

The first design (v1, in the git history before the `redesign-v2` branch) had the same chassis
and V pusher, with two plain arms (one joint each, 0.05–0.30 m high) and the LiDAR at 0.36 m.

| v1 problem | v2 change |
|---|---|
| The V is only 6 cm deep and the arms were open at the front, so nothing stopped a rolling sphere leaving forward or sideways when the robot turned or stopped | A hook on each arm closes in front of the object, so it is boxed in on all four sides |
| The arms swept almost 190° and the wide mode was 0.79 m, leaving little room in the 1.0 m opening | Arms open only to 2.76 rad for the large sphere; the claw is 0.73 m wide when holding it |
| The arms reached 0.30 m high, so the LiDAR had to sit at 0.36 m, above the small sphere (top 0.20 m): the robot could not see the small sphere | Claw lowered to 0.02–0.12 m and pusher to 0.14 m, so the LiDAR drops to 0.17 m and sees all three objects |

The redesign was done on its own branch (`redesign-v2`) and merged once it was tested.

---

## 10. Assessment rules: how they are met

| Rule | How |
|---|---|
| No ground-truth positions in the robot's nodes | The bridge copies only `/clock` (sensors later). No `/pose/info`, `/dynamic_pose/info` or `/model/<object>/pose` topic is bridged or subscribed to by any robot node. `bay_checker` is used only to measure test results |
| Objects moved only by contact | The pusher, arms and hooks are ordinary collision shapes. No attach joints, no set-pose services, no plugins acting on the objects |
| 0.5 m × 0.5 m at spawn | 0.42 × 0.43 m folded; the claw unfolds only after spawn |
| Third-party nodes explained | [Section 7](#7-third-party-nodes-and-why-they-are-used) |
| World not modified | `sim.launch.py` includes the supplied `assessment_bay.launch.py` unchanged |

---

## 11. Known limitations

- **The large sphere can only be held on straight lines.** On on-the-spot turns it slips
  through the hooks in Gazebo (see [section 8](#the-large-sphere-hold-test)). It costs one extra
  repositioning move per change of direction.
- **Objects never stop rolling.** The spheres have almost no rolling resistance in this world,
  so a sphere released in the open drifts by a few centimetres per minute and can roll back out
  of the bay. Leave every sphere resting against a wall or another object.
- **Hooks against the back wall.** If the robot drives so far in that the hooks touch the back
  wall, they cannot open. Stop with the robot's centre around y = 1.95 m.
- **Teleop only, so far.** The robot has no sensors running yet; autonomy is planned (below).

---

## 12. Next steps

Each step on its own branch, merged into `main` only when it works:

1. **Sensors.** LiDAR (`/scan`) and camera (`/camera/image`) Gazebo plugins, bridged to ROS
   and shown in RViz.
2. **SLAM.** Build a map of the empty arena (`spawn_objects:=false`) with `slam_toolbox`, so
   the objects are not baked into the map as walls.
3. **Navigation.** Localise on the saved map (AMCL) and drive to goals with Nav2, using only
   LiDAR and odometry.
4. **Autonomous delivery.** Find objects as LiDAR points that are not on the map, identify them
   by colour with the camera (blue large sphere, red small sphere, green cylinder), then run the
   delivery sequences from section 5: small objects deep in the bay first, large sphere last.

---

## 13. Repository layout

```
pde4430_bot/
├── README.md
├── docs/
│   ├── claw_modes.png              top view of the claw modes (from the URDF)
│   └── rqt_graph.png               RQT graph of the running system
├── bot_description/
│   ├── urdf/bot.urdf.xacro         robot model: chassis, wheels, casters, pusher, claw, sensor bodies
│   ├── urdf/bot_ros2_control.xacro wheel (velocity) and claw (position) interfaces, gz_ros2_control plugin
│   ├── urdf/inertial_macros.xacro  mass/inertia macros for boxes, cylinders, spheres
│   ├── launch/display.launch.py    model in RViz with joint sliders
│   └── rviz/display.rviz
├── bot_control/
│   ├── config/bot_controllers.yaml diff drive, arm controller, joint state broadcaster
│   └── launch/controllers.launch.py start controllers, then fold the claw
├── bot_gazebo/
│   ├── launch/sim.launch.py        world + spawn + bridge + controllers
│   └── config/bridge.yaml          Gazebo ↔ ROS topics (only /clock for now)
└── bot_teleop/
    └── bot_teleop/
        ├── teleop_keyboard.py      keyboard teleop node
        └── keyboard.py             raw terminal key reader
```

---

## 14. Credits

- `inertial_macros.xacro` is taken from the PDE4430 lab example robot (`pushbot_description`),
  used unchanged apart from its header comment.
- The `assessment_bay` world, object spawner and `bay_checker` are supplied with the coursework
  and are not modified.
- Standard ROS 2 packages used are listed in [section 7](#7-third-party-nodes-and-why-they-are-used).
