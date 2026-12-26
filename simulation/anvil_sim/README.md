# ANVIL Gazebo starter simulation

This package uses the actual folded sheet-metal chassis in your `sumo.zip`.
It is a first simulation model, **not a validated digital twin or workshop drawing**.

## Target platform

- Gazebo Fortress (`ign gazebo`), Ubuntu 22.04, ROS 2 Humble for the optional bridge.
- Gazebo alone is enough for manual driving. ROS 2 is needed only for the Python controller.
- This is the Fortress-native version, not Gazebo Classic or Harmonic. Do not mix their plugins or message namespaces.

Official setup: https://gazebosim.org/docs/fortress/ros_installation/

Check installed versions:

```bash
lsb_release -ds
echo "$ROS_DISTRO"
ign gazebo --versions
```

If you already have ROS 2 Humble installed and sourced but do not have the ROS/Gazebo integration, install the standard Humble package:

```bash
sudo apt update
sudo apt install ros-humble-ros-gz
```

## 1. Start the world

Extract the ZIP, open a terminal in the extracted `simulation/anvil_sim` directory:

```bash
bash scripts/run_sim.sh
```

You should see the ANVIL chassis with a semi-transparent shell and visible electronics, two red wheels, a dark circular ring with a white boundary, and a red practice block. Simulation starts unpaused.

If the mesh is missing, verify `models/anvil/meshes/chassis.stl` exists and launch using the script (it adds the model resource path). If graphics fail, check your GPU driver / Ogre2 rendering; the edge and IR substitutes require a rendering engine.

## 2. Manual movement test (no ROS required)

With Gazebo running, open a second terminal:

```bash
ign topic -l
ign topic -t /anvil/cmd_vel -m ignition.msgs.Twist -p 'linear: {x: 0.15}, angular: {z: 0.0}'
```

Verify it moves forward. Stop immediately with:

```bash
ign topic -t /anvil/cmd_vel -m ignition.msgs.Twist -p 'linear: {x: 0.0}, angular: {z: 0.0}'
```

Then try a stationary turn, and stop again:

```bash
ign topic -t /anvil/cmd_vel -m ignition.msgs.Twist -p 'linear: {x: 0.0}, angular: {z: 0.8}'
ign topic -t /anvil/cmd_vel -m ignition.msgs.Twist -p 'linear: {x: 0.0}, angular: {z: 0.0}'
```

The DiffDrive plugin may retain the last published command, so always publish zero after a test. The GUI pause button also stops physics. Reset the world if the robot leaves the ring.

## 3. Bridge to ROS 2

In another terminal in the package root:

```bash
source /opt/ros/humble/setup.bash
bash scripts/run_bridge.sh
```

Check topics from a third sourced terminal:

```bash
ros2 topic list
ros2 topic echo /anvil/ir/front --once
ros2 topic echo /anvil/edge/front_left --once
ros2 topic echo /anvil/odom --once
```

| Topic | Type | Role |
| --- | --- | --- |
| /anvil/cmd_vel | geometry_msgs/msg/Twist | linear velocity (m/s), angular velocity (rad/s) |
| /anvil/odom | nav_msgs/msg/Odometry | simulated wheel odometry |
| /anvil/ir/front, /left, /right (all under /anvil/ir) | sensor_msgs/msg/LaserScan | narrow-beam range stand-ins for IR opponent detectors |
| /anvil/edge/front_left, front_right, rear_left, rear_right (all under /anvil/edge) | sensor_msgs/msg/Image | downward small cameras as reflectance sensor proxies |

Do not run multiple command publishers at the same time.

## 4. Start programming

In the third terminal, run logic tests (no ROS required):

```bash
python3 -m unittest discover -s tests -v
```

Then after verifying manual movement and that all seven topics publish:

```bash
python3 scripts/sumo_controller.py
```

Modify `scripts/strategy.py` to write your own search, align, push and boundary avoidance logic. It receives simulated detection values and returns desired linear and angular velocity. The ROS adapter handles topic I/O separately. This structure makes it easier to port the decision logic to your Arduino later.

The starter controller waits for all seven fresh sensor streams. Before testing autonomous behavior, inspect the edge camera images / brightness on the black floor and white stripe. Tune the brightness threshold, pose, and range thresholds as needed. Example threshold override:

```bash
python3 scripts/sumo_controller.py --ros-args -p white_threshold:=150.0
```

If the controller reports WAIT_OR_STALE_SENSOR, check sensor topic output and the bridge. Ctrl+C the node, then manually send zero velocity as shown earlier. This starter is simulation-only, not a hardware safety system.

## Geometry and assumptions

| Item | Value |
| --- | --- |
| Original chassis | actual STEP (one valid solid), tessellated visual mesh; not altered |
| Original envelope | approx. 197.97 mm width × 173.98 mm depth × 86.10 mm height |
| Axis direction | CAD +Y becomes sim +X (forward); CAD -X becomes sim +Y (left); +Z up |
| Axle | CAD Y = 42.875 mm, Z = 24.542 mm, from two shaft openings |
| Wheels | two 52 × 30 mm cylinders derived from the BOM |
| Wheel center distance | 141 mm, estimated from 110 mm plate separation and 0.5 mm gap per side |
| Bottom clearance | ~1.46 mm from shaft center and wheel radius; adjustable |
| Robot mass | provisional 1.5 kg (1.3 kg body incl. electronics + 0.10 kg per wheel) |
| Ring | provisional 1.54 m diameter, 50 mm stripe; confirm competition rules |
| Opponent | simple movable 0.8 kg practice block |
| Contact | simplified box and skid collisions; not exact contact geometry |
| Drive | differential velocity control, idealized wheel effort and acceleration limits |
| Sensors | three narrow-beam GPU lidars, four tiny downward cameras; positions and responses are approximate |

The supplied STEP contains only the metal body, so motors, wheels, electronics, mass distribution, sensor poses, friction and motor behavior must be checked against the finished assembly. Wheel and skid friction are initial settings; no traction accuracy is claimed. The simulated camera brightness and virtual sensor ranges do not reproduce the optics or analog electronics of a QTR1A/MZ80/JS200XF. Use the model for strategy development first; measure the real robot before tuning speed or torque.

This package was checked for valid geometry, triangle bounds, XML structure, local mesh references, topic consistency and strategy unit tests. Gazebo and ROS 2 are not installed in the execution environment used to build it, so live rendering, plugin loading, physics and ROS integration are not yet verified. Run the manual movement and topic checks before calling it operational.

## Visible sensors and electronics

The original metal STEP is retained; its Gazebo visual is 60% transparent for inspection. All added components are simplified colored visual geometry in `models/anvil/model.sdf`, not mechanically verified CAD or an electrical circuit model.

| Component | Qty | Simulation representation |
| --- | ---: | --- |
| JS200XF front opponent sensor | 1 | Rectangular optical housing at the front CAD opening; narrow-beam range proxy |
| MZ80 side opponent sensor | 2 | Yellow cylindrical housings at the side openings; horizontal range proxies aligned to the housing faces |
| QTR1A edge sensor | 4 | Red boards at existing virtual edge sensor positions; downward camera proxies |
| Titan 12 V DC gearmotor | 2 | Motor cans, gearheads and shafts |
| IBT-4 H-bridge | 2 | Blue 48 × 44 mm boards with simplified heatsinks and terminals |
| LiPower 3S 2200 mAh battery | 1 | Battery pack and XT60 visual |
| Arduino Nano | 2 | PCB envelopes, headers and USB port; the second board may be a spare |
| XL4015 buck converter | 1 | Red board, coil, terminals and capacitors |
| Voltage tester, power switch, fuse holder | 1 each | Approximate colored visual envelopes |

Only the front and side IR locations were aligned to the identified STEP apertures. The internal layout, component sizes, QTR board mounts and switch placement are provisional and require a real assembly fit check. The side optical axes use a horizontal approximation. The off-board charger and spare fuse assortment are not modeled.

All seven ROS sensor topic names remain unchanged. The three IR positions were adjusted to match the new visible sensor faces. The original collision geometry, mass properties, joints, edge sensor poses and drive plugin are unchanged. A static mesh-ray intersection check confirmed that the lidar sample rays and downward camera center rays do not hit the original chassis at their new/existing poses; this does not establish real optical performance or runtime Gazebo sensor behavior.

## Next development steps

1. Spawn and drive with velocity commands.
2. Verify the four boundary inputs and three opponent inputs.
3. Tune strategy on the practice opponent (edge behavior takes priority).
4. Replace the block with a second controlled robot and add randomized starts.
5. Measure the physical ANVIL, then tune simulation physics and port the strategy to Arduino.

References:
- https://gazebosim.org/docs/fortress/moving_robot/
- https://gazebosim.org/docs/fortress/sensors/
- https://gazebosim.org/docs/fortress/ros_installation/
