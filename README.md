# ANVIL SUMO

Autonomous competitive sumo robot project. This repository combines Mamoun Al Amer's
mechanical workshop files, the final purchasing list, documentation, and a starting simulation for developing the competition strategy before hardware is complete.

**Target:** Ubuntu 22.04, ROS 2 Humble, Gazebo Fortress (Ignition Gazebo 6).

## Repository layout

| Path | Content |
|---|---|
| `hardware/cad/3d_step/metal.step` | Original folded chassis STEP |
| `hardware/cad/CNC/sheet.dxf` | Original sheet drawing; verify with workshop before cutting |
| `hardware/cad/dimensions/` | Original dimension and flat-pattern PDFs |
| `hardware/bom/Final_Sumo_Purchase_List.xlsx` | Final bill of materials, including two Titan motors, 2200 mAh LiPo and XL4015 buck converter |
| `docs/Guide.pdf` | Project and fabrication guide |
| `docs/media/` | Compressed playback copy of the original explanation video (same resolution, duration and audio; original retained in the supplied project ZIP) |
| `simulation/anvil_sim/` | Fortress-compatible SDF, meshes, world, bridge, ROS 2 launch and controller |
 
The final purchase list totals JD 266.40 (from the supplied spreadsheet; excludes any unlisted fabrication costs).
The source CAD, drawings and BOM are retained unchanged. Do not release the chassis for fabrication until the checks in the guide are complete.

## Quick start

Prerequisites: Ubuntu 22.04 with ROS 2 Humble installed and sourced. Use the default Humble/Fortress pairing, not Gazebo Classic or Harmonic.

```bash
source /opt/ros/humble/setup.bash
sudo apt update
sudo apt install ros-humble-ros-gz python3-colcon-common-extensions
ign gazebo --versions
```

Build from the repository root:

```bash
colcon build --base-paths simulation --symlink-install
source install/setup.bash
ros2 launch anvil_sim training.launch.py
```

Gazebo starts with ANVIL on a training ring, a movable practice opponent, two simulated wheels,
three virtual opponent sensors and four virtual edge sensors. The launch file starts the ROS bridge,
but autonomous movement is opt-in.

In a new terminal at repository root:

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 topic list
ros2 topic echo /anvil/ir/front --once
ros2 topic pub --once /anvil/cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.15}}"
ros2 topic pub --once /anvil/cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.0}}"
```

Check that the robot moves and stops, then verify all seven simulated sensor topics. Calibrate edge brightness before running autonomous logic. Do not run multiple velocity publishers at once.

```bash
ros2 run anvil_sim sumo_controller.py
```

After Ctrl+C, publish zero velocity as shown above. Check `simulation/anvil_sim/README.md` for
manual Ignition commands, topics, tuning and limitations.

### No-colcon option

If you just want to open Gazebo:

```bash
bash simulation/anvil_sim/scripts/run_sim.sh
```

Start the bridge in another sourced terminal with:

```bash
bash simulation/anvil_sim/scripts/run_bridge.sh
```

## Develop the strategy

Edit `simulation/anvil_sim/scripts/strategy.py` (ROS-independent decisions).
The ROS adapter `sumo_controller.py` reads the virtual sensors and sends linear/angular velocity.
Start with search, align, push, and edge avoidance; later add matched Arduino firmware and calibrated physics.

```bash
python3 -m unittest discover -s simulation/anvil_sim/tests -v
```

## Status

- Original STEP geometry tessellated in metres; CAD mounting hole positions used for virtual wheel axes.
- Wheel dimensions from BOM. Separation, mass, collisions, friction, motor behavior and sensors are approximate.
- Nine logic tests and file/reference checks pass. ROS 2 Humble, Fortress and a GPU rendering context are not available in the authoring environment, so live execution and the colcon build still require verification on your machine.
- This is simulation only. No real-robot movement commands or firmware are included.

References: [Fortress differential drive](https://gazebosim.org/docs/fortress/moving_robot/), [Fortress sensors](https://gazebosim.org/docs/fortress/sensors/), [ROS/Gazebo compatibility](https://gazebosim.org/docs/harmonic/ros_installation/).

The owner retains rights in the original project designs and media. No open-source or redistribution license is assumed.
