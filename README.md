# ANVIL SUMO

Autonomous competitive sumo robot project. This repository combines Mamoun Al Amer's
mechanical workshop files, the final purchasing list, documentation, and a starting simulation for developing the competition strategy before hardware is complete.

**Simulation target:** Ubuntu 22.04, ROS 2 Humble, Gazebo Fortress (Ignition Gazebo 6).

**Hardware target:** Classic Arduino Nano (ATmega328P, AVR), native Arduino C/C++. Python runs only on the simulation computer, not on the Nano.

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
| `firmware/anvil_nano/` | Native Arduino C++ strategy and read-only sensor commissioning sketch |
| `firmware/anvil_robot/` | Match firmware: LQR heading control, strategy, gyro and motor output (locked off by default) |
| `control/lqr_heading.m` | LQR gain design for MATLAB or Octave |
| `firmware/tests/` | Host C++ tests for the portable decision logic |
 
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
Start with search, align, push and edge avoidance. The native C++ port in `firmware/anvil_nano/strategy.h` implements the same state priorities without ROS, Python, dynamic allocation or floating-point arithmetic. Keep the two implementations aligned as the competition strategy evolves.

```bash
python3 -m unittest discover -s simulation/anvil_sim/tests -v
```

## Real robot: Arduino Nano (ATmega328P)

The classic Nano has 32 KB flash and 2 KB SRAM. Use the Arduino IDE and the Arduino AVR Boards core, not MicroPython or ROS on this microcontroller. Python remains a useful Gazebo-side prototyping tool.

### Architecture

- Simulation: Gazebo virtual sensors -> ROS adapter -> Python decision logic -> simulated `cmd_vel`.
- Hardware: physical IR/edge sensors -> Arduino C++ decision logic -> desired motion targets -> future calibrated motor adapter.
- The C++ API is independent of sensor hardware and uses Boolean detection flags plus a validity flag. It returns signed linear speed (mm/s) and yaw rate (mrad/s); those targets are **not** PWM values.
- The real digital IR flags cannot rank two simultaneous side detections by distance as the simulated laser scans can. The C++ port chooses left on a tie; measure detection ranges and tune the policy.
- The second Nano listed in the BOM is not required by this starter; a single Nano can read the seven candidate channels. Its actual pin assignment and role are provisional.

### First hardware milestone: read-only diagnostic

1. Disconnect motor power and confirm the sensor power, output voltage, ground/reference, output type (including any required pull-up) and polarity for each actual board before wiring to the Nano. Never connect a high-voltage sensor output or the LiPo directly to an I/O pin.
2. Open `firmware/anvil_nano/anvil_nano.ino` in the Arduino IDE. Select **Arduino Nano** in Arduino AVR Boards, ATmega328P processor, and the correct USB port. For a compatible clone that requires the old bootloader, select that option if normal upload fails.
3. The initial diagnostic pin proposal is JS200XF front D2, MZ80 left D4, MZ80 right D7; QTR1A front-left A0, front-right A1, rear-left A2, rear-right A3. Confirm the purchased modules' electrical interfaces before using these assignments.
4. Verify/compile, upload to the USB-powered board, and open Serial Monitor at 115200 baud. Record all seven raw inputs on actual black and white ring surfaces and with/without an opponent.
5. Set each QTR threshold and polarity and each IR polarity from those measurements, then set `SENSORS_CALIBRATED = true` to inspect proposed strategy states. The original Pololu QTR-1A typically reads lower voltage over a reflective white surface; verify the purchased boards at their installed height.

The diagnostic sketch never configures or drives motor pins, even after calibration. The startup flag does not prove sensor health. A real motor adapter requires verified IBT-4 control truth table, pin assignments, safe startup/stop hardware, current and power checks, a measured PWM-to-wheel-speed mapping and restrained commissioning. Do not use the simulated speeds as raw PWM. No automatic physical movement is enabled by this firmware.

### Match firmware: `firmware/anvil_robot/`

`brain.h` picks a drive voltage and heading target, `heading_lqr.h` turns the robot to it at 200 Hz
using the gyro, and `anvil_robot.ino` handles the hardware. Motors stay off until `MOTORS_ENABLED = true`.

Needs two parts that are not in the BOM: an MPU6050 gyro and a push button.

| Pin | Connection |
|---|---|
| D9, D10 | Left IBT-4 IN1, IN2 |
| D3, D11 | Right IBT-4 IN1, IN2 |
| D2 / D4 / D7 | JS200XF front / MZ80 left / MZ80 right |
| D8 | Start/stop button to GND |
| A0 / A1 / A2 / A3 | QTR1A front-left / front-right / rear-left / rear-right |
| A4, A5 | MPU6050 SDA, SCL |

Add a 10 k resistor from each IBT-4 input to GND, so the motors stay off while the Nano boots.

Commissioning order:

1. Motors locked off: check every sensor in the Serial Monitor (115200) and set `EDGE_THRESHOLD`.
2. Turn the robot left by hand: heading must increase. If not, set `GYRO_SIGN = -1`.
3. Wheels off the ground, `MOTORS_ENABLED = true`, `MAX_DUTY = 60`: check directions, set `FLIP_LEFT` / `FLIP_RIGHT`.
4. On the ring: raise `MAX_DUTY` in steps up to 250.
5. Weigh the robot, update `m` in `control/lqr_heading.m`, run it and paste the new gains.

Match simulator (runs the real `brain.h` and `heading_lqr.h` on a simplified robot and a passive block):

```bash
g++ -std=c++14 -O2 firmware/tests/match_sim.cpp -o /tmp/match_sim && /tmp/match_sim
```

The Gazebo controller still uses the original `strategy.py`; the new strategy is not ported to it yet.

### Test the portable logic on a PC

```bash
g++ -std=c++11 -Wall -Wextra -Werror -pedantic firmware/tests/test_strategy.cpp -o /tmp/anvil_strategy_test
/tmp/anvil_strategy_test
```

Host tests cover all 128 binary detection combinations in calibrated and uncalibrated states (256 cases). The C++ core passes; the Arduino board build and physical I/O remain to be verified.

References: [Arduino Nano specifications](https://store.arduino.cc/products/arduino-nano), [QTR analog sensor behavior](https://www.pololu.com/docs/0J13/3).

## Status

- Original STEP geometry tessellated in metres; CAD mounting hole positions used for virtual wheel axes.
- Wheel dimensions from BOM. Separation, mass, collisions, friction, motor behavior and sensors are approximate.
- Nine logic tests and file/reference checks pass. ROS 2 Humble, Fortress and a GPU rendering context are not available in the authoring environment, so live execution and the colcon build still require verification on your machine.
- A native C++ strategy and motor-disabled diagnostic sketch are included for the Nano. `firmware/anvil_robot/` adds motor output, locked off by default. Both sketches compile for the ATmega328P; bench tests remain pending.

References: [Fortress differential drive](https://gazebosim.org/docs/fortress/moving_robot/), [Fortress sensors](https://gazebosim.org/docs/fortress/sensors/), [ROS/Gazebo compatibility](https://gazebosim.org/docs/harmonic/ros_installation/).

The owner retains rights in the original project designs and media. No open-source or redistribution license is assumed.
