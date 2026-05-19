# microAMR: Research and educational platform for robot localization and state-estimation algorithms

This repository contains the software and firmware for a differential-drive Autonomous Mobile Robot (AMR). It connects a high-level ROS 2 localization system with low-level STM32 microcontroller motor control and sensor data communication over a UART serial interface.

---

## 1. Physical Constants & Robot Dimensions

These mechanical specifications are found into both the ROS 2 controller node and the URDF model:

* **Wheel Diameter:** 0.067 m (67 mm)
* **Wheel Radius:** 0.0335 m (33.5 mm)
* **Track Width (Distance between wheels):** 0.203 m (203 mm)
* **Encoder Resolution:** 900 ticks per revolution
* **Chassis Dimensions:** 0.205 m × 0.16 m × 0.033 m

---

## 2. UART Communication Layer

Data is exchanged across a USB-to-UART serial link (`/dev/ttyUSB0`) running at a baud rate of **115200**.

### Telemetry Packet (STM32 → ROS 2)
Sent automatically by the STM32 every 50ms (20Hz) as a comma-separated text string:
```text
D:<left_ticks>,<right_ticks>,<ax>,<ay>,<az>,<gx>,<gy>,<gz>\r\n
```

### Command Packet (ROS 2 → STM32)
Sent by ROS 2 whenever a new velocity command is received:
```text
M<left_speed>,<right_speed>\n
```
* **Speed Range:** Signed integers bounded from `-100` (full reverse) to `100` (full forward).

---

## 3. STM32 Firmware Core (main.c)

The microcontroller coordinates hardware peripherals using the STM32 HAL framework:

### 32-Bit Tick Accumulators
The hardware encoder timers (`TIM3` and `TIM4`) use 16-bit counters that overflow quickly during normal driving. To fix this, every 50ms the code calculates the signed change (`delta_l` and `delta_r`) since the last reading and adds it to 32-bit signed variables (`left_total` and `right_total`). This prevents overflow errors.

### Motor Control Function (`Set_Motors`)
Converts the `-100` to `100` speed commands into hardware outputs:
* **PWM Generation:** Maps the absolute command magnitude linearly to a `0` to `999` pulse width range using `TIM2` (Channel 1 for Right, Channel 2 for Left).
* **Direction Switching:** Toggles digital pins (`PA2` for Right, `PA3` for Left) to control motor spin direction based on positive or negative command signs.

### IMU Data
The BMI160 sensor is polled via **SPI** (`SPI2`). Every 50ms, it reads a consecutive 12-byte block containing raw 16-bit signed integers for the 3-axis accelerometer (`ax, ay, az`) and 3-axis gyroscope (`gx, gy, gz`).

---

## 4. ROS 2 Controller Node (`amr_controller_node.py`)

This node acts as the bridge between ROS 2 topics and raw serial text. It contains two main functions:

### `read_telemetry` (Runs at 50Hz)
Reads incoming serial text data, filters for the `D:` prefix, splits the CSV string, and processes the values:
* **Kinematics & Odometry:** Calculates differential-drive equations to find the robot's coordinates (x, y, and heading angle theta) using the encoder tick changes.
* **IMU Scaling & Calibration:** Converts raw gyro steps into radians per second (rad/s) using a scale factor of `0.000133` (for +/-250dps range) and applies a static zero-rate calibration offset of `75.7` to the Z-axis.
* **Publishers:** Broadcasts calculations over the `/odom/raw` (`nav_msgs/msg/Odometry`) and `/imu/data` (`sensor_msgs/msg/Imu`) topics.

### `cmd_vel_callback` (Triggered by Topic)
Listens to `/cmd_vel` (`geometry_msgs/msg/Twist`) movement requests and converts them into wheel actions:
* **Logic:** Combines requested linear velocity (x) and angular velocity (z) to determine individual left and right targets:
  * `left_wheel = linear.x - angular.z`
  * `right_wheel = linear.x + angular.z`
* **Scaling:** Multiplies the output by a scaling factor of `60`, clamps the final integers between `-100` and `100`, and writes the `M` text command to the serial port (PID to be implemented for accurate navigation).

---

## 5. URDF Robot Model Variables (`description.urdf`)

The robot description configures the physical tree layout for visualization in RViz and coordinates transform frames:

* **`base_link`**: The coordinate center of the robot, located on the ground directly between the center of the two main drive wheels.
* **`chassis`**: A fixed joint offset `0.0335 m` vertically above `base_link`. Visualized as a white box matching the real physical frame dimensions.
* **`left_wheel` / `right_wheel`**: Continuous rotational joints offset laterally at `+0.08 m` (Left) and `-0.08 m` (Right) along the Y-axis. Represented as black cylinders with a radius of `0.0335 m`.
* **`caster_wheel`**: A fixed structural point set `0.104 m` forward along the X-axis to stabilize the front of the vehicle.
* **`imu_link`**: Mounting coordinate offsets (x=0.056, y=-0.038, z=0.05 m) including mounting roll/pitch compensation angles (r=-0.0293, p=0.1608 rad) found using /utils/robot_offset.py and static tests (because IMU is not perfectly flat).

---

## 6. How to Build and Run

### Workspace
```bash
cd ~/ros2_ws
colcon build --packages-select amr_base
source install/setup.bash
```

### Launch Sequence

1. **Start the Control Node:**
   ```bash
   ros2 run amr_base amr_controller
   ```
2. **Launch RViz**
   ```bash
   ros2 launch amr_base description.launch.py
   ```
3. **Run the Extended Kalman Filter:**
   ```bash
   ros2 run robot_localization ekf_node --ros-args --params-file src/amr_base/config/ekf.yaml
   ```
4. **Run teleop Package to Control the Robot**
   ```bash
   ros2 run teleop_twist_keyboard teleop_twist_keyboard
   ```