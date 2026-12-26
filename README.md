**English** | [Deutsch](README.de.md)

# edu_drive_ros2 (DBG-Robots fork for the LümmelBot)

**For everything about the software itself (installation, setup of the Raspberry Pi, parameters, kinematics, troubleshooting) see the original repository: [EduArt-Robotik/edu_drive_ros2](https://github.com/EduArt-Robotik/edu_drive_ros2).** This fork follows it and only adds the changes listed below.

Hardware, CAD and documentation of the robot: [LuemmelBot](https://github.com/DBG-Robots/LuemmelBot).

## What it does

ROS 2 driver for EduArt's motor controllers, adapter board and power management board, connected over CAN. It turns velocity commands into wheel speeds for differential, skid steer or mecanum robots and publishes odometry (with tf), IMU data and the state of the boards.

| | |
|---|---|
| Input | `geometry_msgs/Twist` (default topic `vel/teleop`), `sensor_msgs/Joy` |
| Output | odometry and tf, `imu`, `rpm`, `enabled`, `temperature`, `voltageAdapter`, `voltagePwrMgmt`, `currentPwrMgmt` |
| Services | `enable`, `reset_odometry` |
| Configuration | `parameter/edu_drive.yaml` (all parameters are explained in the original README) |

```bash
ros2 launch edu_drive_ros2 edu_drive.launch.py
```

After start the drive is disabled until the `enable` service is called.

## Changes in this fork

Based on the upstream state of 2026-12-07.

- **Controller profiles.** The joystick mapping is a profile (`teleop.*` parameters) instead of a fixed one. `ros2 run edu_drive_ros2 setup_controller.py --name <name>` asks you to move sticks and press buttons and writes `~/.config/luemmelbot/controllers/<name>.yaml`. The launch file loads the file named by `EDU_CONTROLLER_PROFILE`, or `controllers/radiomaster.yaml`.
- **Velocity topic.** `cmdVelTopic` sets the topic for `Twist` commands. A leading `/` makes it independent of the namespace.
- **Battery state.** For the 16-cell NiMH pack the state of charge is estimated from the pack voltage and published as `sensor_msgs/BatteryState` on `battery` and as a percentage on `batteryPercent`. Parameters are under `battery.*`. The temperature is not available, because the board does not expose the NTC.
- **Six-wheel robot.** `parameter/edu_drive.yaml` describes the LümmelBot with three motor controllers (front, middle, rear) and skid steer kinematics. Values marked `TEMP` in the file are temporary. The node runs as `luemmelbot_node` in the namespace `luemmelbot`, `EDU_ROBOT_NAMESPACE` overrides it.

## Planned

Changes we work on or want to add are listed here before they are merged.

- (nothing yet)

## License

The license of the original applies (BSD-3-Clause).
