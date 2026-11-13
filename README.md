# Victron BMV-700 battery monitor for ROS 2

Reads the passive VE.Direct text stream and publishes `sensor_msgs/msg/BatteryState`. The BMV-700 is a battery monitor; this package does not control a BMS or change device settings. Target platform: Linux with ROS 2 Jazzy. Other ROS 2 distributions have not been validated.

## Hardware

Connect the monitor using a suitable VE.Direct-to-USB interface and grant the user access to the serial device. Victron recommends an isolated interface; VE.Direct uses TTL signalling and must not be connected directly to an RS-232 port. The software uses 19200 baud, 8N1, no flow control. VE.Direct-to-RS232 adapters may require DTR/RTS power and have not been validated with this driver.

## Build and run

```bash
source /opt/ros/jazzy/setup.bash
cd <ros2_workspace>
colcon build --packages-select victron_energy_bmv_700
source install/setup.bash
ros2 launch victron_energy_bmv_700 battery_monitor.launch.py port:=/dev/ttyUSB0 design_capacity:=100.0
ros2 topic echo /victron_energy_bmv_700/status
```

Parameters: `port` (default `/dev/ttyUSB_BATTERY`), `design_capacity` (nominal Ah, default `50.0`), and `data_timeout` (seconds, default `5.0`). Both numeric parameters must be positive and finite. The node reconnects automatically. A timeout or disconnection after valid data publishes an unavailable message (`present=false`, measurements `NaN`); new valid data restores publication.

The topic `~/status` contains voltage in V, signed current in A, SOC as a fraction from 0 to 1, and temperature in °C when supplied. `design_capacity` is configured, not measured; actual `capacity` and `charge` remain unknown (`NaN`). Serial number is populated only from `SER#`; PID is not a serial number. Alarm bits are mapped to health when one supported cause is unambiguous. Unknown fields are ignored. The device's time-to-go is not published. The old Robotnik state topic and the toggle service documented by the ROS 1 README are not provided.

Frames are accepted only after checksum validation. VE.Direct can transmit multiple blocks with different fields; validated values are combined until communication becomes stale, when they are cleared. This driver does not issue HEX commands. Hardware validation against the monitor display or VictronConnect is still required.
