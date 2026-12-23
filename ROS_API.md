# ROS 2 API

## `husarion_ugv_crsf_interfaces`

Contains custom message definitions for the `husarion_ugv_crsf_teleop` node. Currently, it only contains the `LinkStatus` message.

## `husarion_ugv_crsf_teleop`

The main package for controlling robots using a CRSF compatible remote control. A receiver should be connected to the robot's computer via USB-UART converter or be integrated as a hardware USB dongle. The CRSF protocol parser is implemented based on the following [specification](https://github.com/crsf-wg/crsf/wiki).

### Launch Files

- `teleop.launch.yaml`: Launches crsf_teleop_node node. Automatically respawns node if a remote controller is connected. Parameters files are loaded in order, a later file overriding an earlier one: `common.yaml`, `robot/<robot_model>.yaml`, `radio/<radio>.yaml` and `params_file`.

#### Parameters

- `config_dir` [*string*, default: **`$(find-pkg-share husarion_ugv_crsf_teleop)/config`**]: Directory with the parameters files.
- `robot_model` [*string*, default: **`$ROBOT_MODEL_NAME`**, or **`panther`** if not set]: Robot model, one of `panther`, `lynx`.
- `radio` [*string*, default: **`tx16s`**]: Remote control, one of `tx16s`, `t8l`.
- `params_file` [*string*, default: **`<config_dir>/custom.yaml`**]: Path to a parameters file loaded last, overriding all other parameters.
- `namespace` [*string*, default: **`$ROBOT_NAMESPACE`**]: Namespace for the node.

### Configuration Files

- [`common.yaml`](./husarion_ugv_crsf_teleop/config/common.yaml): Parameters shared by all robots and remote controls.
- [`robot/panther.yaml`](./husarion_ugv_crsf_teleop/config/robot/panther.yaml), [`robot/lynx.yaml`](./husarion_ugv_crsf_teleop/config/robot/lynx.yaml): Speed presets of the Panther and Lynx robots.
- [`radio/tx16s.yaml`](./husarion_ugv_crsf_teleop/config/radio/tx16s.yaml), [`radio/t8l.yaml`](./husarion_ugv_crsf_teleop/config/radio/t8l.yaml): Channel mapping of the RadioMaster TX16S and T8L remote controls.
- [`custom.yaml`](./husarion_ugv_crsf_teleop/config/custom.yaml): User parameters, empty by default.

### ROS Nodes

#### crsf_teleop_node

Translates received CRSF commands to velocity commands for the robot.

It is also available as the composable node `husarion_ugv_crsf_teleop::CrsfTeleopNode`. If the receiver is unplugged, the node publishes a zero velocity command and keeps trying to reopen the serial port every 2 seconds.

The following channels are used for controlling the robot via the TX16S remote control:

- Channel 2 - Right gimbal up/down - forward/backward velocity (configurable via `linear_velocity_channel`)
- Channel 4 - Left gimbal left/right - turning (angular) velocity (configurable via `angular_velocity_channel`)
- Channel 5 - SF switch - emergency stop (configurable via `e_stop_channel`)
- Channel 7 - SA switch (down position) - silence `cmd_vel` messages, allows other nodes to control the robot while enabling e_stop functionality (configurable via `cmd_vel_silence_channel`)
- Channel 11 - SG switch - tristate switch, selects robot speed (configurable via `speed_preset_channel`)

##### Publishes

- `cmd_vel` [*geometry_msgs/Twist*]: Publishes velocity commands to the robot.
- `link_status` [*panther_crsf_teleop_msgs/LinkStatus*]: Describes a radio link status between the remote control and the robot. Parameters are described in the [CRSF_FRAMETYPE_LINK_STATISTICS frame documentation](https://github.com/crsf-wg/crsf/wiki/CRSF_FRAMETYPE_LINK_STATISTICS).
- `crsf_channel<N>/float` [*std_msgs/Float32*]: Channel value in range [-1.0, 1.0], if `aux_channels.ch<N>` is `float`.
- `crsf_channel<N>/bool` [*std_msgs/Bool*]: Switch state, if `aux_channels.ch<N>` is `bool`.

##### Subscribes

- `battery/battery_status` [*sensor_msgs/BatteryState*]: Robot battery state, sent to the remote control as telemetry if `send_telemetry` is enabled.
- `hardware/e_stop` [*std_msgs/Bool*]: Robot emergency stop state, sent to the remote control as telemetry if `send_telemetry` is enabled.

##### Service Clients

- `hardware/e_stop_trigger` [*std_srvs/Trigger*]: Triggers an emergency stop.
- `hardware/e_stop_reset` [*std_srvs/Trigger*]: Resets an emergency stop.
- `crsf_channel<N>/set_bool` [*std_srvs/SetBool*]: Called with the switch state whenever it changes, if `aux_channels.ch<N>` is `set_bool`.
- `crsf_channel<N>/trigger` [*std_srvs/Trigger*]: Called when the switch is turned on, if `aux_channels.ch<N>` is `trigger`.
- `crsf_channel<N>/empty` [*std_srvs/Empty*]: Called when the switch is turned on, if `aux_channels.ch<N>` is `empty`.

##### Parameters

- `serial_port` [*string*, default: **/dev/ttyUSB0**]: Serial port to which the CRSF receiver is connected.
- `baudrate` [*int*, default: **576000**]: Baudrate of the serial port.
- `e_stop_republish` [*bool*, default: **False**]: Rebroadcasts asserted emergency stop signal once per second. Will override other emergency stop sources.
- `send_telemetry` [*bool*, default: **False**]: Sends the robot state to the remote control once per second. On EdgeTX remote controls the battery state is shown as the `RxBt` (voltage), `Curr` (current), `Capa` (used capacity) and `Bat%` (remaining charge) telemetry sensors, and the emergency stop state as the `FM` (flight mode) sensor, `E-STOP` or `READY`. A change of the emergency stop state is sent immediately. The node also answers CRSF device pings with its `robot_name`, used by remote control widgets to recognize the robot. Enabled in `common.yaml`.
- `robot_name` [*string*, default: **husarion_ugv**]: Robot name sent to the remote control in answer to a device ping, if `send_telemetry` is enabled. Set to `panther` or `lynx` in `robot/<robot_model>.yaml`.
- `linear_velocity_channel` [*int*, default: **2**]: RC channel (1-based, 1-16) of the stick controlling linear velocity.
- `angular_velocity_channel` [*int*, default: **4**]: RC channel (1-based, 1-16) of the stick controlling angular velocity.
- `e_stop_channel` [*int*, default: **5**]: RC channel (1-based, 1-16) of the emergency stop switch.
- `enable_cmd_vel_silence_switch`[*bool*, default: **False**]: Enables remote to disable publishing `cmd_vel` messages on demand. Can be used as a remote emergency stop when using other nodes to control the robot.
- `cmd_vel_silence_channel` [*int*, default: **7**]: RC channel (1-based, 1-16) of the `cmd_vel` silence switch.
- `linear_speed_presets` [*double_array*, default: **[0.5, 1.0, 2.0]**]: Selectable robot maximum linear speed for `cmd_vel` topic.
- `angular_speed_presets` [*double_array*, default: **[0.5, 1.0, 2.0]**]: Selectable robot maximum angular speed for the `cmd_vel` topic.
- `speed_preset_channel` [*int*, default: **11**]: RC channel (1-based, 1-16) of the tri-state switch selecting the speed preset.
- `aux_channels.ch<N>` [*string*, default: **""**]: Interface of auxiliary RC channel N (1-16): `set_bool`, `trigger`, `empty`, `float` or `bool`. Empty string leaves the channel unused. Channels used by other parameters are rejected.
