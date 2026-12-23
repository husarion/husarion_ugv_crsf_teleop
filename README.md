# husarion_ugv_crsf_teleop

## Getting started

To run the RadioMaster TX16S, you must meet certain requirements listed below:

### Software

- [**Docker Engine and Docker Compose**](https://docs.docker.com/engine/install/).
- Device with Linux based OS (e.g. robot, laptop).

### Hardware

- Hardware receiver dongle (ELRS receiver with an integrated USB to UART converter) connected to a USB port of the User Computer.

## Demo

[husarion_ugv_crsf_teleop](https://github.com/husarion/husarion_ugv_crsf_teleop) package creates a ROS 2 node, allowing control of the ROS-powered mobile and manipulation robots with a CRSF compatible RC remote such as RadioMaster TX16S. `crsf_teleop` node converts received CRSF packets from the receiver dongle to `geometry_msgs/Twist` message type in order to provide velocity commands for the robot.

The result of this demo will be the publication of a velocity messages on the ROS topic `/cmd_vel`. An example with a mobile robot will be described below.

### Start guide

#### 1. Setup udev rules

> [!WARNING] Husarion OS
> If you are using Husarion OS, you can skip this step as the udev rules are already set up.

To be able to distinguish between connected devices it is necessary to add a rule that aliases detected hardware dongle to a known symlink file.

Open (or create) the udev rules file:

```bash
sudo nano /etc/udev/rules.d/99-local.rules
```

Append the following line to the file:

```bash
ACTION=="add", ,ATTRS{interface}=="PAD02 Dongle", SYMLINK+="ttyUSBPAD"
```

Press <kbd>ctrl</kbd> + <kbd>o</kbd> and then <kbd>ctrl</kbd> + <kbd>x</kbd> to save and quit.

Reload rules by executing:

```bash
sudo udevadm control --reload-rules
sudo udevadm trigger
```

#### 2. Test receiver dongle

Connect receiver dongle to the USB port of the User Computer. You can verify that the device is detected by typing:

```bash
ls /dev | grep "ttyUSBPAD"
```

You should see a file named `ttyUSBPAD` in the output.

#### 3. Clone repository

```bash
git clone https://github.com/husarion/husarion_ugv_crsf_teleop.git
cd husarion_ugv_crsf_teleop
```

#### 4. Select robot and remote control

The robot is selected with the `ROBOT_MODEL_NAME` environment variable (`panther`, `lynx`), which is set on the robot from `/run/husarion/robot_config.env`, the same as for `husarion_ugv_ros`. If it is not set, Panther is used. The remote control is selected with the `RADIO` environment variable (`tx16s`, `t8l`), TX16S by default, e.g.:

```bash
export RADIO=t8l
```

The parameters are split into files in the `husarion_ugv_crsf_teleop/config` directory, which is mounted into the container:

- `common.yaml` - parameters shared by all robots and remote controls,
- `robot/<robot_model>.yaml` - speed presets of the robot,
- `radio/<radio>.yaml` - channel mapping of the remote control,
- `custom.yaml` - your own parameters, loaded last so they override all other files.

To change a parameter, add it to `custom.yaml`. A different file can be provided with the `params_file` launch argument.

#### 5. Start Docker service

```bash
docker compose up -d
```

You can view the logs of the running container by typing:

```bash
docker compose logs -f
```

After a successful connection to the RC remote, you should see the following message:

```bash
[panther.crsf_teleop]: Connected
[panther.crsf_teleop]: Link quality restored: 100%
```

### Result

Exec into running container:

```bash
docker compose exec -it husarion_ugv_crsf_teleop /bin/bash
```

Now you should see the relevant ROS 2 topic:

```bash
user@docker:~$ ros2 topic list
/panther/cmd_vel
/panther/link_status
/parameter_events
/rosout
```

Tilting sticks on the RC controller should result in `/cmd_vel` topic being updated with velocity commands. Namespace fields should be updated with used robot model name (e.g. `panther`).

```bash
ros2 topic echo /<namespace>/cmd_vel
```

Additionally, you can check the link status by echoing the `/link_status` topic:

```bash
ros2 topic echo /<namespace>/link_status
```

Sticks are mapped to the following axes:

- Left stick horizontal (channel 4): angular velocity
- Right stick vertical (channel 2): linear velocity

The stick channels can be remapped with the `linear_velocity_channel` and `angular_velocity_channel` parameters.

RC controller has some additional buttons that can be used for different functionalities:

- SG switch - tri-state switch, selects robot speed from values specified in the parameters yaml file (slow, normal, fast)
- SF switch - emergency stop
- SA switch (down position) - silence `cmd_vel` messages, allows other nodes to control the robot while enabling e_stop functionality

The channels used by the SF, SA and SG switches can be remapped with the `e_stop_channel`, `cmd_vel_silence_channel` and `speed_preset_channel` parameters.

The silence switch is enabled in `common.yaml`. To disable it, set `enable_cmd_vel_silence_switch: false` in `custom.yaml`.

Unused channels can be mapped to services and topics with the `aux_channels` parameter, e.g. in `custom.yaml`:

```yaml
/**:
  crsf_teleop:
    ros__parameters:
      aux_channels:
        ch9: set_bool  # calls crsf_channel9/set_bool service when the switch changes
        ch10: float  # publishes crsf_channel10/float topic with the channel value
```

## ROS node API

### Publishes

- `cmd_vel` [*geometry_msgs/Twist* or *geometry_msgs/TwistStamped*]: Command velocity, the type of the message depends on `cmd_vel_stamped` parameter.
- `link_status` [*husarion_ugv_crsf_interfaces/LinkStatus*]: CRSF link status.

### Service clients

- `hardware/e_stop_trigger` [*std_srvs/Trigger]: Trigger robot emergency stop.
- `hardware/e_stop_release` [*std_srvs/Trigger]: Release robot emergency stop.

### Parameters

- `port` [*string*, default: **/dev/ttyUSB0**]: CRSF receiver serial port".
- `baud` [*int*, default: **576000**]: CRSF receiver baud rate".
- `cmd_vel_stamped` [*bool*, default: **False**]: Publish cmd_vel as TwistStamped instead of Twist.
- `e_stop_republish` [*bool*, default: **False**]:  Rebroadcast asserted e-stop signal once per second
- `linear_velocity_channel` [*int*, default: **2**]: RC channel (1-based, 1-16) of the stick controlling linear velocity (right vertical on TX16S).
- `angular_velocity_channel` [*int*, default: **4**]: RC channel (1-based, 1-16) of the stick controlling angular velocity (left horizontal on TX16S).
- `e_stop_channel` [*int*, default: **5**]: RC channel (1-based, 1-16) of the emergency stop switch (SF on TX16S).
- `enable_cmd_vel_silence_switch` [*bool*, default: **False**]: Enable cmd_vel silence switch allowing other nodes to take control.
- `cmd_vel_silence_channel` [*int*, default: **7**]: RC channel (1-based, 1-16) of the cmd_vel silence switch (SA on TX16S).
- `linear_speed_presets` [*list[float]*, default: **[0.5, 1.0, 2.0]**]: Selectable robot maximum linear speed for cmd_vel in value range from 0.0 to 10.0.
- `angular_speed_presets` [*list[float]*, default: **[0.5, 1.0, 2.0]**]: Selectable robot maximum angular speed for cmd_vel in value range from 0.0 to 10.0.
- `speed_preset_channel` [*int*, default: **11**]: RC channel (1-based, 1-16) of the tri-state switch selecting the speed preset (SG on TX16S).
- `aux_channels.ch<N>` [*string*, default: **""**]: Interface of auxiliary RC channel N (1-16): `set_bool`, `trigger` or `empty` service client, or `float` or `bool` publisher, named `crsf_channel<N>/<interface>`. Empty string leaves the channel unused. Channels used by other parameters are rejected.
