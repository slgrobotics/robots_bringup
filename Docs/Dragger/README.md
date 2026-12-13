**Back to** [Wiki](https://github.com/slgrobotics/articubot_one/wiki)

## Dragger Notes

```
/ˈdrægər/ Other forms: draggers. Definitions of dragger. noun.
 someone who pulls or tugs or drags in an effort to move something.
 well, this robot drags his casters across the lawn...
```

**Contents:**

- [Raspberry Pi 5 ("dragger") Build and Run Instructions](#raspberry-pi-5-dragger-build-and-run-instructions)
  - [STL-19P or LD14 LIDAR setup](#stl-19p-or-ld14-lidar-setup)
  - [GPS setup](#gps-setup)
  - [Making USB devices persistent](#making-usb-devices-persistent)
  - [IMU Driver](#imu-driver)
  - [Battery monitoring package](#battery-monitoring-package)
- [Installing additional navigation components](#installing-additional-navigation-components)
  - [Differential Drive Control setup](#differential-drive-control-setup)
    - [Note: Arduino Mega 2560 should be on /dev/ttyACM0](#note-arduino-mega-2560-should-be-on-devttyacm0)
  - [Environment variables setup](#environment-variables-setup)
  - [Build and deploy robot's components](#build-and-deploy-robots-components)
  - [Run the robot (on-board Raspberry 5 8GB)](#run-the-robot-on-board-raspberry-5-8gb)
  - [Optional: Create a Linux service for on-boot autostart](#optional-create-a-linux-service-for-on-boot-autostart)

-------------

Dragger photos are here: https://photos.app.goo.gl/eAdKiD7YYnL9Vou6A

If you want to browse the robot's code, look here: https://github.com/slgrobotics/articubot_one

Dragger is a *"larger Turtlebot"* - running all ROS2 nodes on-board. Only RViz2 runs on a desktop "ground station" computer. On board Dragger has a Raspberry Pi 5 ("dragger") [and an "FPV Drone" TV camera. - TBD].

The robot's Raspberry Pi 5 (8GB) runs sensor drivers (GPS, LD14 LIDAR and MPU9250), Differential Drive Control (inspired by Articulated Robotics), SLAM Toolkit and Nav2. Arduino Mega 2650 drives the wheels and reports encoder readings over serial.

**Note:** You can just run the Dragger robot in Gazebo sim on a Desktop machine (no robot hardware required) - 
refer to [this section](https://github.com/slgrobotics/robots_bringup/blob/main/Docs/ROS-Jazzy/README.md#build-articubot_one-robot-codebase)

## Raspberry Pi 5 ("dragger") Build and Run Instructions

Dragger has _Ubuntu 26.04 Server (64 bit)_ and _ROS2 Lyrical Base_ installed - see https://github.com/slgrobotics/robots_bringup/tree/main/Docs/Ubuntu-RPi for instructions.

Dragger and Plucky both have two Arduino boards: one drives the Ultrasonic Parking Sensor - while the main Arduino Mega 2560 drives the wheels and combines all sensor data into a single serial stream for Raspberry Pi Dragger.

Dragger and Plucky use a parking sensor (four ultrasonic rangers) for obstacle avoidance and mapping, converting its data to *sensor_msgs/msg/Range* messages.

Arduino Mega 2560 code - wheels/sensors driver, talking to Articulated Robotics ROS node: 

https://github.com/slgrobotics/Misc/tree/master/Arduino/Sketchbook/WheelsROS_Dragger

Parking sensor info and driver:

https://photos.app.goo.gl/WsqkA4XpYSLrVDX59

https://github.com/slgrobotics/Misc/tree/master/Arduino/Sketchbook/ParkingSensorI2C

MPU9250 and GPS Drivers come standard with ROS

### STL-19P or LD14 LIDAR setup

Follow this guide: https://github.com/slgrobotics/robots_bringup/blob/main/Docs/Sensors/LD14.md

### GPS setup

Dragger has a _"BE-880 GPS Receiver Module with Flash HMC5883L Compass 10th Chip GPS Antenna"_, available on Amazon. A u-blox NEO-M10N module is part of it.

Follow this guide: https://github.com/slgrobotics/robots_bringup/blob/main/Docs/Sensors/GPS.md

### Making USB devices persistent

Dragger has three USB-to-Serial devices: Arduino "wheels/base", GPS and LIDAR.

Follow this guide: https://github.com/slgrobotics/robots_bringup/blob/main/Docs/Sensors/PersistentUSB.md

### IMU Driver

See one of:
- BNO085 - https://github.com/slgrobotics/robots_bringup/blob/main/Docs/Sensors/BNO085%20IMU.md
- BNO055 - https://github.com/slgrobotics/robots_bringup/blob/main/Docs/Sensors/BNO055%20IMU.md
- MPU9250 - https://github.com/slgrobotics/robots_bringup/blob/main/Docs/Sensors/MPU9250.md

### Battery monitoring package

Install as described [here](https://github.com/slgrobotics/robots_bringup/blob/main/Docs/Sensors/BatteryStateBroadcaster.md)

## Installing additional navigation components

To allow GPS operation in sim, install the localization package:
```
sudo apt install ros-${ROS_DISTRO}-robot-localization ros-${ROS_DISTRO}-imu-tools ros-${ROS_DISTRO}-slam-toolbox
sudo apt install ros-${ROS_DISTRO}-navigation2 ros-${ROS_DISTRO}-nav2-bringup
```
optionally, install Cyclone DDS:
```
sudo apt install  ros-${ROS_DISTRO}-rmw-cyclonedds-cpp
```
More info - see "Useful Links" below.

### Differential Drive Control setup

See https://github.com/slgrobotics/diffdrive_arduino (inspired by Articulated Robotics)

#### Note: Arduino Mega 2560 should be on /dev/ttyACM0

Prerequisites:
```
sudo apt install ros-${ROS_DISTRO}-ros2-control ros-${ROS_DISTRO}-ros2-controllers
sudo apt ros-${ROS_DISTRO}-range-sensor-broadcaster
sudo apt install ros-${ROS_DISTRO}-xacro ros-${ROS_DISTRO}-twist-mux libi2c-dev
sudo adduser ros dialout
```
Now, to the business:
```
mkdir -p ~/robot_ws/src
cd ~/robot_ws/src
wget https://raw.githubusercontent.com/slgrobotics/articubot_one/lyrical/scripts/clone_all_onboard.sh
# while we are here, pull useful GitHub helpers:
wget https://raw.githubusercontent.com/slgrobotics/articubot_one/lyrical/scripts/pull_all_repos.sh
wget https://raw.githubusercontent.com/slgrobotics/articubot_one/lyrical/scripts/show_branches.sh

# ! examine the scripts for your safety before running them !
chmod +x *.sh
./clone_all_onboard.sh

cd ~/robot_ws

sudo rosdep init    # do it once, if you haven't done it before
rosdep update
rosdep install --from-paths src --ignore-src --rosdistro=${ROS_DISTRO} -r -y --skip-keys ament_python

cd ~/robot_ws
colcon build
```
The `colcon build` command will place all necessary files in the `~/robot_ws/install` directory,
and you robot will be ready to run.

Dragger, Plucky and any other robot using the _[diffdive_arduino](https://github.com/slgrobotics/diffdrive_arduino)_ package need a _BatteryStateBroadcaster_ component.
In my code it is configured to use all 9 available State interfaces, not only "voltage" available in the official distribution at this time.

ROS nodes produce a _robot description_ and need to know some basic parameters of the robot. Edit the following to match your values, for example:
```
~/robot_ws/src/articubot_one/robots/dragger/description/ros2_control.xacro

           look for  <param name="enc_counts_per_rev">13730</param>

~/robot_ws/src/articubot_one/robots/dragger/description/robot_core.xacro

           look for <xacro:property name="wheel_radius" value="0.192"/>
                    <xacro:property name="wheel_offset_y" value="0.290"/>

~/robot_ws/src/articubot_one/robots/dragger/config/controllers.yaml

           look for "wheel_separation" and "wheel_radius", "Velocity and acceleration limits"
```
### Environment variables setup

Make sure that the "tail" of your _~/.bashrc_ file looks like this:
```
source /opt/ros/lyrical/setup.bash
export ROS_DOMAIN_ID=0
```

### Build and deploy robot's components

```
cd ~/robot_ws
sudo rosdep init    # do it once, if you haven't done it before
rosdep update
rosdep install --from-paths src --ignore-src --rosdistro=${ROS_DISTRO} -r -y --skip-keys ament_python
colcon build
```
**Note:** For _rosdep_ see https://docs.ros.org/en/lyrical/Tutorials/Intermediate/Rosdep.html

### Run the robot (on-board Raspberry 5 8GB)

For convenience, create and populate the _launch_ directory:
```
mkdir ~/launch
cp ~/robot_ws/src/articubot_one/launch/bootup_launch.sh ~/launch/.
chmod +x ~/launch/bootup_launch.sh    
```
The script looks like this:
```
#!/bin/bash

source /opt/ros/lyrical/setup.bash

cd /home/ros/robot_ws
colcon build
cd /home/ros/launch

source /home/ros/robot_ws/install/setup.bash

ros2 launch /home/ros/robot_ws/src/articubot_one/robots/dragger/launch/dragger.launch.py
```
The robot can be started with:
```
cd ~/launch
./bootup_launch.sh
```
On the Desktop, run the following:
```
cd ~/robot_ws
source ~/robot_ws/install/setup.bash
colcon build; ros2 launch articubot_one launch_rviz.launch.py use_sim_time:=false
```
For diagnostics, run *rqt* and *rqt_graph*

If you choose to save maps (using _slam_toolkit_ RViz2 control) - the files will appear in the _~/launch_ directory.

**Note:** See https://github.com/slgrobotics/robots_bringup/tree/main/Docs/ROS-Jazzy  for Desktop machine setup.

### _Optional:_ Create a Linux service for on-boot autostart

With _Dragger_ ROS2 nodes tested, you can set up autostart on boot for hands-free operation.

Follow this guide: https://github.com/slgrobotics/robots_bringup/blob/main/Docs/Ubuntu-RPi/LinuxService.md

----------------

**Back to** [Wiki](https://github.com/slgrobotics/articubot_one/wiki) or [Docs Folder](https://github.com/slgrobotics/robots_bringup/tree/main/Docs)

