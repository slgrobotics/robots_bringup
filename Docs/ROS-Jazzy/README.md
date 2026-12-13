**Back to** [Wiki](https://github.com/slgrobotics/articubot_one/wiki)

> If you are looking to upgrade (Ubuntu 24 -> 26, ROS2 Jazzy -> Lyrical) follow [this guide](https://github.com/slgrobotics/articubot_one/wiki/Jazzy-to-Lyrical-migration). 

# Set up Desktop ROS  "Clean Machine" from scratch

For your ROS setups:
- Ubuntu 24.04 LTS Noble Numbat → ROS 2 Jazzy
- Ubuntu 26.04 LTS Resolute Raccoon → ROS 2 Lyrical

Here we set up a clean **Desktop PC** to become a ROS playground machine and a Ground Station (*Workstation*) for our robots.

For the robot's on-board **Raspberry Pi** setup see [this guide](https://github.com/slgrobotics/robots_bringup/tree/main/Docs/Ubuntu-RPi)

--------------------

`Lewis Carroll, Alice’s Adventures in Wonderland, Chapter XII`
- _“Begin at the beginning,”_ the King said gravely, _“and go on till you come to the end: then stop.”_

--------------------------------

**Contents:**

- [Install Ubuntu 26.04 ("Resolute Raccoon") or 24.04 LTS ("Noble Numbat") on a Workstation](https://github.com/slgrobotics/robots_bringup/tree/main/Docs/ROS-Jazzy#install-ubuntu-2604-resolute-raccoon-or-2404-lts-noble-numbat-on-a-workstation)
  - [Expand "server" edition to "desktop" (just add GUI)](https://github.com/slgrobotics/robots_bringup/tree/main/Docs/ROS-Jazzy#expand-server-edition-to-desktop-just-add-gui)
  - [...set up Chrony, Samba and other OS things here...](https://github.com/slgrobotics/robots_bringup/tree/main/Docs/ROS-Jazzy#set-up-chrony-samba-and-other-os-things-here)
- [Install ROS Desktop LTS](https://github.com/slgrobotics/robots_bringup/tree/main/Docs/ROS-Jazzy#install-ros-desktop-lts)
  - [Install RQT with all plugins and PlotJuggler](https://github.com/slgrobotics/robots_bringup/tree/main/Docs/ROS-Jazzy#install-rqqt-with-all-plugins-and-plotjuggler)
- [Joystick setup](https://github.com/slgrobotics/robots_bringup/tree/main/Docs/ROS-Jazzy#joystick-setup)
- [For 24.04 / Jazzy: Install Gasebo](https://github.com/slgrobotics/robots_bringup/tree/main/Docs/ROS-Jazzy#for-2404--jazzy-install-gasebo)
- [Solving Gazebo crash on startup and weird RQT display on Lyrical](https://github.com/slgrobotics/robots_bringup/tree/main/Docs/ROS-Jazzy#solving-gazebo-crash-on-startup-and-weird-rqt-display-on-lyrical)
- [*"RViz2 blinking"* problem](https://github.com/slgrobotics/robots_bringup/tree/main/Docs/ROS-Jazzy#rviz2-blinking-problem)
- [*Optional:* Delegating Linux Desktop to a Windows machine](https://github.com/slgrobotics/robots_bringup/tree/main/Docs/ROS-Jazzy#optional-delegating-linux-desktop-to-a-windows-machine)
- [Additional installs](https://github.com/slgrobotics/robots_bringup/tree/main/Docs/ROS-Jazzy#additional-installs) - expand instructions
  - [Controller Manager and its infrastructure](https://github.com/slgrobotics/robots_bringup/tree/main/Docs/ROS-Jazzy#additional-installs)
  - [xacro processor and Joystick mixer](https://github.com/slgrobotics/robots_bringup/tree/main/Docs/ROS-Jazzy#additional-installs)
  - [additional navigation and visualization components](https://github.com/slgrobotics/robots_bringup/tree/main/Docs/ROS-Jazzy#additional-installs)
- [Verify your installation](https://github.com/slgrobotics/robots_bringup/tree/main/Docs/ROS-Jazzy#verify-your-installation)
- [Build "articubot_one" robot codebase](https://github.com/slgrobotics/robots_bringup/tree/main/Docs/ROS-Jazzy#build-articubot_one-robot-codebase)
- **[Bringing up robot simulation in Gazebo](https://github.com/slgrobotics/robots_bringup/tree/main/Docs/ROS-Jazzy#bringing-up-robot-simulation-in-gazebo)**
- [Test worlds](https://github.com/slgrobotics/robots_bringup/tree/main/Docs/ROS-Jazzy#test-worlds)
- [Running a physical robot](https://github.com/slgrobotics/robots_bringup/tree/main/Docs/ROS-Jazzy#running-a-physical-robot)
- [Note: Visualizing terrain maps](https://github.com/slgrobotics/robots_bringup/tree/main/Docs/ROS-Jazzy#note-visualizing-terrain-maps)
- [Optional: running Cartographer instead of Slam_Toolbox](https://github.com/slgrobotics/robots_bringup/tree/main/Docs/ROS-Jazzy#optional-running-cartographer-instead-of-slam_toolbox)
- [Optional: Explore Nav2 and Behavior Trees](https://github.com/slgrobotics/robots_bringup/tree/main/Docs/ROS-Jazzy#optional-explore-nav2-and-behavior-trees)
- [Optional: Install Husarnet VPN](https://github.com/slgrobotics/robots_bringup/tree/main/Docs/ROS-Jazzy#optional-install-husarnet-vpn)
- [Useful links](https://github.com/slgrobotics/robots_bringup/tree/main/Docs/ROS-Jazzy#useful-links)

-------------

<img src="https://github.com/user-attachments/assets/3fe68730-c8a9-4779-809f-ecea9ec824e2" width="320">

## Install Ubuntu 26.04 ("Resolute Raccoon") or 24.04 LTS ("Noble Numbat") on a Workstation

If your machine can boot up from USB media, go for the Desktop image:

https://ubuntu.com/download/desktop

<details>
<summary>Click <b>here</b> if your machine can't boot from USB Flash Drive</summary>

Install the "server" image from DVD (the Desktop image doesn't fit on DVD):

https://ubuntu.com/download/server

### Expand "server" edition to "desktop" (just add GUI):
```
sudo apt update
sudo apt upgrade
sudo apt install ubuntu-desktop gdm3
sudo reboot now
locale
sudo apt install software-properties-common
```
</details>

### (...set up Chrony, Samba and other OS things here...).

Take a look at Raspberry Pi setup and choose what is relevant to your Desktop installation:

https://github.com/slgrobotics/robots_bringup/blob/main/Docs/Ubuntu-RPi/README.md

## Install ROS Desktop LTS:

Follow  [this guide](https://docs.ros.org/en/lyrical/Get-Started/Installation/Ubuntu-Install-Debs.html)

### Install [RQqt](https://docs.ros.org/en/jazzy/Concepts/Intermediate/About-RQt.html) with all plugins and [PlotJuggler](https://plotjuggler.io):
```
sudo apt install ros-${ROS_DISTRO}-rqt* ros-${ROS_DISTRO}-plotjuggler-ros
```
*rqt* and *rqt_graph* can be directly run from a command prompt. They show nodes and topics in the most friendly way.

Run *PlotJuggler* as a ROS2 process. It subscribes to topic values (i.e. "*imu_data*" *yaw*) and shows them in real time:
```
ros2 run plotjuggler plotjuggler
```

## Joystick setup

Install joystick packages:
```
sudo apt install ros-${ROS_DISTRO}-joy*
```
Follow [this guide](https://github.com/slgrobotics/robots_bringup/blob/main/Docs/Sensors/Joystick.md)

For joystick operation - make sure your "ros" account has access to ports:
```
sudo adduser "$USER" dialout
```
Then log out and back in for the new group membership to take effect. Verify with:
```
groups
```
You should see *dialout* in the list.

### For 24.04 / Jazzy: Install Gasebo

Use "Default Gazebo/ROS Pairing":

https://gazebosim.org/docs/jetty/ros_installation/
```
sudo apt install ros-${ROS_DISTRO}-ros-gz
# see if Gazebo UI comes up without crashing:
source ~/.bashrc
gz sim
```

### Solving Gazebo crash on startup and weird RQT display on Lyrical:
```
export QT_QPA_PLATFORM=xcb
gz sim
gz sim -v 4 shapes.sdf
```
### "RViz2 blinking" problem

RViz blinking fix:
```
export QT_ENABLE_HIGHDPI_SCALING=0
```

### *Optional:* Delegating Linux Desktop to a Windows machine

<details>
<summary>Click <b>here</b> to expand instructions</summary>

My Windows machine has a good video card, and can act as an X Window Server, relieving the Linux box.

Running Gnome Desktop on a different machine (Windows 10 with VcXsrv in my case):
```
export DISPLAY=<machine>.local:0.0
gnome-shell --x11 --replace
```
now Gazebo UI can show up on VcXsrv:
```
export DISPLAY=<machine>.local:0.0
gz sim -v 4 shapes.sdf
```

</details>

## Additional installs

There are two installs to support OAK-D camera URDF and RViz:
```
sudo apt install ros-${ROS_DISTRO}-depthai-ros
sudo apt install ros-${ROS_DISTRO}-rviz-2d-overlay-plugins

sudo apt install ros-${ROS_DISTRO}-vision-msgs-rviz-plugins    <- good for Jazzy, not available yet for Lyrical

# Lyrical only: for rviz_attitude_plugin:
sudo apt-get install -y qt6-base-dev

```

Most of the additional packages will be installed when you run *rosdep* on your project's source directory.
You can skip this section unless you need to install something that *rosdep* missed.

<details>
<summary>Click <b>here</b> to expand instructions</summary>

### Install Controller Manager and its infrastructure:
```
sudo apt install ros-${ROS_DISTRO}-ros2-control ros-${ROS_DISTRO}-ros2-controllers

# this puts in place /opt/ros/jazzy/lib/libgz_ros2_control-system.so - a plugin for Gazebo:
sudo apt install ros-${ROS_DISTRO}-gz-ros2-control

# some extras just in case:
sudo apt install ros-${ROS_DISTRO}-joint-state-publisher ros-${ROS_DISTRO}-joint-state-publisher-gui
```
Install the _"topic relay"_ tool for remapping - in case you ever need it.

See https://github.com/ros-tooling/topic_tools/blob/jazzy/README.md for details.
```
sudo apt install ros-${ROS_DISTRO}-topic-tools
```

### Install xacro processor and Joystick mixer:
```
sudo apt install ros-${ROS_DISTRO}-xacro ros-${ROS_DISTRO}-twist-mux
```
### Install additional navigation and visualization components

To allow GPS operation in sim, install the localization package, SLAM Toolbox and Nav2:
```
sudo apt install ros-${ROS_DISTRO}-robot-localization ros-${ROS_DISTRO}-imu-tools ros-${ROS_DISTRO}-slam-toolbox
sudo apt install ros-${ROS_DISTRO}-navigation2 ros-${ROS_DISTRO}-nav2* ros-${ROS_DISTRO}-rmw-cyclonedds-cpp
sudo apt install ros-${ROS_DISTRO}-cartographer-ros
```

Default DDS usually works fine. 
At some point later you may want to configure ROS to use Cyclone DDS. Make sure the tail of your _.bashrc_ looks like this:
```
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID=0
```
</details>

## Verify your installation

At this point you can verify your installation by trying a "Turtlebot SIM Test", described here:

https://docs.nav2.org/getting_started/index.html

There's no need to install anything else or set up Turtle environment variables for Jazzy.

Just bring up a new terminal (so that your updated _.bashrc_ is sourced) and paste the following:
```
ros2 launch nav2_bringup tb3_simulation_launch.py headless:=False
```
You should see Gazebo and RViz windows coming up. In RViz set _2D Pose Estimate_ as described [here](https://docs.nav2.org/getting_started/index.html#navigating).

You should see a costmap and should be able to set a _Nav2 Goal_ and watch the robot navigating there autonomously.

## Build "articubot_one" robot codebase.

**Note:** If you want to browse the robot's code, look here: https://github.com/slgrobotics/articubot_one

Here we build a ROS2 package we need to run *Seggy* *Dragger*, *Fido*, *Plucky* or *Turtle* in Gazebo sim - or use RViz to control physical robots.

So, on the Desktop machine:

```
mkdir -p ~/robot_ws/src
cd ~/robot_ws/src
wget https://raw.githubusercontent.com/slgrobotics/articubot_one/lyrical/scripts/clone_all.sh
# while we are here, pull useful GitHub helpers:
wget https://raw.githubusercontent.com/slgrobotics/articubot_one/lyrical/scripts/pull_all_repos.sh
wget https://raw.githubusercontent.com/slgrobotics/articubot_one/lyrical/scripts/show_branches.sh

# ! examine the scripts for your safety before running them !
chmod +x *.sh
./clone_all.sh

cd ~/robot_ws

sudo rosdep init    # do it once, if you haven't done it before
rosdep update
rosdep install --from-paths src --ignore-src --rosdistro=${ROS_DISTRO} -r -y --skip-keys ament_python

cd ~/robot_ws
colcon build
```
The `colcon build` command will place all necessary files in the `~/robot_ws/install` directory, and all robots
will be ready to run - in sim or [for real](https://github.com/slgrobotics/robots_bringup/tree/main/Docs/Dragger#run-the-robot-on-board-raspberry-5-8gb).

If all goes well, we can now:
1. Use a joystick to control the robots - simulated or physical.
2. Run any robot in Gazebo with RViz to monitor the simulated robot.
3. Run RViz alone to monitor a physical robot.

**Tip**: use [helper scripts](https://github.com/slgrobotics/articubot_one/tree/lyrical/scripts/helpers)

## Bringing up robot simulation in Gazebo

Once the *articubot_one* package is built on the Desktop machine, we can run simulation in Gazebo.
```
source /opt/ros/${ROS_DISTRO}/setup.bash
cd ~/robot_ws
colcon build
source ~/robot_ws/install/setup.bash
ros2 launch articubot_one seggy_sim.launch.py

or
ros2 launch articubot_one dragger_sim.launch.py

or
ros2 launch articubot_one plucky_sim.launch.py

or
ros2 launch articubot_one turtle_sim.launch.py

or
ros2 launch articubot_one fido_sim.launch.py
```
You should see Gazebo and RViz GUI coming up. You may see a white 150m x 150m square ("empty_map" from *map_server*)
or SLAM Toolbox or Cartographer should be building a map as you move the robot around with a joystick. If you zoom a bit out in RViz, for an outdoor robot you will see an aerial map. 
(The Aerial Map plugin in RViz needs a push - flip the topic's *Reliability Policy* to see the map). 

The simulated robot should respond to Joystick via teleop. Make sure that your "enable" and "turbo" buttons are assigned correctly in _~/robot_ws/src/articubot_one/launch/joystick.launch.py_

You must do _"colcon build"_ in _~/robot_ws_ every time you change anything. The "_source ..._" statements above should be put in your _.bashrc_ for convenience.

**Tip:** If this happens:
```
[ERROR] [component_container_mt-...]: process has died ..., exit code -4, ...
```
The `"-4"` indicates an illegal instruction crash due to incompatible optimization flags in the installed binaries.
See [this guide](https://github.com/slgrobotics/articubot_one/wiki/jazzy-to-lyrical-migration#solving-nav2-mppi-crashes-on-older-intel-i7-sandbridge-cpus).

**Note:**
- as of *October 2025* Plucky is retired. The code works, but will not be updated. You can use [Seggy](https://github.com/slgrobotics/robots_bringup/tree/main/Docs/Seggy) as a template.
- [Fido](https://github.com/slgrobotics/articubot_one/tree/lyrical/robots/fido) is a cleaned up template
for [your own robot](https://github.com/slgrobotics/robots_bringup/tree/main/Docs/MakeYourOwn) - ready to copy and modify. It closely follows *Seggy*.
There is no real robot that runs this code.

## Test worlds

By default, robots are spawned in the *test_robot_world*. Several additional worlds are available in the *assets/worlds* directory:
- empty_world
- four_rooms (see [README_patrol](https://github.com/slgrobotics/articubot_one/blob/lyrical/README_patrol.md))
- sonoma_racetrack
- warehouse
- baylands

(credits: [gazebosim.org](http://models.gazebosim.org/))

To select a different world for a robot, use the *robot_world* launch argument. For example, uncomment and edit the corresponding line in:
```
    drive_sim_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(drive_sim_launch_path),
        launch_arguments={
            'namespace': namespace,
            'use_sim_time': use_sim_time,
            'robot_model': robot_model,
            # 'robot_world': 'baylands', # see assets/worlds/*.sdf Default: 'test_robot_world'
            # 'initial_x': '1.0',   # Default: 0
            # 'initial_y': '1.0',   # Default: 0
            # 'initial_z': '20.0',  # make sure robot starts above the ground, falls down gently
            # 'initial_yaw': '1.57' # related to 0=East. Default: 0.333 radians - 30 degrees towards North
        }.items(),
        condition=IfCondition(use_sim_time)
    )
```
The two outdoor worlds, *sonoma_racetrack* and *baylands*, are properly configured with georeferenced coordinates.
This allows the RViz Aerial map to be correctly overlaid when NavSat-related nodes are active
(for example, when running the Dragger robot with the [outdoors_loc_nav](https://github.com/slgrobotics/outdoors_loc_nav) package).

Below is an example of how the Dragger robot appears in the *baylands* world.
Note that *baylands* world model is massive, and its rendering in Gazebo may take ~1 minute or more.

<img width="1377" height="1005" alt="Screenshot from 2025-12-07 13-00-46" src="https://github.com/user-attachments/assets/c5b32e76-2f6b-483c-a242-6c2e6dc2730c" />

## Running a physical robot

**Note:** Consult physical robot pages:
- Seggy: https://github.com/slgrobotics/robots_bringup/tree/main/Docs/Seggy
- Dragger: https://github.com/slgrobotics/robots_bringup/tree/main/Docs/Dragger
- Plucky: https://github.com/slgrobotics/robots_bringup/tree/main/Docs/Plucky
- Turtle: https://github.com/slgrobotics/robots_bringup/tree/main/Docs/Create1
- A _"Make Your Own"_ DIY robot: https://github.com/slgrobotics/robots_bringup/tree/main/Docs/MakeYourOwn

You are unlikely to have an exact clone of _Seggy_, _Dragger_ or _Plucky_, although an old _Create 1 Turtlebot_ might be still alive in your collection. Or you could've created files for your own robot in the _robots/_ directory.

There are launch files in _robots/_ directories for real robots, intended to *run on their Raspberry Pis*. So, once the Pi is up and is running the robot's nodes, this is how to launch RViz alone on the Desktop computer:
```
cd ~/robot_ws
source ~/robot_ws/install/setup.bash
ros2 launch articubot_one launch_rviz.launch.py use_sim_time:=false  # also runs joystick node
```
**Note:** While Raspberry Pi 5 on *[Turtle](https://github.com/slgrobotics/robots_bringup/tree/main/Docs/Create1)*, *Seggy*, *Dragger* and *Plucky* run all robots' Nodes (including Slam Toolbox and Nav2),
the *[Legacy Turtle](https://github.com/slgrobotics/robots_bringup/tree/main/Docs/Create1_RPi3B)*'s Raspberry Pi 3B only runs Create 1 _base_ and sensors Nodes.
So, the turtle launch file must run all the remaining robot's nodes on the Desktop. It is still started the same way (and brings up RViz):
```
# Important: using a snapshot of "main" branch dated before November 1, 2025
cd ~/robot_ws
source ~/robot_ws/install/setup.bash
ros2 launch articubot_one turtle.launch.py
```

## Note: Visualizing terrain maps

Some robots could be designed for outdoor operation and will use GPS for localization - for example, Dragger. So, we want to see where it is on the aerial map.

There are two ways of visualizing robot position on a map - *mapviz* and *rviz-satellite*

Here are the links:

https://swri-robotics.github.io/mapviz/

https://github.com/nobleo/rviz_satellite/tree/main/

There is no binary distribution of *mapviz* for Jazzy; you have to compile it from sources.
Microsoft deprecated Bing Maps keys, and Azure keys don't seem to work with mapviz.
I wasn't able to make the sim work with mapviz anyway.

For *rviz-satellite* things are much easier. It works as an Rviz2 "AerialMap" plugin. To install it:
```
sudo apt install ros-${ROS_DISTRO}-rviz-satellite
```
Object URI ```https://tile.openstreetmap.org/{z}/{x}/{y}.png```  works just fine and doesn't require API keys.

The plugin is sensitive to time stamps, so all components must use the same *use_sim_time* settings.

Running the sim as described below brings Rviz2 with a map view.

--------------------------------------------

## Optional: running Cartographer instead of Slam_Toolbox

Cartographer is just one of the localizers - *slam_toolbox* and *map_server* being the other two I use. It can be run from a robot's launch file or separately, as described here.

Cartographer nodes are normally commented out in my _*.launch.py_ files; you need to edit them to try Cartographer.

## Optional: Explore Nav2 and Behavior Trees

The robot's path planning and its ability to reach its goals are programmed in the Nav2 package. The Behavior Trees library is used in that package.

See https://github.com/slgrobotics/robots_bringup/blob/main/Docs/ROS-Jazzy/README-BT.md

## Optional: Install Husarnet VPN

If you want Cyclone DDS to work across LAN _subnets_, 5G/LTE phone hotspots etc. - you need Husarnet VPN.

See https://github.com/slgrobotics/robots_bringup/blob/main/Docs/ROS-Jazzy/README-Husarnet.md

--------------------------------------------

## Useful links

**Note:** there is plenty of information in this repository under the
[Docs/Sensors](https://github.com/slgrobotics/robots_bringup/tree/main/Docs/Sensors), [Docs/Ubuntu-PRi](https://github.com/slgrobotics/robots_bringup/tree/main/Docs/Ubuntu-RPi) and other folders.

_Gazebo Harmonic - Differential Drive project template_ : https://gazebosim.org/docs/latest/ros_gz_project_template_guide

_and its GitHub repository_ : https://github.com/gazebosim/ros_gz_project_template/tree/main

_How to Use ROS2 Jazzy and Gazebo Harmonic for Robot Simulation_: https://www.youtube.com/watch?v=b8VwSsbZYn0

_ros2_control documentation_ : https://control.ros.org/jazzy/index.html

_IMU tools for Rviz_ : https://github.com/CCNYRoboticsLab/imu_tools/tree/humble

_ROS DDS Tuning guide_: https://docs.ros.org/en/rolling/How-To-Guides/DDS-tuning.html

**Articulated Robotics (Josh Newans):**

https://articulatedrobotics.xyz/category/build-a-mobile-robot-with-ros

https://articulatedrobotics.xyz/mobile-robot-1-project-overview/

https://articulatedrobotics.xyz/mobile-robot-13-ros2-control-real/

https://www.youtube.com/@ArticulatedRobotics/videos

https://www.facebook.com/ArticulatedRobotics/

**"Automatic Addison" (Addison Sears-Collins) tutorials:**

https://automaticaddison.com/tutorials/

https://automaticaddison.com/sensor-fusion-using-the-robot-localization-package-ros-2/

**GPS - localization and navigation:**

https://docs.ros.org/en/melodic/api/robot_localization/html/integrating_gps.html

https://docs.nav2.org/tutorials/docs/navigation2_with_gps.html

https://index.ros.org/p/robot_localization/#jazzy

**SLAM Toolbox**

https://www.youtube.com/watch?v=0G6LDuslqmA

https://www.youtube.com/watch?v=hMTxb8Y2cxI

https://github.com/SteveMacenski/slam_toolbox/tree/jazzy

https://docs.nav2.org/tutorials/docs/navigation2_with_slam.html

https://roboticsbackend.com/ros2-nav2-generate-a-map-with-slam_toolbox/  <- DDS change to CycloneDDS

https://stevengong.co/notes/slam_toolbox

----------------

**Back to** [Wiki](https://github.com/slgrobotics/articubot_one/wiki) or [Docs Folder](https://github.com/slgrobotics/robots_bringup/tree/main/Docs)

