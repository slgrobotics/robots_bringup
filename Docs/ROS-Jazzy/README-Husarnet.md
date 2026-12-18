**Back to** [Wiki](https://github.com/slgrobotics/articubot_one/wiki)

_"hus·​sar (ˌ)hə-ˈzär  -ˈsär : a member of any of various European military units originally modeled on the Hungarian light cavalry of the 15th century"_

# Set up Husarnet VPN

**Contents:**

- [Creating Husarnet account](#creating-husarnet-account)
- [Installing Husarnet](#installing-husarnet)
- [Configuring Cyclone DDS](#configuring-cyclone-dds)
- [Useful Links](#useful-links)

-------------

Here we set up a virtual private network (VPN), specifically designed to overcome limitations of ROS2 DDS and WiFi.

Default ROS2 DDS implementation, as some others:

- flood the LAN with UDP packets
- cannot go across LAN subnets
- cannot "go global" - over LTE, 5G or even wired Internet

Husarnet VPN is built specifically with ROS2 in mind and solves the above problems.

Here are the links:

https://husarnet.com/docs/how-husarnet-works/ - straight from the horse's mouth

https://husarion.com/tutorials/other-tutorials/husarnet-cyclone-dds/ - good tutorial from a robot vendor

Note that Husarnet web site/server _arranges_ direct peer-to-peer communication, but doesn't _participate_ in traffic.

Below is a simplified version of the setup, without unnecessary options.

## Creating Husarnet account

Sign up here: https://app.husarnet.com

Assign a name to your new VPN and get a _private key_ (keep it secret).

## Installing Husarnet

See: https://husarnet.com/docs/platform-linux-install

Do it on your robot(s) and on the desktop "workstation":
```
curl https://install.husarnet.com/install.sh | sudo bash

ifconfig -a
(shows _"hnet0"_ network adapter now, representing the VPN)

systemctl status husarnet

sudo husarnet join <your private key here>

husarnet status
```
Run "_ifconfig -a hnet0_" and make a list of your machines' IPv6 addresses:
```
mydesktop: ab35:f451:xxx:xxx:xxx:xxx:xxx:678
plucky:    ab35:69d9:xxx:xxx:xxx:xxx:xxx:123
dragger:   ab35:e0b1:xxx:xxx:xxx:xxx:xxx:345
```
Keep an eye on the list at the VPN Dashboard - https://app.husarnet.com too.

## Configuring Cyclone DDS

> **Note:** this is optional. Husarnet works fine with default Lyrical DDS, and actually prefers [Zenoh](https://docs.ros.org/en/lyrical/Get-Started/Installation/RMW-Implementations/Non-DDS-Implementations/Working-with-Zenoh.html).

If you haven't installed Cyclone DDS, do it now:
```
sudo apt install ros-${ROS_DISTRO}-rmw-cyclonedds-cpp
```
On each machine:

- Create a configuration file:

cat ~/cyclonedds.xml
```
<CycloneDDS xmlns="https://cdds.io/config" xmlns:xsi="http://www.w3.org/2001/XMLSchema-instance" xsi:schemaLocation="https://cdds.io/config https://raw.githubusercontent.com/eclipse-cyclonedds/cyclonedds/master/etc/cyclonedds.xsd">
    <Domain>
        <General>
            <Interfaces>
                <NetworkInterface name="hnet0"/>
            </Interfaces>
            <AllowMulticast>false</AllowMulticast>
            <FragmentSize>1194B</FragmentSize><!-- default: 1344 B minus Husarnet metadata (~150 B) -->
            <Transport>udp6</Transport>
        </General>      
    </Domain>
</CycloneDDS>
```
- Edit .bashrc on each machine to look like this:

Dragger's _.bashrc_, for example:
```
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export CYCLONEDDS_URI=file:///home/ros/cyclonedds.xml # !actual path! enable IPv6 in Cyclone DDS
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST #optional: thanks to this env, you make sure all remote traffic goes through Husarnet
#export ROS_STATIC_PEERS="mydesktop;dragger"  # try static addresses here, if you are using IPv4
# or with IPv6 addresses - a robot has two, workstation has three (for all robots):
export ROS_STATIC_PEERS="ab35:f451:xxx:xxx:xxx:xxx:xxx:678;ab35:e0b1:xxx:xxx:xxx:xxx:xxx:345"

source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID=0
```
**Note:** Workstation's _.bashrc_ should refer to all robots' IPv6 addresses.

After you source the _.bashrc_, whatever you launch (ROS2 related) will talk directly (_peer-to-peer_) across the VPN, not flooding the LAN with UDP traffic.

And, magically, it should talk the same way while your robot is across subnets, or connected to a phone hotspot WiFi or anything similar.

**Note:** after a reboot, the "_husarnet status_" shows that everything is operational, but the machine is "_not joined_". ROS still works across the subnets, and it _seems_ that the joining operation is only needed for a larger scope (across the Internet, 5G and similar). There is no "_unjoin_" operation.

## Useful Links:

https://husarnet.com/docs/cli-guide

https://github.com/slgrobotics/robots_bringup/tree/main/Docs/ROS-Jazzy

https://github.com/slgrobotics/robots_bringup/tree/main

----------------

**Back to** [Wiki](https://github.com/slgrobotics/articubot_one/wiki) or [Docs Folder](https://github.com/slgrobotics/robots_bringup/tree/main/Docs)
