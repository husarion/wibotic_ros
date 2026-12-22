# wibotic_ros

The repository contains `wibotic_connector_can` and `wibotic_msgs` packages. It reads the CAN bus of a [WiBotic wireless charger](https://husarion.com/tutorials/ros-equipment/wch01-02/) receiver over SocketCAN and publishes its measurements to ROS 2.

## Quick start

### Add CAN interface

The Husarion CAN01 adapter on a WCH01 receiver runs at 1 Mbit/s (`-s8`).

```bash
sudo slcand -o -s8 -t hw -S 3000000 /dev/ttyACM0 can0
sudo ip link set can0 up
```

### Create workspace

```bash
mkdir ~/husarion_ws
cd ~/husarion_ws
git clone -b ros2 https://github.com/husarion/wibotic_ros.git src/wibotic_ros
```

### Build

```bash
sudo rosdep init
rosdep update --rosdistro $ROS_DISTRO
rosdep install --from-paths src -y -i

source /opt/ros/$ROS_DISTRO/setup.bash
colcon build --symlink-install --packages-up-to wibotic_connector_can --cmake-args -DCMAKE_BUILD_TYPE=Release

source install/setup.bash
```
