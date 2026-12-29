# <img src="vizanti_server/public/assets/icon/512.png" alt="Icon" title="Grid" width="50" height="50"/> Vizanti - Web Visualizer & Mission Planner for ROS

[![License](https://img.shields.io/badge/License-BSD_3--Clause-blue.png)](https://opensource.org/licenses/BSD-3-Clause) [![Build Status](https://build.ros2.org/buildStatus/icon?job=Hdev__vizanti__ubuntu_jammy_amd64)](https://build.ros2.org/job/Hdev__vizanti__ubuntu_jammy_amd64/)

Vizanti is a web-based visualization and control tool developed for more convenient operation of outdoor robots running the Robot Operating System (ROS). The application attempts to replicate RViz's orthographic 2D view as closely as possible with a smartphone friendly interface. The second goal is to allow planning and executing movement and mission commands, i.e. goals and waypoints, with custom buttons and parameter reconfigure.

<img src="vizanti_server/public/assets/icon/preview.jpg" alt=""/> 

## Installation

This branch is compatible with:
- [ROS 2 Humble](https://docs.ros.org/en/humble/Installation.html) on 22.04 
- [ROS 2 Jazzy](https://docs.ros.org/en/jazzy/Installation.html) on 24.04
- [ROS 2 Lyrical](https://docs.ros.org/en/lyrical/Installation.html) on 26.04

For ROS 1 [see here](https://github.com/MoffKalast/vizanti/tree/ros1).

As a field tool, Vizanti is designed to operate just as well without internet access, and as such the intended way is to host it on a robot, with rosbridge autoconnecting to the host IP.

```bash
cd ~/colcon_ws/src
git clone -b ros2 https://github.com/MoffKalast/vizanti.git

cd ..
rosdep install -i --from-path src/vizanti -y
colcon build
```

### Docker

Alternatively, you can also containerize Vizanti. For that you need to [install Docker](https://docs.docker.com/engine/install/ubuntu/) and build the container:

In case you're building on a system with a different version of ROS or it's not installed, replace `$ROS_DISTRO` with either humble or jazzy.

```bash
git clone -b ros2 https://github.com/MoffKalast/vizanti.git
cd vizanti
docker build -f docker/Dockerfile -t vizanti:2.0 . --build-arg ROS_VERSION=$ROS_DISTRO
```

### WebRTC video streaming (optional)

The image widget can also stream camera topics as H.264 video over WebRTC, which uses far less bandwidth than sending individual images, at the cost of video encoding on the robot's CPU. This requires aiortc and PyAV, which are not installed by rosdep. To install them into a separate directory that only Vizanti uses, leaving your system Python packages untouched:

```bash
pip3 install --upgrade --target "${ROS_HOME:-$HOME/.ros}/vizanti/pylib" aiortc
```

PyAV is installed along with it. pip may warn about dependency conflicts with system packages, which can be ignored since the directory is only loaded by Vizanti's image streamer node. A regular `pip3 install aiortc` works as well, aiortc 1.4 or newer is required, but not directly compatible with system packages on 22.04 and earlier. The node prints the aiortc and PyAV versions it found on startup. The Docker image installs this automatically, and its `--net=host` option is required for WebRTC since the video is sent over UDP on random ports.

## Run
```bash
ros2 launch vizanti_server vizanti_server.launch.py
```  
Or with Docker (set env vars directly if they need to be different):
```bash
docker run --rm -it --net=host --name vizanti-ros2 -e ROS_DOMAIN_ID=$ROS_DOMAIN_ID -e RMW_IMPLEMENTATION=$RMW_IMPLEMENTATION -e USE_RWS=false -v /dev/shm:/dev/shm vizanti:2.0
```  

The web app can be accessed at `http://<host_ip>:5000`. Client settings are automatically saved in localStorage. The satelite imagery renderer also uses the indexedDB to store tiles for offline use (note that this is IP specific). By default the rosbridge instance also occupies port 5001.

If you're using a mobile device connected to a robot's hotspot that doesn't have internet access and can't load the page, turn off mobile data. This will prevent the browser from sending packets to the wrong gateway.

If Vizanti runs on a different machine than the robot, a slow link can make the robot resend `/tf` messages and overload its CPU. Subscribing to `/tf` as best effort avoids that:

```bash
ros2 launch vizanti_server vizanti_server.launch.py tf_best_effort:=true
```

####  Check [the wiki](https://moffkalast.github.io/vizanti_docs) for usage and configuration instructions, as well as feature and compatibility info.

## Recommended - RWS Backend

With rosbridge being a Tornado python based package and rclpy being overly CPU heavy, this cpp drop-in replacement server should result in a ~5x lower overhead and faster response times. It works with CycloneDDS out of the box, for FastDDS it requires the `rmw_fastrtps_dynamic_cpp` version which includes interface introspection. Zenoh does not support topic introspection at all, so it's not supported at the moment.

```bash
cd ~/colcon_ws/src
git clone -b $ROS_DISTRO https://github.com/v-kiniv/rws.git

cd ..
rosdep install -i --from-path src/rws -y 
colcon build
```

If using FastDDS:

```bash
sudo apt install ros-$ROS_DISTRO-rmw-fastrtps-dynamic-cpp
export RMW_IMPLEMENTATION=rmw_fastrtps_dynamic_cpp
```

Then run the RWS launch instead:

```bash
ros2 launch vizanti_server vizanti_rws.launch.py
```

Or with Docker (set env vars directly if they need to be different):
```bash
docker run --rm -it --net=host --name vizanti-ros2 -e ROS_DOMAIN_ID=$ROS_DOMAIN_ID -e RMW_IMPLEMENTATION=$RMW_IMPLEMENTATION -e USE_RWS=true -v /dev/shm:/dev/shm vizanti:2.0
```

----

## Contributing

Please see [Contributing.md](Contributing.md) for more information.
