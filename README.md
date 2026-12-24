# Autonomous Firefighting Robot

A ROS Noetic and Gazebo project for a robot designed to find a fire with its camera, drive to it, and put it out by throwing an extinguisher ball from a catapult arm. See [Status](#status) for what works so far.

![Render of the firebot body, catapult arm and extinguisher ball](docs/robot.png)

*The robot's body, throwing arm and ball, rendered from the meshes in this repo.*

**Authors:** Pranav Jha, Tanishq Khurana and Rohit Mittal, Department of IoT & Intelligent Systems, Manipal University Jaipur

**Paper:** [Autonomous Firefighting Robot with Catapult-Based Suppression in ROS-Gazebo Environment](https://link.springer.com/chapter/10.1007/978-3-032-19529-6_24), HITA 2025

## What's here

| Part | Files |
|:--|:--|
| Robot model: body, eight wheels, ball, LiDAR, camera | `src/firebot_description/models/firebot.sdf` |
| Throwing arm | `src/firebot_description/models/arm.sdf` |
| Blender meshes | `src/firebot_description/meshes/` |
| Obstacle avoidance from LiDAR | `src/firebot_description/scripts/collision_avoidance.py` |
| Camera-based fire detection and approach | `src/firebot_description/scripts/fire_navigation.py` |
| Gazebo plugin that places the fire and removes it on a hit | `src/firebot_control/src/fire_plugin.cpp` |
| Gazebo plugin that ends the run on contact with the fire | `src/firebot_control/src/fire_extinguish.cpp` |

## Setup

You need Ubuntu 20.04, ROS Noetic and Gazebo 11.

```bash
sudo apt install ros-noetic-desktop-full ros-noetic-turtlebot3-gazebo ros-noetic-cv-bridge
pip3 install torch ultralytics opencv-python

git clone https://github.com/admiral-vader88/autonomous-firefighting-robot.git
cd autonomous-firefighting-robot
source /opt/ros/noetic/setup.bash
catkin_make
source devel/setup.bash
```

## Run

```bash
roslaunch firebot_description start_simulation.launch
```

This opens the TurtleBot3 house world and spawns the robot, the arm and a fire.

## Status

Work in progress. Still to be connected in this repo:

- [ ] Wheel drive, so the robot responds to `/cmd_vel`
- [ ] Camera and LiDAR publishing to `/camera/image_raw` and `/scan`
- [ ] Fire-trained YOLOv8 weights, and loading them through the `ultralytics` package
- [ ] Joints that hold the arm, ball and sensors to the body
- [ ] The throw itself
- [ ] SLAM navigation

## License

[MIT](LICENSE)
