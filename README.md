# Autonomous Firefighting Robot

A ROS Noetic and Gazebo robot that explores a house it has never seen, finds a fire with its camera, and puts it out by throwing an extinguisher ball from a catapult arm.

[![The robot explores the house, finds the fire and throws a ball at it](docs/demo.gif)](docs/simulation.mp4)

**[Watch the full simulation video](docs/simulation.mp4)** (45 seconds)

**Authors:** Pranav Jha, Tanishq Khurana and Rohit Mittal, Department of IoT & Intelligent Systems, Manipal University Jaipur

**Paper:** [Autonomous Firefighting Robot with Catapult-Based Suppression in ROS-Gazebo Environment](https://link.springer.com/chapter/10.1007/978-3-032-19529-6_24), HITA 2025

The code has grown since the paper, so it is not the exact version behind the paper's results. See [Changes since the paper](#changes-since-the-paper).

## How it works

1. **Explore.** gmapping builds a map from the LiDAR. The robot keeps driving to the edge of the known map with move_base until the camera sees fire.
2. **Find.** A YOLOv8 model detects the fire. The camera gives its direction and the LiDAR its distance. If the two disagree, something is in the way.
3. **Approach.** The robot moves to a spot about 2.6 m away with a clear line to the fire.
4. **Throw.** It lines up the catapult, swings the arm, and lets the ball go when the predicted path crosses the fire. If it misses, it reloads and tries again, with six balls in total.

![Render of the firebot body, catapult arm and extinguisher ball](docs/robot.png)

## Setup

You need Ubuntu 20.04, ROS Noetic and Gazebo 11.

```bash
sudo apt install ros-noetic-desktop-full ros-noetic-gmapping ros-noetic-move-base ros-noetic-dwa-local-planner python3-pip
pip3 install ultralytics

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

| Option | What it does |
|:--|:--|
| `rviz:=true` | Shows the map, LiDAR, planned path and fire detections |
| `fire_x:=3.6 fire_y:=-2.4` | Moves the fire |
| `x:=2.6 y:=-2.2 yaw:=1.57` | Moves the robot's start |
| `mission:=false` | Starts everything except the mission, for driving by hand |
| `gui:=false` | Runs without the Gazebo window |

With `mission:=false` you can throw a ball yourself. This one lands 3 m ahead:

```bash
rosservice call /firebot/throw "{distance: 3.0, height: 0.35}"
```

## Results in simulation

| Test | Result |
|:--|:--|
| 16 missions: 6 with the default setup, 9 with random start and fire positions in different rooms, 1 with furniture in the way | All 16 fires put out, each with one throw |
| House with no fire | Explored it all, then stopped |
| Throws at 2 to 4 m | Landed within 1 cm of the target distance |
| Fire detector on 150 held-out simulated images | Found 84 of 88 fires, no false alarms |

## Changes since the paper

Made in December 2026, compared with the project files from the time of the paper.

| Part | Before | Now |
|:--|:--|:--|
| Robot model | The wheels were template code that Gazebo could not read. The ball and sensors were loose, and the arm was a separate model | One model with every part attached, including eight wheels, the arm and the ball |
| Driving | No drive, so `/cmd_vel` did nothing | Skid-steer drive with odometry |
| Camera and LiDAR | Defined, but not publishing to ROS | Publish to `/camera/image_raw` and `/scan` |
| Fire detection | A general YOLOv8 model with no fire class; any object counted as fire | YOLOv8 trained to detect the simulated fire, with red and orange decoys in the training images |
| Navigation | Drove forward when something was detected | SLAM with gmapping, path planning with move_base, and a search of the whole house |
| Aiming | None | Camera and LiDAR together locate the fire, and the robot moves if something blocks the throw |
| Catapult | Arm and ball meshes only | A Gazebo plugin that swings the arm, times the release and reloads, up to six throws |
| Putting the fire out | The fire waited for a hit message that nothing sent | The fire goes out when a ball touches it |
| Test world | TurtleBot3 house | Three-room house included in this repo |

The body, wheels, arm and ball still use the original Blender meshes.

## What's here

| Part | Files |
|:--|:--|
| Mission: explore, approach, aim, throw | `src/firebot_description/scripts/fire_navigation.py` |
| Fire detector | `src/firebot_description/scripts/fire_detector.py` |
| Simple LiDAR wandering, separate from the mission | `src/firebot_description/scripts/collision_avoidance.py` |
| Catapult plugin | `src/firebot_control/src/catapult_plugin.cpp` |
| Fire plugins: placing it, and noticing a hit | `src/firebot_control/src/fire_plugin.cpp`, `fire_extinguish.cpp` |
| Robot and fire models | `src/firebot_description/models/` |
| SLAM and navigation settings | `src/firebot_description/config/` |
| Trained detector weights | `src/firebot_description/weights/fire_sim.pt` |

## Limits

- The detector was trained only on images from this simulation. It will not recognise real fire without retraining on real photos.
- Wheel odometry comes from the simulator and is close to perfect, which makes SLAM easier than on a real robot.
- Reloading is simplified: the next ball is placed in the cup without a loading mechanism.

## License

[MIT](LICENSE). The detector uses [Ultralytics YOLOv8](https://github.com/ultralytics/ultralytics), which has its own AGPL-3.0 license. The weights were fine-tuned from its `yolov8n` model.
