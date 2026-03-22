## USTB 19th Smart Car Project
### Introduction
This repository contains the software stack for the 19th Smart Car competition project from USTB. It is built on the ROS (Robot Operating System) framework using a Catkin workspace. The system integrates autonomous navigation, visual perception, and simulation capabilities.

### Features
Autonomous Navigation: Utilizes teb_local_planner for local path planning and ucar_navigation for global strategy.
Visual Perception: Integrates yolov5_ros for object detection and qr for QR code recognition.
Simulation: Supports Gazebo simulation with mecanum_sim (Nexus 4WD Mecanum wheel model).
Control Logic: Core decision-making handled in ucar_decision and ucar_commander.
Hardware Interface: Camera drivers via usb_cam and custom timers in ucar_accumtimer.
#### Prerequisites
OS: Ubuntu 18.04/20.04 (Recommended for ROS Melodic/Noetic)
ROS: ROS Melodic or Noetic
#### Dependencies:
catkin
OpenCV
YOLOv5 (PyTorch environment)
Gazebo
Installation
#### Clone the Repository:

``` bash
cd ~/catkin_ws/src
git clone https://github.com/CarllSagan/ustb_smartcar19th.git
```
#### Install Dependencies:

```bash
rosdep install --from-paths . --ignore-src -r -y
```
#### Build the Workspace:

```bash
cd ~/catkin_ws
catkin_make
source devel/setup.bash
```
#### Usage
Launch Simulation
To start the Gazebo simulation with the Mecanum robot model:

``` bash
roslaunch gazebo_pkg simulation.launch
```
#### Run Navigation Stack
To launch the navigation modules including teb_local_planner:

``` bash
roslaunch ucar_navigation navigation.launch
```
#### Run Perception Nodes
To start object detection and QR code reading:

``` bash
roslaunch yolov5_ros detection.launch
roslaunch qr qr_detection.launch
```
#### Main Logic Node
The core logistics logic is implemented in src/smart_logistics_node.cpp. Compile and run via the ucar_bringup package:

```bash
roslaunch ucar_bringup main_system.launch
```
### Project Structure
``` text
.
├── src                     # Source code directory
│   ├── ucar_bringup        # Launch files and system bringup
│   ├── ucar_navigation     # Navigation stack configuration
│   ├── ucar_decision       # Decision-making logic
│   ├── ucar_commander      # Command control interfaces
│   ├── yolov5_ros          # YOLOv5 integration
│   ├── teb_local_planner   # Local planner configuration
│   ├── gazebo_pkg          # Gazebo simulation models
│   ├── mecanum_sim         # Robot description and simulation
│   ├── usb_cam             # Camera drivers
│   └── smart_logistics_node.cpp  # Main entry point
├── build                   # Catkin build directory (Auto-generated)
├── devel                   # Catkin development environment (Auto-generated)
└── README.md               # Project documentation
```

### License
This project is developed for academic and competition purposes. Please refer to the individual package licenses for specific terms.

### Notes
Ensure the devel/setup.bash is sourced in every new terminal session.
Calibration files for usb_cam should be placed in the config directory within respective packages.
For real robot deployment, check hardware interfaces in ucar_bringup.