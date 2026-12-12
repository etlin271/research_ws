# IA*-FTG Autonomous Navigation Robot (2026 ISEF project)

A ROS 2 workspace for a differential-drive robot that navigates to a goal using an improved A* global planner (`IA*`) and an improved Follow-the-Gap (`FTG`) local controller. It was tested against a classical A* baseline.

## What it does

- `IA*`: A* with obstacle inflation and a penalty for paths that pass close to obstacles.
- Improved Follow-the-Gap: a gap scoring function that weighs clearance, goal alignment, the static map and motion consistency, combined with pure pursuit path following.
- Both were compared against classical A* in physical runs, looking at path completion and collisions.

## Hardware

- Raspberry Pi 4B running ROS 2
- Teensy 4.0 for low-level motor and encoder control
- 2D LiDAR
- Two DRV8871 motor drivers and wheel encoders

## Packages (in src/)

- `research_bot_navigation`: planners and controllers (Python)
- `research_bot_bringup`: launch files for simulation and the real robot
- `research_bot_description`: URDF/xacro model and meshes
- `robot_hardware_communication`: sends velocity commands to the Teensy
- `research_bot_teleop`: keyboard teleoperation
- `diffdrive_teensy`: ros2_control hardware interface (adapted, see Attribution)
- `config`: SLAM, AMCL and controller configuration, plus trial maps

Main files in `research_bot_navigation`:

- `new_classical_astar_with_metrics.py`: classical A* baseline
- `new_improved_astar_with_metrics.py`: `IA*`
- `pure_pursuit_ftg_controller.py`: FTG controller

The other planner files are earlier versions kept for the project history. Launch files for each setup are in `src/research_bot_bringup/launch/`.

## Build

    cd ~/research_ws
    colcon build
    source install/setup.bash

## Notes

Paths, serial ports and sensor settings are specific to my robot. Only the maps from the trials are included.

## Attribution

- `diffdrive_teensy` is adapted from the ros2_control DiffBot demo (Stogl Robotics, Apache-2.0) and Josh Newans' diffdrive_arduino. It keeps its original license and authors.
- The Teensy firmware it talks to is a port of Josh Newans' ros_arduino_bridge, in a separate repository.
- Everything else, including the planners and controllers, is my own work, under the MIT license (see LICENSE).
