# Simulation Files

These files must be placed into your PX4-Autopilot installation for the ArUco mission simulation to work.

## Setup

1. Copy the ArUco tag 3 model into PX4's models directory:
   ```
   cp -r arucotag_3/ ~/PX4-Autopilot/Tools/simulation/gz/models/
   ```

2. Copy the world file (or replace the existing one):
   ```
   cp aruco.sdf ~/PX4-Autopilot/Tools/simulation/gz/worlds/
   ```

## What these files do

- **arucotag_3/**: A 0.5m x 0.5m ArUco tag (ID 3, dictionary DICT_4X4_250) placed as a ground target 2m East of the drone's start position.
- **aruco.sdf**: Gazebo world containing the ground plane, both ArUco tags (ID 0 at origin, ID 3 at position 2,0,0), and standard physics/lighting.

## Running the simulation

Terminal 1 (PX4 SITL):
```
cd ~/PX4-Autopilot && PX4_GZ_WORLD=aruco make px4_sitl gz_x500_mono_cam_down
```

Terminal 2 (DDS bridge):
```
snap run micro-xrce-dds-agent udp4 -p 8888
```

Terminal 3 (Mission):
```
export GZ_VERSION=harmonic
source ~/tracktor-beam/install/setup.bash
ros2 launch aruco_mission mission.launch.py
```
