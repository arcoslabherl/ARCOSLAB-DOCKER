# ARCOSLAB-DOCKER

Reproducible Docker environments for robotics development at
**ARCoS Lab — University of Costa Rica.**

This repository provides containerized development environments
for NVIDIA Jetson platforms, ROS 2, robotics sensors and robot
simulation.

Each integration has its own Docker environment, ROS 2 workspace
and configuration files.

## Supported Integrations

| Platform | Sensor | Integration | Documentation |
| --- | --- | --- | --- |
| NVIDIA Jetson AGX Orin | RoboSense E1R | RSLiDAR SDK, ROS 2 Humble, RViz2 | [RoboSense E1R](jetson-orin/rslidar_sdk/README.md) |
| NVIDIA Jetson AGX Orin | Ouster OS1-128 | Official Ouster ROS driver, ROS 2 Humble, RViz2 | [Ouster OS1-128](jetson-orin/ouster_ros/README.md) |
| Dell Precision 5860 Tower or x86_64 PC | Franka Panda + GELLO | ROS 2 Humble, simulator and real robot (libfranka 0.8.0), RViz2 | [Franka Panda with a GELLO](tower/panda_sim/README.md) |
| x86_64 PC with an NVIDIA GPU | ZED Mini + Apple Vision Pro | ZED SDK, Vuer (WebXR), ROS 2 Humble, 2-servo camera mount that follows the head | [TeleVision](tower/television/README.md) |
| Dell Precision 5860 Tower or x86_64 PC | Ouster OS1-128 | Official Ouster ROS driver, ROS 2 Humble, RViz2 | [Ouster OS1-128 on x86_64](tower/ouster_ros/README.md) |

Both sensors have been tested with live point cloud visualization in RViz2.

## Repository Structure

```text
ARCOSLAB-DOCKER/
├── common/
│   └── base-jetson/
│       └── base-zedsdk-jetson-jp-ros2-humble/
├── jetson-orin/
│   ├── rslidar_sdk/
│   └── ouster_ros/
├── tower/
│   ├── panda_sim/
│   │   ├── Dockerfile
│   │   ├── Makefile
│   │   ├── patches/
│   │   └── ros2_ws/
│   ├── television/
│   └── ouster_ros/
└── README.md
```

- **`common/`** contains the shared Docker base environment.
- **`jetson-orin/rslidar_sdk/`** contains the RoboSense E1R integration.
- **`jetson-orin/ouster_ros/`** contains the Ouster OS1-128 integration, including a versioned compatibility patch.
- **`tower/panda_sim/`** contains GELLO teleoperation of the Franka
  Panda, in a simulator or on the real robot, for x86_64 computers.
- **`tower/television/`** streams the ZED Mini's stereo video to the
  Apple Vision Pro and moves the camera mount with the head.
- **`tower/ouster_ros/`** is the Ouster OS1-128 integration for x86_64
  computers (same driver and patch as the Jetson one).

## Technology Stack

- NVIDIA Jetson AGX Orin and JetPack 6.1
- Docker with NVIDIA Container Runtime
- ROS 2 Humble
- RViz2
- C++ and Python
- Ethernet-based LiDAR communication

## Getting Started

### 1. Clone the repository

```bash
git clone -b develop https://github.com/arcoslabherl/ARCOSLAB-DOCKER.git
cd ARCOSLAB-DOCKER
```

### 2. Build the shared Jetson base image

```bash
cd common/base-jetson/base-zedsdk-jetson-jp-ros2-humble
make .build
```

### 3. Select a sensor integration

**RoboSense E1R**

Follow the [RoboSense setup guide](jetson-orin/rslidar_sdk/README.md) for dependency installation, network configuration, ROS 2 compilation, and RViz2 visualization.

**Ouster OS1-128**

Follow the [Ouster setup guide](jetson-orin/ouster_ros/README.md) for the pinned driver, compatibility patch, network configuration, and RViz2 visualization.

-----
### Franka Panda with a GELLO

It doesn't use the Jetson base image (step 2). Install, use and what
each guide covers: [tower/panda_sim/README.md](tower/panda_sim/README.md).
What was tested on the real Panda and what is left: its
[project status](tower/panda_sim/README.md#project-status-december-2026).

### TeleVision and Ouster on x86_64

They don't use the Jetson base image either. Follow
[tower/television/README.md](tower/television/README.md) and
[tower/ouster_ros/README.md](tower/ouster_ros/README.md).

## Development Guidelines

- Keep each sensor integration in its own directory and ROS 2 workspace.
- Use pinned upstream driver versions for reproducible builds.
- Store local configuration files, startup scripts, and compatibility patches in Git.
- Do not commit downloaded vendor repositories, compiled workspaces, generated sensor metadata, or container data.
- Review each sensor's README before configuring Ethernet or launching its driver.

## Documentation

- [RoboSense E1R — Setup and Usage](jetson-orin/rslidar_sdk/README.md)
- [Ouster OS1-128 — Setup and Usage](jetson-orin/ouster_ros/README.md)
- [Franka Panda with a GELLO — Setup and Usage](tower/panda_sim/README.md)
- [GELLO session, step by step](tower/panda_sim/TELEOP.md)
- [TeleVision — Setup and Usage](tower/television/README.md)
- [Ouster OS1-128 on x86_64 — Setup and Usage](tower/ouster_ros/README.md)

## License

GNU General Public License v3.0, see [LICENSE](LICENSE), the same license
as the ARCoS-Lab repositories this project builds on. Third-party code keeps
its own license, noted in the file: the libfranka rate limiter copied into
`tower/panda_sim/ros2_ws/tools/fake_franka/src/rate_limiting.h` is
Apache-2.0 (Franka Emika GmbH).

## About

Developed as part of robotics research and development activities at **ARCoS Lab, University of Costa Rica**.
