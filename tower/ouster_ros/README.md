# Ouster OS1-128 - x86_64 workstation

Docker environment for the Ouster OS1-128 LiDAR on an x86_64 computer
(Dell Precision 5860 Tower or any x86_64 Linux PC) using ROS 2 Humble,
the official Ouster ROS driver and RViz2.

This is the x86_64 port of [jetson-orin/ouster_ros](../../jetson-orin/ouster_ros/README.md):
same driver commit, same compatibility patch, same sensor configuration.
Only the Docker base image changes (`ros:humble-ros-base` instead of the
ZED SDK JetPack image), so no NVIDIA runtime or ZED SDK is needed.

## Requirements

- x86_64 Linux with Docker (no NVIDIA Container Runtime needed)
- Git and Make
- X11 graphical environment (for RViz2)
- Ouster OS1-128 connected via Ethernet

## 1. First-time setup

    cd tower/ouster_ros
    make setup

This runs, in order:

- `make .pull`: downloads the official Ouster ROS driver at the pinned
  commit, initializes its submodules and applies the WINDOW compatibility
  patch (safe to repeat).
- `make .build`: builds the Docker image `arcoslab-ouster:os1-128-x86`.
- `make run`: starts the container `ouster-os1-128`.
- `make .colcon_build`: builds the ROS 2 workspace inside the container.

Rebuild the workspace only when the driver source changes.

## 2. Configure Ethernet

The sensor configuration in `config/driver_params.yaml` uses:

- Ouster host IP: 169.254.168.100
- Ouster sensor IP: 169.254.168.178

Both are link-local addresses (the sensor takes one when it finds no
DHCP). Connect the sensor straight to the wired port and give that
connection a fixed address. NetworkManager usually lets a logged-in
user do this without sudo (replace the connection name with yours;
`nmcli connection show` lists them):

    nmcli connection modify "Wired connection 1" \
      ipv4.method manual ipv4.addresses 169.254.168.100/16
    nmcli connection up "Wired connection 1"

Verify:

    ip -4 addr show
    ping -c 3 169.254.168.178

If the profile stays on `ipv4.method auto`, NetworkManager waits 45 s
for DHCP, fails and drops the address; that is why `manual` is needed.
Switch it back to `auto` to use that port on a normal network again.

If the sensor has another IP, change `sensor_hostname` and `udp_dest`
in `config/driver_params.yaml`; the container reads it at launch, no
rebuild needed.

### Firewall

The LiDAR data is unsolicited incoming UDP, which a host firewall
drops (the HTTP configuration still works, so the symptom is only
`sensor::poll_client() returned error or timed out` in the driver and
an empty RViz). With ufw, this needs sudo:

    sudo ufw allow in on <iface> from 169.254.168.178 proto udp comment 'Ouster OS1-128'

Replace `<iface>` with the wired interface (`eno1`, `enp...`).

## 3. Launch Ouster and RViz2

    make run      # if the container is not running
    make debug

Inside the container:

    ./start_ouster.sh

It starts the Ouster driver with `/ouster_config/driver_params.yaml` and
opens RViz2 (Fixed Frame `os_sensor`, topic `/ouster/points`, Best Effort).
Sensor initialization takes about 10-15 seconds.

## 4. Verify ROS 2 data

In another `make debug` terminal:

    ros2 lifecycle get /ouster/os_driver
    ros2 topic info /ouster/points
    ros2 topic hz /ouster/points

Expected: driver state `active`, one publisher, about 10 Hz at 1024x10.

## 5. Stop

Ctrl+C in the `start_ouster.sh` terminal, `exit`, then on the host:

    make stop

## Configuration

- Sensor: Ouster OS1-128 (tested firmware 3.1.0 on the Jetson)
- ROS distribution: Humble, DDS: Cyclone DDS, ROS_DOMAIN_ID: 42,
  ROS_LOCALHOST_ONLY=1 (see Notes)
- Point cloud topic: /ouster/points, fixed frame: os_sensor
- Container: ouster-os1-128, image: arcoslab-ouster:os1-128-x86

## Project structure

- Dockerfile: x86_64 image (ros:humble-ros-base + Ouster dependencies)
- Makefile: download, build and run commands
- config/driver_params.yaml: Ouster sensor parameters
- patches/: versioned driver compatibility fix (WINDOW field)
- ros_entrypoint.sh: ROS 2 environment initialization
- ros2_ws/build_ws.sh, ros2_ws/start_ouster.sh: build and launch helpers
- ros2_ws/src/: workspace sources (the driver is downloaded, not committed)

## Notes

- DDS stays on loopback (`ROS_LOCALHOST_ONLY=1` in the entrypoint and in
  `start_ouster.sh`). CycloneDDS hangs at startup when it enables
  multicast on the link-local LiDAR interface, which left the driver
  stuck before contacting the sensor (x86_64 laptop, 2026-11-27). Driver
  and RViz2 run in this container, and other `--network=host`
  containers on the same machine still see the topics. To view the
  cloud from another computer, drop the variable and bind CycloneDDS to
  the right interface with `CYCLONEDDS_URI`.
- `ros2 topic hz/echo` on `/ouster/points` need
  `--qos-reliability best_effort`; the driver publishes sensor-data QoS.
- On Ctrl+C the driver sometimes exits with a segfault (exit code -11)
  during shutdown. Harmless; the data was fine.
- The container runs as your host user, so the files colcon writes in
  `ros2_ws/` are yours. If an older checkout left root-owned files there,
  run `make fix-owner` once.
- The driver writes the sensor metadata JSON next to where it is
  launched (`ros2_ws/169.254.168-metadata.json`, ignored by git).

## Status (December 2026)

- Verified 2026-11-27 on an x86_64 laptop (CachyOS, Docker 29) with the
  real sensor: OS1-128 firmware 3.1.0, 1024x10, cloud 128x1024 in RViz2.
- Not run on the lab tower yet.
- The RoboSense E1R (`jetson-orin/rslidar_sdk/`) has no x86_64 port yet.
