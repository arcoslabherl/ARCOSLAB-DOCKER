# ARCoS-Lab - Ouster OS1-128
# x86_64 workstation (Dell Precision 5860 Tower) / ROS 2 Humble
#
# x86_64 port of jetson-orin/ouster_ros: same driver, same patch, same
# configuration. Only the base image changes: the Jetson version starts from
# the ZED SDK JetPack image (ARM64 + CUDA), which the Ouster driver never uses.

# Same pinned base as tower/panda_sim (ros:humble-ros-base as of 2026-10-27).
FROM ros:humble-ros-base@sha256:d9bcf2e6f72df127fdee07048c2e87b1b4b9a59a74af0592f4489fc2844aa855

ENV DEBIAN_FRONTEND=noninteractive

# Ouster ROS 2 dependencies
RUN apt-get update && \
    apt-get install -y --no-install-recommends \
        build-essential \
        cmake \
        git \
        python3-colcon-common-extensions \
        libeigen3-dev \
        libjsoncpp-dev \
        libspdlog-dev \
        libcurl4-openssl-dev \
        libssl-dev \
        libtins-dev \
        libzip-dev \
        libpcl-dev \
        libopencv-dev \
        ros-humble-pcl-ros \
        ros-humble-tf2-eigen \
        ros-humble-cv-bridge \
        ros-humble-rmw-cyclonedds-cpp \
        ros-humble-rviz2 && \
    rm -rf /var/lib/apt/lists/*

COPY ./ros_entrypoint.sh /sbin/ros_entrypoint.sh
RUN chmod +x /sbin/ros_entrypoint.sh

ENTRYPOINT ["/sbin/ros_entrypoint.sh"]
CMD ["bash"]

WORKDIR /ros2_ws
