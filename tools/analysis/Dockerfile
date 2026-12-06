FROM ros:humble-ros-core

RUN apt-get update \
    && apt-get install -y --no-install-recommends \
        ros-humble-nav-msgs \
        ros-humble-rosbag2 \
        ros-humble-rosbag2-storage-mcap \
        ros-humble-sensor-msgs \
        ros-humble-tf-transformations \
    && rm -rf /var/lib/apt/lists/*

WORKDIR /workspace
