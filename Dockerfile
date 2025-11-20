# Progressive Robotics – ROS 2 dev container

# Step 1.1: start from official Ubuntu 22.04 base image
FROM ubuntu:22.04

# Avoid interactive prompts during build (e.g. tzdata)
ENV DEBIAN_FRONTEND=noninteractive

# ---- Set locale (UTF-8), as recommended by ROS 2 docs ----
RUN apt-get update && apt-get install -y locales \
    && locale-gen en_US en_US.UTF-8 \
    && update-locale LC_ALL=en_US.UTF-8 LANG=en_US.UTF-8 \
    && rm -rf /var/lib/apt/lists/*

ENV LANG=en_US.UTF-8
ENV LC_ALL=en_US.UTF-8

# ---- Basic tools needed to add ROS 2 repository ----
RUN apt-get update && apt-get install -y \
    curl \
    gnupg2 \
    lsb-release \
    software-properties-common \
    && rm -rf /var/lib/apt/lists/*

# ---- Add ROS 2 APT repository and key (for Humble on Ubuntu 22.04) ----
# Based on official docs: https://docs.ros.org/en/humble/Installation/Ubuntu-Install-Debs.html
RUN curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key \
      -o /usr/share/keyrings/ros-archive-keyring.gpg \
    && sh -c 'echo "deb [arch=$(dpkg --print-architecture) \
      signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] \
      http://packages.ros.org/ros2/ubuntu $(lsb_release -cs) main" \
      > /etc/apt/sources.list.d/ros2.list'

# ---- Install ROS 2 Humble (desktop variant) ----
RUN apt-get update && apt-get install -y \
    ros-humble-desktop \
    ros-humble-xacro \
    libeigen3-dev \
    libyaml-cpp-dev \
    ros-humble-rviz-visual-tools \
    build-essential \
    cmake \
    git \
    python3-colcon-common-extensions \
    && rm -rf /var/lib/apt/lists/*

# ---- Environment: remember which ROS distro we use ----
ENV ROS_DISTRO=humble

# ---- Create workspace directory (will be used later) ----
RUN mkdir -p /ros2_ws/src
WORKDIR /ros2_ws

# ---- Auto-source ROS 2 in every shell ----
RUN echo "source /opt/ros/humble/setup.bash" >> /root/.bashrc

# Default command: interactive shell
CMD ["bash"]
