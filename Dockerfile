FROM ros:humble-ros-base

ENV DEBIAN_FRONTEND=noninteractive
ENV ROS_DISTRO=humble
ENV GZ_VERSION=fortress

RUN apt-get update && apt-get install -y --no-install-recommends \
    build-essential \
    pybind11-dev python3-dev \
    ffmpeg \
    util-linux \
    git \
    python3-colcon-common-extensions \
    python3-pip \
    python3-pytest \
    python3-yaml \
    python3-websockets \
    python3-numpy \
    python3-opencv \
    python3-serial \
    libpcap-dev \
    libyaml-cpp-dev \
    python3-rosdep \
    python3-vcstool \
    ros-humble-ament-cmake \
    ros-humble-ament-cmake-pytest \
    ros-humble-ament-lint-auto \
    ros-humble-ament-lint-common \
    ros-humble-ackermann-msgs \
    ros-humble-launch \
    ros-humble-launch-ros \
    ros-humble-geometry-msgs \
    ros-humble-mavros \
    ros-humble-mavros-extras \
    ros-humble-mavros-msgs \
    ros-humble-rosbag2 \
    ros-humble-rosbag2-storage-default-plugins \
    ros-humble-nav-msgs \
    ros-humble-sensor-msgs \
    ros-humble-std-msgs \
    ros-humble-rosgraph-msgs \
    ros-humble-tf2-ros \
    ros-humble-xacro \
    ros-humble-robot-state-publisher \
    ros-humble-robot-localization \
    ros-humble-pointcloud-to-laserscan \
    ros-humble-nav2-collision-monitor \
    ros-humble-nav2-lifecycle-manager \
    ros-humble-navigation2 \
    ros-humble-nav2-bringup \
    ros-humble-rviz2 \
    ros-humble-ros-gz-sim \
    ros-humble-ros-gz-bridge \
    geographiclib-tools \
    liburdfdom-tools \
    && rm -rf /var/lib/apt/lists/*

# geometry2 0.25.23 introduced an ABBA deadlock between a costmap's scan
# MessageFilter and its TF listener (ros2/geometry2#992, fixed by #990).
# Keep this separate from the cached dependency layer so existing CI images
# also receive the fix. Fail the build if the apt repository lacks it.
RUN dpkg-query -W ros-humble-tf2 ros-humble-tf2-ros \
    && apt-get update \
    && apt-get install -y --no-install-recommends \
        ros-humble-tf2 ros-humble-tf2-ros \
    && dpkg --compare-versions "$(dpkg-query -W -f='${Version}' ros-humble-tf2)" ge 0.25.24 \
    && dpkg --compare-versions "$(dpkg-query -W -f='${Version}' ros-humble-tf2-ros)" ge 0.25.24 \
    && dpkg-query -W ros-humble-tf2 ros-humble-tf2-ros \
    && rm -rf /var/lib/apt/lists/*

# MAVROS needs the GeographicLib datasets before a physical Pixhawk owner can
# be started. Use the script shipped by the installed package, not a fetched
# copy, while the image is still root.
RUN . /opt/ros/${ROS_DISTRO}/setup.sh \
    && ros2 run mavros install_geographiclib_datasets.sh

# Ubuntu 22.04 ships websockets 9.1, whose client still passes the removed
# ``loop=`` argument on Python 3.10.  Pin a compatible release for both the
# bridge runtime and its real transport tests.
RUN python3 -m pip install --no-cache-dir websockets==10.4

# All development and Gazebo processes use the same RMW as the rover.
RUN apt-get update \
    && apt-get install -y --no-install-recommends ros-humble-rmw-cyclonedds-cpp \
    && rm -rf /var/lib/apt/lists/*
ENV RMW_IMPLEMENTATION=rmw_cyclonedds_cpp

# Only CI enables the compiler launchers via .github/compose.ci.yaml.
RUN apt-get update \
    && apt-get install -y --no-install-recommends ccache \
    && rm -rf /var/lib/apt/lists/*

# Private Nav2 cores for the simulation launch only. Do not export their
# directory via ENV, ament hooks, or the real runtime image.
COPY tools/nav2_sim_clock/ /tmp/nav2_sim_clock/
RUN bash /tmp/nav2_sim_clock/build.sh /opt/salus/nav2_sim_clock \
    && rm -rf /tmp/nav2_sim_clock

ARG USERNAME=ros
ARG USER_UID=1000
ARG USER_GID=1000

RUN groupadd --gid ${USER_GID} ${USERNAME} \
    && useradd --uid ${USER_UID} --gid ${USER_GID} -m ${USERNAME} \
    && mkdir -p /ros2_ws \
    && chown -R ${USERNAME}:${USERNAME} /ros2_ws

COPY entrypoint.sh /ros_entrypoint.sh
RUN chmod +x /ros_entrypoint.sh

USER ${USERNAME}
WORKDIR /ros2_ws
ENTRYPOINT ["/ros_entrypoint.sh"]
CMD ["bash"]
