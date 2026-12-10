FROM osrf/ros:humble-desktop-full

ENV ROS_DISTRO=humble

RUN apt-get update && apt-get install -y --no-install-recommends \
      python3-colcon-common-extensions \
      python3-pip \
      python3-rosdep \
      ros-${ROS_DISTRO}-joint-state-publisher-gui \
      ros-${ROS_DISTRO}-robot-state-publisher \
      ros-${ROS_DISTRO}-rviz2 \
    && python3 -m pip install --no-cache-dir "mujoco>=3.1,<4.0" \
    && (rosdep init 2>/dev/null || true) \
    && rosdep update --rosdistro "${ROS_DISTRO}" \
    && rm -rf /var/lib/apt/lists/*

WORKDIR /workspace
COPY . /workspace/src/lesson_urdf

COPY .docker/lesson-urdf-entrypoint.sh /usr/local/bin/lesson-urdf-entrypoint
RUN chmod +x /usr/local/bin/lesson-urdf-entrypoint

ENTRYPOINT ["/ros_entrypoint.sh"]
CMD ["/usr/local/bin/lesson-urdf-entrypoint"]
