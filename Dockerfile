FROM osrf/ros:humble-desktop-full

ENV ROS_DISTRO=humble

RUN apt-get update \
    && apt-get install -y --no-install-recommends \
      python3-colcon-common-extensions \
      python3-rosdep \
      ros-${ROS_DISTRO}-turtlesim \
      ros-${ROS_DISTRO}-rqt \
      ros-${ROS_DISTRO}-rqt-graph \
      ros-${ROS_DISTRO}-joint-state-publisher-gui \
    && (rosdep init 2>/dev/null || true) \
    && rosdep update --rosdistro "${ROS_DISTRO}" \
    && rm -rf /var/lib/apt/lists/*

WORKDIR /workspace
COPY . /workspace
COPY .docker/ros2-start-entrypoint.sh /usr/local/bin/ros2-start-entrypoint
RUN chmod +x /usr/local/bin/ros2-start-entrypoint \
    && printf '\nsource /opt/ros/humble/setup.bash\n' >> /root/.bashrc \
    && printf '[ -f /workspace/install/setup.bash ] && source /workspace/install/setup.bash\n' >> /root/.bashrc

ENTRYPOINT ["/ros_entrypoint.sh"]
CMD ["/usr/local/bin/ros2-start-entrypoint"]
