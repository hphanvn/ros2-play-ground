FROM osrf/ros:jazzy-desktop

ENV DEBIAN_FRONTEND=noninteractive \
    ROS_DISTRO=jazzy

# Install C++17, Eigen3, ros2_control, MCAP, lifecycle, and testing dependencies in one layer
RUN apt-get update && apt-get install -y --no-install-recommends \
    build-essential \
    cmake \
    git \
    make \
    sudo \
    libeigen3-dev \
    python3-colcon-common-extensions \
    python3-rosdep \
    python3-pytest \
    python3-numpy \
    python3-yaml \
    ros-jazzy-xacro \
    ros-jazzy-robot-state-publisher \
    ros-jazzy-joint-state-publisher \
    ros-jazzy-tf2-tools \
    ros-jazzy-ros2-control \
    ros-jazzy-ros2-controllers \
    ros-jazzy-hardware-interface \
    ros-jazzy-controller-manager \
    ros-jazzy-controller-interface \
    ros-jazzy-pluginlib \
    ros-jazzy-rclcpp-lifecycle \
    ros-jazzy-rclcpp-components \
    ros-jazzy-lifecycle-msgs \
    ros-jazzy-message-filters \
    ros-jazzy-rosbag2-storage-mcap \
    ros-jazzy-rosbag2-py \
    ros-jazzy-launch-testing-ament-cmake \
    ros-jazzy-launch-testing-ros \
    ros-jazzy-ament-cmake-gtest \
    ros-jazzy-rmw-cyclonedds-cpp \
    && rm -rf /var/lib/apt/lists/*

# Install Gazebo Harmonic + gz_ros2_control for 3D physics & rendered camera simulation
RUN apt-get update && apt-get install -y --no-install-recommends \
    ros-jazzy-ros-gz-sim \
    ros-jazzy-ros-gz-bridge \
    ros-jazzy-gz-ros2-control \
    xvfb \
    x11vnc \
    novnc \
    websockify \
    && rm -rf /var/lib/apt/lists/* \
    && printf '<!DOCTYPE html><html><head><meta http-equiv="refresh" content="0; url=vnc.html?autoconnect=1&resize=scale"></head><body></body></html>\n' > /usr/share/novnc/index.html

# Create non-root user matching host UID/GID (handles Ubuntu 24.04 default UID 1000 'ubuntu' user)
ARG USERNAME=ros
ARG USER_UID=1000
ARG USER_GID=${USER_UID}

RUN set -eux; \
    existing_user="$(getent passwd "${USER_UID}" | cut -d: -f1 || true)"; \
    if [ -n "${existing_user}" ] && [ "${existing_user}" != "${USERNAME}" ]; then \
        userdel -r "${existing_user}"; \
    fi; \
    existing_group="$(getent group "${USER_GID}" | cut -d: -f1 || true)"; \
    if [ -n "${existing_group}" ] && [ "${existing_group}" != "${USERNAME}" ]; then \
        groupmod -n "${USERNAME}" "${existing_group}"; \
    elif [ -z "${existing_group}" ]; then \
        groupadd --gid "${USER_GID}" "${USERNAME}"; \
    fi; \
    if ! id -u "${USERNAME}" >/dev/null 2>&1; then \
        useradd --uid "${USER_UID}" --gid "${USER_GID}" -m -s /bin/bash "${USERNAME}"; \
    fi; \
    echo "${USERNAME} ALL=(ALL) NOPASSWD:ALL" > "/etc/sudoers.d/${USERNAME}"; \
    chmod 0440 "/etc/sudoers.d/${USERNAME}"

# Install entrypoint and noVNC runner, stripping any Windows CRLF defensively
COPY docker/entrypoint.sh /usr/local/bin/entrypoint.sh
COPY docker/run_external_sdk_novnc.sh /usr/local/bin/run_external_sdk_novnc.sh
RUN sed -i 's/\r$//' /usr/local/bin/entrypoint.sh /usr/local/bin/run_external_sdk_novnc.sh \
    && chmod +x /usr/local/bin/entrypoint.sh /usr/local/bin/run_external_sdk_novnc.sh

# Auto-source ROS 2 Jazzy and workspace overlay in interactive shells
RUN echo "source /opt/ros/jazzy/setup.bash" >> "/home/${USERNAME}/.bashrc" && \
    echo "if [ -f /ros2_ws/install/setup.bash ]; then source /ros2_ws/install/setup.bash; fi" >> "/home/${USERNAME}/.bashrc"

RUN mkdir -p /ros2_ws && chown -R "${USERNAME}:${USERNAME}" /ros2_ws

USER ${USERNAME}
WORKDIR /ros2_ws

ENTRYPOINT ["/usr/local/bin/entrypoint.sh"]
CMD ["bash"]
