# syntax=docker/dockerfile:1
#
# Rover sim ROS 2 image (Humble). Multi-arch: linux/amd64 and linux/arm64 (Apple Silicon).
# Everything here comes from apt/pip for both architectures; nothing is arch specific.
#
#   docker buildx build --platform linux/amd64,linux/arm64 -t rover-sim-ros:humble ros/docker
#
FROM ros:humble-ros-base

ARG DEBIAN_FRONTEND=noninteractive
# McGill fork of ROS-TCP-Endpoint, branch main-ros2-optimized, pinned for reproducible builds.
ARG ROS_TCP_ENDPOINT_REPO=https://github.com/mcgill-robotics/ROS-TCP-Endpoint.git
ARG ROS_TCP_ENDPOINT_COMMIT=4e53aa9659025c13b7062a4db50a293e2d61a9bb

SHELL ["/bin/bash", "-o", "pipefail", "-c"]

# ROS packages + tools. --no-install-recommends keeps the image small.
RUN apt-get update && apt-get install -y --no-install-recommends \
      ros-humble-robot-state-publisher \
      ros-humble-joint-state-publisher \
      ros-humble-xacro \
      ros-humble-tf2-ros \
      ros-humble-tf2-tools \
      ros-humble-control-msgs \
      ros-humble-foxglove-bridge \
      ros-humble-robot-localization \
      ros-humble-navigation2 \
      ros-humble-nav2-bringup \
      ros-humble-teleop-twist-keyboard \
      ros-humble-image-transport \
      ros-humble-image-transport-plugins \
      ros-humble-compressed-image-transport \
      ros-humble-aruco-opencv \
      liburdfdom-tools \
      # team drive code (drive_control_MQTT.py) + fake_esc + mqtt_gamepad_cli
      python3-paho-mqtt \
      python3-serial \
      python3-scipy \
      python3-numpy \
      python3-pip \
      # sim_camera_server: JPEG -> H.264 RTP like the rover's jetson_server.py
      python3-gi \
      gir1.2-gstreamer-1.0 \
      gir1.2-gst-plugins-base-1.0 \
      gstreamer1.0-tools \
      gstreamer1.0-plugins-base \
      gstreamer1.0-plugins-good \
      gstreamer1.0-plugins-ugly \
      # tests / CI
      python3-pytest \
      git \
      iproute2 \
      netcat-openbsd \
    && rm -rf /var/lib/apt/lists/*

# python-can >= 4 (the team code uses interface=... and ignore_config=...; Ubuntu 22.04 ships 3.3).
RUN pip3 install --no-cache-dir "python-can==4.4.2"

# ROS-TCP-Endpoint overlay workspace at /opt/ros_tcp_ws
RUN mkdir -p /opt/ros_tcp_ws/src && cd /opt/ros_tcp_ws/src \
    && git clone --branch main-ros2-optimized "${ROS_TCP_ENDPOINT_REPO}" ROS-TCP-Endpoint \
    && cd ROS-TCP-Endpoint && git checkout --detach "${ROS_TCP_ENDPOINT_COMMIT}" \
    && echo "ROS-TCP-Endpoint at $(git rev-parse HEAD)" \
    && rm -rf .git \
    && cd /opt/ros_tcp_ws && source /opt/ros/humble/setup.bash \
    && colcon build --event-handlers console_direct- \
    && rm -rf build log

ENV ROS_DISTRO=humble \
    PYTHONDONTWRITEBYTECODE=1 \
    PYTHONUNBUFFERED=1 \
    RCUTILS_COLORIZED_OUTPUT=1 \
    ROS_LOG_DIR=/tmp/ros_logs \
    SIM_WS=/ws

COPY entrypoint.sh /usr/local/bin/sim-entrypoint
COPY run_bringup.sh /usr/local/bin/sim-run-bringup
COPY run_team_drive.sh /usr/local/bin/sim-run-team-drive
COPY team_drive_launcher.py /opt/rover_sim/team_drive_launcher.py
RUN chmod +x /usr/local/bin/sim-entrypoint /usr/local/bin/sim-run-bringup /usr/local/bin/sim-run-team-drive \
    && mkdir -p /ws/src /ws/build /ws/install /ws/log \
    && echo 'source /usr/local/bin/sim-entrypoint' >> /root/.bashrc

WORKDIR /ws
ENTRYPOINT ["/usr/local/bin/sim-entrypoint"]
CMD ["bash"]
