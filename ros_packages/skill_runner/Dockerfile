FROM ros:jazzy-ros-core

SHELL ["/bin/bash", "-c"]
WORKDIR /app

ENV PIP_ROOT_USER_ACTION=ignore \
    PIP_DISABLE_PIP_VERSION_CHECK=1 \
    PIP_NO_CACHE_DIR=1

RUN apt-get update && apt-get install --no-install-recommends -y \
        build-essential \
        python3-colcon-common-extensions \
        python3-pip \
        python3-yaml \
        python3-numpy \
        ros-${ROS_DISTRO}-trajectory-msgs \
        ros-${ROS_DISTRO}-launch-ros \
    && rm -rf /var/lib/apt/lists/*

# ONNX Runtime has wheels for x86_64 (VirtualBox) and aarch64 (pib's Raspberry Pi 5)
RUN pip install --break-system-packages onnxruntime==1.29.0

COPY ./ros_packages/datatypes ros2_ws/datatypes
COPY ./ros_packages/skill_runner ros2_ws/skill_runner

RUN cd ros2_ws && source /opt/ros/jazzy/setup.bash && colcon build

COPY ./ros_packages/ros_entrypoint.sh /
RUN chmod +x /ros_entrypoint.sh
ENTRYPOINT ["/ros_entrypoint.sh"]
CMD ["bash"]
