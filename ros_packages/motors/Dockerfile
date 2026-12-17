FROM ros:jazzy-ros-core

SHELL ["/bin/bash", "-c"]

WORKDIR /app

# pip runs as root in an image build; silence the warning it prints for every install.
ENV PIP_ROOT_USER_ACTION=ignore \
    PIP_DISABLE_PIP_VERSION_CHECK=1 \
    PIP_NO_CACHE_DIR=1

RUN apt-get update && apt-get install --no-install-recommends -y curl

# Tinkerforge apt repository (GPG key via signed-by, not deprecated apt-key)
RUN curl -sSL https://download.tinkerforge.com/apt/$(. /etc/os-release; echo $ID)/tinkerforge.gpg -o /usr/share/keyrings/tinkerforge.gpg && \
    echo "deb [signed-by=/usr/share/keyrings/tinkerforge.gpg] https://download.tinkerforge.com/apt/$(. /etc/os-release; echo $ID $VERSION_CODENAME) main" > /etc/apt/sources.list.d/tinkerforge.list && \
    apt-get update --fix-missing && \
    apt-get install --no-install-recommends -y \
        build-essential \
        python3-colcon-common-extensions \
        python3-colcon-mixin \
        python3-pip \
        python3-tinkerforge \
        libusb-1.0-0-dev \
        ros-${ROS_DISTRO}-diagnostic-msgs \
        ros-${ROS_DISTRO}-trajectory-msgs \
    && rm -rf /var/lib/apt/lists/*

# PEP 668: Jazzy (Ubuntu 24.04, Python 3.12) requires --break-system-packages
RUN pip install --break-system-packages requests==2.32.3 pyserial==3.5

COPY ./pib_api/client ./client
COPY ./ros_packages/motors/pib_motors ./motors/pib_motors
COPY ./pib_joint_curve /tmp/pib_joint_curve
# In-repo packages without dependencies; --no-deps keeps pip from re-resolving the environment.
RUN pip install --break-system-packages --no-deps ./client ./motors/pib_motors /tmp/pib_joint_curve

COPY ./ros_packages/datatypes ros2_ws/datatypes
COPY ./ros_packages/button_service ros2_ws/button_service
COPY ./ros_packages/motors ros2_ws/motors

RUN cd ros2_ws && \
    source /opt/ros/jazzy/setup.bash && \
    colcon build

COPY ./ros_packages/ros_entrypoint.sh /

RUN chmod +x /ros_entrypoint.sh

ENTRYPOINT ["/ros_entrypoint.sh"]
CMD ["bash"]
