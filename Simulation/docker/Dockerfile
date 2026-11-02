FROM ubuntu:24.04

ENV DEBIAN_FRONTEND=noninteractive

RUN apt-get update && apt-get install -y \
    git \
    wget \
    curl \
    lsb-release \
    gnupg \
    software-properties-common \
    python3 \
    python3-pip \
    python3-dev \
    build-essential \
    cmake \
    ninja-build \
    ccache \
    protobuf-compiler \
    libeigen3-dev \
    && rm -rf /var/lib/apt/lists/*

RUN apt-get update && apt-get install -y locales

RUN locale-gen en_US en_US.UTF-8
ENV LANG=en_US.UTF-8
ENV LC_ALL=en_US.UTF-8

RUN curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key \
    -o /usr/share/keyrings/ros-archive-keyring.gpg

RUN echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] http://packages.ros.org/ros2/ubuntu noble main" \
    > /etc/apt/sources.list.d/ros2.list

RUN apt-get update && apt-get install -y \
    ros-jazzy-desktop

RUN apt-get update && apt-get install -y curl gnupg lsb-release

RUN curl -fsSL https://packages.osrfoundation.org/gazebo.gpg \
    | gpg --dearmor -o /usr/share/keyrings/pkgs-osrf-archive-keyring.gpg

RUN echo "deb [signed-by=/usr/share/keyrings/pkgs-osrf-archive-keyring.gpg] \
http://packages.osrfoundation.org/gazebo/ubuntu-stable $(lsb_release -cs) main" \
> /etc/apt/sources.list.d/gazebo-stable.list

RUN apt-get update

RUN apt-get install -y gz-harmonic

# numpy/pandas from apt: ROS (cv_bridge) and OpenCV are built against Ubuntu's
# numpy 1.x. A pip numpy 2 (pulled in by a new pandas) cannot replace it and
# would break them, so pip is also told never to upgrade numpy.
RUN apt-get update && apt-get install -y python3-numpy python3-pandas \
    && rm -rf /var/lib/apt/lists/*
RUN echo "numpy<2" > /etc/pip-constraints.txt
ENV PIP_CONSTRAINT=/etc/pip-constraints.txt

RUN pip3 install --break-system-packages \
    empy==3.3.4 \
    kconfiglib \
    jinja2 \
    pyserial \
    toml \
    pyyaml

# PX4 python deps
RUN pip3 install --break-system-packages \
    pyros-genmsg jsonschema cerberus coverage nunavut pkgconfig \
    pycryptodome pymavlink pynacl pyulog requests

# ROS2 2 Gazebo bridge
RUN apt-get update && apt-get install -y \
    ros-jazzy-ros-gz \
    ros-jazzy-rqt-image-view \
    python3-colcon-common-extensions \
    && rm -rf /var/lib/apt/lists/*

# Stereo attitude estimation (ros2_ws/src/stereo_attitude)
RUN apt-get update && apt-get install -y \
    ros-jazzy-cv-bridge \
    ros-jazzy-message-filters \
    ros-jazzy-rqt-plot \
    python3-opencv \
    python3-matplotlib \
    python3-pytest \
    && rm -rf /var/lib/apt/lists/*

# Micro XRCE-DDS Agent (PX4 2 ROS2)
RUN git clone --depth 1 https://github.com/eProsima/Micro-XRCE-DDS-Agent.git /tmp/xrce \
    && cmake -S /tmp/xrce -B /tmp/xrce/build -DCMAKE_BUILD_TYPE=Release \
    && cmake --build /tmp/xrce/build -j2 \
    && cmake --install /tmp/xrce/build \
    && ldconfig \
    && rm -rf /tmp/xrce

# px4_msgs workspace
RUN mkdir -p /opt/ros_ws/src && cd /opt/ros_ws/src \
    && git clone --depth 1 https://github.com/PX4/px4_msgs.git \
    && cd /opt/ros_ws \
    && . /opt/ros/jazzy/setup.sh \
    && colcon build --parallel-workers 2

RUN git config --global --add safe.directory '*'
RUN echo "source /opt/ros/jazzy/setup.bash && source /opt/ros_ws/install/setup.bash" >> /root/.bashrc
RUN echo "[ -f /workspace/Simulation/ros2_ws/install/setup.bash ] && source /workspace/Simulation/ros2_ws/install/setup.bash" >> /root/.bashrc

# Foxglove live view (layout in Simulation/foxglove/). Last, so adding it
# only rebuilds this layer.
RUN apt-get update && apt-get install -y ros-jazzy-foxglove-bridge \
    && rm -rf /var/lib/apt/lists/*

WORKDIR /workspace