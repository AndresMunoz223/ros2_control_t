# FROM osrf/ros:jazzy-desktop-full
FROM  ghcr.io/sloretz/ros:jazzy-desktop

SHELL [ "/bin/bash" , "-c" ]

# Upgrade all packages
RUN sudo apt update && sudo apt upgrade -y

# Install essential packages
RUN sudo apt install -y wget
RUN sudo apt install ros-jazzy-gz-sim-vendor \
    ros-jazzy-slam-toolbox \
    ros-jazzy-navigation2 \
    ros-jazzy-nav2-bringup \
    ros-jazzy-ros2-control \
    ros-jazzy-ros2-controllers \
    ros-jazzy-gz-ros2-control \
    ros-jazzy-xacro \
    ros-jazzy-tf-transformations \
    ros-jazzy-ros-gz-sim\
    ros-jazzy-ros-gz-bridge \
    ros-jazzy-ros-gz-interfaces \
    ros-jazzy-topic-tools \
    python3-pip \
    python3-numpy \
    python3-pandas \
    python3-serial \
    terminator -y && \
    rm -rf /var/lib/apt/lists/*

# numpy/pandas/pyserial come from apt above: the ROS python packages are built
# against the distro numpy 1.26 ABI, and pip cannot replace a dpkg-installed
# numpy anyway (no RECORD file). Only pure-python extras go through pip here.
RUN pip install --no-cache-dir --break-system-packages \
    icecream

# Add sourcing ROS setup.bash to .bashrc
RUN echo "source /opt/ros/${ROS_DISTRO}/setup.bash" >> ~/.bashrc
ENV LIBGL_ALWAYS_SOFTWARE=1

RUN git clone https://github.com/gbmhunter/CppLinuxSerial.git /tmp/CppLinuxSerial \
    && cd /tmp/CppLinuxSerial \
    && mkdir build \
    && cd build \
    && cmake .. -DCMAKE_POSITION_INDEPENDENT_CODE=ON \
    && make -j$(nproc) \
    && sudo make install \
    && cd / \
    && rm -rf /tmp/CppLinuxSerial

