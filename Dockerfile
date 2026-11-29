# Multi-stage build: builder stage for compilation
FROM ros:jazzy AS builder

WORKDIR /ros2_ws

# 1. Install system & ROS 2 Jazzy dependencies
RUN apt-get update && apt-get install -y --no-install-recommends \
    python3-setuptools \
    python3-pip \
    python3-numpy \
    python-is-python3 \
    python3-opencv \
    python3-colcon-common-extensions \
    ros-jazzy-pcl-ros \
    ros-jazzy-perception-pcl \
    ros-jazzy-pcl-conversions \
    ros-jazzy-tf2-geometry-msgs \
    ros-jazzy-tf2-ros \
    ros-jazzy-tf2-eigen \
    ros-jazzy-nav-msgs \
    ros-jazzy-cv-bridge \
    ros-jazzy-robot-localization \
    ros-jazzy-sick-scan-xd \
    ros-jazzy-rmw-cyclonedds-cpp \
    ros-jazzy-cyclonedds \
    ros-jazzy-iceoryx-posh \
    ros-jazzy-iceoryx-introspection \
    ros-jazzy-rclcpp-components \
    ros-jazzy-message-filters \
    ros-jazzy-diagnostic-updater \
    ros-jazzy-vision-msgs \
    ros-jazzy-visualization-msgs \
    ros-jazzy-rosidl-default-generators \
    ros-jazzy-rosidl-default-runtime \
    ros-jazzy-ament-cmake-gtest \
    libeigen3-dev \
    ccache \
    procps \
    && rm -rf /var/lib/apt/lists/*

# 2. Install Hailo runtime if available in apt repository
RUN apt-get update && apt-get install -y --no-install-recommends \
    hailort \
    && rm -rf /var/lib/apt/lists/* || true

# 3. Install Python packages
RUN pip3 install --no-cache-dir --break-system-packages \
    pyrealsense2 \
    pyserial \
    pynmea2 \
    ultralytics || true

# 4. Install Hailo Python bindings (HailoRT v4.23.0)
COPY deps/hailo_platform /usr/lib/python3/dist-packages/hailo_platform

# 5. Copy Autoware-structured workspace source & DDS/colcon configuration
COPY src ./src/
COPY config ./config

# 6. Resolve remaining rosdep keys & compile workspace
RUN rosdep update && \
    rosdep install --from-paths src --ignore-src -y \
    --skip-keys "hailort hailo_platform" || true

ENV COLCON_DEFAULTS_FILE=/ros2_ws/config/colcon/defaults.yaml \
    CCACHE_DIR=/ros2_ws/.ccache
RUN /bin/bash -c "source /opt/ros/jazzy/setup.bash && colcon build"

# Runtime stage: lean production image
FROM ros:jazzy

WORKDIR /ros2_ws

COPY --from=builder /ros2_ws/install ./install
COPY --from=builder /ros2_ws/src ./src
COPY --from=builder /ros2_ws/build ./build
COPY --from=builder /ros2_ws/config ./config

ENV RMW_IMPLEMENTATION=rmw_cyclonedds_cpp \
    CYCLONEDDS_URI=file:///ros2_ws/config/dds/cyclonedds.xml \
    COLCON_DEFAULTS_FILE=/ros2_ws/config/colcon/defaults.yaml \
    CCACHE_DIR=/ros2_ws/.ccache

RUN apt-get update && apt-get install -y --no-install-recommends \
    python3-setuptools \
    python3-pip \
    python3-numpy \
    python-is-python3 \
    python3-opencv \
    libopencv-dev \
    python3-colcon-common-extensions \
    ros-jazzy-pcl-ros \
    ros-jazzy-perception-pcl \
    ros-jazzy-pcl-conversions \
    ros-jazzy-tf2-geometry-msgs \
    ros-jazzy-tf2-ros \
    ros-jazzy-tf2-eigen \
    ros-jazzy-nav-msgs \
    ros-jazzy-cv-bridge \
    ros-jazzy-robot-localization \
    ros-jazzy-sick-scan-xd \
    ros-jazzy-rmw-cyclonedds-cpp \
    ros-jazzy-cyclonedds \
    ros-jazzy-iceoryx-posh \
    ros-jazzy-iceoryx-introspection \
    ros-jazzy-rclcpp-components \
    ros-jazzy-message-filters \
    ros-jazzy-diagnostic-updater \
    ros-jazzy-vision-msgs \
    ros-jazzy-visualization-msgs \
    ros-jazzy-rosidl-default-generators \
    ros-jazzy-rosidl-default-runtime \
    ros-jazzy-ament-cmake-gtest \
    libeigen3-dev \
    ccache \
    procps \
    && rm -rf /var/lib/apt/lists/*

RUN pip3 install --no-cache-dir --break-system-packages \
    pyrealsense2 \
    pyserial \
    pynmea2 \
    ultralytics || true

COPY deps/hailo_platform /usr/lib/python3/dist-packages/hailo_platform

RUN echo 'source /opt/ros/jazzy/setup.bash' >> /etc/bash.bashrc && \
    echo 'if [ -f /ros2_ws/install/setup.bash ]; then source /ros2_ws/install/setup.bash 2>/dev/null; fi' >> /etc/bash.bashrc && \
    echo 'if pgrep -x iox-roudi >/dev/null 2>&1; then export CYCLONEDDS_URI=file:///ros2_ws/config/dds/cyclonedds_shm.xml; fi' >> /etc/bash.bashrc

WORKDIR /ros2_ws
CMD ["bash"]
