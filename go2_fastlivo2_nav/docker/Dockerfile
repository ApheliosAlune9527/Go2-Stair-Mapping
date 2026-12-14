FROM ros:humble-perception-jammy

SHELL ["/bin/bash", "-o", "pipefail", "-c"]
ARG BUILD_JOBS=2
ARG DEBIAN_FRONTEND=noninteractive
ARG APT_MIRROR_HOST=""

RUN if [ -n "${APT_MIRROR_HOST}" ]; then \
        sed -i "s|http://ports.ubuntu.com/ubuntu-ports|http://${APT_MIRROR_HOST}/ubuntu-ports|g; s|http://archive.ubuntu.com/ubuntu|http://${APT_MIRROR_HOST}/ubuntu|g; s|http://security.ubuntu.com/ubuntu|http://${APT_MIRROR_HOST}/ubuntu|g" /etc/apt/sources.list; \
        if [ -f /usr/share/ros-apt-source/ros2.sources ]; then \
            sed -i "s|http://packages.ros.org/ros2/ubuntu|http://${APT_MIRROR_HOST}/ros2/ubuntu|g; s|^Types: deb deb-src|Types: deb|" /usr/share/ros-apt-source/ros2.sources; \
        fi; \
    fi \
    && apt-get -o Acquire::Retries=5 update \
    && apt-get -o Acquire::Retries=5 install -y --no-install-recommends \
        build-essential cmake git ca-certificates bash-completion pkg-config \
        libapr1-dev libboost-thread-dev libeigen3-dev libfmt-dev libopencv-dev libpcl-dev \
        python3-colcon-common-extensions python3-pip python3-yaml python3-numpy \
        python3-opencv python3-venv iproute2 iputils-ping usbutils \
        ros-humble-ament-cmake ros-humble-ament-cmake-auto ros-humble-cv-bridge \
        ros-humble-demo-nodes-cpp ros-humble-geometry-msgs ros-humble-image-transport \
        ros-humble-nav-msgs ros-humble-pcl-conversions ros-humble-pcl-ros \
        ros-humble-rcl-interfaces ros-humble-rclcpp ros-humble-rclcpp-components \
        ros-humble-rclpy ros-humble-rcutils ros-humble-ros2bag ros-humble-rosbag2 \
        ros-humble-rosbag2-storage-default-plugins ros-humble-rosidl-default-generators \
        ros-humble-rosidl-default-runtime ros-humble-sensor-msgs ros-humble-sophus \
        ros-humble-std-msgs ros-humble-std-srvs ros-humble-tf2 ros-humble-tf2-geometry-msgs \
        ros-humble-tf2-ros ros-humble-visualization-msgs ros-humble-rmw-cyclonedds-cpp \
        ros-humble-realsense2-camera ros-humble-navigation2 ros-humble-nav2-bringup \
        ros-humble-robot-state-publisher \
    && rm -rf /var/lib/apt/lists/*

# MID-360S device type 35 requires this SDK release.
RUN git clone --depth 1 --branch v1.3.1 https://github.com/Livox-SDK/Livox-SDK2.git /tmp/Livox-SDK2 \
    && cmake -S /tmp/Livox-SDK2 -B /tmp/Livox-SDK2/build -DCMAKE_BUILD_TYPE=Release \
    && cmake --build /tmp/Livox-SDK2/build --parallel "${BUILD_JOBS}" \
        --target livox_lidar_sdk_static livox_lidar_sdk_shared \
    && cmake --install /tmp/Livox-SDK2/build \
    && rm -rf /tmp/Livox-SDK2 \
    && ldconfig

# Keep Python dependencies in a venv. If the ROS DDS prefix is unsuitable for
# the Python binding, install a private DDS library alongside the SDK venv.
ENV GO2_SPORT_PYTHON=/opt/go2-sport-sdk/bin/python
RUN set -e; \
    python3 -m venv --system-site-packages /opt/go2-sport-sdk; \
    if ! CYCLONEDDS_HOME=/opt/ros/humble "${GO2_SPORT_PYTHON}" -m pip install \
            --no-cache-dir --no-binary=cyclonedds cyclonedds==0.10.2; then \
        git clone --depth 1 --branch 0.10.2 \
            https://github.com/eclipse-cyclonedds/cyclonedds.git /tmp/cyclonedds; \
        cmake -S /tmp/cyclonedds -B /tmp/cyclonedds/build \
            -DCMAKE_BUILD_TYPE=Release -DCMAKE_INSTALL_PREFIX=/opt/go2-sport-cyclonedds \
            -DCMAKE_INSTALL_LIBDIR=lib -DBUILD_TESTING=OFF -DBUILD_EXAMPLES=OFF \
            -DENABLE_SECURITY=OFF -DENABLE_SSL=OFF -DENABLE_SHM=OFF; \
        cmake --build /tmp/cyclonedds/build --parallel "${BUILD_JOBS}"; \
        cmake --install /tmp/cyclonedds/build; \
        CYCLONEDDS_HOME=/opt/go2-sport-cyclonedds "${GO2_SPORT_PYTHON}" -m pip install \
            --no-cache-dir --no-binary=cyclonedds cyclonedds==0.10.2; \
        rm -rf /tmp/cyclonedds; \
    fi; \
    git clone --depth 1 https://github.com/unitreerobotics/unitree_sdk2_python.git /tmp/unitree_sdk2_python; \
    "${GO2_SPORT_PYTHON}" -m pip install --no-cache-dir --no-deps /tmp/unitree_sdk2_python; \
    "${GO2_SPORT_PYTHON}" -c 'import cv2, numpy; from unitree_sdk2py.go2.sport.sport_client import SportClient'; \
    rm -rf /tmp/unitree_sdk2_python

WORKDIR /fast_livo_ws
RUN mkdir -p src \
    && git clone --depth 1 --branch 1.2.6 https://github.com/Livox-SDK/livox_ros_driver2.git src/livox_ros_driver2 \
    && cp src/livox_ros_driver2/package_ROS2.xml src/livox_ros_driver2/package.xml \
    && cp -r src/livox_ros_driver2/launch_ROS2 src/livox_ros_driver2/launch \
    && git init src/rpg_vikit_rational_polynomial \
    && git -C src/rpg_vikit_rational_polynomial fetch --depth 1 \
        https://github.com/U-AMC/rpg_vikit_rational_polynomial.git 6f213c7fe6be1aff1fc79c7bd6103e3e9bc4a02d \
    && git -C src/rpg_vikit_rational_polynomial checkout --detach FETCH_HEAD \
    && git init src/FAST-LIVO2-ROS2 \
    && git -C src/FAST-LIVO2-ROS2 fetch --depth 1 \
        https://github.com/U-AMC/FAST-LIVO2-ROS2.git a09599a288c56b832114d7ad9e898248a4111d9e \
    && git -C src/FAST-LIVO2-ROS2 checkout --detach FETCH_HEAD

# The pinned vikit ROS client otherwise allows only 100 ms for DDS discovery.
COPY docker/vikit_ros_parameter_wait.patch /tmp/vikit_ros_parameter_wait.patch
RUN git -C src/rpg_vikit_rational_polynomial apply /tmp/vikit_ros_parameter_wait.patch \
    && rm /tmp/vikit_ros_parameter_wait.patch

RUN source /opt/ros/humble/setup.bash \
    && cmake -S src/rpg_vikit_rational_polynomial/vikit_common -B /tmp/vikit_common \
        -DCMAKE_INSTALL_PREFIX=/usr/local -DCMAKE_CXX_STANDARD=17 \
        -DSophus_INCLUDE_DIRS=/opt/ros/humble/include \
    && cmake --build /tmp/vikit_common --target vikit_common --parallel "${BUILD_JOBS}" \
    && cmake --install /tmp/vikit_common \
    && install -d /usr/local/lib/cmake/vikit_common \
    && printf '%s\n' \
        'set(vikit_common_INCLUDE_DIRS "/usr/local/include")' \
        'set(vikit_common_LIBRARIES "/usr/local/lib/libvikit_common.so")' \
        'set(vikit_common_LIBRARY_DIRS "/usr/local/lib")' \
        > /usr/local/lib/cmake/vikit_common/vikit_commonConfig.cmake \
    && touch src/rpg_vikit_rational_polynomial/{vikit_common,vikit_py}/COLCON_IGNORE \
    && rm -rf /tmp/vikit_common \
    && ldconfig

# Avoid recreating tf2_ros::TransformBroadcaster on every frame, which churns
# DDS /tf endpoints and throws RCLError on SIGINT before savePCD() runs.
# Drain all pending 200 Hz IMU callbacks per loop via a persistent executor and
# drop per-message IMU/image log spam so mapping never lags behind real time.
COPY docker/fastlivo2_tf_broadcaster_fix.patch /tmp/fastlivo2_tf_broadcaster_fix.patch
COPY docker/fastlivo2_realtime_spin_fix.patch /tmp/fastlivo2_realtime_spin_fix.patch
RUN git -C src/FAST-LIVO2-ROS2 apply /tmp/fastlivo2_tf_broadcaster_fix.patch \
    && git -C src/FAST-LIVO2-ROS2 apply /tmp/fastlivo2_realtime_spin_fix.patch \
    && rm /tmp/fastlivo2_tf_broadcaster_fix.patch /tmp/fastlivo2_realtime_spin_fix.patch

# Build the upstream workspace first so edits to our package reuse this layer.
RUN source /opt/ros/humble/setup.bash \
    && MAKEFLAGS="-j${BUILD_JOBS}" colcon build --base-paths src --executor sequential \
        --cmake-args -DROS_EDITION=ROS2 -DDISTRO_ROS=humble -DBUILD_TESTING=OFF \
        -DSophus_INCLUDE_DIRS=/opt/ros/humble/include

COPY ros2_ws/src/go2_fastlivo2_nav_ros/ /fast_livo_ws/src/go2_fastlivo2_nav_ros/
COPY config/ /fast_livo_ws/src/go2_fastlivo2_nav_ros/config/
RUN source /opt/ros/humble/setup.bash \
    && colcon build --base-paths src --packages-select go2_fastlivo2_nav_ros \
    && rm -rf build log \
    && install -d /data/maps /data/bags /workspace/go2_fastlivo2_nav \
        src/FAST-LIVO2-ROS2/Log/{image,result} \
    && ln -sfnT /data/maps src/FAST-LIVO2-ROS2/Log/pcd

COPY docker/entrypoint.sh /usr/local/bin/go2-nav-entrypoint
RUN chmod 0755 /usr/local/bin/go2-nav-entrypoint

ENTRYPOINT ["/usr/local/bin/go2-nav-entrypoint"]
CMD ["ros2", "launch", "go2_fastlivo2_nav_ros", "go2_demo_all.launch.py"]
