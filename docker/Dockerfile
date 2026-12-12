ARG DOCKER_ROS_DISTRO=lyrical
ARG BASE_IMAGE=gazebo

# Multi-arch (amd64 + arm64) base for robot hardware (e.g. Raspberry Pi / Jetson)
FROM ros:${DOCKER_ROS_DISTRO}-ros-base AS hardware
RUN apt-get update && apt-get install -y --no-install-recommends \
        sudo \
        git \
        lsb-release \
        python3-pip \
        python3-rosdep \
        python3-colcon-common-extensions \
        python3-vcstool \
        build-essential \
        cmake \
        libasio-dev \
        libtinyxml2-dev \
        libssl-dev \
    && (rosdep init || true) \
    && rm -rf /var/lib/apt/lists/*

FROM althack/ros2:jazzy-gazebo AS gazebo-jazzy
FROM althack/ros2:lyrical-gazebo AS gazebo-lyrical
# althack/ros2:rolling-gazebo is still on Ubuntu 24.04 (noble), whereas ROS 2
# Rolling targets Ubuntu 26.04 (resolute); derive rolling's gazebo stage from
# official ros:rolling-ros-base + ros-rolling-ros-gz + ros-rolling-rviz2.
FROM hardware AS gazebo-rolling
ARG DOCKER_ROS_DISTRO=rolling
RUN apt-get update && apt-get install -y --no-install-recommends \
        python3-pip \
        ros-${DOCKER_ROS_DISTRO}-ros-gz \
        ros-${DOCKER_ROS_DISTRO}-rviz2 \
    && rm -rf /var/lib/apt/lists/*
FROM gazebo-${DOCKER_ROS_DISTRO} AS gazebo

FROM ${BASE_IMAGE:-gazebo} AS final

# Build arguments
ARG VIRTUALGL_VER="3.1.4"
ARG TARGETARCH
ARG DOCKER_ROS_DISTRO=lyrical
ARG BASE_IMAGE=gazebo
ARG ROBOT_BASE=
ARG LASER_SENSOR=
ARG DEPTH_SENSOR=
ARG USERNAME=ros
ARG WORKSPACE=/home/ros/linorobot2_ws
ARG HOST_UID=1000
ARG HOST_GID=1000
ARG BIN_TO_WRAP="ros2 rviz2 rqt rqt_graph rqt_image_view rqt_plot rqt_console rqt_tf_tree python3"

# Set environment variables
ENV DEBIAN_FRONTEND=noninteractive \
    PIP_BREAK_SYSTEM_PACKAGES=1 \
    WORKSPACE=${WORKSPACE}

# Use bash as the default shell to avoid sh/bash double-wrapping quoting issues
SHELL ["/bin/bash", "-c"]

# Install VirtualGL and graphics libraries, and configure GPU-accelerated CLI wrappers (gazebo-cuda only)
RUN /bin/bash -c " \
    if [ '${BASE_IMAGE}' = 'gazebo-cuda' ]; then \
        apt-get update && \
        apt-get install -y --no-install-recommends \
            wget \
            libglvnd0 \
            libgl1 \
            libglx0 \
            libegl1 \
            libxext6 \
            libx11-6 && \
        wget -O /tmp/virtualgl.deb https://github.com/VirtualGL/virtualgl/releases/download/${VIRTUALGL_VER}/virtualgl_${VIRTUALGL_VER}_${TARGETARCH}.deb && \
        apt-get install -y /tmp/virtualgl.deb && \
        rm -f /tmp/virtualgl.deb && \
        rm -rf /var/lib/apt/lists/* ; \
    fi"

# Copy and configure entrypoint before leaving root user
COPY docker/entrypoint.sh /entrypoint.sh

# Create or remap user to match host UID/GID and grant sudo privileges
RUN if ! id -u ${USERNAME} >/dev/null 2>&1; then \
        existing=$(getent passwd ${HOST_UID} | cut -d: -f1 || true); \
        if [ -n "$existing" ] && [ "$existing" != "${USERNAME}" ]; then \
            usermod -l ${USERNAME} -d /home/${USERNAME} -m "$existing"; \
            groupmod -n ${USERNAME} "$existing" 2>/dev/null || true; \
        else \
            groupadd --gid ${HOST_GID} ${USERNAME} 2>/dev/null || true; \
            useradd --uid ${HOST_UID} --gid ${HOST_GID} -m -s /bin/bash ${USERNAME}; \
        fi; \
    else \
        groupmod --gid ${HOST_GID} ${USERNAME} && \
        usermod --uid ${HOST_UID} --gid ${HOST_GID} ${USERNAME}; \
    fi \
    && echo ${USERNAME} ALL=\(root\) NOPASSWD:ALL > /etc/sudoers.d/${USERNAME} \
    && chmod 0440 /etc/sudoers.d/${USERNAME} \
    && chown -R ${HOST_UID}:${HOST_GID} /home/${USERNAME}

# Switch to ros user for building and create the workspace
USER ${USERNAME}
RUN mkdir -p ${WORKSPACE}/src
WORKDIR ${WORKSPACE}

# Copy source code and import dependencies
COPY --chown=${USERNAME}:${USERNAME} . ${WORKSPACE}/src/linorobot2

# Configure VGL wrapper functions in user's bashrc (gazebo-cuda only)
RUN if [ "$BASE_IMAGE" = 'gazebo-cuda' ]; then \
        echo "BIN_TO_WRAP=(${BIN_TO_WRAP})" >> ~/.bashrc && \
        echo 'for cmd in "${BIN_TO_WRAP[@]}"; do' >> ~/.bashrc && \
        echo '  eval "function $cmd { vglrun -d /dev/dri/card\${GPU_ID:-0} \$(which $cmd) \"\$@\"; }"' >> ~/.bashrc && \
        echo 'done' >> ~/.bashrc ; \
    fi

# Upgrade base-image ROS packages first so both install.bash (sensor drivers /
# micro_ros_agent) and rosdep packages link against the same ABI.
RUN sudo apt-get update && \
    sudo apt-get upgrade -y && \
    sudo rm -rf /var/lib/apt/lists/*

# Install sensor drivers and micro-ROS agent (hardware mode only)
RUN /bin/bash -c " \
    if [ '${BASE_IMAGE}' = 'hardware' ]; then \
        source /opt/ros/${DOCKER_ROS_DISTRO}/setup.bash && \
        sudo apt-get update && \
        bash ${WORKSPACE}/src/linorobot2/install.bash \
            --base ${ROBOT_BASE:-2wd} \
            ${LASER_SENSOR:+--laser ${LASER_SENSOR}} \
            ${DEPTH_SENSOR:+--depth ${DEPTH_SENSOR}} \
            --exclude-udev \
            --workspace ${WORKSPACE} && \
        sudo rm -rf /var/lib/apt/lists/*; \
    fi"

# Update rosdep and install dependencies
# Upgrade first so base-image ROS packages match the current sync; otherwise
# newly installed packages can be ABI-incompatible with stale ones.
RUN sudo apt-get update && \
    sudo apt-get upgrade -y && \
    rosdep update --rosdistro=${DOCKER_ROS_DISTRO} && \
    rosdep install \
        --rosdistro=${DOCKER_ROS_DISTRO} \
        --from-paths src \
        -iry \
        --os=ubuntu:$(lsb_release --codename | cut -f2) \
        --skip-keys microxrcedds_agent \
        --skip-keys micro_ros_agent && \
    sudo rm -rf /var/lib/apt/lists/*

# Source fallback for slam_toolbox when apt does not publish ros-<distro>-slam-toolbox (e.g. rolling)
RUN source /opt/ros/${DOCKER_ROS_DISTRO}/setup.bash \
 && if [ -d "/opt/ros/${DOCKER_ROS_DISTRO}/share/slam_toolbox" ]; then \
        echo "[build] slam_toolbox came from apt; no source build needed"; \
    else \
        sudo apt-get update \
     && sudo apt-get install -y --no-install-recommends \
            git build-essential cmake python3-colcon-common-extensions python3-rosdep \
            libceres-dev libsuitesparse-dev libtbb-dev libboost-serialization-dev \
     && (sudo apt-get install -y --no-install-recommends ros-${DOCKER_ROS_DISTRO}-nanoflann-vendor \
         || sudo apt-get install -y --no-install-recommends libnanoflann-dev) \
     && sudo mkdir -p /opt/slam_ws/src \
     && sudo chown -R ${USERNAME}:${USERNAME} /opt/slam_ws \
     && git clone --depth 1 -b ros2 \
            https://github.com/SteveMacenski/slam_toolbox.git /opt/slam_ws/src/slam_toolbox \
     && rm -rf /opt/slam_ws/src/slam_toolbox/slam_toolbox_rviz_plugin \
     && cd /opt/slam_ws \
     && (rosdep update --rosdistro ${DOCKER_ROS_DISTRO} 2>/dev/null || true) \
     && rosdep install --from-paths /opt/slam_ws/src --ignore-src -y --rosdistro ${DOCKER_ROS_DISTRO} \
            --dependency-types=build --dependency-types=buildtool --dependency-types=exec \
            --skip-keys 'nav2_map_server nanoflann_vendor' \
     && if ! colcon build --merge-install --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF \
                > /tmp/slam.log 2>&1; then \
            echo "[build] slam_toolbox source build FAILED:"; tail -40 /tmp/slam.log; exit 1; \
        fi \
     && tail -5 /tmp/slam.log \
     && test -f /opt/slam_ws/install/share/slam_toolbox/local_setup.bash \
     && rm -rf /opt/slam_ws/build /opt/slam_ws/log /opt/slam_ws/src /tmp/slam.log \
     && sudo rm -rf /var/lib/apt/lists/*; \
    fi

# Source fallback for Nav2 when apt does not publish ros-<distro>-nav2-bringup (e.g. rolling)
RUN source /opt/ros/${DOCKER_ROS_DISTRO}/setup.bash \
 && if [ -f /opt/slam_ws/install/setup.bash ]; then source /opt/slam_ws/install/setup.bash; fi \
 && if [ -d "/opt/ros/${DOCKER_ROS_DISTRO}/share/nav2_bringup" ]; then \
        echo "[build] nav2_bringup came from apt; no source build needed"; \
    else \
        sudo apt-get update \
     && NAV2_PKGS=$(apt-cache --names-only search "^ros-${DOCKER_ROS_DISTRO}-(nav2|opennav)-" \
            | awk '{print $1}' | grep -v -- '-dbgsym$' | tr '\n' ' ') \
     && if [ -n "$NAV2_PKGS" ]; then \
            sudo apt-get install -y --no-install-recommends $NAV2_PKGS; \
        fi \
     && if [ -d "/opt/ros/${DOCKER_ROS_DISTRO}/share/nav2_bringup" ]; then \
            echo "[build] nav2_bringup installed from apt pattern; no source build needed"; \
        elif [ -d "/opt/ros/${DOCKER_ROS_DISTRO}/share/nav2_common" ]; then \
            sudo mkdir -p /opt/nav2_ws/src \
         && sudo chown -R ${USERNAME}:${USERNAME} /opt/nav2_ws \
         && cd /opt/nav2_ws/src \
         && (git clone --depth 1 -b ${DOCKER_ROS_DISTRO} https://github.com/ros-navigation/navigation2.git navigation2 \
             || git clone --depth 1 -b main https://github.com/ros-navigation/navigation2.git navigation2) \
         && KEEP='/(nav2_bringup|navigation2)$' \
         && find /opt/nav2_ws/src/navigation2 -name package.xml -printf '%h\n' \
                | grep -vE "$KEEP" | xargs -r -I@ touch @/COLCON_IGNORE \
         && cd /opt/nav2_ws \
         && (rosdep update --rosdistro ${DOCKER_ROS_DISTRO} 2>/dev/null || true) \
         && (rosdep install --from-paths $(find /opt/nav2_ws/src/navigation2 -name package.xml \
                    -printf '%h\n' | grep -E "$KEEP" | tr '\n' ' ') \
                 --ignore-src -y --rosdistro ${DOCKER_ROS_DISTRO} \
                 --skip-keys 'navigation2 nav2_smac_planner microxrcedds_agent' || true) \
         && if ! colcon build --merge-install --packages-select nav2_bringup navigation2 \
                    --cmake-args -DCMAKE_BUILD_TYPE=Release \
                    > /tmp/nav2.log 2>&1; then \
                echo "[build] Nav2 source build FAILED:"; tail -40 /tmp/nav2.log; exit 1; \
            fi \
         && tail -5 /tmp/nav2.log \
         && test -f /opt/nav2_ws/install/share/nav2_bringup/local_setup.bash \
         && rm -rf /opt/nav2_ws/build /opt/nav2_ws/log /opt/nav2_ws/src /tmp/nav2.log; \
        else \
            sudo apt-get install -y --no-install-recommends \
                git build-essential cmake python3-colcon-common-extensions python3-rosdep \
                libceres-dev libsuitesparse-dev libboost-all-dev libompl-dev \
                libgraphicsmagick++-dev libxtensor-dev nlohmann-json3-dev \
                ros-${DOCKER_ROS_DISTRO}-behaviortree-cpp ros-${DOCKER_ROS_DISTRO}-bondcpp ros-${DOCKER_ROS_DISTRO}-bond \
                ros-${DOCKER_ROS_DISTRO}-angles ros-${DOCKER_ROS_DISTRO}-diagnostics ros-${DOCKER_ROS_DISTRO}-diagnostic-updater \
                ros-${DOCKER_ROS_DISTRO}-test-msgs ros-${DOCKER_ROS_DISTRO}-twist-mux ros-${DOCKER_ROS_DISTRO}-xacro \
                ros-${DOCKER_ROS_DISTRO}-rviz-common ros-${DOCKER_ROS_DISTRO}-rviz-default-plugins \
                ros-${DOCKER_ROS_DISTRO}-rviz-rendering ros-${DOCKER_ROS_DISTRO}-interactive-markers \
                ros-${DOCKER_ROS_DISTRO}-pcl-conversions ros-${DOCKER_ROS_DISTRO}-pcl-ros \
         && sudo mkdir -p /opt/nav2_ws/src \
         && sudo chown -R ${USERNAME}:${USERNAME} /opt/nav2_ws \
         && cd /opt/nav2_ws/src \
         && (git clone --depth 1 -b ${DOCKER_ROS_DISTRO} https://github.com/ros-navigation/navigation2.git navigation2 \
             || git clone --depth 1 -b main https://github.com/ros-navigation/navigation2.git navigation2) \
         && find /opt/nav2_ws/src/navigation2 -maxdepth 3 -type d -name nav2_system_tests -exec touch {}/COLCON_IGNORE \; \
         && cd /opt/nav2_ws \
         && (rosdep update --rosdistro ${DOCKER_ROS_DISTRO} 2>/dev/null || true) \
         && (rosdep install --from-paths /opt/nav2_ws/src --ignore-src -y --rosdistro ${DOCKER_ROS_DISTRO} \
                 --dependency-types=build --dependency-types=buildtool --dependency-types=exec \
                 --skip-keys 'navigation2 nav2_system_tests microxrcedds_agent' || true) \
         && if ! colcon build --merge-install --parallel-workers 8 \
                    --packages-up-to nav2_bringup nav2_map_server nav2_amcl \
                    nav2_navfn_planner nav2_regulated_pure_pursuit_controller nav2_dwb_controller \
                    nav2_bt_navigator nav2_behaviors nav2_waypoint_follower nav2_velocity_smoother \
                    nav2_collision_monitor nav2_lifecycle_manager nav2_costmap_2d nav2_msgs nav2_smoother \
                    --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF \
                    > /tmp/nav2.log 2>&1; then \
                echo "[build] Nav2 full source build FAILED:"; tail -60 /tmp/nav2.log; exit 1; \
            fi \
         && tail -10 /tmp/nav2.log \
         && test -f /opt/nav2_ws/install/share/nav2_bringup/local_setup.bash \
         && rm -rf /opt/nav2_ws/build /opt/nav2_ws/log /opt/nav2_ws/src /tmp/nav2.log; \
        fi \
     && sudo rm -rf /var/lib/apt/lists/*; \
    fi

# Build the workspace
RUN /bin/bash -c "source /opt/ros/${DOCKER_ROS_DISTRO}/setup.bash && \
    if [ -f /opt/slam_ws/install/setup.bash ]; then source /opt/slam_ws/install/setup.bash; fi && \
    if [ -f /opt/nav2_ws/install/setup.bash ]; then source /opt/nav2_ws/install/setup.bash; fi && \
    colcon build"

ENTRYPOINT ["/entrypoint.sh"]
CMD ["/bin/bash"]

# Optional Linux host simulated MCU target (builds linorobot2_hardware/firmware/sim_mcu)
FROM hardware AS sim-mcu
ARG DOCKER_ROS_DISTRO=lyrical
ARG LINOROBOT2_HARDWARE_REPO=https://github.com/linorobot/linorobot2_hardware.git
ARG LINOROBOT2_HARDWARE_BRANCH=jazzy
ENV DEBIAN_FRONTEND=noninteractive
RUN /bin/bash -c 'set -eo pipefail \
    && apt-get update && apt-get upgrade -y && rm -rf /var/lib/apt/lists/* \
    && git clone --depth 1 -b "'"${LINOROBOT2_HARDWARE_BRANCH}"'" "'"${LINOROBOT2_HARDWARE_REPO}"'" /opt/linorobot2_hardware \
    && source /opt/ros/'"${DOCKER_ROS_DISTRO}"'/setup.bash \
    && bash /opt/linorobot2_hardware/firmware/sim_mcu/build_client_ws.sh /opt/sim_mcu_uros_ws "'"${DOCKER_ROS_DISTRO}"'" \
    && source /opt/sim_mcu_uros_ws/install/local_setup.bash \
    && mkdir -p /opt/sim_mcu_ws \
    && cd /opt/sim_mcu_ws \
    && colcon build --base-paths /opt/linorobot2_hardware/firmware/sim_mcu --packages-select linorobot2_sim_mcu \
    && rm -rf /opt/sim_mcu_uros_ws/build /opt/sim_mcu_uros_ws/log /opt/sim_mcu_ws/build /opt/sim_mcu_ws/log'

ENV RMW_IMPLEMENTATION=rmw_microxrcedds
CMD ["/bin/bash", "-c", "source /opt/ros/${ROS_DISTRO}/setup.bash && source /opt/sim_mcu_uros_ws/install/local_setup.bash && exec /opt/sim_mcu_ws/install/linorobot2_sim_mcu/lib/linorobot2_sim_mcu/sim_mcu"]
