ARG DOCKER_ROS_DISTRO=jazzy
ARG BASE_IMAGE=gazebo
FROM althack/ros2:${DOCKER_ROS_DISTRO}-dev AS hardware
FROM althack/ros2:${DOCKER_ROS_DISTRO}-gazebo AS gazebo
FROM althack/ros2:${DOCKER_ROS_DISTRO}-cuda-gazebo AS gazebo-cuda

# hardware-ros-base: the same as hardware, but built on the official
# ros:<distro>-ros-base image instead of althack/ros2. Used for Rolling, where
# althack's images are still on an Ubuntu release that no longer gets Rolling
# packages. Make it look like the althack images: a user named ros with
# UID/GID 1000 (the official Ubuntu 24.04+ images already have a user named
# ubuntu at 1000, so rename it) and the tools the steps below need.
FROM ros:${DOCKER_ROS_DISTRO}-ros-base AS hardware-ros-base
RUN if id ubuntu >/dev/null 2>&1; then \
        usermod -l ros -d /home/ros -m ubuntu && groupmod -n ros ubuntu; \
    else \
        groupadd --gid 1000 ros && useradd --uid 1000 --gid 1000 -m -s /bin/bash ros; \
    fi && \
    apt-get update && \
    apt-get install -y --no-install-recommends sudo wget lsb-release python3-pip && \
    rm -rf /var/lib/apt/lists/*

FROM ${BASE_IMAGE:-gazebo} AS final

# Build arguments
ARG VIRTUALGL_VER="3.1"
ARG TARGETARCH
ARG DOCKER_ROS_DISTRO=jazzy
ARG BASE_IMAGE=gazebo
ARG ROBOT_BASE=
ARG LASER_SENSOR=
ARG DEPTH_SENSOR=
ARG USERNAME=ros
ARG WORKSPACE=/home/ros/linorobot2_ws
ARG HOST_UID=1000
ARG HOST_GID=1000
# Extra rosdep keys to skip, space separated. Empty for Jazzy and Lyrical.
# Rolling CI sets the Nav2/SLAM keys that have no Rolling packages yet.
ARG ROSDEP_SKIP_KEYS=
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

# Remap existing user to match host UID/GID and grant sudo privileges
RUN groupmod --gid ${HOST_GID} ${USERNAME} \
    && usermod --uid ${HOST_UID} --gid ${HOST_GID} ${USERNAME} \
    && echo ${USERNAME} ALL=\(root\) NOPASSWD:ALL > /etc/sudoers.d/${USERNAME} \
    && chmod 0440 /etc/sudoers.d/${USERNAME} \
    && chown -R ${HOST_UID}:${HOST_GID} /home/${USERNAME}

# Switch to ros user for building and create the workspace
USER ${USERNAME}
RUN mkdir -p ${WORKSPACE}/src
WORKDIR ${WORKSPACE}

# Upgrade base-image packages before anything is built, so every package
# built or installed below uses the current ROS sync. Upgrading after the
# sensor drivers are built leaves their build cache pointing at libraries
# that the upgrade replaced (e.g. libfastcdr.so.<old version>).
RUN sudo apt-get update && \
    sudo apt-get upgrade -y && \
    sudo rm -rf /var/lib/apt/lists/*

# Copy source code and import dependencies
COPY --chown=${USERNAME}:${USERNAME} . ${WORKSPACE}/src/linorobot2

# Configure VGL wrapper functions in user's bashrc (gazebo-cuda only)
RUN if [ "$BASE_IMAGE" = 'gazebo-cuda' ]; then \
        echo "BIN_TO_WRAP=(${BIN_TO_WRAP})" >> ~/.bashrc && \
        echo 'for cmd in "${BIN_TO_WRAP[@]}"; do' >> ~/.bashrc && \
        echo '  eval "function $cmd { vglrun -d /dev/dri/card\${GPU_ID:-0} \$(which $cmd) \"\$@\"; }"' >> ~/.bashrc && \
        echo 'done' >> ~/.bashrc ; \
    fi

# Install sensor drivers (hardware and hardware-ros-base only).
# install.bash reads ROSDEP_SKIP_KEYS from the environment.
RUN /bin/bash -c " \
    if [[ '${BASE_IMAGE}' == hardware* ]]; then \
        source /opt/ros/${DOCKER_ROS_DISTRO}/setup.bash && \
        sudo apt-get update && \
        bash ${WORKSPACE}/src/linorobot2/install.bash \
            ${ROBOT_BASE:+--base ${ROBOT_BASE}} \
            ${LASER_SENSOR:+--laser ${LASER_SENSOR}} \
            ${DEPTH_SENSOR:+--depth ${DEPTH_SENSOR}} \
            --exclude-udev \
            --workspace ${WORKSPACE} && \
        sudo rm -rf /var/lib/apt/lists/*; \
    fi"

# Update rosdep and install dependencies
RUN sudo apt-get update && \
    rosdep update --rosdistro=${DOCKER_ROS_DISTRO} && \
    rosdep install \
        --rosdistro=${DOCKER_ROS_DISTRO} \
        --from-paths src \
        -iry \
        --os=ubuntu:$(lsb_release --codename | cut -f2) \
        --skip-keys microxrcedds_agent \
        ${ROSDEP_SKIP_KEYS:+--skip-keys "${ROSDEP_SKIP_KEYS}"} && \
    sudo rm -rf /var/lib/apt/lists/*

# Build the workspace
RUN /bin/bash -c "source /opt/ros/${DOCKER_ROS_DISTRO}/setup.bash && colcon build"

ENTRYPOINT ["/entrypoint.sh"]
CMD ["/bin/bash"] 
