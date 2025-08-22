FROM osrf/ros:humble-desktop-full

ENV DEBIAN_FRONTEND=noninteractive
SHELL ["/bin/bash","-lc"]
ENV WS=/ws

ARG USERNAME=dev
ARG USER_ID=1000
ARG GROUP_ID=1000

# --- essentials: build tools + colcon + rosdep ---
RUN apt-get update && apt-get install -y --no-install-recommends \
    git build-essential cmake \
    python3-colcon-common-extensions python3-rosdep \
    && rm -rf /var/lib/apt/lists/*

# rosdep setup
RUN (rosdep init 2>/dev/null || true) && rosdep update

# --- workspace + KISS-ICP (ROS 2 wrapper) ---
RUN mkdir -p $WS/src
WORKDIR $WS/src

# Pin via build-arg if you want a specific tag; defaults to main
ARG KISS_ICP_REF=main
RUN git clone --depth 1 --branch ${KISS_ICP_REF} https://github.com/PRBonn/kiss-icp.git

# --- build only the ROS package ---
WORKDIR $WS
RUN source /opt/ros/$ROS_DISTRO/setup.bash \
    && apt update \
    && rosdep install --from-paths src --ignore-src -r -y 
RUN apt install ros-$ROS_DISTRO-rosbag2-storage-mcap tmux -y
RUN apt install python3-pip -y
RUN pip install rerun-sdk==0.22.1 
RUN pip install scikit-learn
RUN pip install "numpy<2"

# Convenience: pre-source environments
RUN echo 'source /opt/ros/$ROS_DISTRO/setup.bash' >> /root/.bashrc \
    && echo 'source $WS/install/setup.bash' >> /root/.bashrc

RUN groupadd -g ${GROUP_ID} ${USERNAME} || true && \
    useradd -m -u ${USER_ID} -g ${GROUP_ID} -s /bin/bash ${USERNAME} || true && \
    mkdir -p /ws && chown -R ${USER_ID}:${GROUP_ID} /ws
RUN usermod -aG sudo ${USERNAME} \
    && echo "${USERNAME} ALL=(ALL) NOPASSWD:ALL" > /etc/sudoers.d/${USERNAME} \
    && chmod 0440 /etc/sudoers.d/${USERNAME}
USER ${USERNAME}

ENTRYPOINT ["/ros_entrypoint.sh"]
CMD ["bash"]

# (Optional) Need rosbag2 CLI inside the container? Uncomment:
# RUN apt-get update && apt-get install -y --no-install-recommends \
#     ros-humble-ros2bag ros-humble-rosbag2 \
#  && rm -rf /var/lib/apt/lists/*
