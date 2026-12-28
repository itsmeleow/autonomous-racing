FROM ros:foxy
SHELL ["/bin/bash", "-o", "pipefail", "-c"]
RUN apt-get update && apt-get install -y --no-install-recommends \
    git g++ python3-pip python3-colcon-common-extensions \
    ros-foxy-ackermann-msgs ros-foxy-rviz2 ros-foxy-nav2-map-server \
    ros-foxy-nav2-lifecycle-manager ros-foxy-robot-state-publisher ros-foxy-xacro \
    xvfb x11vnc novnc websockify xauth libgl1-mesa-dri && rm -rf /var/lib/apt/lists/*
RUN python3 -m pip install numpy==1.22.4 scipy==1.10.1 numba==0.58.1 \
    Pillow==9.5.0 PyYAML==6.0.1 transforms3d==0.4.1 gym==0.26.2 pyglet==1.5.27 PyOpenGL==3.1.7
RUN git clone https://github.com/f1tenth/f1tenth_gym.git /opt/gym && \
    git -C /opt/gym checkout 4fdb9c7e6fb7c701290f4dc18377d07c1681724f && \
    python3 -m pip install --no-deps -e /opt/gym
WORKDIR /sim_ws
RUN git clone --depth 1 https://github.com/f1tenth/f1tenth_gym_ros.git src/f1tenth_gym_ros && \
    sed -i "s/import gym$/from f110_gym.envs.f110_env import F110Env/; s/gym.make('f110_gym:f110-v0',/F110Env(/" \
        src/f1tenth_gym_ros/f1tenth_gym_ros/gym_bridge.py && \
    source /opt/ros/foxy/setup.bash && colcon build --symlink-install
RUN python3 -m pip install importlib-metadata==6.8.0
