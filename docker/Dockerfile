# ROS 2 Jazzy + MoveIt 2 + MoveIt Task Constructor, with this repo built in.
#
#   docker build -f docker/Dockerfile -t moveit-bamboo-grasp .
#   docker run --rm -it moveit-bamboo-grasp \
#     ros2 launch bamboo_grasp reachability.launch.py step:=0.10 exit_when_done:=true
#
# For RViz, run with your X11/Wayland display forwarded (see the README).
FROM ros:jazzy

SHELL ["/bin/bash", "-c"]
ENV DEBIAN_FRONTEND=noninteractive

WORKDIR /ws/src/moveit-bamboo-grasp
COPY . .

RUN apt-get update \
 && rosdep update --rosdistro jazzy \
 && rosdep install --from-paths /ws/src --ignore-src -y --rosdistro jazzy \
 && apt-get install -y --no-install-recommends liburdfdom-tools \
 && rm -rf /var/lib/apt/lists/*

WORKDIR /ws
RUN source /opt/ros/jazzy/setup.bash \
 && colcon build --cmake-args -DCMAKE_BUILD_TYPE=Release -DGRASP_CORE_BUILD_TESTS=OFF

RUN echo 'source /opt/ros/jazzy/setup.bash && source /ws/install/setup.bash' >> /root/.bashrc
ENTRYPOINT ["/bin/bash", "-c", "source /opt/ros/jazzy/setup.bash && source /ws/install/setup.bash && exec \"$@\"", "--"]
CMD ["bash"]
