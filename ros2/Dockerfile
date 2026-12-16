FROM ros:jazzy-ros-base
RUN apt-get update && apt-get install -y --no-install-recommends ros-jazzy-control-msgs && rm -rf /var/lib/apt/lists/*
COPY src/deux_hand_msgs /ws/src/deux_hand_msgs
COPY src/deux_lift/deux_lift_controller_interfaces /ws/src/deux_lift_controller_interfaces
COPY src/deux_sim_msgs /ws/src/deux_sim_msgs
RUN . /opt/ros/jazzy/setup.sh && cd /ws && colcon build --merge-install --cmake-args -DBUILD_TESTING=OFF && rm -rf build log
