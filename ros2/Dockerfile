FROM ros:jazzy-ros-base
COPY src/deux_hand_msgs /ws/src/deux_hand_msgs
COPY src/deux_lift/deux_lift_controller_interfaces /ws/src/deux_lift_controller_interfaces
COPY src/deux_sim_msgs /ws/src/deux_sim_msgs
RUN . /opt/ros/jazzy/setup.sh && cd /ws && colcon build --merge-install --cmake-args -DBUILD_TESTING=OFF && rm -rf build log
