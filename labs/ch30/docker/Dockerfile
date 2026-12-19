# Section 30.4: RD-2's companion software in a container. NOT BUILT on the build server
# (no Docker there). Build and run on the companion (arm64) or a laptop (amd64):
#   docker build -t rd2-companion labs/ch30/docker
#   docker run --rm -it --network host --device /dev/ttyAMA0 rd2-companion
FROM ros:jazzy-ros-base
RUN apt-get update && apt-get install -y --no-install-recommends \
        python3-pip && rm -rf /var/lib/apt/lists/*
WORKDIR /ws
# px4_msgs made from the msg/ folder of the PX4 version the flight controller runs
# (Section 30.6), and our own package
COPY px4_msgs src/px4_msgs
COPY rd2_companion src/rd2_companion
RUN . /opt/ros/jazzy/setup.sh && colcon build
ENV ROS_DOMAIN_ID=42 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
CMD ["bash", "-c", ". /ws/install/setup.bash && ros2 launch rd2_companion rd2_launch.py"]
