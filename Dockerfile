# Docker replication of uzh-rpg/fault_tolerant_control (Sun et al., RA-L 2021,
# "Autonomous Quadrotor Flight Despite Rotor Failure With Onboard Vision
# Sensors: Frames vs. Events").
#
# Builds the fault-tolerant flight controller (ftc_ctrl), the RotorS interface,
# the rotation-corrected complementary filter (ftc_state_est) and quad_msgs on
# ROS Melodic, with RotorS / Gazebo 9 pinned to January 2021. The vision-based
# estimator (vio_estimator) is not built: its test bag is no longer online.
#
# Build (at most 3 parallel jobs):
#   docker build --progress=plain -t osrr/uzh-rpg__fault_tolerant_control:demo .
# Run the headless rotor-failure flight demo (CPU only, ~2 min):
#   docker run --rm --cpus=3 -e NVIDIA_VISIBLE_DEVICES=void -e ROS_DOMAIN_ID=31 \
#     --name osrr_ftc osrr/uzh-rpg__fault_tolerant_control:demo
# It prints hover / square-tracking metrics and "[demo] RESULT: PASS|FAIL".
# Set FTC_OUTPUT_DIR (e.g. with a bind mount) to keep the trajectory CSV.

FROM ros:melodic-ros-base-bionic

ENV DEBIAN_FRONTEND=noninteractive
SHELL ["/bin/bash", "-c"]

# snapshots.ros.org (the image's apt source) now answers 403: switch to
# packages.ros.org with the current ROS key.
RUN rm -f /etc/apt/sources.list.d/ros1-snapshots.list \
 && apt-get update \
 && apt-get install -y --no-install-recommends curl ca-certificates gnupg \
 && curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key \
      -o /usr/share/keyrings/ros-archive-keyring.gpg \
 && echo "deb [signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] http://packages.ros.org/ros/ubuntu bionic main" \
      > /etc/apt/sources.list.d/ros1.list \
 && apt-get update && apt-get install -y --no-install-recommends \
      git python-catkin-tools libeigen3-dev libgoogle-glog-dev \
      libprotobuf-dev protobuf-compiler \
      ros-melodic-gazebo-ros ros-melodic-gazebo-plugins ros-melodic-gazebo-ros-pkgs \
      ros-melodic-octomap-ros ros-melodic-octomap-msgs ros-melodic-xacro \
      ros-melodic-robot-state-publisher ros-melodic-joint-state-publisher \
      ros-melodic-tf ros-melodic-cv-bridge ros-melodic-image-transport \
 && rm -rf /var/lib/apt/lists/*

ENV WS=/catkin_ws
WORKDIR /catkin_ws/src

# Dependencies from dependencies.yaml (https instead of ssh), pinned to the
# paper's era. Only what the controller and RotorS need.
RUN git clone https://github.com/catkin/catkin_simple.git \
 && git -C catkin_simple checkout -q 0e62848b12da76c8cc58a1add42b4f894d1ac21e \
 && git clone https://github.com/ethz-asl/eigen_catkin.git \
 && git -C eigen_catkin checkout -q 3323b388540fa95ec9da6f9cd887f70ead055edb \
 && git clone https://github.com/ethz-asl/mav_comm.git \
 && git -C mav_comm checkout -q 46e4d40a13a37e768e438600ee58c824dffa570d \
 && git clone https://github.com/ethz-asl/rotors_simulator.git \
 && git -C rotors_simulator checkout -q 7f6b5529bfc793e77275ca32d8e4970a0c755e5d \
 && touch rotors_simulator/rotors_joy_interface/CATKIN_IGNORE \
          rotors_simulator/rotors_hil_interface/CATKIN_IGNORE \
          rotors_simulator/rotors_simulator/CATKIN_IGNORE

COPY quad_msgs fault_tolerant_control/quad_msgs
COPY ftc_ctrl fault_tolerant_control/ftc_ctrl
COPY rotors_interface fault_tolerant_control/rotors_interface
COPY ftc_state_est fault_tolerant_control/ftc_state_est

WORKDIR /catkin_ws
RUN source /opt/ros/melodic/setup.bash \
 && catkin init \
 && catkin config --extend /opt/ros/melodic --cmake-args -DCMAKE_BUILD_TYPE=Release -DUSE_SYSTEM_EIGEN=ON \
 && catkin build -j3 -p3 --no-status --summarize

COPY docker /catkin_ws/docker

RUN useradd -m -s /bin/bash ftc && chown -R ftc:ftc /catkin_ws/docker
USER ftc
ENV HOME=/home/ftc
CMD ["/catkin_ws/docker/run_demo.bash"]
