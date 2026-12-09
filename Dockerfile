# HR2-KILO (RA-L 2025) replication image: ROS Noetic, HR2-KILO + FAST-LIO2 baseline, headless bag replay.
#
# Build:
#   docker build --progress=plain -t osrr/jixingao__hr2-kilo:demo .
# Data (public Google Drive, see README 1.2): docker/fetch_data.sh /path/data run spin [short_corridor long_corridor]
# Run (headless, CPU only; replays each bag at 1x, evaluates end-to-end error, rate, time/scan):
#   docker run --rm --name osrr_hr2kilo -e ROS_DOMAIN_ID=264 -v /path/data:/data \
#       osrr/jixingao__hr2-kilo:demo                 # default: run spin, methods hr2kilo hr2kilo_H fastlio2
#   docker run ... osrr/jixingao__hr2-kilo:demo /opt/demo/run_demo.sh short_corridor
# Results (odom bags, logs) are written to /data/results. ROS master on port 11564 (ROS_PORT).
FROM ros:noetic
ARG JOBS=3
RUN apt-get update && DEBIAN_FRONTEND=noninteractive apt-get install -y --no-install-recommends \
      ros-noetic-pcl-ros ros-noetic-tf ros-noetic-eigen-conversions ros-noetic-rosbag \
      python3-dev python3-numpy libeigen3-dev libpcl-dev curl ca-certificates \
    && rm -rf /var/lib/apt/lists/*
# HR2-KILO's include/ivox uses glog (not listed in README)
RUN apt-get update && apt-get install -y --no-install-recommends libgoogle-glog-dev && rm -rf /var/lib/apt/lists/*
WORKDIR /catkin_ws/src
# Message-only livox_ros_driver (CustomMsg) so the bags' /livox/lidar can be decoded without the Livox SDK
COPY docker/livox_ros_driver livox_ros_driver
# Baseline: FAST-LIO2 (pinned) with ikd-Tree submodule
RUN curl -sL https://codeload.github.com/hku-mars/FAST_LIO/tar.gz/7cc4175de6f8ba2edf34bab02a42195b141027e9 | tar xz \
    && mv FAST_LIO-* FAST_LIO \
    && curl -sL https://codeload.github.com/hku-mars/ikd-Tree/tar.gz/e2e3f4e9d3b95a9e66b1ba83dc98d4a05ed8a3c4 | tar xz \
    && rm -rf FAST_LIO/include/ikd-Tree && mv ikd-Tree-* FAST_LIO/include/ikd-Tree
COPY . HR2-KILO
RUN touch HR2-KILO/docker/CATKIN_IGNORE
RUN . /opt/ros/noetic/setup.sh && cd /catkin_ws && catkin_make -DCMAKE_BUILD_TYPE=Release -DCMAKE_CXX_STANDARD_LIBRARIES=-lglog -j${JOBS} fast_lio_generate_messages_cpp hr2kilo_generate_messages_cpp livox_ros_driver_generate_messages_cpp \
    && catkin_make -DCMAKE_BUILD_TYPE=Release -DCMAKE_CXX_STANDARD_LIBRARIES=-lglog -j${JOBS}
COPY docker/launch /opt/demo/launch
COPY docker/run_demo.sh docker/eval_traj.py /opt/demo/
ENV ROS_PORT=11564
CMD ["/opt/demo/run_demo.sh"]
