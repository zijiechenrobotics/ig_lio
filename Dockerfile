# iG-LIO (RA-L 2024) -- headless ROS 1 Noetic replication image (CPU only).
#
# Build:
#   docker build --progress=plain -t osrr/zijiechenrobotics__ig_lio:demo .
#
# Data: NCLT 2013-01-10 (the paper's nclt_5), public S3 bucket, no sign-up. A 500 MB prefix of the
# velodyne tarball (~1/3 of the session) plus IMU and ground truth:
#   docker/fetch_nclt.sh <data>/nclt_raw            # add a 2nd argument (MB) for a longer prefix
#   docker run --rm -e NVIDIA_VISIBLE_DEVICES=void -v <data>:/data osrr/zijiechenrobotics__ig_lio:demo \
#       python3 /opt/demo/nclt_to_bag.py /data/nclt_raw /data/nclt_2013-01-10.bag
#
# Demo (headless iG-LIO with the unchanged config/nclt.yaml, bag at 1x, ATE vs. NCLT ground truth,
# prints "[demo] RESULT: PASS|FAIL"):
#   docker run --rm --cpus=3 --name osrr_iglio -e NVIDIA_VISIBLE_DEVICES=void \
#       -v <data>:/data osrr/zijiechenrobotics__ig_lio:demo
# Options: run_demo.sh [bag] [groundtruth.csv] [rate]; -e OUT_DIR=/data/out keeps the outputs;
# -e ROS_MASTER_URI=http://localhost:<port> picks the roscore port; -e MAX_ATE=<m> the PASS threshold.
FROM ros:noetic-perception-focal

ENV DEBIAN_FRONTEND=noninteractive MAKEFLAGS=-j3
SHELL ["/bin/bash", "-c"]

RUN apt-get update && apt-get install -y --no-install-recommends \
        build-essential cmake git libeigen3-dev libpcl-dev libgoogle-glog-dev libgflags-dev \
        libtbb-dev ros-noetic-pcl-ros ros-noetic-tf python3-numpy \
    && rm -rf /var/lib/apt/lists/*

# Livox-SDK + livox_ros_driver: ig_lio depends on livox_ros_driver/CustomMsg (README step 4)
RUN git clone --depth 1 -b v2.3.0 https://github.com/Livox-SDK/Livox-SDK.git /opt/Livox-SDK \
    && cd /opt/Livox-SDK/build && cmake .. && make -j3 && make install \
    && rm -rf /opt/Livox-SDK
RUN mkdir -p /ws/src && cd /ws/src \
    && git clone --depth 1 -b v2.6.0 https://github.com/Livox-SDK/livox_ros_driver.git

COPY CMakeLists.txt package.xml /ws/src/ig_lio/
COPY cmake /ws/src/ig_lio/cmake
COPY config /ws/src/ig_lio/config
COPY include /ws/src/ig_lio/include
COPY launch /ws/src/ig_lio/launch
COPY rviz /ws/src/ig_lio/rviz
COPY src /ws/src/ig_lio/src
COPY thirdparty /ws/src/ig_lio/thirdparty
RUN cd /ws && source /opt/ros/noetic/setup.bash \
    && catkin_make -j3 -DCMAKE_BUILD_TYPE=Release

COPY docker/demo /opt/demo
# the node writes result/lio_odom.txt and log/ into its package directory
RUN useradd -m -u 1000 lio \
    && mkdir -p /ws/src/ig_lio/result /ws/src/ig_lio/log \
    && chown -R lio:lio /ws/src/ig_lio/result /ws/src/ig_lio/log \
    && chmod +x /opt/demo/*.sh /opt/demo/*.py
USER lio
CMD ["/opt/demo/run_demo.sh"]
