# FAST-Dynamic-Vision (IROS 2021): event + depth based detection and 3D
# trajectory estimation of a thrown ball, built as a ROS 1 Noetic catkin
# workspace and replayed headless on the authors' demo rosbags.
#
# Build:   docker build -t fast-dynamic-vision .
#
# Data:    the demo bags live (as Git LFS objects) on the upstream `dataset`
#          branch (~510 MB in total):
#            git clone -b dataset https://github.com/ZJU-FAST-Lab/FAST-Dynamic-Vision.git fdv-dataset
#            (cd fdv-dataset && git lfs pull)
#
# Run the headless demo (detector + trajectory estimator on the mocap bags,
# then the detector on the VINS bag; prints "[demo] RESULT: PASS|FAIL"):
#          docker run --rm -v "$PWD/fdv-dataset/dataset:/data:ro" fast-dynamic-vision
#
# Options (environment variables):
#          DEMO_BAGS="traj_est/mocap_traj_est_demo_01.bag"   bags to replay (relative to /data)
#          DEMO_RATE=0.5                                    rosbag play rate (default 0.5)
#          DEMO_OUT=/some/dir                               where bags/CSVs of the outputs go
#
# With RViz (Linux host with X11):
#          docker run --rm -it -e DISPLAY=$DISPLAY -v /tmp/.X11-unix:/tmp/.X11-unix \
#              -v "$PWD/fdv-dataset/dataset:/data:ro" fast-dynamic-vision \
#              bash -c 'roslaunch bullet_traj_est demo_traj_est_rviz.launch & sleep 3; rosbag play /data/traj_est/mocap_traj_est_demo_01.bag'

FROM osrf/ros:noetic-desktop-full

ENV DEBIAN_FRONTEND=noninteractive

RUN apt-get update && apt-get install -y --no-install-recommends \
        build-essential libeigen3-dev libceres-dev libopencv-contrib-dev \
        python3-numpy \
    && rm -rf /var/lib/apt/lists/*

# Upstream src/CMakeLists.txt is a symlink to /opt/ros/melodic/...: replace it
# with the Noetic toplevel.cmake inside the image.
COPY src /ws/src
RUN rm -f /ws/src/CMakeLists.txt \
    && ln -s /opt/ros/noetic/share/catkin/cmake/toplevel.cmake /ws/src/CMakeLists.txt \
    && . /opt/ros/noetic/setup.sh \
    && cd /ws && catkin_make -j3 -DCMAKE_BUILD_TYPE=Release \
    && rm -rf /ws/build

COPY docker /ws/docker
RUN chmod +x /ws/docker/run_demo.bash \
    && useradd -m -s /bin/bash demo

USER demo
WORKDIR /home/demo
ENV ROS_HOME=/home/demo/.ros
CMD ["/ws/docker/run_demo.bash"]
