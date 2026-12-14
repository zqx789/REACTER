# REACTER (RAL 2025) - headless CPU replication image (OSRR).
#
# Build (from the repository root):
#   docker build --progress=plain -t osrr/zqx789__reacter:demo .
# Run the demo (headless closed-loop tracking simulation, ~2 min, prints
# "[demo] RESULT: PASS|FAIL"):
#   docker run --rm --cpus=3 -e NVIDIA_VISIBLE_DEVICES=void \
#       osrr/zqx789__reacter:demo
# Options (environment variables): DEMO_DURATION (s, default 150),
#   DEMO_OUT (output directory for metrics.json / traj.csv, default a tempdir),
#   DEMO_WAYPOINTS (YAML with a "goals:" list, default the bundled
#   waypoint_recorder/config/target_waypts.yaml).
#
# Notes:
#  * Ubuntu 20.04 + ROS Noetic, as tested by the authors.
#  * The simulated depth camera (uav_simulator/local_sensing) is a CUDA kernel
#    built for sm_86 only; docker/local_sensing_cpu/ is a line-by-line CPU port
#    with the same API, swapped in at build time so no GPU is needed.
#  * RViz / rqt_plot are left out; docker/demo/reacter_headless.launch is
#    reacter.launch without the GUI nodes.
#  * The prebuilt MoveIt/OMPL binaries vendored in src/cmake are not used;
#    OMPL comes from ros-noetic-ompl.
FROM ros:noetic-perception-focal

SHELL ["/bin/bash", "-c"]
ENV DEBIAN_FRONTEND=noninteractive

RUN apt-get update && apt-get install -y --no-install-recommends \
        build-essential \
        libarmadillo-dev \
        libyaml-cpp-dev \
        python3-numpy \
        python3-yaml \
        ros-noetic-ompl \
        ros-noetic-rviz \
        ros-noetic-nodelet \
        ros-noetic-cmake-modules \
        ros-noetic-dynamic-reconfigure \
        ros-noetic-tf \
    && rm -rf /var/lib/apt/lists/*

WORKDIR /ws
COPY src /ws/src
COPY docker/local_sensing_cpu /ws/docker/local_sensing_cpu

# CPU depth renderer instead of the CUDA one (image-local copy only);
# traj_server and waypoint_recorder declare an include/ dir that is not tracked
# (empty in the authors' tree), so create it.
RUN cp docker/local_sensing_cpu/CMakeLists.txt src/uav_simulator/local_sensing/CMakeLists.txt \
    && cp docker/local_sensing_cpu/depth_render.cuh docker/local_sensing_cpu/depth_render.cpp \
          src/uav_simulator/local_sensing/src/ \
    && rm -f src/uav_simulator/local_sensing/src/depth_render.cu \
    && rm -rf src/cmake \
    && mkdir -p src/uav_simulator/traj_server/include src/waypoint_recorder/include \
    && ln -sf /opt/ros/noetic/share/catkin/cmake/toplevel.cmake src/CMakeLists.txt

RUN source /opt/ros/noetic/setup.bash \
    && set -o pipefail \
    && catkin_make -DCMAKE_BUILD_TYPE=Release -j3 2>&1 | tail -n 200 \
    && test -x devel/lib/track_manager/track_manager_node \
    && test -f devel/lib/liblocal_sensing_nodelet.so

COPY docker/demo /ws/docker/demo
RUN useradd -m -u 1000 reacter && chown -R reacter:reacter /ws
USER reacter
ENV ROS_LOG_DIR=/home/reacter/.ros/log
CMD ["bash", "-c", "source /ws/devel/setup.bash && python3 /ws/docker/demo/run_demo.py"]
