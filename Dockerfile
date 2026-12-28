# SF-Tracker (Lin et al., "Safety-First Tracker: A Trajectory Planning Framework for Omnidirectional Robot
# Tracking", IROS 2024) on ROS 1 Noetic / Ubuntu 20.04, CPU only, headless.
#
# Build:   docker build -t sf-tracker-demo .
#
# Demo:    docker run --rm sf-tracker-demo
#          Runs the Gazebo world, robot, planner and controller of this repository. The target (node of this repository,
#          1.5 m/s) follows the target path of Fig. 5(c) of the paper; the metrics of Table II are computed from the
#          recorded topics and printed next to the paper. About 3 minutes with 2 CPU cores.
#          Keep the recordings: add -v <out>:/out -e SF_OUT=/out (the folder must be writable for uid 1000).
#          Environment: TRIALS (default 5), LAMBDA_SAFETY (default 1e2; 0 removes the safety term),
#                       SPEED (default 1; 0.25 runs the simulation at a quarter of real time),
#                       LEAD (default inf: constant 1.5 m/s; 1.5 makes the target wait when it is > 1.5 m ahead),
#                       TIMING=1 (uses the copy of the workspace that also logs the computing times of Table III),
#                       FIXED=1 (uses the copy of the workspace with docker/fixes.patch: gradients and crash),
#                       FIXED=2 (docker/fixes.patch and docker/units.patch: also cells and metres),
#                       STRICT=1 (exit code 1 if a limit of the replication is not met)
#          Exit code: 0 if at least one trial could be evaluated. A crash of the planner is always reported.
#
# No GPU is needed: the simulated lidar (gpu_ray) is rendered by Mesa in a virtual display (Xvfb).
# On a host whose default runtime is nvidia, add -e NVIDIA_VISIBLE_DEVICES=void.

FROM osrf/ros:noetic-desktop-full

ENV DEBIAN_FRONTEND=noninteractive

# snapshots.ros.org answers 403; every ROS package needed is already in the base image.
RUN rm -f /etc/apt/sources.list.d/ros1-snapshots.list \
    && apt-get update \
    && apt-get install -y --no-install-recommends xvfb xauth patch \
    && rm -rf /var/lib/apt/lists/*

COPY src /ws/src
# The real_world package needs the robot's camera and lidars and is not built.
RUN rm -rf /ws/src/real_world && cp -r /ws /ws_timing && cp -r /ws /ws_fixed && cp -r /ws /ws_units
COPY docker /demo
# sf_tracker/CMakeLists.txt finds Eigen3 but does not add its include directory (Ubuntu: /usr/include/eigen3).
ENV CPATH=/usr/include/eigen3
RUN patch -d /ws_timing -p1 < /demo/timing.patch \
    && patch -d /ws_fixed -p1 < /demo/fixes.patch \
    && patch -d /ws_units -p1 < /demo/fixes.patch \
    && patch -d /ws_units -p1 < /demo/units.patch \
    && . /opt/ros/noetic/setup.sh \
    && catkin_make -C /ws -j2 \
    && catkin_make -C /ws_timing -j2 \
    && catkin_make -C /ws_fixed -j2 \
    && catkin_make -C /ws_units -j2

RUN useradd -m -u 1000 demo
ENV ROSCONSOLE_STDOUT_LINE_BUFFERED=1 PYTHONUNBUFFERED=1
USER demo
WORKDIR /home/demo
CMD ["bash", "/demo/run_demo.sh"]
