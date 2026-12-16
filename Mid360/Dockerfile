ARG BASE_IMAGE=ros:humble-ros-base-jammy
FROM ${BASE_IMAGE}

ARG MID360_BUILD_JOBS=2
ENV DEBIAN_FRONTEND=noninteractive \
    MID360_WORKSPACE=/opt/mid360_ws \
    MID360_LIVOX_WS=/opt/mid360_ws \
    MID360_LIVO_WS=/opt/mid360_ws \
    MID360_SDK_PREFIX=/opt/mid360_ws/deps/sdk \
    MID360_ROS_SETUP=/opt/ros/humble/setup.bash \
    MID360_PORTABLE_BUILD=ON \
    RMW_IMPLEMENTATION=rmw_cyclonedds_cpp \
    ROS_LOCALHOST_ONLY=1 \
    ROS_DOMAIN_ID=0 \
    ROS_LOG_DIR=/data/logs \
    PYTHONUNBUFFERED=1 \
    LANG=C.UTF-8

SHELL ["/bin/bash", "-o", "pipefail", "-c"]
RUN apt-get update && apt-get install -y --no-install-recommends \
      build-essential ca-certificates cmake git \
      libapr1-dev libboost-all-dev libeigen3-dev libfmt-dev libopencv-dev libpcl-dev \
      python3-colcon-common-extensions python3-yaml \
      ros-humble-ament-cmake-auto ros-humble-eigen3-cmake-module ros-humble-cv-bridge \
      ros-humble-diagnostic-msgs ros-humble-image-transport \
      ros-humble-pcl-conversions ros-humble-pcl-ros \
      ros-humble-rmw-cyclonedds-cpp ros-humble-rosbag2 \
      ros-humble-rosbag2-storage-default-plugins ros-humble-sophus \
    && rm -rf /var/lib/apt/lists/*

WORKDIR /opt/mid360
COPY algorithms ./algorithms
COPY drivers ./drivers
COPY third_party ./third_party
COPY integration ./integration
COPY scripts ./scripts
COPY config ./config
RUN MID360_BUILD_JOBS=${MID360_BUILD_JOBS} bash scripts/build_workspace.sh \
    && ln -s /opt/mid360_ws /opt/.workspaces/mid360
COPY docker ./docker
COPY tests ./tests
COPY docs ./docs
COPY README.md SOURCES.md ./
RUN python3 docker/prepare_runtime.py && chmod +x docker/entrypoint.sh
ENTRYPOINT ["/opt/mid360/docker/entrypoint.sh"]
CMD ["live", "--algorithm", "fast_livo2"]
