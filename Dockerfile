# syntax=docker/dockerfile:1
FROM ros:galactic-ros-base-focal@sha256:f0d881da46516a06ffa1c241dd7e41a60a45b6fdeb71fe4100258f928186b08f

ADD --checksum=sha256:4a91c49af0d6f0016108b93698782b596c27ccd836937e18e0e36c3347dc602f \
    https://raw.githubusercontent.com/ros/rosdistro/master/ros.key \
    /usr/share/keyrings/ros-galactic-mirror.gpg

RUN chmod 0644 /usr/share/keyrings/ros-galactic-mirror.gpg \
    && rm -f /etc/apt/sources.list.d/ros2-latest.list \
    && printf '%s\n' \
      'deb [arch=amd64 signed-by=/usr/share/keyrings/ros-galactic-mirror.gpg] https://rsync.osuosl.org/pub/ros2 focal main' \
      > /etc/apt/sources.list.d/ros-galactic-mirror.list \
    && apt-get update \
    && apt-get install -y --no-install-recommends \
      build-essential git python3-colcon-common-extensions python3-yaml qtbase5-dev \
      ros-galactic-backward-ros \
      ros-galactic-control-msgs \
      ros-galactic-joint-state-publisher-gui \
      ros-galactic-moveit \
      ros-galactic-rmw-cyclonedds-cpp \
      ros-galactic-ros2-control \
      ros-galactic-ros2-controllers \
      ros-galactic-xacro \
    && rm -rf /var/lib/apt/lists/*

WORKDIR /opt/hanoi_ws
COPY scripts/fetch_mtc.sh scripts/mtc-galactic-ogre.patch scripts/
RUN scripts/fetch_mtc.sh
COPY src/ src/
COPY scripts/ scripts/
RUN scripts/build_galactic.sh
COPY tests/ tests/
