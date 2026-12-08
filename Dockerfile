# syntax=docker/dockerfile:1
FROM ros:galactic-ros-base-focal@sha256:f0d881da46516a06ffa1c241dd7e41a60a45b6fdeb71fe4100258f928186b08f

ADD --checksum=sha256:4a91c49af0d6f0016108b93698782b596c27ccd836937e18e0e36c3347dc602f \
    https://raw.githubusercontent.com/ros/rosdistro/master/ros.key \
    /usr/share/keyrings/ros-galactic-mirror.gpg

RUN chmod 0644 /usr/share/keyrings/ros-galactic-mirror.gpg \
    && printf '%s\n' \
      'deb [arch=amd64 signed-by=/usr/share/keyrings/ros-galactic-mirror.gpg] https://rsync.osuosl.org/pub/ros2 focal main' \
      > /etc/apt/sources.list.d/ros-galactic-mirror.list \
    && apt-get \
      -o Dir::Etc::sourcelist=/etc/apt/sources.list.d/ros-galactic-mirror.list \
      -o Dir::Etc::sourceparts=- update \
    && apt-get \
      -o Dir::Etc::sourcelist=/etc/apt/sources.list.d/ros-galactic-mirror.list \
      -o Dir::Etc::sourceparts=- install -y --no-install-recommends \
      ros-galactic-control-msgs=3.0.0-2focal.20221203.101833 \
    && rm -rf /var/lib/apt/lists/*
