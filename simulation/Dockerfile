FROM node:24-bookworm-slim AS node
FROM ros:jazzy-ros-core@sha256:4fe69270d4363c634d1a327663c2e331c23caf13adcb90025cf8ab95e4cbeed4
WORKDIR /project
COPY --from=node /usr/local/bin/node /usr/local/bin/node
RUN apt-get update && DEBIAN_FRONTEND=noninteractive apt-get install -y --no-install-recommends \
      ros-jazzy-nav2-bringup ros-jazzy-nav2-mppi-controller ros-jazzy-nav2-minimal-tb3-sim \
      ros-jazzy-ros-gz-sim ros-jazzy-ros-gz-bridge ros-jazzy-robot-state-publisher \
      python3-numpy python3-opencv python3-yaml g++ make cmake libgl1-mesa-dri libegl-mesa0 \
    && rm -rf /var/lib/apt/lists/*
COPY simulation/ simulation/
RUN bash simulation/build.sh && rm -rf /tmp/mppi_build
COPY run.mjs verify-report.mjs transport.py ./
COPY src/ src/
COPY scenarios/ scenarios/
COPY examples/ examples/
ENV ROS_DOMAIN_ID=31 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST LIBGL_ALWAYS_SOFTWARE=1
ENTRYPOINT ["bash","simulation/run.sh"]
CMD ["stock"]
