# Build from repository root. Only Harmonic runtime packages, no ROS graph.
FROM ubuntu:24.04
ENV DEBIAN_FRONTEND=noninteractive LIBGL_ALWAYS_SOFTWARE=1 LP_NUM_THREADS=2 PYTHONDONTWRITEBYTECODE=1
RUN apt-get update && apt-get install -y --no-install-recommends ca-certificates curl \
 && curl -fsSL https://packages.osrfoundation.org/gazebo.gpg -o /usr/share/keyrings/osrf.gpg \
 && echo '15d0300460e0c9c0efb21fa9770c0bf228988a07d71c4fac985c2161954a25a4  /usr/share/keyrings/osrf.gpg' | sha256sum -c - \
 && echo 'deb [signed-by=/usr/share/keyrings/osrf.gpg] https://packages.osrfoundation.org/gazebo/ubuntu-stable noble main' >/etc/apt/sources.list.d/osrf.list \
 && apt-get update && apt-get install -y --no-install-recommends \
    python3-gz-sim8 libgz-sim8-plugins libgz-physics7-dartsim libgz-rendering8-ogre2 \
    libgl1-mesa-dri libegl-mesa0 python3-opencv python3-protobuf python3-numpy \
 && cd /tmp && apt-get download libgz-rendering8-ogre2-dev libgz-rendering8-core-dev \
 && for file in libgz-rendering*.deb; do dpkg-deb -x "$file" dev; done \
 && cp -a dev/usr/share/gz/gz-rendering8 /usr/share/gz/ \
 && cd /usr/lib/$(uname -m)-linux-gnu \
 && ln -s libgz-physics7-dartsim-plugin.so.7 gz-physics-7/engine-plugins/libgz-physics-dartsim-plugin.so \
 && ln -s libgz-rendering8-ogre2.so.8 gz-rendering-8/engine-plugins/libgz-rendering-ogre2.so
WORKDIR /project
COPY simulation/ simulation/
ENTRYPOINT ["bash","simulation/run.sh","airport","stand"]
