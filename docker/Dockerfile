# Build/test environment on the course's distribution (Ubuntu 20.04, PCL 1.10).
#
# The full libpcl-dev dependency tree needs many gigabytes, so this installs only
# the PCL runtime libraries and then unpacks the matching headers and linker
# symlinks without their dependencies. pcl-slim/PCLConfig.cmake describes the
# result to CMake. CARLA is not included: it needs a GPU and LibCarla.
FROM ubuntu:20.04
ENV DEBIAN_FRONTEND=noninteractive
RUN apt-get update \
 && apt-get install -y --no-install-recommends \
      g++ cmake make libeigen3-dev libboost-dev libboost-system-dev \
      libboost-filesystem-dev libboost-thread-dev libgtest-dev \
      libpcl-common1.10 libpcl-kdtree1.10 libpcl-search1.10 libpcl-filters1.10 \
      libpcl-registration1.10 libpcl-io1.10 libpcl-visualization1.10 \
      clang-format-10 cppcheck xvfb xauth \
 && mkdir /tmp/headers && cd /tmp/headers \
 && apt-get download libpcl-dev libflann-dev libvtk7-dev \
 && for deb in *.deb; do dpkg-deb -x "$deb" /; done \
 && cd / && rm -rf /tmp/headers /var/lib/apt/lists/* \
 && apt-get clean
COPY pcl-slim /opt/pcl-slim
ENV PCL_DIR=/opt/pcl-slim
WORKDIR /work
