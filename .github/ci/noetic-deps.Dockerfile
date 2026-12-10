# The apt dependencies of the ROS packages under ros/, baked into an image
# for industrial_ci (DOCKER_IMAGE in .github/workflows/test.yml).
#
# Installing them in a fresh container took over 4 minutes of every run on
# the self-hosted runner. Docker's layer cache on the runner keeps this image
# between runs, and only the layers below a changed package.xml are rebuilt.
#
# Built from a context of only the files COPYed below (see test.yml), so that
# an unrelated change does not invalidate the cache.
FROM ros:noetic-ros-base

LABEL org.opencontainers.image.source="https://github.com/iory/rcb4" \
      rcb4-ci-deps="noetic"

COPY .github/ci/apt-mirrors.sh /tmp/apt-mirrors.sh
RUN sh /tmp/apt-mirrors.sh

# industrial_ci installs these itself; having them here saves the download.
RUN apt-get update \
    && apt-get install -y --no-install-recommends \
        build-essential \
        python3-catkin-tools \
        python3-osrf-pycommon \
        python3-pip \
        python3-rosdep \
    && rm -rf /var/lib/apt/lists/*

# The build context holds only ros/*/package.xml, so this copies the
# manifests of every ROS package and nothing else.
COPY ros/ /deps/

RUN apt-get update \
    && rosdep update --rosdistro "$ROS_DISTRO" \
    && rosdep install -y -q --rosdistro "$ROS_DISTRO" \
        --from-paths /deps --ignore-src \
    && rm -rf /var/lib/apt/lists/*
