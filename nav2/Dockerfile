# Minimal ROS 2 Rolling workspace to build and benchmark nav2_mppi_controller.
FROM ros:rolling-ros-base AS workspace

ENV DEBIAN_FRONTEND=noninteractive
RUN apt-get update && apt-get install -y --no-install-recommends \
      git ccache libbenchmark-dev linux-tools-common python3-colcon-common-extensions \
      ros-rolling-rmw-cyclonedds-cpp \
    && rm -rf /var/lib/apt/lists/*

WORKDIR /ws/src
ARG NAV2_REVISION=bdb75f435ecb79d92266060801ba6d95e23447db
RUN git init navigation2 \
    && git -C navigation2 remote add origin https://github.com/ros-navigation/navigation2.git \
    && git -C navigation2 fetch --depth 1 origin "$NAV2_REVISION" \
    && git -C navigation2 checkout --detach FETCH_HEAD

# install the system dependencies of nav2_mppi_controller and the Nav2 packages it needs only
WORKDIR /ws
RUN . /opt/ros/rolling/setup.sh \
    && paths=$(colcon list --packages-up-to nav2_mppi_controller --paths-only) \
    && echo "$paths" \
    && apt-get update && rosdep update \
    && rosdep install -y --ignore-src --from-paths $paths \
    && rm -rf /var/lib/apt/lists/*

ENV RMW_IMPLEMENTATION=rmw_cyclonedds_cpp

FROM workspace AS costcritic-upstream
SHELL ["/bin/bash", "-ec"]
ENV OMP_NUM_THREADS=1
ARG BUILD_JOBS=2
ENV CMAKE_BUILD_PARALLEL_LEVEL=${BUILD_JOBS} MAKEFLAGS=-j${BUILD_JOBS}
COPY nav2/current/benchmarks.patch /tmp/benchmarks.patch
COPY nav2/current/fleet_periodic.cpp /tmp/fleet_periodic.cpp
RUN git -C src/navigation2 apply /tmp/benchmarks.patch \
    && cp /tmp/fleet_periodic.cpp src/navigation2/nav2_mppi_controller/fleet_benchmark/ \
    && sed -i '/^  fleet_cost_equivalence$/a\  fleet_periodic' src/navigation2/nav2_mppi_controller/fleet_benchmark/CMakeLists.txt \
    && source /opt/ros/rolling/setup.bash \
    && colcon build --executor sequential --packages-up-to nav2_mppi_controller \
        --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF \
        -DENABLE_OPENMP=ON -DFLEET_MPPI_BENCHMARKS=ON

FROM costcritic-upstream AS costcritic-patched
COPY nav2/current/footprint.patch /tmp/footprint.patch
RUN git -C src/navigation2 apply /tmp/footprint.patch \
    && source install/setup.bash \
    && colcon build --executor sequential --packages-select nav2_mppi_controller \
        --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF \
        -DENABLE_OPENMP=ON -DFLEET_MPPI_BENCHMARKS=ON
COPY tools/report_costcritic.py /ws/report_costcritic.py
COPY tools/report_fleet_periodic.py /ws/report_fleet_periodic.py

FROM workspace
