FROM osrf/ros:jazzy-desktop-full-noble AS dependencies
SHELL ["/bin/bash", "-eo", "pipefail", "-c"]
RUN printf '%s\n' 'deb https://archive.ubuntu.com/ubuntu noble main universe' > /tmp/viewer.list && \
    apt_opts=(-o Dir::Etc::sourcelist=/tmp/viewer.list -o Dir::Etc::sourceparts=- -o Acquire::Languages=none) && \
    apt-get "${apt_opts[@]}" update && \
    DEBIAN_FRONTEND=noninteractive apt-get "${apt_opts[@]}" install -y --no-install-recommends \
      libglfw3-dev liblodepng-dev xvfb xauth xdotool && rm -rf /var/lib/apt/lists/*
WORKDIR /ws

FROM dependencies AS build
COPY thirdparty/ thirdparty/
COPY LICENSE ./
COPY src/ src/
RUN --mount=type=cache,id=sharpa-mujoco-downloads,target=/ws/build/sharpa_mujoco/downloads,sharing=locked \
    source /opt/ros/jazzy/setup.bash && \
    colcon build --base-paths src --event-handlers console_direct+ \
      --cmake-args -DCMAKE_BUILD_TYPE=Release -DCMAKE_EXPORT_COMPILE_COMMANDS=ON -DFETCHCONTENT_QUIET=OFF && \
    source install/setup.bash && \
    colcon test --base-paths src --return-code-on-test-failure --event-handlers console_direct+ && \
    colcon test-result --verbose

FROM dependencies AS lint
RUN echo 'deb https://archive.ubuntu.com/ubuntu noble-updates main universe' >> /tmp/viewer.list && \
    apt_opts=(-o Dir::Etc::sourcelist=/tmp/viewer.list -o Dir::Etc::sourceparts=- -o Acquire::Languages=none) && \
    apt-get "${apt_opts[@]}" update && \
    DEBIAN_FRONTEND=noninteractive apt-get "${apt_opts[@]}" install -y --no-install-recommends clang-tidy-18
COPY .clang-tidy /
RUN --mount=from=build,source=/ws,target=/ws \
    run-clang-tidy-18 -j 2 -p build/sharpa_mujoco '^/ws/src/sharpa_mujoco/'

FROM build AS runtime
COPY docker/entrypoint.sh /entrypoint.sh
ENV ROS_DOMAIN_ID=73
ENTRYPOINT ["/entrypoint.sh"]
CMD ["ros2", "run", "sharpa_mujoco", "emulator"]
COPY docker/test*.sh /ws/
