# DM-VIO (RA-L 2022) - headless replication image (CPU only).
#
# Build (GTSAM + Pangolin + DM-VIO, ~30-40 min with 3 jobs):
#   docker build --progress=plain --build-arg JOBS=3 -t osrr/lukasvst__dm-vio:demo .
# Fetch EuRoC sequences (ASL format; range-extracted from the ETH Research Collection):
#   docker/fetch_euroc.sh <data> MH_01_easy MH_03_medium V1_02_medium V2_02_medium
# Run the demo (DM-VIO on each EuRoC sequence found in <data>/EuRoC, N runs each, ATE with the
# authors' dm-vio-python-tools evaluation; non-realtime preset=0, nogui=1):
#   docker run --rm --cpus=3 --name osrr_dmvio -v <data>:/data:ro -v <out>:/out \
#     -e SEQS="MH_01_easy MH_03_medium V1_02_medium V2_02_medium" -e ITERS=3 osrr/lukasvst__dm-vio:demo
# Env: SEQS (default: all EuRoC sequences present), ITERS (default 3), PRESET (0 = non-realtime,
#      1 = realtime as in the paper's main table), EXTRA_ARGS (more DM-VIO args).
# Prints per-run RMSE ATE, the per-sequence median, a comparison with the paper and
# "[demo] RESULT: PASS|FAIL".
FROM ubuntu:20.04

ARG JOBS=3
ENV DEBIAN_FRONTEND=noninteractive TZ=Etc/UTC

RUN apt-get update && apt-get install -y --no-install-recommends \
      build-essential cmake git ca-certificates pkg-config \
      libsuitesparse-dev libeigen3-dev libboost-all-dev libyaml-cpp-dev libtbb-dev \
      libopencv-dev \
      libgl1-mesa-dev libglew-dev libegl1-mesa-dev libwayland-dev libxkbcommon-dev wayland-protocols \
      python3 python3-pip python3-numpy python3-matplotlib python3-tabulate python3-tqdm \
      time procps \
    && rm -rf /var/lib/apt/lists/*
RUN pip3 install --no-cache-dir "ruamel.yaml<0.18" pyquaternion==0.9.9

# GTSAM pinned by the README (tag 4.2a6; "newer gtsam versions might not work").
RUN git clone https://github.com/borglab/gtsam.git /opt/gtsam && cd /opt/gtsam && git checkout 4.2a6 \
    && mkdir build && cd build \
    && cmake -DCMAKE_BUILD_TYPE=Release -DGTSAM_POSE3_EXPMAP=ON -DGTSAM_ROT3_EXPMAP=ON -DGTSAM_USE_SYSTEM_EIGEN=ON \
             -DGTSAM_BUILD_WITH_MARCH_NATIVE=OFF -DGTSAM_BUILD_TESTS=OFF -DGTSAM_BUILD_EXAMPLES_ALWAYS=OFF \
             -DGTSAM_BUILD_UNSTABLE=OFF -DGTSAM_WITH_TBB=ON .. \
    && make -j${JOBS} && make install && cd / && rm -rf /opt/gtsam/build

# Pangolin v0.6 (needed to link dmvio_dataset; the demo runs with nogui=1).
RUN git clone https://github.com/stevenlovegrove/Pangolin.git /opt/Pangolin && cd /opt/Pangolin && git checkout v0.6 \
    && mkdir build && cd build \
    && cmake -DCMAKE_BUILD_TYPE=Release -DBUILD_EXAMPLES=OFF -DBUILD_TOOLS=OFF -DBUILD_PANGOLIN_PYTHON=OFF .. \
    && make -j${JOBS} && make install && ldconfig && cd / && rm -rf /opt/Pangolin/build

# Authors' evaluation tools (pinned).
RUN git clone https://github.com/lukasvst/dm-vio-python-tools.git /opt/dm-vio-python-tools \
    && cd /opt/dm-vio-python-tools && git checkout 4d26603

COPY . /dm-vio
RUN cd /dm-vio && rm -rf build && mkdir build && cd build \
    && cmake -DCMAKE_BUILD_TYPE=RelWithDebInfo .. && make -j${JOBS} \
    && ls -la bin/dmvio_dataset

ENV OMP_NUM_THREADS=3 TBB_NUM_THREADS=3
WORKDIR /dm-vio
CMD ["bash", "/dm-vio/docker/run_demo.sh"]
