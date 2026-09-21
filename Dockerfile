FROM ubuntu:24.04

ENV DEBIAN_FRONTEND=noninteractive

ARG SPIKE_RT_REPO=https://github.com/etrobocon/spike-rt-RasPike-ART.git
ARG SPIKE_RT_REF=main

RUN apt-get update && apt-get install -y --no-install-recommends \
    git \
    ca-certificates \
    gcc-arm-none-eabi \
    libnewlib-arm-none-eabi \
    libstdc++-arm-none-eabi-newlib \
    python3 \
    python3-usb \
    libusb-1.0-0 \
    ruby \
    make \
    && rm -rf /var/lib/apt/lists/*

# asp.binの生成やアップロードに必要なものがあるsdk
RUN git clone --depth 1 --branch ${SPIKE_RT_REF} ${SPIKE_RT_REPO} /opt/spike-rt

RUN touch opt/spike-rt/sdk/workspace/HUB_NAME && \
    echo "yoshidome_LOVE" > opt/spike-rt/sdk/workspace/HUB_NAME

# PC用の g++ と PyYAML。
#   g++         : make params の走行シミュレーション（tools/sim/）を Docker の中でビルドする
#   python3-yaml: params/*.yml を読んで src/generated/*.params.hpp を作る（tools/params/gen.py）
# 上の層を作り直さないよう、最後に別の層で足す。
RUN apt-get update && apt-get install -y --no-install-recommends g++ python3-yaml \
    && rm -rf /var/lib/apt/lists/*

WORKDIR /opt/spike-rt/sdk/workspace

CMD ["bash"]
