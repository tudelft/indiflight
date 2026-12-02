FROM ubuntu:26.04

ENV DEBIAN_FRONTEND=noninteractive \
    TZ="Europe/Amsterdam"

# The base image points apt at http://, which some networks block. Switch to https.
# The image has no ca-certificates yet, so install them without peer verification
# (packages stay GPG-verified). Later apt runs, also in sil.Dockerfile, verify TLS.
RUN sed -i 's|http://|https://|g' /etc/apt/sources.list.d/ubuntu.sources && \
    apt-get -o Acquire::https::Verify-Peer=false update --error-on=any && \
    apt-get -o Acquire::https::Verify-Peer=false --no-install-recommends install -y ca-certificates

RUN apt-get update --error-on=any && \
    apt-get --no-install-recommends install -y \
        build-essential \
        python3 \
        python3-venv \
        python3-dev \
        git \
        curl \
        dfu-util \
        ssh \
        rsync \
        sshpass \
        udev \
    && rm -rf /usr/var/apt/lists/*

# install cross compiler
COPY make/tools.mk tools.mk
RUN mkdir -p /downloads && \
    mkdir -p /tools && \
    make -f tools.mk OSFAMILY=linux DL_DIR=/downloads TOOLS_DIR=/tools arm_sdk_install && \
    rm tools.mk

# Point make at this toolchain. tools.mk sets ARM_SDK_DIR with ?=, so this wins over a
# host toolchain in the mounted ./tools/ (from `make arm_sdk_install`), which need not
# run in this container (macOS binary, or x86 on an arm64 host).
ENV ARM_SDK_DIR=/tools/gcc-arm-none-eabi-10.3-2021.10
ENV PATH="${ARM_SDK_DIR}/bin:${PATH}"


# Python tools go into a venv: Ubuntu doesn't let pip install into the system Python
RUN python3 -m venv /opt/venv
ENV PATH="/opt/venv/bin:${PATH}"

COPY lib/main/pi-protocol/python/requirements.txt requirements.txt
RUN pip install -r requirements.txt

COPY lib/main/ekf_c_code_generation/requirements.txt requirements.txt
RUN pip install -r requirements.txt

RUN pip install intelhex pyserial tqdm

RUN git config --global --add safe.directory /indiflight
COPY --chmod=755 entrypoint.sh /entrypoint.sh

ENTRYPOINT [ "/entrypoint.sh" ]
