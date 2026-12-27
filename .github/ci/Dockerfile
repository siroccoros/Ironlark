# Static OS toolchain + headless GL/X11 runtime + pinned upstream ArduPilot SITL for Ironlark CI.
# Contains zero Ironlark source code or build cache; every CI run builds Ironlark cold via ./build.sh.
FROM ubuntu:24.04 AS sitl-builder

ENV DEBIAN_FRONTEND=noninteractive

RUN apt-get update && apt-get install -y --no-install-recommends \
      ca-certificates curl git g++ lld make binutils python3 \
    && curl -LsSf https://astral.sh/uv/install.sh | sh \
    && rm -rf /var/lib/apt/lists/*

ENV PATH="/root/.local/bin:${PATH}"

WORKDIR /tmp/sitl-build
COPY tools/build_sitl.py tools/build_sitl.py
COPY config/ardupilot-webots-clock.patch config/ardupilot-webots-clock.patch

RUN python3 tools/build_sitl.py

FROM ubuntu:24.04

ENV DEBIAN_FRONTEND=noninteractive

RUN apt-get update && apt-get install -y --no-install-recommends \
      bash ca-certificates curl git zstd \
      clang libclang-rt-18-dev lld python3 python3-venv python3-numpy \
      libassimp-dev libzstd-dev libfreetype-dev libpng-dev libjpeg-dev zlib1g-dev libfontconfig1 \
      libglib2.0-0 libdbus-1-3 libgssapi-krb5-2 libsm6 libice6 libx11-xcb1 \
      libwayland-client0 libwayland-cursor0 libwayland-egl1 \
      libgl1-mesa-dev libgl1-mesa-dri libegl1 libx11-dev libxcb1 libxkbcommon0 libxkbcommon-x11-0 \
      libxcb-cursor0 libxcb-icccm4 libxcb-image0 libxcb-keysyms1 libxcb-randr0 \
      libxcb-render0 libxcb-render-util0 libxcb-shape0 libxcb-shm0 libxcb-sync1 \
      libxcb-xfixes0 libxcb-xinerama0 libxcb-xinput0 libxcb-xkb1 xvfb mesa-utils \
    && python3 -m venv --system-site-packages /opt/ironlark-venv \
    && rm -rf /var/lib/apt/lists/* \
    && git config --system --add safe.directory '*'

COPY --from=sitl-builder /tmp/sitl-build/.cache/ardupilot /opt/ironlark-sitl/ardupilot
COPY --from=sitl-builder /tmp/sitl-build/.cache/Webots_Python /opt/ironlark-sitl/Webots_Python
COPY --from=sitl-builder /tmp/sitl-build/.cache/ARDUPILOT-LICENSE.txt /opt/ironlark-sitl/ARDUPILOT-LICENSE.txt
COPY --from=sitl-builder /tmp/sitl-build/.cache/ardupilot-commit /opt/ironlark-sitl/ardupilot-commit
