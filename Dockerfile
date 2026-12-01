# Initial Arguments
# ROS_DISTRO picks the image: humble (Ubuntu 22.04) or jazzy (Ubuntu 24.04).
ARG ROS_DISTRO=jazzy
ARG WINE_VERSION=11.16
ARG WINE_TAG=wine-11.16
ARG WINE_REPO=GerardoFJ/wine
ARG WINE_BRANCH=haptx-usb

# The Ubuntu each ROS 2 distribution is released for.
FROM ubuntu:22.04 AS base-humble
FROM ubuntu:24.04 AS base-jazzy

# ---------------------------------------------------------------------------
# Build the patched USB modules from the Wine fork (WINE_REPO@WINE_BRANCH),
# on the same Ubuntu as the final image (the .so links against its libraries).
# ---------------------------------------------------------------------------
FROM base-${ROS_DISTRO} AS wineusb

ARG WINE_TAG
ARG WINE_REPO
ARG WINE_BRANCH
ARG DEBIAN_FRONTEND=noninteractive

RUN apt-get update && apt-get install -y --no-install-recommends \
        git ca-certificates build-essential flex bison pkg-config \
        gcc-mingw-w64-x86-64 g++-mingw-w64-x86-64 \
        libusb-1.0-0-dev libfreetype-dev libx11-dev libxext-dev \
    && rm -rf /var/lib/apt/lists/*

### WINE SOURCE
# The Wine fork's branch carries the USB changes on top of ${WINE_TAG}.
# Fetching the branch head first busts the cache when the branch moves, so a
# new push is picked up without --no-cache.
ADD https://api.github.com/repos/${WINE_REPO}/git/refs/heads/${WINE_BRANCH} /tmp/wine-ref.json
RUN git clone --depth 1 --branch "${WINE_BRANCH}" \
        "https://github.com/${WINE_REPO}.git" /opt/wine-src \
    && echo "wine fork: $(git -C /opt/wine-src log --oneline -1)" \
    && got="$(cat /opt/wine-src/VERSION)" \
    && case "$got" in \
         "Wine version ${WINE_TAG#wine-}") echo "wine source: $got" ;; \
         *) echo "ERROR: ${WINE_REPO}@${WINE_BRANCH} is '$got' but WINE_TAG is ${WINE_TAG}" >&2; exit 1 ;; \
       esac

## COMPILE WINE
RUN cd /opt/wine-src \
    && ./configure --enable-win64 \
        CPPFLAGS='-I/usr/include/libusb-1.0 -I/usr/include/freetype2'

RUN cd /opt/wine-src && make -j"$(nproc)" \
        dlls/wineusb.sys/x86_64-windows/wineusb.sys \
        dlls/wineusb.sys/wineusb.so \
        dlls/winusb/x86_64-windows/winusb.dll \
        dlls/setupapi/x86_64-windows/setupapi.dll \
        dlls/cfgmgr32/x86_64-windows/cfgmgr32.dll

RUN mkdir -p /out/pe /out/unix \
    && cd /opt/wine-src \
    && cp dlls/wineusb.sys/x86_64-windows/wineusb.sys \
          dlls/winusb/x86_64-windows/winusb.dll \
          dlls/setupapi/x86_64-windows/setupapi.dll \
          dlls/cfgmgr32/x86_64-windows/cfgmgr32.dll /out/pe/ \
    && cp dlls/wineusb.sys/wineusb.so /out/unix/

# ---------------------------------------------------------------------------
# Fetch the MSVC toolchain.
# MSVC, run under Wine by msvc-wine. Only downloads files, so both images
# share this stage.
# ---------------------------------------------------------------------------
FROM ubuntu:24.04 AS msvc

ARG DEBIAN_FRONTEND=noninteractive
ARG MSVC_PACKAGES="--architecture x64 --with-default no --with-msvc yes --with-sdk yes --with-atl no --with-asan no"

RUN apt-get update && apt-get install -y --no-install-recommends \
        git ca-certificates python3 msitools \
    && rm -rf /var/lib/apt/lists/*

RUN git clone --depth 1 https://github.com/mstorsjo/msvc-wine /opt/msvc-wine

# --accept-license accepts Microsoft's Visual Studio Build Tools licence.
RUN python3 /opt/msvc-wine/vsdownload.py --accept-license ${MSVC_PACKAGES} --dest /opt/msvc \
 && test -d /opt/msvc/VC

# ---------------------------------------------------------------------------
# Install wine stable .
# ---------------------------------------------------------------------------
FROM base-${ROS_DISTRO}

ARG ROS_DISTRO
ARG WINE_VERSION
ARG WINE_TAG
ARG DEBIAN_FRONTEND=noninteractive

RUN apt-get update && apt-get install -y --no-install-recommends \
        wget ca-certificates gnupg \
    && rm -rf /var/lib/apt/lists/*

# WineHQ packages per Ubuntu release (noble, jammy), named <version>~<release>-1.
RUN . /etc/os-release \
    && mkdir -p /etc/apt/keyrings \
    && wget -O - https://dl.winehq.org/wine-builds/winehq.key \
       | gpg --dearmor -o /etc/apt/keyrings/winehq-archive.key \
    && dpkg --add-architecture i386 \
    && wget -NP /etc/apt/sources.list.d/ \
       "https://dl.winehq.org/wine-builds/ubuntu/dists/${VERSION_CODENAME}/winehq-${VERSION_CODENAME}.sources"

# Every Wine package pinned, or apt pairs winehq-staging with a newer wine-staging.
RUN . /etc/os-release \
    && v="${WINE_VERSION}~${VERSION_CODENAME}-1" \
    && apt-get update && apt-get install -y --install-recommends \
        "winehq-staging=$v" "wine-staging=$v" "wine-staging-amd64=$v" "wine-staging-i386:i386=$v" \
    && rm -rf /var/lib/apt/lists/*

RUN apt-get update && apt-get install -y --no-install-recommends \
        libusb-1.0-0 usbutils procps python3 binutils \
        x11-utils x11-xserver-utils xdotool xauth \
        cmake ninja-build git ca-certificates\
    && rm -rf /var/lib/apt/lists/*

## PATCH THE WINE FILES

COPY --from=wineusb /out/pe/   /opt/wine-staging/lib/wine/x86_64-windows/
COPY --from=wineusb /out/unix/ /opt/wine-staging/lib/wine/x86_64-unix/

ENV PATH="/opt/wine-staging/bin:${PATH}" \
    WINEPREFIX=/root/.wine \
    WINEARCH=win64 \
    WINEDLLOVERRIDES="mscoree,mshtml=" \
    WINEDEBUG=-all \
    WINEUSB_VIDS=3181

# Fail the build loudly if the source and the package are not the same release.
RUN set -eu; \
    got="$(wine --version)"; \
    want="wine-${WINE_TAG#wine-}"; \
    case "$got" in \
      "$want"*) echo "wine $got matches ${WINE_TAG}" ;; \
      *) echo "ERROR: built ${WINE_TAG} but package is '$got'" >&2; exit 1 ;; \
    esac


# ---------------------------------------------------------------------------
# Wire up MSVC.
# ---------------------------------------------------------------------------
COPY --from=msvc /opt/msvc-wine /opt/msvc-wine
COPY --from=msvc /opt/msvc      /opt/msvc

#
RUN WINEPREFIX=/root/.wine-msvc WINEDEBUG=-all /opt/msvc-wine/install.sh /opt/msvc \
 && test -x /opt/msvc/bin/x64/cl \
 && test -x /opt/msvc/bin/msvctricks.exe \
 && rm -rf /root/.wine-msvc \
 && echo "msvc ready: $(du -sh /opt/msvc | cut -f1)"

RUN --mount=type=bind,source=sdk/haptx-prefix.tar.gz,target=/tmp/prefix.tar.gz \
    tar -C /root -xzf /tmp/prefix.tar.gz \
 && test -f "/root/.wine/drive_c/Program Files/HaptX/SDK/Tools/HaptxDashboard/HaptxDashboard.exe" \
 && test -f "/root/.wine/drive_c/ProgramData/HaptX/SDK/username.txt" \
 && echo "prefix unpacked, $(du -sh /root/.wine | cut -f1), user $(cat '/root/.wine/drive_c/ProgramData/HaptX/SDK/username.txt')"

# ---------------------------------------------------------------------------
# ROS 2 (ROS_DISTRO), for haptx_bridge (ros2/, built at start by start.sh --ros).
# Last, so adding it does not rebuild Wine, MSVC or the SDK prefix.
# ---------------------------------------------------------------------------
RUN . /etc/os-release \
 && apt-get update && apt-get install -y --no-install-recommends curl \
 && ROS_APT_SOURCE_VERSION="$(curl -s https://api.github.com/repos/ros-infrastructure/ros-apt-source/releases/latest \
        | grep -F '"tag_name"' | awk -F'"' '{print $4}')" \
 && test -n "$ROS_APT_SOURCE_VERSION" \
 && curl -fsSL -o /tmp/ros2-apt-source.deb \
        "https://github.com/ros-infrastructure/ros-apt-source/releases/download/${ROS_APT_SOURCE_VERSION}/ros2-apt-source_${ROS_APT_SOURCE_VERSION}.${VERSION_CODENAME}_all.deb" \
 && apt-get install -y /tmp/ros2-apt-source.deb \
 && rm /tmp/ros2-apt-source.deb \
 && apt-get update && apt-get install -y --no-install-recommends \
        "ros-${ROS_DISTRO}-ros-base" python3-colcon-common-extensions build-essential python3-dev \
 && rm -rf /var/lib/apt/lists/* \
 && test -f "/opt/ros/${ROS_DISTRO}/setup.bash" \
 && echo "ROS 2 ${ROS_DISTRO} ready on Ubuntu ${VERSION_ID}"

ENV ROS_DISTRO=${ROS_DISTRO}

CMD ["sleep", "infinity"]
