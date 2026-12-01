
### Common actions on HaptX deplayment

kill_session() {
    ## Function to kill HaptX and wine session to fresh start
    pkill -TERM -f HaptxDashboard.exe 2>/dev/null
    sleep 1

    wineserver -k 2>/dev/null
    sleep 1

    pkill -9 -f HaptxDashboard.exe 2>/dev/null
    for p in wineserver winedevice.exe services.exe explorer.exe plugplay.exe \
            rpcss.exe svchost.exe winedbg.exe start.exe cmd.exe ping.exe; do
        pkill -9 -f "$p" 2>/dev/null
    done
    sleep 2

    if ps -eo pid,comm | grep -iE "haptx|wine|CppStarter" | grep -v grep; then
        echo "^^ still alive"
    else
        echo "(none)"
    fi


}

bindevices() {
    ## Function to bind USB devices
    export WINEPREFIX="${WINEPREFIX:-/root/.wine}"
    SETTLE="${HAPTX_USB_SETTLE:-18}"

    log() { echo "[haptx] $*"; }

    if [ ! -d "$WINEPREFIX" ]; then
        log "no Wine prefix at $WINEPREFIX"
        exit 1
    fi

    if ! grep -qls '^3181$' /sys/bus/usb/devices/*/idVendor 2>/dev/null; then
        log "no HaptX devices on the USB bus -- nothing to bind"
        exit 0
    fi

    # wineusb.sys enumerates asynchronously; the devnodes do not exist immediately.
    log "letting Wine enumerate USB (${SETTLE}s)..."
    ( wine cmd /c "ping -n 300 127.0.0.1" >/dev/null 2>&1 & )
    sleep "$SETTLE"

    kill_session >/dev/null 2>&1

    log "binding HaptX devices:"
    python3 /usr/local/bin/scripts/bind-haptx-devices.py "$WINEPREFIX/system.reg"

}

### ROS 2: haptx_bridge, built from ros2/ (mounted at $ROS_WS/src)

ROS_WS=/ros2_ws
BRIDGE_PID=""

source_ros() {
    ## ROS setup files read unset variables, so not under set -u
    set +u
    source "$1"
    set -u
}

build_ros() {
    ## Builds haptx_msgs and haptx_bridge, then sources them
    if [ -z "${ROS_DISTRO:-}" ] || [ ! -f "/opt/ros/$ROS_DISTRO/setup.bash" ]; then
        echo "[haptx] ROS 2 is not in this image -- rebuild it: docker compose build"
        return 1
    fi
    echo "[haptx] ROS 2 $ROS_DISTRO"
    source_ros "/opt/ros/$ROS_DISTRO/setup.bash"
    if ! ( cd "$ROS_WS" && colcon build --packages-select haptx_msgs haptx_bridge \
               > /tmp/haptx-ros-build.log 2>&1 ); then
        echo "[haptx] ROS build FAILED -- last lines of /tmp/haptx-ros-build.log:"
        tail -20 /tmp/haptx-ros-build.log
        return 1
    fi
    source_ros "$ROS_WS/install/setup.bash"
}

start_bridge() {
    ## Starts haptx_bridge in the background with its YAML, plus extra ROS
    ## arguments ($1, e.g. "-p hands:=right"). Its log: /tmp/haptx-bridge.log
    ##
    ## It runs as the host user (HOST_UID, default 1000), not as root: ROS 2
    ## (Fast DDS) talks to nodes on the same PC through shared memory, and a
    ## root process and a user process cannot open each other's segments --
    ## the topics would show up on the host but carry no data.
    local params="$ROS_WS/src/haptx_bridge/config/haptx_bridge.yaml"
    local uid="${HOST_UID:-1000}" gid="${HOST_GID:-${HOST_UID:-1000}}"
    local as_user=()
    if [ "$uid" != "0" ]; then
        as_user=(setpriv --reuid="$uid" --regid="$gid" --clear-groups
                 env HOME=/tmp ROS_LOG_DIR=/tmp/ros_log)
    fi
    # shellcheck disable=SC2086  # $1 holds several arguments
    "${as_user[@]}" "$ROS_WS/install/haptx_bridge/lib/haptx_bridge/haptx_bridge" \
        --ros-args --params-file "$params" ${1:-} > /tmp/haptx-bridge.log 2>&1 &
    BRIDGE_PID=$!
    sleep 2
    if ! kill -0 "$BRIDGE_PID" 2>/dev/null; then
        echo "[haptx] haptx_bridge did not start:"
        cat /tmp/haptx-bridge.log
        BRIDGE_PID=""
        return 1
    fi
    echo "[haptx] haptx_bridge running (ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-0}), log: /tmp/haptx-bridge.log"
    grep -m1 "gloves:" /tmp/haptx-bridge.log
}

stop_bridge() {
    ## Stops haptx_bridge; on its way out it releases the gloves (zero forces)
    if [ -n "$BRIDGE_PID" ] && kill -0 "$BRIDGE_PID" 2>/dev/null; then
        kill -TERM "$BRIDGE_PID"
        wait "$BRIDGE_PID" 2>/dev/null
        echo "[haptx] haptx_bridge stopped"
    fi
    BRIDGE_PID=""
}


