#!/bin/bash
# HaptX docker main script
# Capabilities
# - Compile project
# - Run dashboard
# - Run Project codes
# - Run the ROS 2 bridge (haptx_bridge) next to them
#
# Usage: start.sh [--compile] [--dashboard] [--no-bind] [--run "Program to run"] [--run-config '--params']
#                 [--ros] [--ros-config '-p name:=value'] [--kill] [--help]
#
# If you want to run this with docker compose send the START_ARGS variable with the args.
#
# Example:
# START_ARGS="--compile --dashboard --ros --run ik_stream_feedback --run-config '-c /workspace/config/ik_stream_feedback.yaml'" docker compose run --rm haptx
#

set -u
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
source "$SCRIPT_DIR/lib.sh"

COMPILE=0
RUN_CODE=""
BIND=0
KILLSESSION=0
DASHBOARD=0
SLEEP=0
CODE_CONFIG=""
ROS=0
ROS_CONFIG=""

while [ $# -gt 0 ]; do
    case "$1" in
        --compile)    COMPILE=1; shift;;
        --dashboard)  DASHBOARD=1; shift;;
        --no-bind)    BIND=1; shift;;
        --run)        RUN_CODE="$2"; shift 2;;
        --run-config) CODE_CONFIG="$2"; shift 2;;
        --ros)        ROS=1; shift;;
        --ros-config) ROS_CONFIG="$2"; shift 2;;
        --kill)       KILLSESSION=1; shift;;
        -h|--help)    sed -n '2,16p' "$0"; exit 0 ;;
        *) echo "unknown argument: $1" >&2; exit 2 ;;
    esac
done

if [ "$KILLSESSION" = "1" ]; then

    kill_session >/dev/null 2>&1
    echo "Session killed successfully"
    exit 0
fi

if [ "$COMPILE" = "1" ]; then
   echo "Compiling code"
   if /workspace/compile_proj.sh; then
     echo "Compiled success"
   else
     echo "Compile FAILED"
     exit 1
   fi

fi

if [ "$DASHBOARD" = "1" ]; then
  if [ "$BIND" = "0" ]; then 
      bindevices
      BIND=1
  fi

  echo "Starting dashboard"
  $SCRIPT_DIR/start-dashboard.sh

  if [ "$RUN_CODE" = "" ]; then
      SLEEP=1
  fi

elif [ "$COMPILE" != "1" ]; then
  SLEEP=1

fi

if [ "$ROS" = "1" ]; then
  echo "Building the ROS 2 bridge"
  build_ros || exit 1
  # hands and ports from the glove program's settings, so both sides agree
  BRIDGE_ARGS="$(python3 "$SCRIPT_DIR/bridge_params.py" "$CODE_CONFIG")" || exit 1
  start_bridge "$BRIDGE_ARGS $ROS_CONFIG" || exit 1
  trap stop_bridge EXIT        # however the script ends, the bridge stops with it
  if [ "$RUN_CODE" = "" ]; then
      SLEEP=1
  fi
fi

if [ "$RUN_CODE" != "" ]; then
  if [ "$BIND" = "0" ]; then
      bindevices
      BIND=1
  fi
  if [ ! -d "/workspace/build-win/" ]; then
    echo "No compilation folder please run --compile first"
    exit 1
  fi
  if [ ! -f "/workspace/build-win/$RUN_CODE.exe" ]; then
    echo "No file found to run, please check program name"
    exit 1
  fi 
  echo "Running code $RUN_CODE"
  wine /workspace/build-win/$RUN_CODE.exe $CODE_CONFIG
  echo "Code finished"
  exit 0
fi


if [ "$SLEEP" = "1" ]; then
  if [ "$DASHBOARD" != "1" ] && [ "$ROS" != "1" ]; then
    echo "No arguments passed keeping docker session, if you want to see options please send -h"
  fi
  echo "Press Ctrl + C to stop the container"
  sleep infinity
  
fi
