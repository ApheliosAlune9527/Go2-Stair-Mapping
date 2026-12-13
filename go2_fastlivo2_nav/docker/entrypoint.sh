#!/usr/bin/env bash
set -e

source /opt/ros/humble/setup.bash
source /fast_livo_ws/install/setup.bash

export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-20}"
# The caller's CYCLONEDDS_URI, if set, is inherited unchanged by ROS nodes.
exec "$@"
