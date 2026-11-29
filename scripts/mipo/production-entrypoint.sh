#!/bin/bash
set -e
source /opt/ros/humble/setup.bash
source /opt/rm65_ws/install/setup.bash
source /overlay/install/local_setup.bash
exec "$@"
