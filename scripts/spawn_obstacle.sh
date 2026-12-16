#!/bin/bash
# usage: spawn_obstacle.sh NAME X Y
ARDU_WS=${ARDU_WS:-~/ardu_ws}
FPV_WS=${FPV_WS:-~/fpv_labs}
source /opt/ros/humble/setup.bash
source $ARDU_WS/install/setup.bash
source $FPV_WS/install/setup.bash
NAME=${1:-obstacle}
X=${2:-0.0}
Y=${3:-0.0}
MODEL=$(ros2 pkg prefix fpv_course)/share/fpv_course/config/obstacle.sdf
ros2 run ros_gz_sim create --world maze --file "$MODEL" --name "$NAME" -x "$X" -y "$Y" -z 0.0
