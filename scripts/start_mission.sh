#!/bin/bash
ARDU_WS=${ARDU_WS:-~/ardu_ws}
FPV_WS=${FPV_WS:-~/fpv_labs}
source /opt/ros/humble/setup.bash
source $ARDU_WS/install/setup.bash
source $FPV_WS/install/setup.bash
RUN_NAME=${1:-run}
shift
CONFIG=$(ros2 pkg prefix fpv_course)/share/fpv_course/config/params.yaml
mkdir -p ~/fpv_results
ros2 run fpv_course mission --ros-args --params-file $CONFIG -p run_name:=$RUN_NAME "$@" \
  2>&1 | tee ~/fpv_results/$RUN_NAME.log
