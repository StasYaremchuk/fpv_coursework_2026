#!/bin/bash
ARDU_WS=${ARDU_WS:-~/ardu_ws}
FPV_WS=${FPV_WS:-~/fpv_labs}
source /opt/ros/humble/setup.bash
source $ARDU_WS/install/setup.bash
source $FPV_WS/install/setup.bash
cd ~
ros2 launch fpv_course sim.launch.py
