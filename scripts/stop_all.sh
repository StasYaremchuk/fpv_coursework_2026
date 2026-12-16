#!/bin/bash
pkill -f "ros2 run fpv_course mission"
pkill -f cartographer
pkill -f rviz2
pkill -f "gz sim"
pkill -f arducopter
pkill -f micro_ros_agent
sleep 2
ps aux | grep -E "cartographer|gz sim|arducopter|mission" | grep -v grep
