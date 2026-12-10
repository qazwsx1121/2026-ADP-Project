#!/bin/bash
# start|stop the Berlin sim stack for MPCC on ROS_DOMAIN_ID=30
cd /home/misys/forza_ws/race_stack && set +u && source /opt/ros/humble/setup.bash && source install/setup.bash && export ROS_DOMAIN_ID=30
B=/tmp/claude-1000/s/319226504929/scratchpad/mpcc
case $1 in
 start) setsid ros2 launch stack_master berlin_sim_launch.xml odom_node:=berlin_model_odom > $B/sim.log 2>&1 < /dev/null & echo $! > $B/sim.pid
   for i in $(seq 60); do timeout 3 ros2 topic list 2>/dev/null | grep -q /pf/pose/odom && break; sleep 1; done; sleep 4; echo started ;;
 stop) kill -INT -- -$(cat $B/sim.pid) 2>/dev/null; sleep 5; kill -9 -- -$(cat $B/sim.pid) 2>/dev/null; rm -f $B/sim.pid ;;
esac
