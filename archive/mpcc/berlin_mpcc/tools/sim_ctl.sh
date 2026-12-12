#!/bin/bash
# Usage: sim_ctl.sh start|stop|ensure   (Berlin sim stack on ROS_DOMAIN_ID=30, model odometry)
cd /home/misys/forza_ws/race_stack && source /opt/ros/humble/setup.bash && source install/setup.bash && export ROS_DOMAIN_ID=30
PIDF=/tmp/claude-1000/s/224132243118/scratchpad/sim.pid
LOG=/tmp/claude-1000/s/224132243118/scratchpad/sim_ctl.log
stop() { if [ -f $PIDF ]; then kill -INT -- -$(cat $PIDF) 2>/dev/null; sleep 5; kill -9 -- -$(cat $PIDF) 2>/dev/null; rm -f $PIDF; fi; }
start() {
  setsid ros2 launch stack_master berlin_sim_launch.xml odom_node:=berlin_model_odom imu_topic:=${IMU_TOPIC:-/vesc/sensors/imu/raw} > $LOG 2>&1 < /dev/null &
  echo $! > $PIDF
  for i in $(seq 60); do timeout 3 ros2 topic list 2>/dev/null | grep -q /pf/pose/odom && break; sleep 1; done
  sleep 4
}
healthy() { timeout 4 python3 - <<'P'
import rclpy, sys, time
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
rclpy.init(); n = rclpy.create_node('sim_health'); got = []
n.create_subscription(LaserScan, '/scan', lambda m: got.append(1), qos_profile_sensor_data)
end = time.time() + 3
while time.time() < end and len(got) < 5: rclpy.spin_once(n, timeout_sec=.1)
sys.exit(0 if len(got) >= 5 else 1)
P
}
case $1 in
  start) start ;;
  stop) stop ;;
  ensure) if ! healthy; then echo "sim unhealthy: restarting"; stop; pkill -f "gym_bridge|particle_filter|berlin_model_odom|frenet_odom_republisher|map_server|rviz2" ; sleep 2; start; fi ;;
esac
