# source this in every laptop terminal for MentorPi work:  source ~/mentor_pi_smc/env.sh
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=91
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
unset ROS_LOCALHOST_ONLY CYCLONEDDS_URI
[ -f ~/mentor_pi_smc/ros2_ws/install/setup.bash ] && source ~/mentor_pi_smc/ros2_ws/install/setup.bash
alias robot='ssh pi@192.168.149.1'
echo "MentorPi env: domain=91 rmw=fastrtps"
