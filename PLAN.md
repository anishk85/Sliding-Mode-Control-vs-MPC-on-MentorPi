# MentorPi SMC plan

## Architecture
Laptop (Humble, dev + monitor)  <--WiFi DDS, same ROS_DOMAIN_ID-->  MentorPi (Pi5, Hiwonder Humble stack in Docker)
- Robot side: Hiwonder driver -> STM32 board -> wheel PID. Publishes /odom (wheel enc + IMU), takes cmd_vel.
- Our node `smc_controller`: /odom -> SMC -> cmd_vel. Runs on laptop first (easy debug), move to Pi later (no WiFi latency).

## Phases
0. Bring-up: robot on WiFi, match ROS_DOMAIN_ID, `tools/check_robot.sh`. Confirm odom + cmd_vel topic names, chassis type (mecanum vs Ackermann).
1. Open-loop sanity: teleop, measure odom accuracy (drive 1 m, measure tape vs odom). Stop Hiwonder app nodes that also publish cmd_vel.
2. Kinematic SMC (this package): hold -> line -> circle -> figure8. Tune lam/k/eta/phi. Record bags.
3. Compare vs PID baseline; inject disturbance (payload, carpet, push) to show SMC robustness.
4. Optional: wheel-level dynamic SMC (direct motor duty via ros_robot_controller), super-twisting to cut chatter, LiDAR/AMCL pose instead of pure odom.

## Run
    cd ros2_ws && colcon build --symlink-install && source install/setup.bash
    ros2 launch smc_controller smc.launch.py
    ros2 service call /smc_controller/start std_srvs/srv/Trigger
    ros2 service call /smc_controller/stop  std_srvs/srv/Trigger
    ros2 run plotjuggler plotjuggler   # /smc_controller/debug: t, pose3, p_d3, e3, s3, u3

## Tuning
- lam up -> faster error decay on surface, more aggressive.
- k must exceed disturbance bound; too big -> chatter.
- phi bigger -> smoother cmd, bigger steady error.
- Start u_max low (0.2 m/s). Robot on blocks for first run.
