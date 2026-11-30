# Terrain notes: keep exploratory slope mode separate from baseline

The previous Ackermann MATLAB Terrain3D heightmap was designed for a nonholonomic,
rear-driven car with front steering. This Omni4 repository preserves the concept of
flat / up-slope / plateau / down-slope as *optional scenarios*, but it does not
re-purpose Ackermann physics or declare that results are directly equivalent.

- MATLAB: +omni4/height.m and p.terrain = true enables a smooth terrain-gradient
  disturbance on vx/vy. This is not the full 3D four-wheel contact model.
- Gazebo: worlds/slope.world contains an approx 5-degree up/plateau/down profile.
  Command body-wrench applied by custom plugin; spherical wheel contacts have
  small friction because passive omni rollers are not physically modeled.
- The default Nav2 occupancy map is 10m x 10m flat-world map with obstacles.
  It is not a slope costmap and does NOT cover x > 5m. For slope scenarios,
  use MANUAL /cmd_vel control in Gazebo; no map-based autonomous terrain claim.
- A physical model would require individual rollers or calibrated anisotropic
  friction, matched tire normal forces, wheel suspensions, calibrated torque
  actuation and gravity/slope feedforward verified by tests.

One can demonstrate an exploratory transition using a new clean terminal:

    ros2 launch omni4_nav sim_nav.launch.py \
      world:=/ABS/PATH/omni4-xdrive-nav2-v1.0.0/ros2_ws/src/omni4_nav/worlds/slope.world

But do not send a Nav2 goal outside the static map. Use teleoperation with
correct safety supervision, e.g. ROS2 topic pub /cmd_vel geometry_msgs/msg/Twist.
