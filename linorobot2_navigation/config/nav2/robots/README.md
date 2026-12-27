# Robot-specific Nav2 parameters

Put a file named `<LINOROBOT2_BASE>.yaml` in this folder (for example
`mowberry.yaml`) and `navigation.launch.py` and `slam.launch.py` merge it
last, on top of `../common.yaml` and `../distro/<release>.yaml`. To use a
file somewhere else, pass `nav2_robot_params:=/path/to/file.yaml`.

Only list the parameters you change. For example:

```yaml
local_costmap:
  local_costmap:
    ros__parameters:
      robot_radius: 0.09

global_costmap:
  global_costmap:
    ros__parameters:
      robot_radius: 0.09

controller_server:
  ros__parameters:
    general_goal_checker:
      xy_goal_tolerance: 0.1
      yaw_goal_tolerance: 0.1
```

Avoid setting parameters under `controller_server.FollowPath`. That block is
laid out differently on each ROS 2 release, so a value set there may need a
different path on another release. Limit speed with `velocity_smoother`
instead.

See docs/navigation.md.
