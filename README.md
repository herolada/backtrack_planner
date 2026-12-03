# backtrack_planner

Records the robot's driven track (`robot_frame` in `map_frame`, default `base_link` in `FP_ENU0`)
and serves `nav2_msgs/action/ComputePathToPose` by returning that track back toward the goal.

## Planning

1. Walk the track from the newest pose back and stop at the first pose within `goal_radius` (2 m) of the goal.
2. Keep walking while the poses get closer to the goal. Stop once the distance grows again
   (by more than `local_min_hysteresis`) or the track leaves `goal_radius`.
3. Return the track from the newest pose (the current robot pose by default) to the nearest pose found.

If no track pose is within `goal_radius`, the goal is aborted with `NO_VALID_PATH`.

## Tracking

- A pose is recorded only after the robot moves at least `min_translation` (0.2 m).
- With `prune_reversals`, driving back along the robot's own track removes the poses it retraces,
  so dead ends are not kept in the track.
- A localization jump (more than `jump_distance`, and faster than `max_speed`) clears the track
  (`clear_on_jump`).

## Interfaces

| Name | Type | |
|---|---|---|
| `~/compute_path_to_pose` | `nav2_msgs/action/ComputePathToPose` | planner action |
| `~/track` | `nav_msgs/Path` | recorded track (published only when it changed and someone subscribes) |
| `~/plan` | `nav_msgs/Path` | last plan (transient local) |
| `~/clear_track` | `std_srvs/srv/Trigger` | clear the track |

Parameters are documented in `config/backtrack_planner.yaml`.

```bash
ros2 launch backtrack_planner backtrack_planner.launch.py
```
