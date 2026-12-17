# CLAUDE.md

ROS 2 Jazzy + Gazebo Harmonic (`gz sim` 8) workspace for a lunar rover: 6-wheel rocker-bogie in a lunar-conditions world. Packages in `src/`.

## Commands
```bash
colcon build --symlink-install && source install/setup.bash
ros2 launch lunar_rover_gazebo gazebo.launch.py          # world:=lunar_surface.world
python3 tools/make_lunar_terrain.py [--seed N]           # regenerate heightmap (flat pad at value 170/255 -> world pos z -3.333 for size z=5)
# drive: ros2 topic pub /diff_drive_controller/cmd_vel geometry_msgs/msg/TwistStamped "{twist: {linear: {x: 0.4}}}"
```

## Architecture
- `lunar_rover_description`: `urdf/lunar_rover.urdf.xacro` (base_footprint root, gold chassis, solar panel on posts, sensor mast with lidar + RGB-D + IMU, rocker/bogie per side, 6 grousered wheels r=0.12, 5-DOF arm + 2-finger gripper (front right, stowed shoulder -1.2 / elbow 2.2), sample bin with hinged lid (rear), ros2_control). `launch/display.launch.py` = RViz + joint sliders (needs ros-jazzy-joint-state-publisher-gui, else falls back to non-GUI publisher).
- `lunar_rover_gazebo`: `worlds/lunar_surface.world` (gravity -1.62, black sky, ambient 0.03, hard sun at ~15 deg, heightmap terrain 60x60x5 m), `config/controllers.yaml` (diff_drive over 3 wheels/side, `use_stamped_vel`; JointTrajectoryControllers `arm_controller`, `gripper_controller` (left_finger_joint, right mimics), `lid_controller`), `launch/gazebo.launch.py`.

- `lunar_rover_control` (ament_python): `tip_guard` node, started by gazebo.launch.py (`tip_guard:=false` to skip). **All drive commands (teleop, Nav2, exploration) go to `/cmd_vel` (TwistStamped); tip_guard forwards to `/diff_drive_controller/cmd_vel`.** Uses only the IMU: tilt < 15 deg passes, 15-25 deg scales speed down (min 0.3), >= 25 deg stops (slow reverse only), resumes below 20 deg; stops if commands stop for 0.5 s. No teleport/reset: the earlier sim-only `self_righting` node was removed on purpose (rover should behave like a real one).

## Gotchas
- Differential: the right rocker joint `mimic`s the left one (multiplier -1). Without it the body pitches freely to the joint limit (34 deg). Rocker/bogie joints are state-only in ros2_control so they appear in TF.
- controllers.yaml must stay outside the description package (controller_manager drops args containing "robot_description").
- `robot_description` param needs `ParameterValue(..., value_type=str)` in launch.
- Don't use `pkill -f` from a Bash call whose command line contains the pattern: it kills its own shell. Use `pkill -x` / short names. Stale gz processes cause "cannot configure controller from active".
- Lunar gravity check: /imu linear_acceleration.z at rest ~1.62.
- Terrain textures are generated PNGs in `media/terrain/` (stock Gazebo textures are not available offline).
- A position-controlled joint resting exactly on its limit (lid at upper=0) would not move in gz; keep the rest pose strictly inside the limits (lid upper=0.05).
- Test arm: `ros2 topic pub --once /arm_controller/joint_trajectory trajectory_msgs/msg/JointTrajectory ...` (read `/arm_controller/controller_state` feedback; `/joint_states` first message can be stale).
- **Heightmap offset quirk (gz sim 8):** the collision heightmap follows the MODEL pose (its `<pos>` is ignored), the visual heightmap follows its own `<pos>` (model pose ignored). The world therefore has model pose z = -3.275 AND visual `<pos>` z = -3.275 (pad height); `tools/make_lunar_terrain.py` patches both. Getting this wrong makes the rover float or sink relative to the visible ground. Pose topics (`/world/lunar_surface/dynamic_pose/info`) give link poses relative to the model; use `pose/info` for world poses. The model entry can be mis-parsed with a loose regex (e-notation).
- A 1 mm/s upward drift of the model z means it is embedded in the collision surface, not at rest.
- No `<sky>` element in the world (it adds a blue Earth-like sky); sun elevation ~27 deg, intensity 2, ambient 0.08. Right gripper finger is commanded separately (gz mimic constraints only work for the revolute rocker, not prismatic fingers).
- To inspect visually without GUI: spawn a camera model with `gz service /world/lunar_surface/create`, bridge `/<name>/image`, save with PIL (scripts were in the session scratchpad).
- Real-rover limits live in controllers.yaml: 0.2 m/s, 0.25 rad/s, accel 0.05 m/s^2 (VIPER-class). The `has_velocity_limits` / `has_acceleration_limits` flags MUST be true or the limits are silently ignored (they were, before).
- Teleop defaults to 0.1 m/s / 0.2 rad/s and publishes to /cmd_vel.
