# slam_doctor

**Use it when** your robot's map looks wrong, stops growing, or the robot seems to lose track of where it is. SLAM is the software that builds the map while working out the robot's position (slam_toolbox, Cartographer, RTAB-Map, ORB-SLAM3 and others).

**What it does:** watches the running system and warns when the map stops updating or is wiped, tracking is lost, the position jumps or drifts, sensor data stops, or the camera sees too little detail. It sends no commands to the robot.

**What you get back:** findings with a code and, with `--hints`, a next step. Real output from a slam_toolbox maze run (a 0.51 m position correction) and an ORB-SLAM3 cafe run:

```
WARN  [BIG_JUMP] map jumped 0.51m / 0.0deg 7s ago
      -> large map correction: expect plan and costmap jumps; clear costmaps after it (costmap_ghost_clear)

WARN  [FEATURE_POOR] 5 consecutive frames: 74 keypoints, sharpness 52, mean 145
      -> few corners in view (blank wall/floor): a feature-based SLAM will lose tracking here
```

**First command,** with your robot or sim running SLAM (more in [Install](#install)):

```bash
source /opt/ros/humble/setup.bash               # use your distro
/usr/bin/python3 -m venv --system-site-packages ~/doctor-venv && source ~/doctor-venv/bin/activate   # the Python your ROS uses
pip install slam-doctor
slam_doctor --once 30 --hints                   # watch for 30 s, then one report; add --image /camera/image_raw for camera checks
```

Companion to [nav2_doctor](https://github.com/darshmenon/nav2_doctor) (why isn't my robot moving?). Built from the [rosnav](https://github.com/darshmenon/rosnav) project's mapping bugs.

![slam_doctor on an ORB-SLAM3 run in Gazebo](docs/demo.gif)

Part of [ros2-doctor-tools](https://github.com/darshmenon/ros2-doctor-tools), an index of my ROS 2 diagnosis, fault injection and evaluation tools.

## Install

Needs a sourced ROS 2 environment (CI builds it on Humble, Jazzy and Lyrical). With pip:

```bash
# ROS 2 sourced; if you use a venv, create it with --system-site-packages
pip install slam-doctor      # latest main instead: pip install git+https://github.com/darshmenon/slam_doctor
slam_doctor --help
```

A pip install puts the `slam_doctor` command on your PATH; run it directly. The `ros2 run` form needs the colcon build.

Or with colcon:

```bash
cd ~/ros2_ws/src && git clone https://github.com/darshmenon/slam_doctor.git
cd .. && colcon build --packages-select slam_doctor && source install/setup.bash
```

## Quick start

```bash
ros2 run slam_doctor slam_doctor                                   # live report every 2 s
ros2 run slam_doctor slam_doctor --image /camera/image_raw --hints # + camera quality, next steps
ros2 run slam_doctor slam_doctor --once 30 --json                  # CI: exit 1 on ERROR
ros2 run slam_doctor slam_doctor --events loops.jsonl              # loop-closure timeline
```

## Checks

| Code | Level | Meaning |
|---|---|---|
| `TRACKING_LOST` | ERROR | `map->odom` silent for 5 s |
| `MAP_RESET` | ERROR | `/map` lost more than half its free cells (at least 500) in one update; shown for 60 s |
| `ODOM_STALE` / `SCAN_STALE` | ERROR | odometry or laser scans, once seen, silent for 5 s |
| `IMAGE_NONE` | WARN | `--image` given but no frame in 5 s |
| `IMAGE_STALE` | ERROR | camera frames stopped for 5 s |
| `TRACKING_FLAP` | WARN | tracker stopped and resumed 3+ times in 30 s |
| `MAP_STALL` | ERROR | no new free cells for 20 s while the robot moved 1 m |
| `JUMP_STORM` / `BIG_JUMP` | WARN | 4+ map corrections in 60 s / a correction of 0.5 m or more |
| `SMOOTH_CORRECTION` | INFO | small `map->odom` steps add up to more than 0.10 m per metre travelled |
| `DRIFT_HIGH` | WARN | more than 0.10 m of map correction per metre travelled |
| `FEATURE_POOR`, `BLURRED`, `DARK`, `OVEREXPOSED` | WARN | camera frames a feature-based SLAM will struggle with (`--image`) |
| `NO_MAP_ODOM`, `MAP_NONE` | WARN | no `map->odom` or no `/map` seen |

A correction is a `map->odom` step over 0.10 m or 2 degrees, which is what a loop closure or scan-match jump looks like to the rest of the stack. `--events` writes each one with its time, distance and angle. `--diagnostics` also publishes `/diagnostics`, and the report carries a 0-100 health score.

## Per-robot baselines

A 20 Hz `map->odom` is normal for one SLAM setup and a struggling tracker on another. Record normal once, then get warned on drift:

```bash
slam_doctor --learn 60 --baseline-file my_robot.json      # on a healthy run: writes the normal map->odom and odom rates
slam_doctor --baseline --baseline-file my_robot.json      # later: RATE_DROP / RATE_SPIKE below half or above double normal
```

The rate is the median messages per second: plain statistics, no model. A tracker that goes silent is still `TRACKING_LOST`, not a rate finding. Sparse streams such as `/map` (a few updates a minute) are not baselined.

## Calibrate the camera checks

```bash
slam_doctor --calibrate frames/     # .png/.jpg frames from a healthy run; needs OpenCV, no ROS
```

It prints keypoint, sharpness and brightness statistics for your frames and suggests `KEYPOINTS_MIN` and `SHARPNESS_MIN`. It only prints them: there is no option to set them, so change the constants in `slam_doctor/features.py`.

## How it works

Only topics: `/tf` (`map->odom`), `/odom`, `/map` and optionally a camera. No SLAM-specific plugin, so it works with any backend. Camera checks use OpenCV ORB when installed and a NumPy corner proxy otherwise, sampled at 1 Hz.

## Tested on

- 2026-12-19: the repo's unit tests, `python3 -m pytest test` in a sourced ROS 2 Humble shell: 35 passed, 1 skipped. It only reads live topics, so there was no saved log or bag to run it on; it has not been run on a recorded run.

## Limits

- Loop closures are inferred from `map->odom` steps, so a SLAM that publishes corrections smoothly will show smaller steps. `SMOOTH_CORRECTION` (INFO) adds up those small steps and says when they exceed 0.10 m per metre travelled; sensor jitter in `map->odom` also adds up, so read it as a hint, not proof.
- Camera thresholds were calibrated on 20 Gazebo cafe frames (ORB at `fastThreshold=7`, ORB-SLAM3's own minimum: 681-1000 keypoints everywhere; default FAST gave as few as 8). Real cameras differ, so check your own frames; the first draft used default FAST and flagged a healthy ORB-SLAM3 run in 44 of 47 reports.
- One robot per run; use `--ns` once per robot.

## Roadmap

- live terminal view, live multi-robot discovery (offline bags already work: `slam_doctor --bag DIR [--json]`, and `--bag DIR --all-ns` finds every robot namespace in the bag and reports each; tested on synthetic records only)
- score a rosbag offline

Apache-2.0

## What covers what

| Tool | When | What it checks |
|---|---|---|
| slam_doctor | live, while the robot runs | map updates, lost tracking, jumps, silent sensors, camera texture |
| [vslam_preflight](https://github.com/darshmenon/vslam_preflight) | before a visual SLAM run | settings yaml against camera_info, depth units, tracking-loss lines in a log |
| [slam_score](https://github.com/darshmenon/slam_score) | after the run | final map against true walls |
| [evo](https://github.com/MichaelGrupp/evo) | after the run | trajectory error (ATE, RPE) |

## Works well with

| Repo | How |
|---|---|
| [slam_score](https://github.com/darshmenon/slam_score) | score the finished map |
| [lidar_imu_check](https://github.com/darshmenon/lidar_imu_check) | check inputs before running |
| [vslam_preflight](https://github.com/darshmenon/vslam_preflight) | visual SLAM preflight |
| [run_hygiene](https://github.com/darshmenon/run_hygiene) | run pass rules |
| [rosnav](https://github.com/darshmenon/rosnav) | SLAM stack |
| [lio-vio-fusion-tools](https://github.com/darshmenon/lio-vio-fusion-tools) | uses or checks this repo |
| [ros2_doctor_mcp](https://github.com/darshmenon/ros2_doctor_mcp) | uses or checks this repo |

More robotics tools and stacks: [github.com/darshmenon](https://github.com/darshmenon?tab=repositories). If this helps you, a star on the repos you use is appreciated.
