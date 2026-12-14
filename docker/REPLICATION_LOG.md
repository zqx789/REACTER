---
venue: RAL
year: 2025
repo: zqx789__REACTER
url: https://github.com/zqx789/REACTER
commit: b735715
paper: "REACTER: Perception-Informed Adaptive Tracker in Cluttered Environments"
languages: C++, Python (catkin workspace)
ros: ROS 1 Noetic
upstream_docker: none
replication_files: Dockerfile, .dockerignore, docker/local_sensing_cpu/ (CMakeLists.txt, depth_render.cuh, depth_render.cpp), docker/demo/reacter_headless.launch, docker/demo/run_demo.py
base_image: ros:noetic-perception-focal
gpu_required: "no"
data: synthetic (mockamap forest, seed 1500; bundled target_waypts.yaml)
demo: headless reacter.launch closed-loop simulation; target drone flies the bundled 28 waypoints (96.6 s min-jerk trajectory) and the REACTER tracker chases it through the mockamap obstacles; run scored for tracking distance, line of sight, FOV and clearance
run_command: docker build --progress=plain -t osrr/zqx789__reacter:demo . && docker run --rm --cpus=3 -e NVIDIA_VISIBLE_DEVICES=void osrr/zqx789__reacter:demo
result: partial
result_detail: "README simulation runs end to end on CPU: tracker follows the 96.6 s target trajectory (100 m flown), mean/max distance 2.97/4.27 m, target never lost (>8 m), line of sight 100%, target in camera FOV 99%, min obstacle clearance 0.46 m, 0 collisions, 4973 replans 'Replan Success', 0 failed; second run PASS too (3.01/4.27 m, clearance 0.28 m); [demo] RESULT: PASS"
fixes: local_sensing depth renderer is CUDA sm_86 only -> CPU port with same DepthRender API swapped in at image build; missing (untracked empty) include/ dirs of traj_server and waypoint_recorder created; OMPL from ros-noetic-ompl instead of vendored prebuilt libs in src/cmake; RViz/rqt_plot dropped (headless launch); Ctrl+F keyboard step replaced by publishing the waypoint Path directly
image_size: 5.2 GB
build_minutes: 5
work_minutes: 50
date: "2026-12-14"
---

## Summary

REACTER is a ROS 1 Noetic quadrotor tracking planner (target prediction, occlusion-aware viewpoint search over
obstacle clusters, MINCO/L-BFGS trajectory optimisation). The repository has no Docker files; I added a
Noetic image that builds the whole catkin workspace (19 packages) with `catkin_make -j3` and a headless
demo that runs the authors' `reacter.launch` simulation (minus RViz/rqt_plot) with the bundled target
waypoints and scores the closed-loop tracking. Both runs: `[demo] RESULT: PASS`. CPU only (GPU containers
were not available on the host at the time; none is needed: the only CUDA code, the simulated depth camera,
was ported to C++). All containers ran with `--cpus=3`, builds with `-j3`, `-e NVIDIA_VISIBLE_DEVICES=void`.

## Repository

- `src/track_manager` (main node, `reacter.launch`, `track_manager.yaml`), `target_prediction`, `path_planning`,
  `odi_construct`, `traj_optimize`, `plan_env` (SDF map from FUEL), `uav_utils` (MINCO, FIRI, L-BFGS),
  `target_planner` + `waypoint_recorder` (target drone trajectory from waypoints), `mockamap`,
  `map_generator`, `gcopter`, `uav_simulator/*` (so3 quadrotor + controller, traj_server, CUDA
  `local_sensing`, odom_vis, quadrotor_msgs, decomp_ros).
- `src/cmake/` vendors 120 MB of prebuilt MoveIt/OMPL 1.6 binaries and headers (not needed; excluded via
  `.dockerignore`). `src/CMakeLists.txt` is an absolute symlink to the Noetic toplevel.cmake.
- No tests, no benchmark scripts; the baselines (Fast-Tracker, Elastic-Tracker, Auto-Filmer) are not included.

## Steps

1. Read README / launch files. The README demo is `roslaunch track_manager reacter.launch` +
   `roslaunch waypoint_recorder waypoint_recorder.launch` followed by Ctrl+F in the recorder's terminal.
   `waypoint_recorder` reads the key from stdin and then publishes the collected waypoints as
   `nav_msgs/Path` on `/target/manual_input_waypoints`.
2. `uav_simulator/local_sensing` does `find_package(CUDA REQUIRED)` with `-gencode arch=compute_86`. Wrote
   `docker/local_sensing_cpu/` (CMakeLists without CUDA, `depth_render.cuh` / `depth_render.cpp`: same
   transform/project/square-splat/z-min as the kernels), copied over the package in the image only. Note:
   in this configuration the planner builds its map from the global cloud (`/manual_global_cloud`), the
   depth images are only for visualisation, so the port does not influence the planning results.
3. Build 1 failed at configure: `catkin_package() include dir 'include' does not exist relative to
   '/ws/src/uav_simulator/traj_server'` (empty dirs are not tracked by git; same for `waypoint_recorder`).
   Fixed with `mkdir -p` in the Dockerfile. Build 2: all packages built in ~4 min (`[100%] Built target
   track_manager_node`). OMPL from `ros-noetic-ompl`, rviz installed because `decomp_ros_utils` is an RViz plugin.
4. `docker/demo/reacter_headless.launch` = `reacter.launch` without rviz and the two rqt_plot nodes.
   `docker/demo/run_demo.py`: starts it, publishes `target_waypts.yaml` as the Path (what Ctrl+F does),
   samples `/odom` and `/target/odom` at 10 Hz until the target trajectory ends (+5 s), then scores against
   the mockamap cloud (0.15 m voxels): tracking distance, line-of-sight occlusion, target inside the camera
   FOV (79 x 63 deg from fx=387, 640x480), min clearance. PASS = whole trajectory tracked, tracker moved > 10 m,
   distance never > 8 m, clearance never < 0.1 m.
5. Run 1 (output mounted) and run 2 (default, tempdir, non-root user): both PASS.

## Result

```
[demo] simulator up after 0.2 s: odom=True target_odom=True obstacle_points=17159
[demo] 28 waypoints -> target trajectory of 27 pieces, 96.6 s
[demo] t= 10.0s tracker=(  5.07, -6.37, 0.76) dist=2.75 m tracker_trajs=304
...
[demo] t=100.1s tracker=( -9.10, -4.87, 2.79) dist=3.29 m tracker_trajs=5449
[demo] duration_s: 101.532
[demo] tracker_path_m: 100.244
[demo] target_path_m: 78.758
[demo] dist_mean_m: 2.974
[demo] dist_max_m: 4.269
[demo] dist_min_m: 1.465
[demo] lost_samples: 0
[demo] los_visible_ratio: 1.000
[demo] in_fov_ratio: 0.990
[demo] min_clearance_m: 0.455
[demo] collision_samples: 0
[demo] log_replan_success: 4973
[demo] log_replan_failed: 0
[demo] RESULT: PASS
```

Run 2: dist mean/max 3.01/4.27 m, LOS 100%, FOV 99%, min clearance 0.28 m, PASS. From the log: front-end path
search mean 2.4 ms (5167 calls), optimisation time mean 45 ms (93 throttled prints) on 3 CPU cores; 23
transient "No valid path found" messages in the first seconds.

## How to reproduce

```bash
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/zqx789__REACTER.git
cd zqx789__REACTER
docker build --progress=plain -t osrr/zqx789__reacter:demo .
docker run --rm --cpus=3 -e NVIDIA_VISIBLE_DEVICES=void osrr/zqx789__reacter:demo
# keep outputs (metrics.json, traj.csv, roslaunch.log):
docker run --rm -e DEMO_OUT=/out -v <outdir>:/out osrr/zqx789__reacter:demo
```

## Limitations / notes

- Only the README simulation scenario (one map seed, one waypoint set) was run. The paper's benchmark
  (tracking success rate over many trials, > 25% better than Fast-Tracker / Elastic-Tracker / Auto-Filmer)
  cannot be reproduced: baselines and trial scripts are not in the repo. Timing table (TABLE I) not compared.
- The success criteria (lost > 8 m, clearance < 0.1 m) are mine, not the paper's.
- The CUDA depth renderer was replaced by a CPU port (visualisation-only in this setup); the original CUDA
  path was not exercised.
- The target position is known to the tracker (as stated in the README); there is no detection.
- The Ctrl+F interaction of `waypoint_recorder` is bypassed by publishing the same Path message.
- Real-world experiments (REAL400 drone, VINS-Fusion) not replicable.

## Reviewer note (main session, 2026-12-14)
Downgraded success → partial: the README simulation runs end to end on CPU and tracks the target without loss or collision, but only one map seed and one waypoint set were run, and the pass criteria (8 m lost, 0.1 m collision) are the agent's own. The paper's headline comparison (over 25 % higher tracking success than Fast-Tracker, Elastic-Tracker and Auto-Filmer) cannot be checked, because the baselines and trial scripts are not in the repo, and its timing table was not compared. The CUDA depth renderer was replaced by a CPU port; in this setup the planner maps from the global cloud, so that port only affects visualisation.
