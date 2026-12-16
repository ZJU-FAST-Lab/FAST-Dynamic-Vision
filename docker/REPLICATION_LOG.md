---
venue: IROS
year: 2021
repo: ZJU-FAST-Lab__FAST-Dynamic-Vision
url: https://github.com/ZJU-FAST-Lab/FAST-Dynamic-Vision
commit: a2a77f0
paper: "FAST-Dynamic-Vision: Detection and Tracking Dynamic Objects with Event and Depth Sensing"
languages: C++, Python
ros: ROS 1 Noetic
upstream_docker: none
replication_files: Dockerfile, docker/run_demo.bash, docker/evaluate.py
base_image: osrf/ros:noetic-desktop-full
gpu_required: "no"
data: downloaded upstream dataset branch (Git LFS) 3 rosbags, ~510 MB
demo: replays the two distinct Vicon mocap bags through detector_node + bullet_estimation and the VINS bag through detector_node, records outputs and computes trajectory APE vs Vicon ball ground truth
run_command: docker build -t osrr/zju-fast-lab__fast-dynamic-vision:demo . && docker run --rm --cpus=3 -e NVIDIA_VISIBLE_DEVICES=void -v <data>/dataset:/data:ro osrr/zju-fast-lab__fast-dynamic-vision:demo
result: partial
result_detail: "all 3 bags: ball detected (23/26/16 event detections), 78/68 ceres trajectory estimates; APE vs Vicon after 7 event detections RMSE 1.28 m (demo_01) and 0.30 m (demo_03), best estimate 0.24/0.20 m, vs Table II fusion 0.201 m; final estimates drift (1.33/0.80 m)"
fixes: src/CMakeLists.txt symlink points to /opt/ros/melodic, replaced by the Noetic toplevel.cmake in the image; libopencv-contrib-dev for cv::rgbd; /avoid_start_trigger not recorded (upstream publishes PointStamped on a PoseStamped topic, bag unreadable); demo bags fetched from the dataset branch with git lfs
image_size: 4.78 GB
build_minutes: 1
work_minutes: 50
date: "2026-12-16"
---

## Summary

FAST-Dynamic-Vision builds cleanly as a ROS Noetic catkin workspace (OpenCV 4.2 with
contrib, Ceres 2.0) and runs headless on the authors' demo rosbags. The event detector
finds the thrown ball and the ceres estimator publishes ballistic trajectories. I compared
them with the Vicon track of the ball in the bags. The best estimate per throw reaches
0.20 to 0.24 m RMSE, which is the level of Table II (fusion, fast forward: 0.201 m RMSE).
The estimate after the paper's observation budget (7 event detections, about 0.2 s) is
0.30 m on demo_03 but 1.28 m on demo_01. The estimates then drift once the ball bounces,
because the estimator never resets. The bags also don't match the Table II scenarios:
in the bags the drone hovers, while in the paper it flies at 2 m/s. So the result is
`partial`.

## Repository

- `src/event-detector` (`detector_node`): ego-motion compensation, detection, depth
  segmentation, tracking. `src/bullet_traj` (`bullet_estimation`): ceres trajectory fit.
  Plus message and utility packages.
- No Dockerfile, no tests. The data is on the `dataset` branch as Git LFS objects:
  `traj_est/mocap_traj_est_demo_0{1,2,3}.bag` (01 and 02 are byte-identical, 91 MB each)
  and `event_detector/test_vins.bag` (214 MB).

## Steps

1. Read the README, the CMake files and the launch files. The README targets Ubuntu
   18.04/Melodic and needs `opencv2/rgbd.hpp`, which is in opencv_contrib. I chose Noetic
   because `libopencv-contrib-dev` is packaged for focal.
2. Fetched the bags: `git clone --depth 1 -b dataset --no-checkout`, then `git lfs pull`.
   The SHA-256 of every bag matches its LFS pointer.
3. Dockerfile: `osrf/ros:noetic-desktop-full`, plus `libceres-dev`, `libopencv-contrib-dev`
   and `libeigen3-dev`. Upstream `src/CMakeLists.txt` is a symlink to
   `/opt/ros/melodic/share/catkin/cmake/toplevel.cmake`, so the image replaces it with the
   Noetic one. `catkin_make -j3` built all targets in about 55 s with no source changes
   (detector_node, bullet_estimation, sim_node, odom_visualization, rviz_plugins).
4. Demo script: roscore with `use_sim_time`, `traj_estimate.launch` (detector, estimator,
   odom_visualization; no RViz) or `detection_vins.launch`, `rosbag record` of the outputs,
   `rosbag play --clock -r 0.5`.
5. On the first run the evaluator crashed: `genpy DeserializationError: unpack requires a
   buffer of 56 bytes` on `/avoid_start_trigger`. The cause is an upstream bug:
   `TrackSingleObj::PubTrigger` publishes a `PointStamped` (40 bytes) on a publisher
   advertised as `PoseStamped`. I dropped that topic from the recording.
6. Evaluation: the Vicon ball track covers only x > 3.5 m, and the ball bounces on the
   floor partway through. I use the GT samples of the first flight (up to the minimum z,
   after the estimator's start time) and compute the APE of the polynomial trajectory at
   the GT timestamps. Three estimates are reported:
   - "7 det": the first estimate after the 7th event detection, which is the paper's
     observation budget.
   - "final": the last estimate.
   - "best": the lowest-RMSE estimate, given for reference only.
7. Repeated at play rates 0.5 and 0.25. "7 det" and "best" are stable (demo_01 7 det
   1.23 to 1.28 m). The final estimate on demo_01 varies between 0.90 and 1.33 m with
   timing.
8. PASS gate: the best estimate must be under 0.5 m RMSE on each mocap bag, and the VINS
   bag must have at least one detection. Build limited to `-j3` and every run used
   `--cpus=3`. All runs were CPU-only with `-e NVIDIA_VISIBLE_DEVICES=void` and
   `ROS_DOMAIN_ID=20` (ROS 1 ignores the domain ID; each container has its own roscore).
   The final image runs as the non-root user `demo`.

## Result

```
[demo] === traj_est/mocap_traj_est_demo_01.bag  (bullet_traj_est traj_estimate.launch, rate 0.5) ===
[eval] ...mocap_traj_est_demo_01.out.bag: 23 event detections, 58 depth points, 78 trajectory estimates, 43 vicon ball poses
[eval] throw starts at 97.410 s; 12 Vicon samples in the first flight (0.442..0.696 s after start)
[eval] 7 det (traj 19, 0.209 s after start): v0=(12.18, 1.11, 2.52) m/s  APE mean 1.265 min 1.062 max 1.809 RMSE 1.280 m
[eval] final (traj 77, 1.578 s after start): v0=(11.92, 1.17, 2.40) m/s  APE mean 1.318 min 1.132 max 1.809 RMSE 1.330 m
[eval] best  (traj 32, 0.440 s after start): v0=(8.86, 1.16, 0.12) m/s  APE mean 0.228 min 0.197 max 0.436 RMSE 0.237 m
[demo] === traj_est/mocap_traj_est_demo_03.bag  (bullet_traj_est traj_estimate.launch, rate 0.5) ===
[eval] ...mocap_traj_est_demo_03.out.bag: 26 event detections, 44 depth points, 68 trajectory estimates, 45 vicon ball poses
[eval] throw starts at 937.460 s; 23 Vicon samples in the first flight (0.163..0.750 s after start)
[eval] 7 det (traj 7, 0.201 s after start): v0=(10.52, 1.78, 1.77) m/s  APE mean 0.263 min 0.027 max 0.529 RMSE 0.303 m
[eval] final (traj 67, 1.505 s after start): v0=(11.63, 1.90, 2.36) m/s  APE mean 0.691 min 0.070 max 1.376 RMSE 0.802 m
[eval] best  (traj 17, 0.367 s after start): v0=(10.55, 1.89, 1.34) m/s  APE mean 0.169 min 0.055 max 0.416 RMSE 0.201 m
[demo] === event_detector/test_vins.bag  (detector detection_vins.launch, rate 0.5) ===
[eval] ...test_vins.out.bag: 16 event detections, 54 depth points, 0 trajectory estimates, 0 vicon ball poses
[eval] detection-only bag (no ground truth): OK
[demo] RESULT: PASS
```

Paper, Table II (fusion): fast forward mean 0.194, min 0.169, max 0.285, RMSE 0.201 m;
swing mean 0.424 m. The ball speed in the bags matches the paper's description (thrown at
about 12 m/s).

## How to reproduce

```
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/ZJU-FAST-Lab__FAST-Dynamic-Vision.git
cd ZJU-FAST-Lab__FAST-Dynamic-Vision
git clone -b dataset https://github.com/ZJU-FAST-Lab/FAST-Dynamic-Vision.git <data>
(cd <data> && git lfs pull)
docker build -t osrr/zju-fast-lab__fast-dynamic-vision:demo .
docker run --rm -v <data>/dataset:/data:ro osrr/zju-fast-lab__fast-dynamic-vision:demo
# options: -e DEMO_RATE=0.25  -e DEMO_BAGS="traj_est/mocap_traj_est_demo_03.bag"  -e DEMO_OUT=/out -v <out>:/out
```

## Limitations / notes

- The paper's Table II experiments (drone flying at 2 m/s, forward and swing) are not in the
  released bags. The bags have a hovering drone (Vicon odometry is near-constant), so the
  numbers are not a like-for-like reproduction.
- My evaluation protocol (which estimate, which GT window) is my own choice; the paper does
  not specify one. The Vicon track starts about 0.16 to 0.44 s after the first detection,
  so the error is measured on the later part of the throw.
- The estimator keeps adding residuals after the bounce and the detector re-publishes stale
  depth points, so later estimates degrade. The README's RViz demo was not run (headless).
- Table I (ego-motion compensation comparison) and the avoidance flights need the planner
  and hardware, so they were not attempted.
- No GPU is needed. The pipeline runs in real time at play rate 0.5 on 3 CPUs, and the
  results are the same at 0.25.

## Reviewer note (2026-12-16)
Partial confirmed. The pipeline runs on the released bags and detects and tracks the ball. But the evaluation protocol (evaluate.py) is our own. Only the best estimate per throw (0.20–0.24 m) is near Table II's 0.201 m; after 7 event detections we get 0.30 and 1.28 m. In the released bags the drone hovers, while in Table II it flies at 2 m/s. Table I and the avoidance flights were not attempted. Upstream bug: TrackSingleObj::PubTrigger publishes a PointStamped on /avoid_start_trigger, a topic advertised as PoseStamped.
