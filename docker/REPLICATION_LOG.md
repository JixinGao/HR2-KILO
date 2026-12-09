---
venue: RAL
year: 2025
repo: JixinGao__HR2-KILO
url: https://github.com/JixinGao/HR2-KILO
commit: bb97dcb
paper: "HR^2-KILO: A High-Rate, Robust, Kinematic-Inertial-LiDAR Odometry for Humanoid Robots"
languages: C++, Python
ros: ROS 1 Noetic
upstream_docker: none
replication_files: Dockerfile, .dockerignore, docker/livox_ros_driver/ (msg-only pkg), docker/launch/hr2kilo_headless.launch, docker/launch/fastlio_headless.launch, docker/run_demo.sh, docker/eval_traj.py, docker/fetch_data.sh
base_image: ros:noetic
gpu_required: "no"
data: downloaded authors' HR2-KILO dataset bags from public Google Drive (run.bag 370 MB, spin.bag 239 MB, short_corridor.bag 1.3 GB)
demo: replays the Unitree G1 bags at 1x through HR2-KILO (10 Hz and high-rate (H) output) and the FAST-LIO2 baseline, records odometry, prints end-to-end (start=end) Z/3D error, output rate and time/scan
run_command: docker build --progress=plain -t osrr/jixingao__hr2-kilo:demo . && docker/fetch_data.sh $DATA run spin && docker run --rm --name osrr_hr2kilo -e ROS_DOMAIN_ID=264 -v $DATA:/data osrr/jixingao__hr2-kilo:demo
result: success
result_detail: end-to-end Z error HR2-KILO vs paper(KILVO Tab.IV) short_corr 0.0004 m (0.0012), spin 0.0019/0.0022(H) m (0.0027), run 0.0117/0.0023(H) m (0.0019); FAST-LIO2 0.0066/0.0124/0.0255 m (paper 0.0093/0.0063/0.0251); H mode ~16 kHz output; 27-52 ms/scan CPU (load 4.6-14)
fixes: livox_ros_driver replaced by message-only package (bags use livox_ros_driver2/CustomMsg, same md5); added libgoogle-glog-dev (ivox uses glog, not in README) and -lglog link; CATKIN_IGNORE on docker/ inside workspace; FAST-LIO2 message-generation race fixed by building *_generate_messages_cpp first; headless launch files (no rviz/RealTimePlot)
image_size: 4.33 GB
build_minutes: 12
work_minutes: 55
date: "2026-12-06"
---

## Summary
HR2-KILO (ROS 1 Noetic, Point-LIO-derived ESKF fusing joint-kinematics, IMU and Livox MID360 LiDAR) builds in a
`ros:noetic` Docker image and runs headless on CPU on the authors' public Unitree G1 bags (Google Drive folder linked in the README,
no login). A FAST-LIO2 baseline (pinned upstream commit) is built in the same image and run on the same bags. The dataset has no
ground-truth trajectories; the paper's companion evaluation (same authors' KILVO paper, Table IV, which lists HR2-KILO and
FAST-LIO2 on the HR2-KILO dataset) uses the end-to-end error on the Z axis (the robot ends where it started). We reproduce that metric:
HR2-KILO reaches 0.4-2 mm end-to-end Z error on short corridor and spinning (paper 1.2 and 2.7 mm), and on switchback running
2.3 mm in high-rate mode (paper 1.9 mm) but 11.7 mm in the default 10 Hz mode. In all three sequences HR2-KILO beats FAST-LIO2, in agreement with the paper.

## Repository
- `src/laserMapping.cpp` main node (contact detection, pointwise updates, publish), `src/Estimator.cpp` measurement models,
  `include/IKFoM` ESKF toolkit, `include/ivox` voxel map; `config/mid360.yaml` (G1 dataset), `config/velody16.yaml` (LIKO dataset).
- No Dockerfile, no tests; README: `roslaunch hr2kilo mapping_mid360.launch` + `rosbag play`. Launch also opens rviz and a matplotlib plot.
- The paper PDF is paywalled (IEEE); `Supplementary/HR2_KILO_supplementary.pdf` gives the sequence list and the time/scan table (S3: Proposed 25.3 ms,
  Proposed (H) 28.5 ms, FAST-LIO2 14.9 ms on the LIKO dataset). Odometry accuracy numbers were taken from the authors' follow-up
  KILVO paper (arXiv 2608.05647, Table IV), which reports HR2-KILO and FAST-LIO2 end-to-end Z errors on the HR2-KILO dataset.

## Steps
1. Read README, CMakeLists, launch/config, supplementary. Listed the Drive folder via the public `embeddedfolderview` page: long_corridor.bag (4.3 GB),
   short_corridor.bag (1.3 GB), run.bag (370 MB), spin.bag (239 MB). Downloaded run, spin, short_corridor with gdown into the scratch dir (no login).
2. Bags publish `/livox/lidar` as `livox_ros_driver2/CustomMsg` (md5 e4d6829b...), while the code uses `livox_ros_driver` v1; the md5 is identical, so a
   message-only `livox_ros_driver` package (`docker/livox_ros_driver`) suffices and roscpp accepts the connection (verified: scans processed).
3. Dockerfile: `ros:noetic` + pcl_ros/tf/eigen_conversions; FAST_LIO tarball at 7cc4175 + ikd-Tree e2e3f4e (codeload, ~5 min download).
   First build failed:
   - `include/ivox/ivox3d.h:8:10: fatal error: glog/logging.h` -> added `libgoogle-glog-dev` and `-DCMAKE_CXX_STANDARD_LIBRARIES=-lglog`.
   - `FAST_LIO/include/common_lib.h: fatal error: fast_lio/Pose6D.h` (parallel message-generation race) -> build `*_generate_messages_cpp` targets first.
   - `docker/livox_ros_driver` would be found twice inside the workspace -> `touch HR2-KILO/docker/CATKIN_IGNORE`.
   Second build OK (`catkin_make -j3`).
4. `docker/run_demo.sh`: roscore on port 11564, per sequence and method runs the headless launch (copy of `mapping_mid360.launch` with
   `runtime_pos_log_enable=1`, no rviz/plot; `high_rate:=true` sets `odometry/publish_odometry_without_downsample`), `rosbag record` of the odometry,
   `rosbag play` at 1x, then `eval_traj.py`. FAST-LIO2 uses its upstream `config/mid360.yaml` + `mapping_mid360.launch` params (pcd saving off).
5. Ran default demo (run, spin x 3 methods), then short_corridor (hr2kilo, fastlio2). High-rate odometry bags are ~1 GB/min, so the script deletes them
   after evaluation (KEEP_BAGS=1 keeps them).

## Result
Host load (uptime): 4.6-5.5 during run/spin; 4.6 -> 14.1 during short corridor. CPU only (GPU down; not needed).
```
[eval] run/hr2kilo: n=900 dur=89.9s rate=10.0Hz path=23.64m end2end_xyz=[+0.1754 -0.2517 +0.0117] |Z|=0.0117m |3D|=0.3070m
[eval] run/hr2kilo: mean time/scan 46.091293 ms
[eval] run/hr2kilo_H: n=1428476 dur=90.0s rate=15872.1Hz path=153.32m end2end_xyz=[+0.1844 -0.2522 +0.0023] |Z|=0.0023m |3D|=0.3125m
[eval] run/hr2kilo_H: mean time/scan 51.658450 ms
[eval] run/fastlio2: n=901 dur=90.0s rate=10.0Hz path=23.32m end2end_xyz=[+0.1598 -0.2513 +0.0255] |Z|=0.0255m |3D|=0.2990m
[eval] spin/hr2kilo: n=579 dur=57.8s rate=10.0Hz path=9.43m end2end_xyz=[+0.2269 +0.0969 +0.0019] |Z|=0.0019m |3D|=0.2468m
[eval] spin/hr2kilo: mean time/scan 40.467848 ms
[eval] spin/hr2kilo_H: n=930451 dur=57.9s rate=16070.5Hz path=88.12m end2end_xyz=[+0.2338 +0.0995 -0.0022] |Z|=0.0022m |3D|=0.2541m
[eval] spin/hr2kilo_H: mean time/scan 46.344923 ms
[eval] spin/fastlio2: n=580 dur=57.9s rate=10.0Hz path=9.15m end2end_xyz=[+0.2307 +0.0979 +0.0124] |Z|=0.0124m |3D|=0.2509m
[demo] RESULT: PASS
[eval] short_corridor/hr2kilo: n=3147 dur=314.6s rate=10.0Hz path=144.32m end2end_xyz=[+0.0245 +0.0072 +0.0004] |Z|=0.0004m |3D|=0.0255m maxdist=48.46m
[eval] short_corridor/hr2kilo: mean time/scan 27.183209 ms
[eval] short_corridor/fastlio2: n=3148 dur=314.7s rate=10.0Hz path=143.35m end2end_xyz=[+0.1002 -0.0026 -0.0066] |Z|=0.0066m |3D|=0.1005m maxdist=48.56m
[demo] RESULT: PASS
```
End-to-end Z error (m), ours vs. reported (KILVO Table IV; same authors, same dataset):

| Sequence | HR2-KILO ours (10 Hz / H) | HR2-KILO reported | FAST-LIO2 ours | FAST-LIO2 reported |
|---|---|---|---|---|
| short corridor | 0.0004 / - | 0.0012 | 0.0066 | 0.0093 |
| switchback run (run.bag) | 0.0117 / 0.0023 | 0.0019 | 0.0255 | 0.0251 |
| spinning (spin.bag) | 0.0019 / 0.0022 | 0.0027 | 0.0124 | 0.0063 |

Rate: default mode outputs at the LiDAR rate (10 Hz); high-rate mode publishes after every point update, ~16 kHz mean (stamps median ~50 kHz).
Time per scan: 27 ms (short corridor), 40-46 ms (spin/run), 46-52 ms in H mode, vs 25.3 / 28.5 ms reported in Table S3 on the LIKO dataset (i5-13490F),
here on a shared host with load 4.6-14.

## How to reproduce
```
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/JixinGao__HR2-KILO.git
cd JixinGao__HR2-KILO
docker build --progress=plain -t osrr/jixingao__hr2-kilo:demo .
docker/fetch_data.sh $DATA run spin            # + short_corridor long_corridor (1.3 / 4.3 GB)
docker run --rm --name osrr_hr2kilo -e ROS_DOMAIN_ID=264 -v $DATA:/data osrr/jixingao__hr2-kilo:demo        # run + spin, ~9 min
docker run --rm --name osrr_hr2kilo -e ROS_DOMAIN_ID=264 -e METHODS="hr2kilo fastlio2" -v $DATA:/data \
    osrr/jixingao__hr2-kilo:demo /opt/demo/run_demo.sh short_corridor                                     # ~11 min
```

## Limitations / notes
- No ground truth in the dataset; only the end-to-end (closed-loop) metric. The 3D end-to-end offset is 0.25-0.31 m on run/spin for all methods
  (identical between HR2-KILO and FAST-LIO2), so the robot did not return exactly to its start in XY; that is why the authors report Z only.
- Reference numbers come from the authors' KILVO paper (Table IV), not from the paywalled RA-L paper itself; the RA-L tables were not checked.
  The paper's "switchback running" is listed as 2:30 in Table S1, while the released run.bag is 1:30, so it may be a trimmed/different take.
- Which output mode the paper evaluated is not stated; on run.bag the default 10 Hz mode gives 11.7 mm Z error while H mode gives 2.3 mm (close to 1.9 mm).
  Single runs with real-time (1x) playback on a loaded host: results are not bit-deterministic.
- long_corridor (4.3 GB, 18 min) and the LIKO dataset (velody16 config) were not run; other baselines (Point-LIO, LIKO, LIO-SAM) not run.
- FAST-LIO2 run with its upstream mid360 config (not tuned); timing for FAST-LIO2 not logged (runtime_pos_log left at upstream default).
- Contact-detection metrics (Table S2) need manually labeled contact ground truth, not released.
