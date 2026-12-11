---
venue: RAL
year: 2023
repo: ethz-asl__dynablox
url: https://github.com/ethz-asl/dynablox
commit: 44a1537
paper: "Dynablox: Real-Time Detection of Diverse Dynamic Objects in Complex Environments"
languages: C++, Python
ros: ROS 1 Noetic
upstream_docker: Dockerfile broken (only clones deps, never builds the workspace; its recursive vcs import of catkin_grpc pulls the full grpc history + submodules and had not finished after 55 min, cancelled)
replication_files: docker/Dockerfile.demo, docker/demo.rosinstall, docker/demo/run_demo.bash, docker/fetch_doals_sequence.sh
base_image: osrf/ros:noetic-desktop-full
gpu_required: "no"
data: downloaded DOALS hauptgebaeude/sequence_1 + shopville/sequence_1 from ETH Research Collection (range-extracted from scene zips, 3.1 + 2.9 GB download, 6.8 + 6.7 GB bags)
demo: rosbag play of DOALS sequences through lidar_undistortion + Dynablox motion_detector with evaluation (10 annotated frames each), then the repo's evaluate_data.py + point-level metrics + timings
run_command: docker build -f docker/Dockerfile.demo -t osrr/ethz-asl__dynablox:demo . && docker/fetch_doals_sequence.sh ~/data/DOALS hauptgebaeude 1 && docker run --rm --name osrr_dynablox -e ROS_DOMAIN_ID=262 -v ~/data/DOALS:/data/DOALS:ro -v ~/dynablox_output:/output osrr/ethz-asl__dynablox:demo
result: success
result_detail: "DOALS HG seq1 object IoU/P/R 89.3/99.4/89.7 % (README 89.8/99.3/90.3), point IoU 85.2 %; Shopville seq1 object IoU 86.4 %, point IoU 82.1 % (paper 20 m: HG 86.0, Shopville 87.8); detection 63.8 +- 10.0 ms/frame CPU at load ~17-26 (paper 58.1 +- 1.9 ms); RESULT: PASS"
fixes: DOALS host robotics.ethz.ch dead -> ETH Research Collection, single-sequence range extraction script; own Dockerfile without catkin_grpc/numpy_eigen; ouster-ros pinned to v0.10.0; spdlog pinned v1.11.0; USER env var unset in container breaks launch-file defaults -> export USER
image_size: 6.1 GB
build_minutes: 11
work_minutes: 80
date: "2026-12-06"
---

## Summary

Dynablox (volumetric-map based, class-agnostic moving-object detection on LiDAR) builds in a
standalone ROS Noetic image and runs the paper's DOALS evaluation headless and CPU-only. On
hauptgebaeude sequence 1 the repository's `evaluate_data.py` reports object IoU 89.3 +- 6.0 %,
precision 99.4 %, recall 89.7 %, practically identical to the README's example output (89.8 / 99.3 /
90.3). Shopville sequence 1 gives 86.4 % object IoU. Per-frame detection time is 63-64 ms on a busy
16-core host vs. 58.1 +- 1.9 ms reported in the paper on a laptop-grade AMD 4800U, i.e. real time at
10 Hz (all ~1000 scans of each bag were processed). The main obstacles were the dead dataset host and
the upstream Dockerfile's huge grpc clone.

## Repository

- `dynablox/`: core C++ library (preprocessing, ever-free integration, clustering, tracking,
  evaluation against DOALS ground truth).
- `dynablox_ros/`: `motion_detector` node, launch files (`run_experiment.launch` plays a DOALS bag via
  `play_doals_data.launch` with `lidar_undistortion`), config `motion_detector/default.yaml`
  (20 m max range, `shutdown_after: 10` evaluated frames), Python evaluation
  (`src/evaluation/evaluate_data.py`), data download scripts.
- `drift_simulation/`: odometry drift rollouts for robustness experiments (not run).
- Dependencies via `https.rosinstall` (voxblox `dynablox/release`, lidar_undistortion `dynablox/release`,
  ouster-ros, ETH catkin wrappers, catkin_grpc, numpy_eigen ...).
- Upstream `Dockerfile` (by a third party, Kin Zhang): noetic-desktop-full + zsh, clones dynablox from
  GitHub and imports the dependencies, builds spdlog; it does not build the workspace.

## Steps

1. Read README, launch files, evaluator and evaluation scripts; extracted reference numbers from the
   arXiv version of the paper (Table I, Sec. VII-D).
2. Data: `download_doals_data.sh` uses `http://robotics.ethz.ch/~asl-datasets/...`; connection
   times out. `projects.asl.ethz.ch/datasets/doku.php?id=doals` now says "Datasets have moved" ->
   `ethz-asl.github.io/datasets/doals` -> doi:10.3929/ethz-c-000788171 (ETH Research Collection, DSpace).
   The DSpace REST API lists hauptgebaeude.zip 7.5 GB, niederdorf 9.8, shopville 8.4, station 9.9 GB
   (+ small_town_simulation 1.7 GB). The bitstream content URL supports HTTP ranges, so I read the zip
   central directory remotely and downloaded only the deflate streams of `hauptgebaeude/sequence_1`
   (3.13 GB -> 6.8 GB bag) and `shopville/sequence_1` (2.87 GB -> 6.7 GB bag) in 6 parallel resumable
   range requests, then inflated locally with CRC check (all CRCs ok). This is packaged as
   `docker/fetch_doals_sequence.sh <dir> <scene> <seq>` (the shopville sequence was fetched with the
   final script). Throughput 1-4 MB/s, ~45 min for both sequences.
3. Upstream Dockerfile (`docker build -t osrr/ethz-asl__dynablox:upstream .`, log
   `build_upstream.log`): the dynablox GitHub clone took 217 s on the congested network, then
   `vcs import --recursive` of `https.rosinstall` spent > 50 min in catkin_grpc's grpc clone
   (full history, 560k objects, then boringssl/... submodules). Cancelled after 56 min. Even when it
   finishes it only provides an unbuilt workspace.
4. Wrote a standalone `docker/Dockerfile.demo` (same base image and dependency set):
   `docker/demo.rosinstall` = `https.rosinstall` without catkin_grpc / numpy_eigen /
   catkin_boost_python_buildtool (not dependencies of dynablox_ros), ouster-ros pinned to v0.10.0
   (2023 ROS 1 release providing `ouster_ros/os_point.h` used by lidar_undistortion; master is 0.15),
   spdlog v1.11.0 from source, local checkout copied in, `catkin build -j3 dynablox_ros`
   (RelWithDebInfo as in the README). All 17 packages built first time; build 10-11 min.
5. First demo run: `RLException: Invalid <arg> tag: environment variable 'USER' is not set` (launch
   defaults use `$(env USER)`; Docker sets no USER). Fixed by exporting USER in `run_demo.bash`.
6. Second run: both sequences evaluated 10/10 frames and printed the tables below. Remarks:
   - lidar_undistortion prints `Failed to find match for field 'ambient' / 'ring'` for every scan
     (the 2020 DOALS bags have the old Ouster point layout; only `t` is used for undistortion, the
     missing fields are zero-filled). Harmless; filtered from the console.
   - `motion_detector` segfaults (exit -11) on `ros::shutdown()` after the 10th evaluated frame; all
     output files are already written, so this is cosmetic (same behaviour on both sequences).

## Result

`docker run --rm --name osrr_dynablox -e ROS_DOMAIN_ID=262 -v .../DOALS:/data/DOALS:ro -v .../output:/output osrr/ethz-asl__dynablox:demo`
(host load before/after: 17.9 / 25.5 on 16 CPUs; GPU unused):

```
[demo] ROS master port 11562; sequences: hauptgebaeude/sequence_1 shopville/sequence_1
I1206 11:16:09.470417   144 evaluator.cpp:96] Evaluated cloud 10 with timestamp 1582196460820841984.
I1206 11:16:09.470438   144 motion_detector.cpp:190] Evaluated 10 frames, shutting down
[demo] hauptgebaeude/sequence_1 finished in 111 s (load: 26.11 18.40 11.54)
[demo] shopville/sequence_1 finished in 102 s (load: 25.28 19.89 12.75)
[demo] === Object-level metrics (repository evaluate_data.py) ===
2/2 data entries are complete.
Data              object_IoU        object_Precision   object_Recall
shopville_1       86.4 +- 7.9       94.8 +- 2.7        90.6 +- 7.1
hauptgebaeude_1   89.3 +- 6.0       99.4 +- 0.4        89.7 +- 6.0
All               87.8 +- 7.2       97.1 +- 3.0        90.1 +- 6.6
[demo] === Point-level metrics ===
Data                point_IoU       point_Precision  point_Recall   cluster_IoU
shopville_1         82.1 +- 9.1     95.0 +- 2.6      85.6 +- 8.6    86.4 +- 7.9
hauptgebaeude_1     85.2 +- 7.3     98.9 +- 0.5      86.0 +- 7.3    89.3 +- 6.0
[demo] === Timings (timings.txt, s: calls total (mean +- std) [min,max]) ===
hauptgebaeude_1  motion_detection   1051  (0.063773 +- 0.009968)  tsdf_integration 0.040332  update_ever_free 0.012909  indexing 0.006279  preprocessing 0.003347  clustering 0.000766
shopville_1      motion_detection    979  (0.062968 +- 0.008044)  tsdf_integration 0.037989  update_ever_free 0.013430  indexing 0.007085  preprocessing 0.003386  clustering 0.000790
[demo] shopville_1: 10/10 GT frames evaluated, object IoU 86.4% -> ok
[demo] hauptgebaeude_1: 10/10 GT frames evaluated, object IoU 89.3% -> ok
[demo] RESULT: PASS
```

Comparison with the paper / README (default config = 20 m range):

| Sequence | Metric | This run | Reference |
|---|---|---|---|
| hauptgebaeude 1 | object IoU / P / R | 89.3 / 99.4 / 89.7 | README example: 89.8 / 99.3 / 90.3 |
| hauptgebaeude (seq 1 only here) | IoU | object 89.3, point 85.2 | Paper Tab. I "Ours (20m)" HG: 86.0 (mean over seq 1+2) |
| shopville (seq 1 only here) | IoU | object 86.4, point 82.1 | Paper Tab. I "Ours (20m)" Shopville: 87.8 (seq 1+2) |
| all | detection time / frame | 63.8 +- 10.0 ms (HG), 63.0 +- 8.0 ms (SV), loaded 16-core host | Paper: 58.1 +- 1.9 ms at 20 m (AMD 4800U), 17.2 FPS |
| all | TSDF integration share | ~40 ms of ~64 ms | Paper: "regular TSDF integration takes up the majority" |

The paper's Table I metric corresponds to what the README / `evaluate_data.py` print (object_IoU:
points belonging to detected objects vs. annotated dynamic points); the HG1 result reproduces the
README to within 0.6 points, and the two sequences are within -1.4 / +3.3 points of the paper's
scene-level (two-sequence) averages. Processing kept up with the 10 Hz bag in real time (1051 and 979
scans processed for ~105 s and ~98 s of playback).

Baselines: not run. The paper's learning baselines (4DMOS, LMNet, MotionSeg3D, DOALS-3DMiniNet) need
network inference (GPU down until 2026-12-07; out of the quick-compare scope), and the "LC Free
Space" / Occupancy baselines are not released as runnable code in this repository.

## How to reproduce

```bash
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/ethz-asl__dynablox.git
cd ethz-asl__dynablox
docker build --progress=plain -f docker/Dockerfile.demo -t osrr/ethz-asl__dynablox:demo .
docker/fetch_doals_sequence.sh ~/data/DOALS hauptgebaeude 1     # 3.1 GB download -> 6.8 GB bag
docker/fetch_doals_sequence.sh ~/data/DOALS shopville 1         # 2.9 GB download -> 6.7 GB bag
docker run --rm --name osrr_dynablox -e ROS_DOMAIN_ID=262 \
  -v ~/data/DOALS:/data/DOALS:ro -v ~/dynablox_output:/output osrr/ethz-asl__dynablox:demo
```

Outputs per sequence (scores.csv, timings.txt, config.txt, clouds.csv) are written to the
directory mounted at `/output`.

## Limitations / notes

- Only 2 of the 8 DOALS sequences were run (one per scene for HG and Shopville); niederdorf and
  station sequences are 4.6-5.3 GB downloads each. The paper's Table I averages both sequences.
- Bag playback is real time (rate 1) as in the README; on a heavily loaded host frames could be
  queued/dropped (queue_size 20). No drops were observed here (load 17-26 on 16 cores).
- Runtime is not directly comparable: different CPU (desktop server, multi-threaded per default
  config) and concurrent load from other jobs.
- The upstream Dockerfile was not changed; it would likely eventually finish but only clones sources.
- ouster-ros v0.10.0 is newer than the 2020 bag format, causing the harmless "Failed to find match
  for field" messages; the motion_detector segfault on shutdown is cosmetic.
- Drift-robustness experiments (drift_simulation rollouts) and the Dynablox dataset were not run.
