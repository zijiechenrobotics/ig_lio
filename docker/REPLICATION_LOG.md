---
venue: RAL
year: 2024
repo: zijiechenrobotics__ig_lio
url: https://github.com/zijiechenrobotics/ig_lio
commit: 2d79259
paper: "iG-LIO: An Incremental GICP-Based Tightly-Coupled LiDAR-Inertial Odometry"
languages: C++
ros: ROS 1 Noetic
upstream_docker: none (README points to a separate ig_lio_workspace repo, not used)
replication_files: Dockerfile, docker/fetch_nclt.sh, docker/demo/ (nclt_to_bag.py, lio_nclt_headless.launch, run_demo.sh, evaluate.py)
base_image: ros:noetic-perception-focal
gpu_required: "no"
data: "downloaded: NCLT 2013-01-10 (the paper's nclt_5), public S3: 500 MB prefix of the 2.9 GB velodyne tarball (first 329 s, about 1/3 of the 1.14 km run) + ms25.csv + ground truth -> 2.3 GB bag"
demo: headless iG-LIO with the unchanged config/nclt.yaml on the first 329 s of NCLT 2013-01-10 at 1x, TUM trajectory from the node vs. NCLT ground truth (SE(3) Umeyama ATE), per-stage timing from the node's timer, prints PASS/FAIL (ATE RMSE <= 2 m)
run_command: "docker build --progress=plain -t osrr/zijiechenrobotics__ig_lio:demo . && docker run --rm --cpus=3 --name osrr_iglio -e NVIDIA_VISIBLE_DEVICES=void -v <data>:/data osrr/zijiechenrobotics__ig_lio:demo"
result: partial
result_detail: "NCLT 2013-01-10 (nclt_5) first 329 s / 360 m: 3271 scans in real time, ATE RMSE 0.696 m (0.19 % of path; paper 0.956 m on the full 1.14 km), 1366 effective features per scan (paper 1300), measurement update 3.65 ms + preprocessing 0.77 ms per scan on 3 CPUs (paper 8.0 ms total); RESULT: PASS; only a prefix of one of the paper's 17 sequences was run"
fixes: no source changes; Livox-SDK v2.3.0 + livox_ros_driver v2.6.0 built in the image (build dependency); own NCLT bin -> rosbag converter (topics /points_raw, /imu_raw, per-point time in microseconds for time_scale 0.001, points rotated Velodyne -> z-up IMU frame and MS25 flipped to match nclt.yaml's identity extrinsic); headless launch without RViz; result/ and log/ dirs in the package made writable for the non-root user
image_size: 4.0 GB
build_minutes: 3
work_minutes: 45
date: "2026-12-14"
---

## Summary

iG-LIO builds unchanged in a ROS Noetic image (CPU only, `--cpus=3`, `make -j3` / `MAKEFLAGS=-j3`). The demo runs it headless on one of the paper's own sequences, NCLT 2013-01-10 (nclt_5 in the paper), with the authors' `config/nclt.yaml` left as it is. Only the first 329 s (360 m of the 1.14 km run) were used, because the full velodyne tarball is 2.9 GB, above the 2 GB data limit. On that part iG-LIO ran in real time at 1x and reached an ATE RMSE of 0.70 m (SE(3) alignment). The paper reports 0.956 m on the full sequence. The mean number of effective features per scan was 1366 (paper 1300), and the measurement update took 3.65 ms per scan on this host (the paper reports 8.0 ms in total). Result: **partial**. The method works and the numbers fit the paper, but only a prefix of one of its 17 sequences was run, so Table III is not reproduced as such.

## Repository

- ROS 1 catkin package `ig_lio` (C++17): `src/ig_lio_node.cpp` (ROS node), `src/lio.cpp` (state, IMU propagation, GICP + IMU MAP update), `src/voxel_map.cpp` (incremental voxel map), `src/faster_voxel_grid.cpp` (VSCE), vendored Sophus.
- Dependencies: PCL, Eigen, glog, gflags, TBB, livox_ros_driver (for CustomMsg, even with Velodyne data).
- Six configs and launch files (NCLT, NCD, ULHK, AVIA, Botanic Garden); every launch file starts RViz.
- No sample data. The node writes its TUM trajectory to `<pkg>/result/lio_odom.txt` (first 50 scans skipped) and prints average time per stage on SIGINT.
- No Dockerfile in the repo. The README links a separate `ig_lio_workspace` repository for Docker, which was not used.

## Steps

1. Read the README, CMakeLists, the node and the configs, and the bundled paper PDF (Table II timing/features, Table III APE). NCLT is the dataset the code supports directly with a published config. The NCLT bucket is public, and the shortest NCLT sequence in the paper is nclt_5 = 2013-01-10 (1.14 km).
2. Dockerfile on `ros:noetic-perception-focal`: apt glog/gflags/TBB 2020.1/pcl_ros. Livox-SDK v2.3.0 and livox_ros_driver v2.6.0 were cloned into the same workspace, and `catkin_make -j3` was run with `MAKEFLAGS=-j3`. Only the source dirs were copied (not the PDF or figures). The first build succeeded with no changes, about 3 min (the base layers were cached).
3. Data: `docker/fetch_nclt.sh` downloads the ground truth CSV, `ms25.csv` from the sensor tarball, and a 500 MB range prefix of `2013-01-10_vel.tar.gz`. That gives a 783 MB `velodyne_hits.bin`, 329 s.
4. Converter `docker/demo/nclt_to_bag.py`, based on the one written for the FAST-LIO replication but adapted to iG-LIO's config:
   - Topics `/points_raw` and `/imu_raw`, as `nclt.yaml` expects.
   - Per-point `time` in microseconds since scan start, because `nclt.yaml` has `time_scale: 0.001` and curvature is in ms. The `ring` field is uint16.
   - `nclt.yaml` has `R_imu_lidar = I` and `t_imu_lidar = [0,0,0.28]`. So the authors' bags must have the points already rotated into a z-up IMU frame. The NCLT body/MS25 frame is x forward / y right / z down. The converter therefore rotates the points Velodyne -> body (NCLT extrinsic rpy [0.807, 0.166, -90.703] deg) -> z-up, and negates the y/z axes of the MS25 accel and gyro. At rest, accel z is then +9.80, which matches `gravity: 9.80665`. Points are not translated; the yaml's 0.28 m z offset is kept (the exact lever arm would be about [0.11, -0.18, 0.25] m).
   - Result: 3276 scans, 15523 IMU messages, a 2.3 GB bag.
5. Headless launch `docker/demo/lio_nclt_headless.launch`: the same rosparam load as `launch/lio_nclt.launch`, without RViz. `run_demo.sh` starts roscore, the launch file and `rosbag play` at 1x, then SIGINTs the node (so it prints its timer), copies `lio_odom.txt` and runs `evaluate.py`. `evaluate.py` does nearest-stamp association (<= 20 ms), SE(3) Umeyama alignment and APE RMSE in numpy, and parses features and timings from the glog output.
6. First test with `--user <host uid>` failed: the node aborted with `create_directory: Permission denied: "//.ros/"`, and the `result/` directory belongs to uid 1000. Fixed by running as the image's `lio` user (uid 1000) and making the mounted output dir writable.
7. A 60 s test bag gave PASS: 541 poses, ATE 0.118 m over 56.6 m, 903 features per scan.
8. Full run on the 329 s bag (`--cpus=3`, `-e NVIDIA_VISIBLE_DEVICES=void`): PASS (output below). There were no WARNING/ERROR lines in the node log. ba_norm was about 0.001 (the README says 0 to 0.5 is normal).

## Result

```
[demo] iG-LIO on nclt_2013-01-10.bag at rate 1.0 (outputs in /data/out)
[demo] bag finished after 330 s wall time
> [ Cloud Preprocess (Standard) ] average time usage: 0.768786 ms , called times: 3276
> [ downsample ] average time usage: 1.16956 ms , called times: 3271
> [ lidar constraints ] average time usage: 0.272794 ms , called times: 15834
> [ measurement update ] average time usage: 3.64962 ms , called times: 3271
> [ undistort ] average time usage: 0.416855 ms , called times: 3271
> [ update voxel map ] average time usage: 0.464078 ms , called times: 3260
[eval] poses written     : 3220 (323.0 s of trajectory)
[eval] matched to GT     : 3219 (|dt| <= 20 ms)
[eval] GT path length    : 360.5 m (estimate 363.3 m)
[eval] ATE RMSE (SE3)    : 0.696 m  (mean 0.646, max 1.314 m) = 0.19 % of path
[eval] LiDAR frames      : 3271
[eval] effective features: mean 1366.1 per scan
[demo] RESULT: PASS
```

| nclt_5 (2013-01-10) | this run (first 329 s, 360 m) | paper (full, 1.14 km) |
|---|---|---|
| APE RMSE (SE(3)) | 0.696 m | 0.956 m |
| effective features / scan | 1366 | 1299.67 |
| time per scan | 3.65 ms measurement update (+0.77 ms preprocessing) | 8.031 ms |

## How to reproduce

```bash
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/zijiechenrobotics__ig_lio.git
cd zijiechenrobotics__ig_lio
docker build --progress=plain -t osrr/zijiechenrobotics__ig_lio:demo .
docker/fetch_nclt.sh <data>/nclt_raw            # ~530 MB download; add "3000" for the whole sequence
docker run --rm -e NVIDIA_VISIBLE_DEVICES=void --user $(id -u):$(id -g) -v <data>:/data osrr/zijiechenrobotics__ig_lio:demo \
    bash -c "source /opt/ros/noetic/setup.bash; python3 /opt/demo/nclt_to_bag.py /data/nclt_raw /data/nclt_2013-01-10.bag"
docker run --rm --cpus=3 --name osrr_iglio -e NVIDIA_VISIBLE_DEVICES=void -v <data>:/data osrr/zijiechenrobotics__ig_lio:demo
# keep outputs: mkdir -m 777 <data>/out and add -e OUT_DIR=/data/out
```

## Limitations / notes

- Only the first 329 s (about 32 %) of one of the paper's 17 sequences were run, so the ATE is not directly comparable with Table III. On a shorter run the error is expected to be lower. The other datasets (NCD, ULHK, Botanic Garden, AVIA, GDUT) were not tried.
- The authors' NCLT bags and converter are not published. Our own conversion keeps the yaml's extrinsic convention, which we inferred from it. The 0.28 m z offset is the authors' value, not the exact NCLT lever arm.
- Timing is from the node's own `timer`. The paper does not say exactly which stages its 8.0 ms covers, and the hardware is different, so the timing comparison is only indicative. The run was limited to 3 CPUs and used TBB.
- Comparison methods (Faster-LIO, FAST-LIO2, DLIO, NDT-LIO) were not run.
- CPU only; no GPU is needed. The image runs as the non-root user `lio` (uid 1000).

## Reviewer note (main session, 2026-12-14)
Partial confirmed. The method ran unchanged with the authors' config on the first third (329 s, 360 m) of the paper's own nclt_5 sequence. The ATE of 0.696 m and the feature count of 1366 per scan are in line with the paper but not directly comparable with Table III's full-sequence 0.956 m. The bag comes from our own converter, and its LiDAR-IMU extrinsic follows the authors' nclt.yaml. The other 16 sequences and the comparison methods were not run.
