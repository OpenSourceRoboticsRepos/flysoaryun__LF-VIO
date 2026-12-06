# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## Overview

LF-VIO (IROS 2022, Wang et al., Zhejiang Univ.) is a monocular visual-inertial odometry for large field-of-view
(panoramic annular, fisheye) cameras whose FoV exceeds 180 deg, so that part of the image rays point into the
"negative plane" (z < 0 in the camera frame). It is a fork of HKUST VINS-Mono (ROS 1, catkin) in which features are
handled as unit bearing vectors instead of normalized image-plane points: initialization (essential matrix by
8-point SVD on bearings, pose recovery by positive dot-product check, triangulation, EPnP), and the reprojection
residuals are reformulated on the unit sphere. Camera models: Scaramuzza (OCamCalib) and MEI. Paper's own data:
the PALVIO dataset (ROS bags, Google Drive ID01/ID06/ID10, Baidu ID01-ID10).

## Architecture (catkin packages)

- `camera_model/` - camodocal camera models (`ScaramuzzaCamera.cc`, `CataCamera.cc` (MEI), pinhole, equidistant) + calibration tool. Needs Ceres, Boost, OpenCV.
- `feature_tracker/` - node `feature_tracker`: KLT tracking on the raw image within an annular mask (`center_x`, `center_y`, `min_r`, `max_r` in the YAML), lifts points to unit bearing vectors, publishes `/feature_tracker/feature` (PointCloud). Subscribes to `image_topic`.
- `vins_estimator/` - node `vins_estimator`: sliding-window optimization (Ceres) with IMU pre-integration; `src/initial/` holds the LF-specific initialization (`solve_5pts.cpp`, `initial_ex_rotation.cpp`, `initial_sfm.cpp`; RANSAC seeded from `std::random_device`, so runs are not deterministic). `src/factor/projection*_factor.cpp` are the sphere residuals. Writes the trajectory in TUM format (`t x y z qx qy qz qw`) to `<output_path>/stamped_traj_estimate.txt` (`utility/visualization.cpp`).
- `ar_demo/`, `benchmark_publisher/`, `pointcloud_image_fusion/` - auxiliary VINS-Mono/LF-VIO nodes, not needed for odometry. `pose_graph` (loop closure) was deleted upstream.
- `config/mindvision/mindvision.yaml` - the PALVIO configuration (Scaramuzza model of the up-looking PAL camera, IMU `/mavros/imu/data`, image `/mindvision/mindvision/left/image_mono`). `output_path` points to the authors' home dir and must be overridden. Other `config/*` folders are VINS-Mono leftovers.
- `vins_estimator/launch/mindvision.launch` - feature_tracker + vins_estimator + RViz.

## Build / run (native)

```bash
cd ~/catkin_ws/src && git clone https://github.com/flysoaryun/LF-VIO.git && cd .. && catkin_make
roslaunch vins_estimator mindvision.launch
rosbag play ID06.bag
```

## Docker

- `docker/Dockerfile` (upstream, inherited from VINS-Mono): `ros:kinetic-perception` + Ceres 1.12.0 from source + `catkin build`. Still builds as-is (2026).
- `docker/Dockerfile.demo` (replication): layered on the upstream image; adds `docker/demo/`:
  - `run_demo.bash` - roscore, headless launch (`lfvio_headless.launch`, no RViz), `rosbag play` of the IMU + left PAL image topics at `DEMO_RATE` (default 0.25), repeated `DEMO_RUNS` (default 3) times, then `eval_ate.py` computes the SE(3)-aligned ATE vs. `/vicon/pal/pal`. The YAML is patched at runtime: `output_path`, and `freq: 10 -> 0` (`DEMO_FREQ`; with the upstream 10 Hz throttling of the 15 Hz images the estimator diverged in ~70% of runs, with every frame it gives ~0.08-0.11 m ATE on ID06, paper 0.093 m). Prints per-run ATE and `[demo] RESULT: PASS|FAIL` (PASS if every run has ATE RMSE < 0.3 m; init RANSAC is randomized).
- `docker/fetch_data.sh <dir>` downloads PALVIO ID06 (1.9 GB) from Google Drive.

```bash
docker build --progress=plain -f docker/Dockerfile -t osrr/flysoaryun__lf-vio:upstream .
docker build --progress=plain -f docker/Dockerfile.demo -t osrr/flysoaryun__lf-vio:demo .
docker/fetch_data.sh /path/to/palvio
docker run --rm --name osrr_lfvio -e ROS_MASTER_PORT=11350 -v /path/to/palvio:/data:ro osrr/flysoaryun__lf-vio:demo
```

CPU only; no GPU code in the repository.

<!-- osrr-prebuilt-image -->
- Prebuilt image (instead of building): the fork's GitHub Actions workflow (`.github/workflows/osrr-docker.yml`)
  builds this Dockerfile on every push to `osrr-replication` and publishes it as a public package (linux/amd64):
  `docker pull ghcr.io/opensourceroboticsrepos/flysoaryun__lf-vio:demo`
  `docker tag ghcr.io/opensourceroboticsrepos/flysoaryun__lf-vio:demo osrr/flysoaryun__lf-vio:demo`
  then use the same `docker run` command as above. The demo itself still runs locally (data/GPU as noted above).
