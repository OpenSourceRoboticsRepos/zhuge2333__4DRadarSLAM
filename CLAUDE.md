# CLAUDE.md

4DRadarSLAM: graph SLAM for a 4D imaging radar (Oculii Eagle), ICRA 2023. ROS 1 catkin package `radar_graph_slam`, derived from hdl_graph_slam.

## Architecture

Three nodelets in one manager (`launch/radar_graph_slam.launch`, `config/params.yaml`):

- `apps/preprocessing_nodelet.cpp`: `/radar_enhanced_pcl` (sensor_msgs/PointCloud) to the Livox lidar frame (calibration hard-coded), ego velocity from Doppler, distance/voxel/radius filters, `/filtered_points`.
- `apps/scan_matching_odometry_nodelet.cpp`: scan-to-keyframe registration, `/odom`. Method chosen by `registration_method` in `src/radar_graph_slam/registrations.cpp`; FAST_APDGICP comes from the separate package `fast_apdgicp`.
- `apps/radar_graph_slam_nodelet.cpp`: keyframes every 2 m, g2o pose graph on a wall-clock timer (2 s), loop closure with intensity scan context (`loop_detector.cpp`, off by default), optional GPS and barometer edges.

Publishing `output_aftmapped` on `/command` writes the optimised keyframe poses to `/home/zhuge/stamped_pose_graph_estimate.txt` (path fixed in the source); `time` prints median times.

## Dependencies

`fast_apdgicp`, `barometer_bmp388` (both from github.com/zhuge2333), `ndt_omp`, libg2o, GTSAM, PCL, OpenCV.

## Docker replication

- `Dockerfile`: Noetic, all dependencies pinned, two small patches (`docker/patches/`, upstream PRs #18 and #19).
- `docker/fetch_data.sh <data>`: the authors' `cp` bag and ground truth.
- `docker/demo/make_launch.py`: headless copy of the upstream launch file. `run_demo.py`: runs and checks. `evaluate.py`: rpg_trajectory_evaluation plus a cross-check.

```
docker build -t osrr/zhuge2333__4dradarslam:demo .
docker run --rm --cpus=3 -e RUNS=3 -v <data>:/data:ro osrr/zhuge2333__4dradarslam:demo
```
