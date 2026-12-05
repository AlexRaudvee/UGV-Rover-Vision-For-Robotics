# Session 3 offline 3D mapping

The workflow extracts timestamped, rectified RGB frames from a ROS 2 bag,
then runs CPU COLMAP Structure from Motion. It uses the RGB projection
matrix from the recorded camera calibration and keeps those intrinsics fixed
during reconstruction.

## Run on a recording

Install COLMAP, ROS 2 Humble's Python rosbag tools and CV Bridge, and the MCAP
plugin if the recording uses MCAP. Source ROS before extraction.

```bash
source /opt/ros/humble/setup.bash
python3 scripts/lab3/offline_sfm.py extract \
  runs/assignment3/visualisationlab_v5.mcap runs/assignment3/sfm_supplied_frames --hz 1
python3 scripts/lab3/offline_sfm.py reconstruct \
  runs/assignment3/sfm_supplied_frames runs/assignment3/sfm_supplied
```

Use new output directories for each run. For your own recording, provide the
bag path and adjust `--storage`, `--image-topic`, and `--info-topic` as needed.
Use a higher extraction rate if consecutive frames have too little overlap.
The RGB topic must be rectified and match the projection matrix and optical
frame in the selected CameraInfo topic.

## Outputs

- `frames.csv` associates each extracted image with its bag and sensor timestamps.
- `camera.json` contains the calibrated pinhole intrinsics and extraction settings.
- `sparse/` holds all the reconstructed components.
- `point_cloud.ply` contains the colored sparse points of the component with the most registered images.
- `camera_poses.csv` contains the camera centers in reconstruction coordinates
  and the COLMAP world-to-camera quaternions in (w,x,y,z) order.
- `summary.json` reports how many images were registered and how many points
  were triangulated in the exported component.

Monocular SfM yields a sparse reconstruction in arbitrary units and an
arbitrary orientation. Map scale and floor alignment need additional
information before using it as a metric occupancy map.

## RGB-D SLAM with RTAB-Map

For bags with aligned, rectified RGB and depth, the RGB-D workflow exports a
metric point cloud and optimized camera poses. Install RTAB-Map's ROS 2 odometry
and SLAM packages and its standalone export tool, then source ROS. The default
topics are the OAK RGB image, aligned depth and RGB calibration. The camera
transform must be present in the bag's `/tf_static`.

```bash
bash scripts/lab3/rtabmap_rgbd.sh \
  runs/assignment3/visualisationlab_v5.mcap runs/assignment3/rtabmap_visual
```

The default run estimates odometry from RGB-D. If a recording also includes a
reliable odometry topic, the following variant uses those recorded poses as
motion estimates while RTAB-Map builds and optimizes the RGB-D map. This is an
odometry-assisted reconstruction.

```bash
RGBD_ODOM_TOPIC=/rtabmap/icp_odom bash scripts/lab3/rtabmap_rgbd.sh \
  runs/assignment3/visualisationlab_v5.mcap runs/assignment3/rtabmap_icp
```

Each run needs a fresh output directory with an existing parent. An optional
third argument sets playback speed and defaults to 1. The script runs on an
isolated local ROS domain and replays mapping inputs only. It saves the
RTAB-Map database, colored PLY cloud, optimized camera pose file, and logs.
For a bag with different names, set `RGBD_RGB_TOPIC`, `RGBD_DEPTH_TOPIC`,
`RGBD_INFO_TOPIC`, and `RGBD_BASE_FRAME` as appropriate.
