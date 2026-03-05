# FUTURE.md — image_pipeline

> ROS2 metapackage that bridges raw camera images to higher-level vision processing — debayering, rectification, depth processing, stereo disparity, calibration, and viewing utilities.
> Last updated: 2026-03-05

## Purpose
Fills the gap between raw camera driver output and computer vision subsystems. Provides a standard processing pipeline: raw → debayer → rectify → depth/stereo → pointcloud. Upstream of any perception package in the stack.

## Sub-Packages

| Package | Description |
|---------|-------------|
| `image_pipeline` | Top-level metapackage (no nodes, just groups the others) |
| `camera_calibration` | Python tool for monocular/stereo camera calibration (checkerboard/circle) |
| `depth_image_proc` | Converts depth images to metric, pointclouds (XYZ/XYZI/XYZRGB), registers depth to color |
| `image_proc` | Debayer, rectify, crop, resize, edge-aware operations on monocular images |
| `image_publisher` | Publishes image files (static or directory) as ROS topics |
| `image_rotate` | Rotates images based on IMU or fixed angle |
| `image_view` | Display, save, record images and stereo disparity (GUI nodes) |
| `stereo_image_proc` | Stereo rectification, disparity estimation, stereo pointcloud generation |
| `tracetools_image_pipeline` | LTTng tracepoint instrumentation for pipeline latency profiling |

## Nodes

### image_proc
| Node | Plugin | Purpose |
|------|--------|---------|
| `debayer_node` | `image_proc::DebayerNode` | Converts raw Bayer image to mono/color |
| `rectify_mono_node` | `image_proc::RectifyNode` | Rectifies mono image using camera_info |
| `rectify_color_node` | `image_proc::RectifyNode` | Rectifies color image using camera_info |
| `crop_decimate_node` | `image_proc::CropDecimateNode` | Crop + decimate |
| `crop_non_zero_node` | `image_proc::CropNonZeroNode` | Crop to bounding box of non-zero pixels |
| `resize_node` | `image_proc::ResizeNode` | Resizes image |

### depth_image_proc
| Node | Purpose |
|------|---------|
| `PointCloudXyzNode` | Depth → XYZ pointcloud |
| `PointCloudXyzRadialNode` | Radial depth → XYZ pointcloud |
| `PointCloudXyziNode` | Depth+intensity → XYZI pointcloud |
| `PointCloudXyzrgbNode` | Depth+RGB → XYZRGB pointcloud |
| `ConvertMetricNode` | Raw depth (uint16) → metric float depth |
| `CropForemostNode` | Keeps closest depth pixel in each 2D bin |
| `DisparityNode` | Depth → disparity image |
| `RegisterNode` | Registers depth image to another camera frame |

### stereo_image_proc
| Node | Purpose |
|------|---------|
| `DisparityNode` | Computes stereo disparity (SGM/BM) |
| `PointCloudNode` | Disparity → 3D pointcloud |

### image_publisher
| Node | Purpose |
|------|---------|
| `ImagePublisherNode` | Publishes images from file/directory to a topic |

### image_rotate
| Node | Purpose |
|------|---------|
| `ImageRotateNode` | Rotates image stream (IMU-based or fixed) |

### image_view
| Node | Purpose |
|------|---------|
| `ImageViewNode` | Display live image stream (OpenCV GUI) |
| `DisparityViewNode` | Visualize disparity map |
| `ImageSaverNode` | Save images to disk on trigger |
| `ExtractImagesNode` | Extract frames at interval |
| `VideoRecorderNode` | Record image stream to video file |
| `StereoViewNode` | Display stereo pair |

## Design Pattern

**Composable node container pattern** (image_proc, depth_image_proc, stereo_image_proc):

All processing nodes are ROS2 composable nodes (`rclcpp_components`). They can be loaded into an existing container or launch their own:

```python
# image_proc.launch.py pattern — reuse across pipeline:
ComposableNodeContainer(
    condition=LaunchConfigurationEquals('container', ''),
    name='image_proc_container',
    package='rclcpp_components',
    executable='component_container',
    composable_node_descriptions=[...],
)
LoadComposableNodes(
    condition=LaunchConfigurationNotEquals('container', ''),
    composable_node_descriptions=[...],
    target_container=LaunchConfiguration('container'),
)
```

Pass `container:=<name>` to compose into a shared container (zero-copy intraprocess comms).

**camera_calibration**: Python script-based tool (`cameracalibrator.py`), not a persistent node. Run standalone, outputs `calibration.yaml`.

## ROS Interfaces

### image_proc — Key Topics
| Topic | Type | Direction | Notes |
|-------|------|-----------|-------|
| `image_raw` | `sensor_msgs/Image` | Sub | Raw (possibly Bayer) image |
| `camera_info` | `sensor_msgs/CameraInfo` | Sub | Camera calibration |
| `image_mono` | `sensor_msgs/Image` | Pub | Debayered mono |
| `image_color` | `sensor_msgs/Image` | Pub | Debayered color |
| `image_rect` | `sensor_msgs/Image` | Pub | Rectified mono |
| `image_rect_color` | `sensor_msgs/Image` | Pub | Rectified color |

### depth_image_proc — Key Topics
| Topic | Type | Direction | Notes |
|-------|------|-----------|-------|
| `image_rect` | `sensor_msgs/Image` | Sub | Rectified depth image |
| `camera_info` | `sensor_msgs/CameraInfo` | Sub | Depth camera calibration |
| `points` | `sensor_msgs/PointCloud2` | Pub | Output pointcloud |
| `rgb/image_rect_color` | `sensor_msgs/Image` | Sub | (XYZRGB only) Color image |
| `depth_registered/image_rect` | `sensor_msgs/Image` | Pub | (register node) |

### stereo_image_proc — Key Topics
| Topic | Type | Direction | Notes |
|-------|------|-----------|-------|
| `left/image_rect` | `sensor_msgs/Image` | Sub | Rectified left image |
| `right/image_rect` | `sensor_msgs/Image` | Sub | Rectified right image |
| `left/camera_info` / `right/camera_info` | `sensor_msgs/CameraInfo` | Sub | |
| `disparity` | `stereo_msgs/DisparityImage` | Pub | |
| `points2` | `sensor_msgs/PointCloud2` | Pub | |

### Parameters (Notable)
| Package | Param | Default | Description |
|---------|-------|---------|-------------|
| image_proc | `debayer` | auto | Debayer algorithm (auto/bilinear/edgeaware/edgeaware_avg) |
| image_proc | `interpolation` | 1 | Rectification interpolation (cv::INTER_*) |
| depth_image_proc | `queue_size` | 5 | Subscriber queue depth |
| stereo_image_proc | `stereo_algorithm` | 0 | 0=BM, 1=SGBM |

## Launch Files

```bash
# image_proc (monocular pipeline)
ros2 launch image_proc image_proc.launch.py namespace:=/camera container:=''

# depth → pointcloud
ros2 launch depth_image_proc point_cloud_xyz.launch.py

# stereo pipeline
ros2 launch stereo_image_proc stereo_image_proc.launch.py

# camera calibration (run standalone)
ros2 run camera_calibration cameracalibrator --size 8x6 --square 0.108 \
  image:=/camera/image_raw camera:=/camera
```

## Config Files
- `camera_calibration/rosdoc.yaml`, `image_view/rosdoc.yaml`: rosdoc build config only, not runtime.
- `image_proc/test/test_bayer.xml`, `test_rectify.xml`: test launch files.

## Key Dependencies

| Dependency | Usage |
|------------|-------|
| `image_transport` | Compressed/raw transport layer for all image pub/sub |
| `image_geometry` | Camera model math (projection, rectification) |
| `cv_bridge` | ROS↔OpenCV conversion |
| `libopencv-dev` | Debayer, rectification, disparity algorithms |
| `message_filters` | Time-synchronized subscriber pairs (depth+rgb, stereo L+R) |
| `tracetools_image_pipeline` | Optional LTTng tracepoints; compile-time disabled if LTTng absent |

## Build Notes

Standard `ament_cmake` for C++ packages, `ament_python` for `camera_calibration`.

```bash
colcon build --packages-up-to image_pipeline
```

`tracetools_image_pipeline` requires LTTng userspace library (`liblttng-ust-dev`) for tracing support; falls back gracefully if absent.

## Known Issues

| Severity | Description |
|----------|-------------|
| Info | This is an upstream community package (ros-perception/image_pipeline). Avoid modifying source — prefer remapping/composition. Pin to a release tag for stability. |
| Info | `image_view` nodes require a display (X server). Do not launch on headless systems without `DISPLAY` set or a virtual framebuffer. |
| Low | `camera_calibration` is Python-only and requires OpenCV with GUI support (`python3-opencv` with GTK). |
