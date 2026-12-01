# VCF-LGD ROS1 Integration

`vcf_lgd_ros` is a general ROS1 wrapper for VCF-LGD. It receives local point clouds and estimated poses, manages historical descriptors, and publishes loop candidates. It is independent of specific datasets and odometry algorithms. It does not require ground truth, write CSV files, perform PR evaluation, or provide ICP verification and pose graph optimization.

## 1. Installation

The tested environment is Ubuntu 18.04 with ROS Melodic and GCC 7.5.0. With a ROS Melodic development environment installed, install the required dependencies:

```bash
sudo apt install libeigen3-dev libpcl-dev ros-melodic-pcl-ros ros-melodic-pcl-conversions ros-melodic-tf ros-melodic-message-generation ros-melodic-message-runtime
```

Place the entire VCF-LGD repository in the `src` directory of a Catkin workspace. The following example assumes the repository has been downloaded to `~/VCF-LGD`:

```bash
source /opt/ros/melodic/setup.bash
mkdir -p ~/vcf_lgd_ws/src
cd ~/vcf_lgd_ws/src
catkin_init_workspace
cp -r ~/VCF-LGD .
touch VCF-LGD/benchmark/CATKIN_IGNORE
cd ~/vcf_lgd_ws
catkin_make -j2
```

Keep the repository structure intact: the ROS package uses the shared core source outside its package directory. Use a clean source copy without build artifacts. `CATKIN_IGNORE` is a local marker that excludes the optional benchmark and its Livox packages from this build. Remove it if you later want to build the benchmark. No FAST-LIO2 or M3DGR installation is required for this wrapper.

Add the following line to `~/.bashrc` after the ROS and any required underlay workspace setup lines (once the build succeeds):

```bash
source ~/vcf_lgd_ws/devel/setup.bash
```

Open a new terminal or run `source ~/.bashrc`. If using an existing Catkin workspace, adapt the paths and avoid duplicate ROS package names within the same workspace.

## 2. ROS interfaces

| Private parameter / topic | Message type | Default |
|---|---|---|
| `points_topic` | `sensor_msgs/PointCloud2` | `/points` |
| `odom_topic` | `nav_msgs/Odometry` | `/Odometry` |
| `scan_topic` (alternative input) | `sensor_msgs/LaserScan` | `/scan` |
| `imu_topic` (optional) | `sensor_msgs/Imu` | `/imu/data` |
| `~loop_candidates` (output) | `vcf_lgd_ros/LoopCandidates` | `/vcf_lgd_node/loop_candidates` |

Set `input_type` to `pointcloud2` (default) or `laserscan`. Supply local sensor observations, not point clouds already expressed in a global map. The odometry orientation must correspond to the reference frame of the points relative to a consistent odometry world frame.

- With `transform_input_to_base: true` (default), the node uses TF to transform points into `frame_id` (default: `base_link`). The odometry `child_frame_id` must match this target frame.
- With `transform_input_to_base: false`, no point transformation is applied. The odometry `child_frame_id` must match the incoming cloud or scan `header.frame_id`.

A frame-name mismatch causes the query to be skipped. Ensure that the actual sensor extrinsics are correct; matching frame names alone do not establish geometric consistency. Use consistent timestamps and clocks. The node associates observations with a timestamped odometry cache using interpolation or the nearest available pose. Default settings are 1 Hz fixed-grid descriptor sampling, a 10 s odometry cache, a 0.10 s maximum association time difference, and a pending queue of 200 selected observations.

Gravity alignment is disabled by default. If enabled with `enable_gravity_alignment`, supply IMU acceleration data, the correct IMU-to-reference rotation, and a suitable startup acceleration window. Restart the node when replaying a bag from the beginning or resetting the odometry reference.

### Candidate output

Each accepted query publishes a `LoopCandidates` message, including an empty candidate array if no match satisfies the retrieval criteria. Each `LoopCandidate` contains:

| Field | Description |
|---|---|
| `current_id`, `historical_id` | Current and historical descriptor IDs |
| `current_stamp`, `historical_stamp` | Observation timestamps |
| `similarity` | Best descriptor similarity |
| `best_shift` | Signed optimal perturbation step |
| `best_angle_deg` | Corresponding angle in degrees |

IDs are local to the node instance and start at 1. Use timestamps to associate candidates with your SLAM keyframes. The default retrieval settings are top 3 candidates, similarity >= 0.98, and at least 10 s temporal separation. Candidates are sorted by descending similarity, with historical ID as the tie-breaker. The perturbation angle is defined about the virtual reference's vertical axis, not necessarily the sensor's local z axis. The caller is responsible for geometric verification, relative pose estimation, and loop constraints.

## 3. Run with your own data

Start `roscore` in one terminal. Start your sensor or dataset publisher and odometry separately. For bag replay, set `/use_sim_time` to `true` before starting the processing nodes and play the bag with `--clock`; for live data use `false`.

In another terminal, load the algorithm configuration and run the node (replace the example topics and frame with your actual ones):

```bash
rosparam load "$(rospack find vcf_lgd_ros)/config/vcf_lgd.yaml" /vcf_lgd_node
rosrun vcf_lgd_ros vcf_lgd_node \
    _points_topic:=/your_points \
    _odom_topic:=/your_odom \
    _frame_id:=lidar \
    _transform_input_to_base:=false
```

Inspect the output:

```bash
rostopic echo /vcf_lgd_node/loop_candidates
```

You can also create a launch file in your own ROS package or under `vcf_lgd_ros/launch/` to connect VCF-LGD to your dataset, sensor, and odometry. For example:

```xml
<launch>
  <node pkg="vcf_lgd_ros" type="vcf_lgd_node" name="vcf_lgd_node" output="screen">
    <rosparam command="load" file="$(find vcf_lgd_ros)/config/vcf_lgd.yaml"/>
    <param name="points_topic" value="/your_points"/>
    <param name="odom_topic" value="/your_odom"/>
    <param name="frame_id" value="lidar"/>
    <param name="transform_input_to_base" value="false"/>
    <param name="descriptor_frame_rate" value="1.0"/>
  </node>
</launch>
```

This is a configuration example, not an additional supplied launch file.

## 4. Main parameters

Algorithm settings are in [`config/vcf_lgd.yaml`](config/vcf_lgd.yaml). The sampling rate and other ROS input settings can be set as private node parameters.

| Parameter | Default | Meaning |
|---|---:|---|
| `lgd_sectors` | 60 | Horizontal directional bins |
| `lgd_vertical_layers` | 30 | Vertical directional bins |
| `lgd_max_range` | 80.0 | Maximum descriptor range (m) |
| `lgd_virtual_rotation_mode` | `full_3d` | Virtual frame rotation mode |
| `lgd_vertical_layer_min/max` | 1 / 30 | Included vertical layer indices |
| `lgd_perturbation_half_steps` | 3 | Perturbation steps on each side |
| `lgd_variance_weight_c` | 2.0 | Confidence coefficient beta |
| `lgd_confidence_eta` | 0.2 | Confidence enhancement coefficient alpha |
| `descriptor_frame_rate` | 1.0 | Descriptor sampling rate (Hz) |
| `candidate_min_time_diff` | 10.0 | Minimum historical separation (s) |
| `top_k` | 3 | Maximum number of published candidates |
| `similarity_threshold` | 0.98 | Minimum candidate similarity |

The confidence combination is fixed to the minimum rule used in the paper. Each azimuth shift corresponds to `360 / lgd_sectors` degrees (6 degrees by default). The YAML also exposes range/height filters, optional voxel downsampling, and frame-index exclusions. The search scans the historical descriptor database, so its cost grows with database size. Restart the node when changing descriptor geometry or the reference frame.

The `top_k` and `similarity_threshold` settings apply to this wrapper only. For the optional all-pairs PR experiment, see [the benchmark guide](../benchmark/README.md).
