# M3DGR PR Benchmark

This optional example reproduces the pair-level precision–recall (PR) experiments on the three public indoor sequences of M3DGR. It is separate from the general ROS1 wrapper and is not required for using VCF-LGD in a SLAM system. The benchmark uses the same core descriptor implementation, records all eligible historical pairs, and uses ground truth (GT) to select evaluation frames and assign sample labels, not to compute descriptor similarities.

## 1. Requirements

The tested environment is Ubuntu 18.04, ROS Melodic and GCC 7.5.0. Install the ROS development environment and the following dependencies if needed:

```bash
sudo apt install libeigen3-dev libpcl-dev python-numpy python3-yaml ros-melodic-pcl-ros ros-melodic-pcl-conversions ros-melodic-tf ros-melodic-message-generation ros-melodic-message-runtime
```

Two external resources are required:

- [FAST-LIO2](https://github.com/hku-mars/FAST_LIO): install and compile it independently according to its instructions. It can be located in a separate Catkin workspace; do not copy its source into VCF-LGD. The experimental FAST-LIO2 tree was based on upstream commit `7cc4175de6f8ba2edf34bab02a42195b141027e9` with local modifications. The benchmark was validated with that existing experimental build; the unmodified upstream version has not been independently validated here.
- [M3DGR](https://github.com/sjtuyinjie/M3DGR): download the `Varying-illu01`, `Dynamic01`, and `Occlusion01` indoor ROS bags.

The included `dependencies/` directory supplies ROS1 Livox message-only packages and does not require Livox hardware SDKs. The benchmark also includes the Mid360 point-cloud bridge, pose conversion, FAST-LIO2 launch settings, and PR evaluation code. No additional data-conversion repository is needed. FAST-LIO2's own installation dependencies are the responsibility of its installation procedure.

## 2. Build the benchmark

The example below assumes FAST-LIO2 is already compiled in `~/catkin_ws`, and a clean VCF-LGD source repository is available at `~/VCF-LGD`. Adapt these paths to your installation.

Ensure the following lines are in `~/.bashrc`, in this order, before building the new workspace:

```bash
source /opt/ros/melodic/setup.bash
source ~/catkin_ws/devel/setup.bash
```

Run `source ~/.bashrc` (or open a new terminal), then prepare the workspace:

```bash
mkdir -p ~/vcf_lgd_ws/src
cd ~/vcf_lgd_ws/src
catkin_init_workspace
cp -r ~/VCF-LGD .
chmod +x VCF-LGD/benchmark/vcf_lgd_benchmark/scripts/*.py
cd ~/vcf_lgd_ws
catkin_make --only-pkg-with-deps livox_ros_driver livox_ros_driver2 -j2
catkin_make -DCATKIN_WHITELIST_PACKAGES="" -j2
```

Keep the full repository structure intact. The above procedure builds the included message-only packages in the new workspace; it does not rebuild FAST-LIO2. If a generic-only installation was previously configured, remove `VCF-LGD/benchmark/CATKIN_IGNORE` from the workspace's `src` directory tree before building. Do not copy same-named Livox driver packages into the same workspace. If you intentionally use existing compatible driver packages instead of the supplied message packages, mark the corresponding included package directories with `CATKIN_IGNORE` and omit their names from the first build command (skip that command if neither is needed).

After a successful build, add this line after the FAST-LIO2 workspace setup line in `~/.bashrc`:

```bash
source ~/vcf_lgd_ws/devel/setup.bash
```

Open a new terminal or run `source ~/.bashrc`. Verify that ROS can find the packages:

```bash
rospack find fast_lio
rospack find vcf_lgd_ros
rospack find vcf_lgd_benchmark
rospack find livox_ros_driver
rospack find livox_ros_driver2
rosmsg md5 livox_ros_driver/CustomMsg
rosmsg md5 livox_ros_driver2/CustomMsg
```

The supplied message definitions have matching MD5 sums. With the included message packages, the two Livox package paths should resolve to the new workspace, while `fast_lio` should resolve to its existing installation. On ROS Melodic, the bridge uses the ROS Python environment (normally Python 2), whereas the offline evaluator uses Python 3 and PyYAML.

## 3. Run one sequence

Terminal 1:

```bash
roslaunch vcf_lgd_benchmark vcf_lgd_m3dgr.launch sequence:=Dynamic01
```

Terminal 2 (after the nodes have initialized, from the bag directory):

```bash
rosbag play Dynamic01.bag --clock
```

The main launch automatically includes `fast_lio_m3dgr.launch`, starts the Mid360 bridge and pose converter, and runs the PR experiment node. Simulated time is enabled by default. The generic `vcf_lgd_node` is not started.

| Topic | Purpose |
|---|---|
| `/livox/mid360/lidar` | Raw Livox point messages for FAST-LIO2 and the bridge |
| `/livox/mid360/imu` | IMU data for FAST-LIO2 and gravity alignment |
| `/livox/mid360/points` | Converted local PointCloud2 for VCF-LGD |
| `/Odometry_fastlio_raw` | FAST-LIO2 pose before reference-frame conversion |
| `/Odometry` | Converted LiDAR pose for VCF-LGD |
| `/vrpn_client_node/UGV/pose` | GT for evaluation |

The pose converter uses `livox_frame` as the output child frame, consistent with the original Mid360 cloud frame. The input cloud is not transformed by TF. FAST-LIO2 PCD saving and artificial drift injection are not used in this benchmark.

If FAST-LIO2 is not receiving data, inspect `rostopic info /livox/mid360/lidar` and `rostopic hz /Odometry_fastlio_raw`. If a Livox message-type compatibility problem is confirmed, restart with:

```bash
roslaunch vcf_lgd_benchmark vcf_lgd_m3dgr.launch sequence:=Dynamic01 use_v1_relay:=true
```

The optional relay converts raw V2 messages to V1 while preserving point-level timestamps and other fields. FAST-LIO2 then subscribes to `/livox/mid360/lidar_v1`; the PointCloud2 output for VCF-LGD is unchanged. This fallback is disabled by default; enable it only when necessary. The launch also supports `run_fast_lio:=false` and `run_bridge:=false` if the corresponding standard inputs are already supplied externally.

After playback, allow pending observations to be processed, then stop the launch with Ctrl+C to close the CSV writers normally.

## 4. Compute PR metrics

Run the offline evaluator after the benchmark node has exited:

```bash
rosrun vcf_lgd_benchmark compute_pr_data.py --sequence Dynamic01
```

Repeat Sections 3 and 4 for `Varying-illu01` and `Occlusion01`, using the corresponding sequence name in both commands and playing the matching bag. Restart the launch for each sequence.

The default output directory is `vcf_lgd_benchmark/results/<sequence>/`, relative to the benchmark ROS package (not the terminal working directory). It is created automatically. The four files are:

| File | Contents |
|---|---|
| `lgd_pair_scores.csv` | Raw historical-pair scores, shifts and GT labels |
| `lgd_descriptor_frames.csv` | Per-frame statistics and processing times |
| `lgd_pr_pair_level.csv` | Precision, recall, F1 and counts at distinct score thresholds |
| `lgd_pr_metrics.csv` | Summary metrics, runtime and sample counts |

The first two files are generated by the C++ node; the latter two by the Python evaluator. To use a custom result directory, pass `output_dir:=/your/directory` to the launch and `--output-dir /your/directory` to the evaluator, using the same path. Running the same sequence again overwrites its raw CSVs by default. Generated results are excluded from version control.

Inspect the metrics, for example:

```bash
cat "$(rospack find vcf_lgd_benchmark)/results/Dynamic01/lgd_pr_metrics.csv"
```

Reference PR data and metrics for the three public sequences are provided separately in [`results/`](results/). The corresponding figures are in [`../figures/`](../figures/). These reference files are not overwritten by a normal benchmark run.

## 5. Evaluation protocol

The shared algorithm parameters are in [`../vcf_lgd_ros/config/vcf_lgd.yaml`](../vcf_lgd_ros/config/vcf_lgd.yaml), and the benchmark-specific sampling and labeling settings are in [`vcf_lgd_benchmark/config/evaluation.yaml`](vcf_lgd_benchmark/config/evaluation.yaml).

The benchmark samples descriptors at 1 Hz. Historical pairs separated by less than 10 s are excluded by the candidate time filter. A pair is positive if its GT planar distance is at most 1 m, negative if it is at least 2 m, and ignored otherwise. The label-time exclusion is also 10 s by default; no GT heading filter is applied. The benchmark requires a matched GT pose for each evaluation frame. Neither GT position nor GT orientation enters descriptor construction or similarity calculation.

The C++ node records all eligible historical pair scores without applying the generic node's top-k or similarity threshold. Labels are generated by the C++ node, so changing label or sampling parameters requires rerunning the benchmark. The Python evaluator uses the stored labels and all distinct finite scores, handles equal scores jointly, and computes the original trapezoidal PR-AUC, Max F1, R@100P and other metrics.

Processing time is measured after input selection, point conversion and GT association, through descriptor construction, confidence evaluation and historical comparisons with matching diagnostics. Candidate sorting, label generation, CSV writing, FAST-LIO2 and ICP are excluded. The evaluator reports the mean time for frames with historical candidates and for all descriptor frames separately.

## 6. Reference results and scope

| Sequence | AUC | R@100P (%) |
|---|---:|---:|
| Varying-illu01 | 0.963034 | 56.53 |
| Dynamic01 | 0.917682 | 32.74 |
| Occlusion01 | 0.932107 | 48.52 |

R@100P is the maximum recall at 100% precision. All three public sequences were replayed in the tested ROS Melodic environment with the existing experimental FAST-LIO2 build and the included Livox message packages. The reported AUC and R@100P agree with the original experiments. Runtime may differ across computers and software environments. The unmodified upstream FAST-LIO2 and its standalone build with the supplied message-only packages have not been tested here. This release does not reproduce the self-collected sequences, drift-injection ablation, or RTAB-Map system-level experiments.
