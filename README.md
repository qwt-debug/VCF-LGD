# VCF-LGD

**VCF-LGD: A LiDAR Loop Closure Detection Method Based on a Virtual Coordinate Frame**

VCF-LGD is a LiDAR-based loop closure candidate retrieval method designed for indoor environments with similar geometric structures, sparse geometric features, and heading changes. It uses an orientation prior to express local point clouds in a virtual coordinate frame whose origin remains at the robot reference point. Median radial distances are encoded in spherical directional bins, and radial-variance-based confidence is used to weight descriptor matching. A limited yaw perturbation search compensates for orientation estimation errors.

The repository provides an independent C++ implementation, a general ROS1 interface, and an optional benchmark on the M3DGR dataset using FAST-LIO2. It outputs candidate similarities and yaw corrections; geometric verification (e.g., ICP), loop constraint construction, and pose graph optimization are left to the host SLAM system.

## Results on M3DGR

Precision–recall (PR) curves of VCF-LGD on three public indoor sequences:

| Varying-illu01 | Dynamic01 | Occlusion01 |
| :---: | :---: | :---: |
| ![Varying-illu01 PR curve](figures/lgd_pr_Varying-illu01.png) | ![Dynamic01 PR curve](figures/lgd_pr_Dynamic01.png) | ![Occlusion01 PR curve](figures/lgd_pr_Occlusion01.png) |

| Sequence | AUC | Max F1 | R@100P (%) |
| --- | ---: | ---: | ---: |
| Varying-illu01 | 0.963034 | 0.884104 | 56.53 |
| Dynamic01 | 0.917682 | 0.834807 | 32.74 |
| Occlusion01 | 0.932107 | 0.841410 | 48.52 |

R@100P denotes the maximum recall at 100% precision. The results are obtained using pair-level evaluation over all eligible historical descriptor pairs, rather than only the top-ranked candidates. The PR curve data and detailed metrics are available in [benchmark/results/](benchmark/results/).

## Usage

| Usage | Software requirements | Input |
| --- | --- | --- |
| Direct C++ integration | C++14, Eigen3, CMake | Local point cloud and corresponding orientation |
| General ROS1 integration | ROS1, PCL, Eigen3, C++14 | `PointCloud2` (or `LaserScan`) and `Odometry`; optional `Imu` |
| M3DGR benchmark | ROS1 wrapper dependencies, FAST-LIO2, Livox message definitions, Python 3 and PyYAML | M3DGR indoor ROS bags with ground truth |

The core algorithm is independent of ROS, FAST-LIO2, Livox drivers, M3DGR, and ground truth. The general ROS node does not subscribe to ground truth or write CSV files. Dataset-specific interfaces and PR evaluation are confined to the optional benchmark.

### 1. Direct C++ integration

Install a C++14-compatible compiler, CMake and Eigen3 (`libeigen3-dev` on Ubuntu). Build from the repository root:

```bash
mkdir -p build
cd build
cmake .. -DCMAKE_BUILD_TYPE=Release
make -j2
```

Optionally, run the regression tests:

```bash
ctest --output-on-failure
```

To integrate the algorithm into your own application, link the `vcf_lgd_core` library or compile `src/lgd_descriptor.cpp` directly with the repository's `include/` directory and Eigen include paths. The following code illustrates descriptor construction and pairwise matching using the existing API; it is not a standalone executable.

```cpp
#include <vcf_lgd/lgd_descriptor.h>
using namespace vcf_lgd;

// Local points in metres, expressed in the robot/LiDAR reference frame.
// R rotates points into a consistent virtual orientation reference.
// No global translation is applied.
LGDDescriptor makeDescriptor(const std::vector<LGDPoint3D>& points,
                             const Eigen::Matrix3f& R) {
    auto d = buildLGDDescriptor(points, R, 0.0f, 30, 60, 80.0f, 1, 30);
    evaluateLGDConfidence(d, 2.0f, 0.2f);
    return d;
}

// Both descriptors must use the same binning and orientation reference.
void match(const LGDDescriptor& current, const LGDDescriptor& history,
           float& score, float& correction_deg) {
    score = -1.0f;
    int best_shift = 0;
    for (int j = -3; j <= 3; ++j) {
        const float s = compareLGDDescriptors(current, history, nullptr,
            LGDConfidencePairMode::kMin, true, j);
        if (s > score) { score = s; best_shift = j; }
    }
    correction_deg = best_shift * (360.0f / current.sectors);
}
```

The example uses the benchmark settings of 60 horizontal sectors, 30 vertical layers, and three perturbation steps on either side of the original descriptor (6° per step). A positive shift rotates the current descriptor in the positive azimuth direction: history sector `h` is compared with current sector `(h - j) mod U`, where `U` is the number of horizontal sectors. The correction is about the virtual frame's vertical axis, not necessarily the local sensor z-axis. Apply it consistently with your registration convention. A score of zero is returned when there are no usable common bins.

For loop closure candidate retrieval, maintain a database of historical descriptors and exclude temporally adjacent observations. Perform geometric verification before accepting a loop constraint.

### 2. General ROS1 integration

The `vcf_lgd_ros` package provides a general ROS1 node that receives local point clouds and odometry, associates them by timestamp, maintains historical descriptors, and publishes loop closure candidates containing frame IDs, timestamps, similarity scores and yaw corrections.

It can be used with other datasets, live LiDAR sensors and different odometry algorithms, provided that input timestamps and coordinate frames are consistent. Users can create their own launch files and configure the algorithm parameters in `vcf_lgd_ros/config/vcf_lgd.yaml`. Neither FAST-LIO2 nor M3DGR is required.

See [vcf_lgd_ros/README.md](vcf_lgd_ros/README.md) for installation, ROS topics, parameters and launch configuration.

### 3. Reproduce the M3DGR benchmark

The optional benchmark uses [FAST-LIO2](https://github.com/hku-mars/FAST_LIO) and the [M3DGR dataset](https://github.com/sjtuyinjie/M3DGR) as an example application of VCF-LGD. Install FAST-LIO2 independently and download the M3DGR sequences. FAST-LIO2 may reside in a separate catkin workspace.

The repository includes the necessary M3DGR point cloud conversion, Livox message-only packages (when needed), FAST-LIO2 launch configuration, pose conversion and PR evaluation scripts. The benchmark node shares the same core algorithm as the general ROS node but records all eligible descriptor pairs for offline evaluation. Ground truth is used for evaluation frame selection and sample labels, not for descriptor construction or similarity calculation.

See [benchmark/README.md](benchmark/README.md) for workspace preparation, data playback and PR evaluation.

## Repository structure

```text
VCF-LGD/
├── include/vcf_lgd/          # Core API and data structures
├── src/                      # Core descriptor implementation
├── vcf_lgd_ros/              # General ROS1 wrapper and configuration
├── benchmark/
│   ├── vcf_lgd_benchmark/    # M3DGR experiment and PR evaluation
│   ├── dependencies/         # Optional Livox message-only packages
│   └── results/              # Reference PR data and metrics
├── figures/                  # VCF-LGD PR curves
├── tests/                    # Regression tests
├── CMakeLists.txt
├── README.md
└── LICENSE
```

## Tested environment

The independent C++ core and ROS1 packages have been tested on Ubuntu 18.04 with GCC 7.5.0 and ROS Melodic. The core regression tests passed, candidate publication from the general ROS node was verified, and the PR benchmark was reproduced on all three M3DGR sequences using an existing FAST-LIO2 installation in a separate workspace. Other ROS distributions and unmodified upstream FAST-LIO2 configurations have not been independently validated in this release.

## Citation

Citation information will be provided once the paper is published.

## License

VCF-LGD is released under the BSD 3-Clause License.
See [LICENSE](LICENSE) for details.

The included Livox message definitions retain their
respective upstream MIT licenses.
