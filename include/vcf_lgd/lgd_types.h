#ifndef VCF_LGD_LGD_TYPES_H_
#define VCF_LGD_LGD_TYPES_H_

#include <cmath>
#include <vector>
#include <Eigen/Core>
#include <Eigen/Geometry>

namespace vcf_lgd
{

struct LGDPoint3D
{
  float x;
  float y;
  float z;
  LGDPoint3D() : x(0.0f), y(0.0f), z(0.0f) {}
  LGDPoint3D(float x_, float y_, float z_) : x(x_), y(y_), z(z_) {}
};

// Each directional cell keeps only the median radial distance as the direct
// matching feature. Radial-distance variance is retained only for confidence
// estimation and diagnostics.
struct LGDCellStat
{
  int count;
  float median;
  float variance;
  float confidence; // independently evaluated for this descriptor

  LGDCellStat() : count(0), median(0.0f), variance(0.0f), confidence(0.0f) {}
};

struct LGDDescriptor
{
  int rings;
  int sectors;
  float maxRange;
  int verticalLayerMin;
  int verticalLayerMax;
  int totalPoints;
  int nonEmptyCells;
  float referenceVariance; // mean delta^2 used for per-cell confidence (THIS descriptor)
  // Cached once per descriptor. Diagnostic variance stats do not depend on
  // sector shift or historical match; do NOT recompute during matching.
  float meanVariance;
  float maxVariance;
  std::vector<LGDCellStat> cells;

  LGDDescriptor() : rings(0), sectors(0), maxRange(0.0f), verticalLayerMin(1), verticalLayerMax(0), totalPoints(0), nonEmptyCells(0), referenceVariance(0.0f), meanVariance(0.0f), maxVariance(0.0f) {}
};


struct LGDMatchStats
{
  float totalDifference;          // 1 - confidence-weighted cosine similarity
  float medianDifference;         // unweighted mean normalized median difference (diagnostic)
  float currentMeanVariance;      // RAW variance mean over occupied cells in current descriptor
  float currentMaxVariance;       // RAW variance max over occupied cells in current descriptor
  float historyMeanVariance;      // RAW variance mean over occupied cells in history descriptor
  float historyMaxVariance;       // RAW variance max over occupied cells in history descriptor
  float currentReferenceVariance; // mean variance USED for confidence, current (possibly perturbed) descriptor
  float historyReferenceVariance; // mean variance USED for confidence, historical descriptor
  float bestShiftDeg;
  int supportCells;               // cells nonempty in both descriptors (fixed mode=1)
  int currentOnlyNonEmptyCells;
  int historyOnlyNonEmptyCells;
  int bothEmptyCells;

  LGDMatchStats() :
    totalDifference(0.0f),
    medianDifference(0.0f),
    currentMeanVariance(0.0f),
    currentMaxVariance(0.0f),
    historyMeanVariance(0.0f),
    historyMaxVariance(0.0f),
    currentReferenceVariance(0.0f),
    historyReferenceVariance(0.0f),
    bestShiftDeg(0.0f),
    supportCells(0),
    currentOnlyNonEmptyCells(0),
    historyOnlyNonEmptyCells(0),
    bothEmptyCells(0)
  {}
};

struct Pose3
{
  double stamp;
  Eigen::Isometry3f T;

  Pose3() : stamp(0.0), T(Eigen::Isometry3f::Identity()) {}
};


inline float yawFromIsometry(const Eigen::Isometry3f & T)
{
  const Eigen::Matrix3f & R = T.rotation();
  return std::atan2(R(1, 0), R(0, 0));
}

inline float planarDistance(const Eigen::Isometry3f & a, const Eigen::Isometry3f & b)
{
  const float dx = a.translation().x() - b.translation().x();
  const float dy = a.translation().y() - b.translation().y();
  return std::sqrt(dx*dx + dy*dy);
}

inline float normalizeAngle(float a)
{
  while(a > static_cast<float>(M_PI)) a -= static_cast<float>(2.0 * M_PI);
  while(a < -static_cast<float>(M_PI)) a += static_cast<float>(2.0 * M_PI);
  return a;
}

} // namespace vcf_lgd

#endif
