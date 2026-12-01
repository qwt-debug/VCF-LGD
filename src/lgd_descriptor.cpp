#include <vcf_lgd/lgd_descriptor.h>

#include <algorithm>
#include <cmath>
#include <limits>

namespace vcf_lgd
{

float computePercentile(const std::vector<float> & sortedValues, float percentile)
{
  if(sortedValues.empty())
  {
    return 0.0f;
  }
  if(sortedValues.size() == 1)
  {
    return sortedValues.front();
  }
  const float p = std::max(0.0f, std::min(100.0f, percentile));
  const float position = (p / 100.0f) * static_cast<float>(sortedValues.size() - 1);
  const int lower = static_cast<int>(std::floor(position));
  const int upper = static_cast<int>(std::ceil(position));
  if(lower == upper)
  {
    return sortedValues[lower];
  }
  const float ratio = position - static_cast<float>(lower);
  return sortedValues[lower] * (1.0f - ratio) + sortedValues[upper] * ratio;
}


LGDDescriptor buildLGDDescriptor(
    const std::vector<LGDPoint3D> & points,
    const Eigen::Matrix3f & robotToVirtualRotation,
    float angleOffsetRad,
    int rings,
    int sectors,
    float maxRange,
    int verticalLayerMin,
    int verticalLayerMax,
    bool computeRadialVariance)
{
  LGDDescriptor out;
  if(rings <= 0 || sectors <= 0 || maxRange <= 0.0f)
  {
    return out;
  }

  out.rings = rings;
  out.sectors = sectors;
  out.maxRange = maxRange;
  out.cells.resize(static_cast<size_t>(rings * sectors));

  struct LGDCellAccum
  {
    std::vector<float> radii;
  };

  const int cellCount = rings * sectors;
  std::vector<LGDCellAccum> accum(static_cast<size_t>(cellCount));

  // Partition the complete [0, pi] vertical domain first, then keep the
  // selected 1-based CLOSED interval [verticalLayerMin, verticalLayerMax].
  const int selectedLayerMin = std::max(1, std::min(rings, verticalLayerMin));
  const int requestedLayerMax = verticalLayerMax <= 0 ? rings : verticalLayerMax;
  const int selectedLayerMax = std::max(selectedLayerMin, std::min(rings, requestedLayerMax));
  out.verticalLayerMin = selectedLayerMin;
  out.verticalLayerMax = selectedLayerMax;

  const float dPhi = static_cast<float>(2.0 * M_PI) / static_cast<float>(sectors);
  const float dPsi = static_cast<float>(M_PI) / static_cast<float>(rings);

  // First rotate points from robot coordinates into the virtual coordinate
  // frame, then apply the perturbation descriptor's small yaw offset about +Z.
  const float c = std::cos(angleOffsetRad);
  const float s = std::sin(angleOffsetRad);

  for(size_t i=0; i<points.size(); ++i)
  {
    const Eigen::Vector3f pv = robotToVirtualRotation * Eigen::Vector3f(points[i].x, points[i].y, points[i].z);
    const float x = c * pv.x() - s * pv.y();
    const float y = s * pv.x() + c * pv.y();
    const float z = pv.z();
    const float r = std::sqrt(x*x + y*y + z*z);
    if(!std::isfinite(r) || r <= 0.0f || r > maxRange)
    {
      continue;
    }

    float phi = std::atan2(y, x);
    if(phi < 0.0f)
    {
      phi += static_cast<float>(2.0 * M_PI);
    }

    // Standard spherical polar angle theta measured down from virtual +Z.
    const float xy = std::sqrt(x*x + y*y);
    float theta = std::atan2(xy, z);
    theta = std::max(0.0f, std::min(static_cast<float>(M_PI) - 1e-6f, theta));

    const int vIndex = std::min(rings - 1, static_cast<int>(std::floor(theta / dPsi)));
    const int hIndex = std::min(sectors - 1, static_cast<int>(std::floor(phi / dPhi)));
    const int cellIndex = vIndex * sectors + hIndex;
    accum[static_cast<size_t>(cellIndex)].radii.push_back(r);
  }

  for(int idx=0; idx<cellCount; ++idx)
  {
    const int verticalLayerOneBased = idx / sectors + 1;
    if(verticalLayerOneBased < selectedLayerMin || verticalLayerOneBased > selectedLayerMax)
    {
      continue;
    }

    LGDCellStat & cell = out.cells[static_cast<size_t>(idx)];
    LGDCellAccum & a = accum[static_cast<size_t>(idx)];
    cell.count = static_cast<int>(a.radii.size());
    out.totalPoints += cell.count;
    if(cell.count == 0)
    {
      continue;
    }
    ++out.nonEmptyCells;

    // Median radial distance is the only feature used for direct matching.
    std::sort(a.radii.begin(), a.radii.end());
    cell.median = computePercentile(a.radii, 50.0f);

    // w/o CW: this entire branch is skipped. No radial mean/variance is
    // calculated, including for any of the perturbed query descriptors.
    if(computeRadialVariance)
    {
      // Population variance used ONLY to calculate confidence weights.
      double mean = 0.0;
      for(size_t k=0; k<a.radii.size(); ++k)
      {
        mean += static_cast<double>(a.radii[k]);
      }
      mean /= static_cast<double>(a.radii.size());

      double variance = 0.0;
      for(size_t k=0; k<a.radii.size(); ++k)
      {
        const double d = static_cast<double>(a.radii[k]) - mean;
        variance += d*d;
      }
      variance /= static_cast<double>(a.radii.size());
      cell.variance = static_cast<float>(std::max(0.0, variance));
    }
  }

  return out;
}

// Confidence evaluation is a single-descriptor module, entirely independent
// of the candidate retrieval and matching stages.
void evaluateLGDConfidence(
    LGDDescriptor & descriptor,
    float varianceWeightC,
    float confidenceEta)
{
  const double c = (std::isfinite(varianceWeightC) && varianceWeightC > 0.0f) ?
      static_cast<double>(varianceWeightC) : 0.0;
  const double eta = (std::isfinite(confidenceEta) && confidenceEta >= 0.0f) ?
      static_cast<double>(confidenceEta) : 0.15;

  descriptor.referenceVariance = 0.0f;
  descriptor.meanVariance = 0.0f;
  descriptor.maxVariance = 0.0f;

  // Once per descriptor: the occupied-cell statistics are independent of yaw
  // perturbation and of every historical comparison.
  double sum = 0.0;
  size_t n = 0;
  float maxVariance = 0.0f;
  for(size_t i=0; i<descriptor.cells.size(); ++i)
  {
    const LGDCellStat & cell = descriptor.cells[i];
    if(cell.count == 0) continue;
    const float v = std::max(0.0f, cell.variance);
    sum += static_cast<double>(v);
    maxVariance = std::max(maxVariance, v);
    ++n;
  }
  if(n > 0)
  {
    descriptor.meanVariance = static_cast<float>(sum / static_cast<double>(n));
    descriptor.maxVariance = maxVariance;
  }

  if(c == 0.0)
  {
    for(size_t i=0; i<descriptor.cells.size(); ++i)
    {
      descriptor.cells[i].confidence = descriptor.cells[i].count > 0 ? 1.0f : 0.0f;
    }
    return; // C=0 baseline, preserve referenceVariance=0 as before
  }

  if(n == 0) return;
  const double e = sum / static_cast<double>(n);
  descriptor.referenceVariance = static_cast<float>(e);

  // Per-cell weights are evaluated only here, never during any cyclic shift.
  for(size_t i=0; i<descriptor.cells.size(); ++i)
  {
    LGDCellStat & cell = descriptor.cells[i];
    if(cell.count == 0) { cell.confidence = 0.0f; continue; }
    const double v = std::max(0.0, static_cast<double>(cell.variance));
    double w;
    if(v <= e)
    {
      w = 1.0 + eta * (-std::expm1(-c * (e - v)));
    }
    else
    {
      w = std::exp(-c * (v - e));
    }
    cell.confidence = static_cast<float>(w);
  }
}

namespace
{

inline bool compatibleLGDDescriptors(const LGDDescriptor & current,
                                     const LGDDescriptor & history)
{
  return current.rings == history.rings &&
         current.sectors == history.sectors &&
         current.sectors > 0 &&
         current.verticalLayerMin == history.verticalLayerMin &&
         current.verticalLayerMax == history.verticalLayerMax &&
         current.cells.size() == history.cells.size() &&
         current.maxRange > 0.0f;
}

// Compute the sector mapping ONCE per horizontal column, not once per cell.
// The 60-column mapping is shared by all 30 vertical layers.
inline void makeShiftIndex(const int sectors, const int shift,
                           std::vector<int> & queryColumns)
{
  queryColumns.resize(static_cast<size_t>(sectors));
  const int normalizedShift = ((shift % sectors) + sectors) % sectors;
  for(int h=0; h<sectors; ++h)
  {
    int queryH = h - normalizedShift;
    if(queryH < 0) queryH += sectors;
    queryColumns[static_cast<size_t>(h)] = queryH;
  }
}

} // namespace

void computeLGDMatchDiagnostics(
    const LGDDescriptor & current,
    const LGDDescriptor & history,
    float selectedScore,
    LGDMatchStats & stats,
    bool useConfidenceWeighting,
    int horizontalShiftSectors)
{
  stats = LGDMatchStats();
  if(!compatibleLGDDescriptors(current, history))
  {
    stats.totalDifference = 1.0f;
    return;
  }

  // These values were computed when their respective descriptors were made.
  // When CW is disabled the raw variance was deliberately never computed.
  if(useConfidenceWeighting)
  {
    stats.currentMeanVariance = current.meanVariance;
    stats.currentMaxVariance = current.maxVariance;
    stats.historyMeanVariance = history.meanVariance;
    stats.historyMaxVariance = history.maxVariance;
    stats.currentReferenceVariance = current.referenceVariance;
    stats.historyReferenceVariance = history.referenceVariance;
  }

  std::vector<int> queryColumns;
  makeShiftIndex(current.sectors, horizontalShiftSectors, queryColumns);
  double differenceSum = 0.0;
  const int sectors = current.sectors;
  for(int v=current.verticalLayerMin-1; v<current.verticalLayerMax; ++v)
  {
    const size_t row = static_cast<size_t>(v * sectors);
    for(int h=0; h<sectors; ++h)
    {
      const LGDCellStat & a = current.cells[row + static_cast<size_t>(queryColumns[h])];
      const LGDCellStat & b = history.cells[row + static_cast<size_t>(h)];
      if(a.count == 0 && b.count == 0)
      {
        ++stats.bothEmptyCells;
      }
      else if(a.count == 0)
      {
        ++stats.historyOnlyNonEmptyCells;
      }
      else if(b.count == 0)
      {
        ++stats.currentOnlyNonEmptyCells;
      }
      else
      {
        ++stats.supportCells;
        const float medianDen = 0.5f * (std::fabs(a.median) + std::fabs(b.median)) + 1e-6f;
        differenceSum += static_cast<double>(std::fabs(a.median - b.median) / medianDen);
      }
    }
  }
  stats.medianDifference = stats.supportCells > 0 ?
      static_cast<float>(differenceSum / static_cast<double>(stats.supportCells)) : 0.0f;
  stats.totalDifference = stats.supportCells > 0 ? 1.0f - selectedScore : 1.0f;
}

float compareLGDDescriptors(
    const LGDDescriptor & current,
    const LGDDescriptor & history,
    LGDMatchStats * stats,
    LGDConfidencePairMode confidencePairMode,
    bool useConfidenceWeighting,
    int horizontalShiftSectors)
{
  if(!compatibleLGDDescriptors(current, history))
  {
    return 0.0f;
  }

  std::vector<int> queryColumns;
  makeShiftIndex(current.sectors, horizontalShiftSectors, queryColumns);

  // Hot path: ONLY weighted/unweighted median cosine. All the cell confidences
  // are already stored in the two descriptors; no variance/weight recomputation,
  // median-difference diagnostics or extra occupied-cell statistics occur here.
  double cosineDot = 0.0;
  double cosineNormCurrent = 0.0;
  double cosineNormHistory = 0.0;
  int supportCells = 0;
  const int sectors = current.sectors;
  for(int v=current.verticalLayerMin-1; v<current.verticalLayerMax; ++v)
  {
    const size_t row = static_cast<size_t>(v * sectors);
    for(int h=0; h<sectors; ++h)
    {
      const LGDCellStat & a = current.cells[row + static_cast<size_t>(queryColumns[h])];
      const LGDCellStat & b = history.cells[row + static_cast<size_t>(h)];
      if(a.count == 0 || b.count == 0) continue;

      ++supportCells;
      const double ma = static_cast<double>(a.median);
      const double mb = static_cast<double>(b.median);
      if(useConfidenceWeighting)
      {
        const double wa = static_cast<double>(a.confidence);
        const double wb = static_cast<double>(b.confidence);
        const double weight = confidencePairMode == LGDConfidencePairMode::kMin ?
            std::min(wa, wb) : std::max(wa, wb);
        cosineDot += weight * ma * mb;
        cosineNormCurrent += weight * ma * ma;
        cosineNormHistory += weight * mb * mb;
      }
      else
      {
        cosineDot += ma * mb;
        cosineNormCurrent += ma * ma;
        cosineNormHistory += mb * mb;
      }
    }
  }

  float cosineSimilarity = 0.0f;
  if(supportCells > 0)
  {
    const double denom = std::sqrt(cosineNormCurrent) * std::sqrt(cosineNormHistory);
    if(std::isfinite(denom) && denom > 1e-12)
    {
      cosineSimilarity = static_cast<float>(cosineDot / denom);
      cosineSimilarity = std::max(0.0f, std::min(1.0f, cosineSimilarity));
    }
  }
  // Backward-compatible API for tests/callers requesting full diagnostics:
  // diagnostics are computed only once, after the chosen shift's score.
  if(stats)
  {
    computeLGDMatchDiagnostics(current, history, cosineSimilarity, *stats,
                               useConfidenceWeighting, horizontalShiftSectors);
  }
  return cosineSimilarity;
}

} // namespace vcf_lgd
