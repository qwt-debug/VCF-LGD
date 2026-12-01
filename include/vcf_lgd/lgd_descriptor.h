#ifndef VCF_LGD_LGD_DESCRIPTOR_H_
#define VCF_LGD_LGD_DESCRIPTOR_H_

#include <vector>
#include <vcf_lgd/lgd_types.h>

namespace vcf_lgd
{

float computePercentile(const std::vector<float> & sortedValues, float percentile);

LGDDescriptor buildLGDDescriptor(
    const std::vector<LGDPoint3D> & points,
    const Eigen::Matrix3f & robotToVirtualRotation,
    float angleOffsetRad,
    int rings,
    int sectors,
    float maxRange,
    int verticalLayerMin = 1,
    int verticalLayerMax = -1,
    // False for w/o CW: do not calculate cell variance at construction time.
    bool computeRadialVariance = true);

// Independent confidence evaluation for ONE completed descriptor.
// Integer-sector perturbations are matched by cyclic column index lookup,
// so confidence is calculated ONCE and re-used for every shift. The reference e is the mean RAW radial
// variance over all occupied cells of this descriptor. eta is configurable.
//   v <= e: w = 1 + eta*(1 - exp(-C*(e-v)))
//   v >  e: w = exp(-C*(v-e))
// No positive weight floor. C=0 sets every occupied-cell confidence to one.
void evaluateLGDConfidence(
    LGDDescriptor & descriptor,
    float varianceWeightC,
    float confidenceEta);

// Pair-level confidence aggregation is separate from the single-descriptor
// confidence evaluation: switch ONLY the combination of already stored weights.
enum class LGDConfidencePairMode { kMax, kMin };

// Fixed one-sided-empty mode=1: ignore one-empty and both-empty cells.
// Fixed similarity: weighted cosine over medians of cells occupied in both.
// All confidences are evaluated and stored for each descriptor beforehand.
// kMin is the paper default; kMax is retained for historical regression tests.
float compareLGDDescriptors(
    const LGDDescriptor & current,
    const LGDDescriptor & history,
    LGDMatchStats * stats = nullptr,
    LGDConfidencePairMode confidencePairMode = LGDConfidencePairMode::kMin,
    // False for w/o CW: raw median cosine; skip ALL confidence/variance reads
    // and matching-time variance diagnostics.
    bool useConfidenceWeighting = true,
    // Positive offset means a +sector-angle rotation of the current descriptor.
    // The lookup for history sector h is current sector (h - shift) modulo U.
    int horizontalShiftSectors = 0);

// Called ONLY for the best-scoring offset, AFTER the search. Computes CSV
// diagnostics from stored medians, variances and confidences. Does not
// reevaluate confidence and does not repeat the cosine score calculation.
void computeLGDMatchDiagnostics(
    const LGDDescriptor & current,
    const LGDDescriptor & history,
    float selectedScore,
    LGDMatchStats & stats,
    bool useConfidenceWeighting = true,
    int horizontalShiftSectors = 0);


} // namespace vcf_lgd

#endif
