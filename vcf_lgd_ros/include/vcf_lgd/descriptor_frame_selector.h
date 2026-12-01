#ifndef VCF_LGD_DESCRIPTOR_FRAME_SELECTOR_H_
#define VCF_LGD_DESCRIPTOR_FRAME_SELECTOR_H_

#include <limits>

namespace vcf_lgd
{

// Deterministic fixed-rate selector.
//
// The old implementation measured every interval from the previously accepted
// frame, so a one-frame timing change could permanently shift the whole query
// sequence.  This selector instead uses one immutable time origin and a fixed
// time grid origin + k / rate.  Missing grid points are skipped, but the grid
// itself never drifts.
class DescriptorFrameSelector
{
public:
  DescriptorFrameSelector();

  void setFixedRate(double rateHz);
  void reset();

  // Observe the source timeline without consuming a descriptor/query frame.
  // LGD calls this on the raw laser stream so the grid origin does not depend
  // on gravity-initialization callback timing.
  void observe(double stamp);

  // Select the first available frame at/after the next fixed grid target.
  // minStamp can be used to make the first descriptor no earlier than a fixed
  // data timestamp (e.g. the end of the gravity initialization window).
  bool accept(double stamp,
              double minStamp = -std::numeric_limits<double>::infinity());

  bool hasOrigin() const { return originInitialized_; }
  double originStamp() const { return originStamp_; }
  double nextTargetStamp() const { return nextTargetStamp_; }

private:
  void initializeSchedule(double minStamp);

  double rateHz_;
  double originStamp_;
  double nextTargetStamp_;
  bool originInitialized_;
  bool scheduleInitialized_;
};

} // namespace vcf_lgd

#endif
