#include <vcf_lgd/descriptor_frame_selector.h>

#include <algorithm>
#include <cmath>

namespace vcf_lgd
{

DescriptorFrameSelector::DescriptorFrameSelector()
  : rateHz_(1.0),
    originStamp_(0.0),
    nextTargetStamp_(0.0),
    originInitialized_(false),
    scheduleInitialized_(false)
{
}

void DescriptorFrameSelector::setFixedRate(double rateHz)
{
  rateHz_ = std::max(0.0, rateHz);
  scheduleInitialized_ = false;
}

void DescriptorFrameSelector::reset()
{
  originStamp_ = 0.0;
  nextTargetStamp_ = 0.0;
  originInitialized_ = false;
  scheduleInitialized_ = false;
}

void DescriptorFrameSelector::observe(double stamp)
{
  if(stamp <= 0.0 || !std::isfinite(stamp))
  {
    return;
  }
  if(!originInitialized_)
  {
    originStamp_ = stamp;
    originInitialized_ = true;
    scheduleInitialized_ = false;
  }
}

void DescriptorFrameSelector::initializeSchedule(double minStamp)
{
  if(scheduleInitialized_ || !originInitialized_)
  {
    return;
  }

  if(rateHz_ <= 0.0)
  {
    nextTargetStamp_ = std::max(originStamp_, minStamp);
    scheduleInitialized_ = true;
    return;
  }

  const double period = 1.0 / rateHz_;
  const double start = std::max(originStamp_, minStamp);
  const double rel = std::max(0.0, start - originStamp_);
  // Numerical epsilon keeps an exact grid point on the same index instead of
  // accidentally advancing one whole period because of floating-point noise.
  const double kReal = std::ceil(rel / period - 1e-9);
  const long long k = static_cast<long long>(std::max(0.0, kReal));
  nextTargetStamp_ = originStamp_ + static_cast<double>(k) * period;
  scheduleInitialized_ = true;
}

bool DescriptorFrameSelector::accept(double stamp, double minStamp)
{
  if(stamp <= 0.0 || !std::isfinite(stamp))
  {
    return false;
  }

  observe(stamp);
  initializeSchedule(minStamp);

  if(!scheduleInitialized_)
  {
    return false;
  }

  if(rateHz_ <= 0.0)
  {
    if(stamp + 1e-9 < nextTargetStamp_)
    {
      return false;
    }
    nextTargetStamp_ = stamp;
    return true;
  }

  const double period = 1.0 / rateHz_;
  if(stamp + 1e-6 < nextTargetStamp_)
  {
    return false;
  }

  // Accept this source frame for the current target.  If one or more target
  // instants were missed because the source had a gap, skip those targets but
  // never re-anchor the grid to this actual frame stamp.
  do
  {
    nextTargetStamp_ += period;
  }
  while(nextTargetStamp_ <= stamp + 1e-6);

  return true;
}

} // namespace vcf_lgd
