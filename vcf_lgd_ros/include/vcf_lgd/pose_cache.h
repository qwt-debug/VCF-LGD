#ifndef VCF_LGD_POSE_CACHE_H_
#define VCF_LGD_POSE_CACHE_H_

#include <algorithm>
#include <cmath>
#include <deque>

#include <Eigen/Geometry>

#include <vcf_lgd/lgd_types.h>

namespace vcf_lgd
{

class PoseCache
{
public:
  PoseCache() : duration_(600.0) {}

  void setDuration(double seconds)
  {
    duration_ = std::max(1.0, seconds);
  }

  void clear()
  {
    poses_.clear();
  }

  void add(const Pose3 & pose)
  {
    if(pose.stamp <= 0.0)
    {
      return;
    }

    if(!poses_.empty() && pose.stamp + 1e-9 < poses_.back().stamp)
    {
      poses_.clear();
    }

    poses_.push_back(pose);
    const double oldestAllowed = pose.stamp - duration_;
    while(!poses_.empty() && poses_.front().stamp < oldestAllowed)
    {
      poses_.pop_front();
    }
  }

  bool nearest(double stamp, double maxTimeDiff, Pose3 & out) const
  {
    if(stamp <= 0.0 || poses_.empty())
    {
      return false;
    }

    const std::deque<Pose3>::const_iterator it = std::lower_bound(
        poses_.begin(), poses_.end(), stamp,
        [](const Pose3 & p, double t) { return p.stamp < t; });

    const Pose3 * best = 0;
    if(it != poses_.end())
    {
      best = &(*it);
    }
    if(it != poses_.begin())
    {
      const Pose3 & prev = *(it - 1);
      if(best == 0 || std::fabs(prev.stamp - stamp) <= std::fabs(best->stamp - stamp))
      {
        best = &prev;
      }
    }

    if(best == 0)
    {
      return false;
    }

    if(maxTimeDiff >= 0.0 && std::fabs(best->stamp - stamp) > maxTimeDiff)
    {
      return false;
    }

    out = *best;
    return true;
  }

  // Deterministic pose lookup at an exact data timestamp. If sufficiently close
  // bracketing poses exist, translation is linearly interpolated and rotation
  // uses quaternion slerp. If a valid two-sided interpolation cannot be formed,
  // fall back to the nearest cached pose as long as that single pose is within
  // maxTimeDiff. This avoids dropping a laser frame merely because the farther
  // side of an otherwise usable odometry bracket exceeds the threshold.
  bool interpolate(double stamp, double maxTimeDiff, Pose3 & out) const
  {
    if(stamp <= 0.0 || poses_.empty())
    {
      return false;
    }

    const std::deque<Pose3>::const_iterator hi = std::lower_bound(
        poses_.begin(), poses_.end(), stamp,
        [](const Pose3 & p, double t) { return p.stamp < t; });

    if(hi != poses_.end() && std::fabs(hi->stamp - stamp) <= 1e-9)
    {
      out = *hi;
      out.stamp = stamp;
      return true;
    }

    if(hi != poses_.begin() && hi != poses_.end())
    {
      const Pose3 & p0 = *(hi - 1);
      const Pose3 & p1 = *hi;
      const double d0 = stamp - p0.stamp;
      const double d1 = p1.stamp - stamp;
      if(d0 < -1e-9 || d1 < -1e-9)
      {
        return false;
      }
      const bool canInterpolate =
          maxTimeDiff < 0.0 || (d0 <= maxTimeDiff && d1 <= maxTimeDiff);
      if(!canInterpolate)
      {
        // Interpolation is rejected only because one side is too far away.
        // A close sample on the other side is still a deterministic and useful
        // pose estimate for this laser frame, so use the nearest neighbor.
        const Pose3 & nearestPose = d0 <= d1 ? p0 : p1;
        const double nearestDiff = std::min(d0, d1);
        if(maxTimeDiff >= 0.0 && nearestDiff > maxTimeDiff)
        {
          return false;
        }
        out = nearestPose;
        out.stamp = stamp;
        return true;
      }

      const double dt = p1.stamp - p0.stamp;
      if(dt <= 1e-12)
      {
        out = p0;
        out.stamp = stamp;
        return true;
      }

      const float a = static_cast<float>((stamp - p0.stamp) / dt);
      Eigen::Quaternionf q0(p0.T.rotation());
      Eigen::Quaternionf q1(p1.T.rotation());
      q0.normalize();
      q1.normalize();
      Eigen::Quaternionf q = q0.slerp(a, q1);
      q.normalize();

      out.stamp = stamp;
      out.T = Eigen::Isometry3f::Identity();
      out.T.linear() = q.toRotationMatrix();
      out.T.translation() =
          (1.0f - a) * p0.T.translation() + a * p1.T.translation();
      return true;
    }

    // Cache boundary fallback.
    const Pose3 * p = 0;
    if(hi == poses_.begin())
    {
      p = &poses_.front();
    }
    else if(hi == poses_.end())
    {
      p = &poses_.back();
    }

    if(p == 0)
    {
      return false;
    }
    if(maxTimeDiff >= 0.0 && std::fabs(p->stamp - stamp) > maxTimeDiff)
    {
      return false;
    }

    out = *p;
    out.stamp = stamp;
    return true;
  }

  size_t size() const { return poses_.size(); }
  bool empty() const { return poses_.empty(); }
  double oldestStamp() const { return poses_.empty() ? 0.0 : poses_.front().stamp; }
  double latestStamp() const { return poses_.empty() ? 0.0 : poses_.back().stamp; }

private:
  double duration_;
  std::deque<Pose3> poses_;
};

} // namespace vcf_lgd

#endif
