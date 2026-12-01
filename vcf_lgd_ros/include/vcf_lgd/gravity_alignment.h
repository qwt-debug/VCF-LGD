#ifndef VCF_LGD_GRAVITY_ALIGNMENT_H_
#define VCF_LGD_GRAVITY_ALIGNMENT_H_

#include <sensor_msgs/Imu.h>
#include <Eigen/Core>
#include <Eigen/Geometry>
#include <algorithm>
#include <cmath>
#include <cstddef>
#include <string>

namespace vcf_lgd
{

// Estimates one FIXED rotation R_GW that levels the FAST-LIO world frame W
// to a gravity-aligned reference frame G.
//
// Reproducibility rule: the accelerometer average is taken from one immutable
// data-time window [first_valid_imu_stamp, first_valid_imu_stamp+duration].
// Samples arriving after that end stamp are NEVER added, regardless of ROS
// callback scheduling.  Finalization is a separate step and may happen later
// once an odometry pose at the fixed reference stamp is available.
class GravityAlignmentEstimator
{
public:
  GravityAlignmentEstimator()
  {
    reset();
  }

  void configure(bool enabled,
                 double initDuration,
                 int minSamples,
                 float accelSign,
                 float imuToBodyRollDeg,
                 float imuToBodyPitchDeg,
                 float imuToBodyYawDeg)
  {
    enabled_ = enabled;
    initDuration_ = std::max(0.0, initDuration);
    minSamples_ = std::max(1, minSamples);
    accelSign_ = accelSign;

    const float k = static_cast<float>(M_PI / 180.0);
    const Eigen::AngleAxisf rx(imuToBodyRollDeg * k, Eigen::Vector3f::UnitX());
    const Eigen::AngleAxisf ry(imuToBodyPitchDeg * k, Eigen::Vector3f::UnitY());
    const Eigen::AngleAxisf rz(imuToBodyYawDeg * k, Eigen::Vector3f::UnitZ());
    // R_BI: vector expressed in IMU frame I -> robot/body frame B.
    imuToBodyRotation_ = (rz * ry * rx).toRotationMatrix();
    resetSamplesOnly();
    worldToGravityRotation_.setIdentity();
    ready_ = !enabled_;
    tiltDeg_ = 0.0f;
    avgAccelNorm_ = 0.0f;
  }

  void addImu(const sensor_msgs::ImuConstPtr & msg)
  {
    if(!enabled_ || ready_ || !msg)
    {
      return;
    }

    const double stamp = msg->header.stamp.toSec();
    if(stamp <= 0.0 || !std::isfinite(stamp))
    {
      return;
    }

    const Eigen::Vector3f a(
        static_cast<float>(msg->linear_acceleration.x),
        static_cast<float>(msg->linear_acceleration.y),
        static_cast<float>(msg->linear_acceleration.z));
    if(!a.allFinite())
    {
      return;
    }

    const float n = a.norm();
    if(!std::isfinite(n) || n < 0.1f || n > 100.0f)
    {
      return;
    }

    if(sampleCount_ == 0)
    {
      firstStamp_ = stamp;
      windowEndStamp_ = firstStamp_ + initDuration_;
      imuFrameId_ = msg->header.frame_id;
    }

    // A later IMU sample is the deterministic signal that the fixed window is
    // complete.  Crucially, that later sample is NOT accumulated.
    if(stamp > windowEndStamp_ + 1e-9)
    {
      windowFrozen_ = true;
      return;
    }

    // Guard against out-of-order replay.  Samples before the fixed first stamp
    // are ignored instead of changing the already-established window origin.
    if(stamp + 1e-9 < firstStamp_)
    {
      return;
    }

    accelSumImu_ += a;
    lastIncludedStamp_ = stamp;
    ++sampleCount_;

    if(initDuration_ <= 0.0 || stamp >= windowEndStamp_ - 1e-9)
    {
      windowFrozen_ = true;
    }
  }

  bool canFinalize() const
  {
    if(!enabled_ || ready_ || !windowFrozen_ || sampleCount_ < minSamples_)
    {
      return false;
    }
    return true;
  }

  // R_WB maps a vector from current robot/body coordinates B to the original
  // FAST-LIO world coordinates W (camera_init).  The caller supplies R_WB at
  // the FIXED gravityReferenceStamp(), not at an arbitrary callback time.
  bool tryFinalize(const Eigen::Matrix3f & RWorldBody)
  {
    if(!enabled_)
    {
      ready_ = true;
      worldToGravityRotation_.setIdentity();
      return true;
    }
    if(ready_)
    {
      return true;
    }
    if(!canFinalize())
    {
      return false;
    }

    Eigen::Vector3f avgImu = accelSumImu_ / static_cast<float>(sampleCount_);
    avgAccelNorm_ = avgImu.norm();
    if(!avgImu.allFinite() || avgAccelNorm_ < 1e-6f)
    {
      return false;
    }

    Eigen::Vector3f upBody = imuToBodyRotation_ * avgImu.normalized();
    Eigen::Vector3f upWorld = RWorldBody * upBody;
    if(!upWorld.allFinite() || upWorld.norm() < 1e-6f)
    {
      return false;
    }
    upWorld.normalize();

    if(accelSign_ > 0.5f)
    {
      // keep measured direction as physical up
    }
    else if(accelSign_ < -0.5f)
    {
      upWorld = -upWorld;
    }
    else if(upWorld.dot(Eigen::Vector3f::UnitZ()) < 0.0f)
    {
      upWorld = -upWorld;
    }

    const float dot = std::max(-1.0f, std::min(1.0f, upWorld.dot(Eigen::Vector3f::UnitZ())));
    tiltDeg_ = std::acos(dot) * 180.0f / static_cast<float>(M_PI);

    Eigen::Quaternionf q = Eigen::Quaternionf::FromTwoVectors(upWorld, Eigen::Vector3f::UnitZ());
    q.normalize();
    worldToGravityRotation_ = q.toRotationMatrix();
    ready_ = worldToGravityRotation_.allFinite();
    return ready_;
  }

  bool enabled() const { return enabled_; }
  bool ready() const { return ready_; }
  bool windowFrozen() const { return windowFrozen_; }
  int sampleCount() const { return sampleCount_; }
  double sampleSpan() const { return sampleCount_ > 0 ? lastIncludedStamp_ - firstStamp_ : 0.0; }
  double windowStartStamp() const { return firstStamp_; }
  double windowEndStamp() const { return windowEndStamp_; }
  double gravityReferenceStamp() const { return windowEndStamp_; }
  double lastIncludedStamp() const { return lastIncludedStamp_; }
  float tiltDeg() const { return tiltDeg_; }
  float avgAccelNorm() const { return avgAccelNorm_; }
  const std::string & imuFrameId() const { return imuFrameId_; }
  const Eigen::Matrix3f & worldToGravityRotation() const { return worldToGravityRotation_; }

private:
  void reset()
  {
    enabled_ = false;
    initDuration_ = 1.0;
    minSamples_ = 50;
    accelSign_ = 0.0f;
    imuToBodyRotation_.setIdentity();
    worldToGravityRotation_.setIdentity();
    ready_ = true;
    tiltDeg_ = 0.0f;
    avgAccelNorm_ = 0.0f;
    resetSamplesOnly();
  }

  void resetSamplesOnly()
  {
    accelSumImu_.setZero();
    sampleCount_ = 0;
    firstStamp_ = 0.0;
    windowEndStamp_ = 0.0;
    lastIncludedStamp_ = 0.0;
    windowFrozen_ = false;
    imuFrameId_.clear();
  }

  bool enabled_ = false;
  double initDuration_ = 1.0;
  int minSamples_ = 50;
  float accelSign_ = 0.0f;
  Eigen::Matrix3f imuToBodyRotation_ = Eigen::Matrix3f::Identity();
  Eigen::Vector3f accelSumImu_ = Eigen::Vector3f::Zero();
  int sampleCount_ = 0;
  double firstStamp_ = 0.0;
  double windowEndStamp_ = 0.0;
  double lastIncludedStamp_ = 0.0;
  bool windowFrozen_ = false;
  std::string imuFrameId_;

  bool ready_ = true;
  Eigen::Matrix3f worldToGravityRotation_ = Eigen::Matrix3f::Identity();
  float tiltDeg_ = 0.0f;
  float avgAccelNorm_ = 0.0f;
};

} // namespace vcf_lgd

#endif
