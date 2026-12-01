#include <ros/ros.h>
#include <stdexcept>
#include <ros/callback_queue.h>
#include <ros/spinner.h>
#include <sensor_msgs/PointCloud2.h>
#include <sensor_msgs/LaserScan.h>
#include <sensor_msgs/Imu.h>
#include <nav_msgs/Odometry.h>
#include <tf/transform_listener.h>
#include <tf/transform_datatypes.h>
#include <pcl_conversions/pcl_conversions.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl/filters/voxel_grid.h>

#include <algorithm>
#include <cmath>
#include <deque>
#include <iomanip>
#include <limits>
#include <map>
#include <memory>
#include <mutex>
#include <numeric>
#include <sstream>
#include <string>
#include <vector>
#include <utility>

#include <vcf_lgd_ros/LoopCandidates.h>
#include <vcf_lgd/descriptor_frame_selector.h>
#include <vcf_lgd/lgd_descriptor.h>
#include <vcf_lgd/gravity_alignment.h>
#include <vcf_lgd/pose_cache.h>

namespace vcf_lgd
{

static Eigen::Isometry3f poseMsgToEigen(const geometry_msgs::Pose & pose)
{
  Eigen::Quaternionf q(
      static_cast<float>(pose.orientation.w),
      static_cast<float>(pose.orientation.x),
      static_cast<float>(pose.orientation.y),
      static_cast<float>(pose.orientation.z));
  if(q.norm() == 0.0f)
  {
    q = Eigen::Quaternionf::Identity();
  }
  q.normalize();

  Eigen::Isometry3f T = Eigen::Isometry3f::Identity();
  T.linear() = q.toRotationMatrix();
  T.translation() = Eigen::Vector3f(
      static_cast<float>(pose.position.x),
      static_cast<float>(pose.position.y),
      static_cast<float>(pose.position.z));
  return T;
}

static Eigen::Isometry3f tfToEigen(const tf::Transform & tf)
{
  Eigen::Quaternionf q(
      static_cast<float>(tf.getRotation().w()),
      static_cast<float>(tf.getRotation().x()),
      static_cast<float>(tf.getRotation().y()),
      static_cast<float>(tf.getRotation().z()));
  q.normalize();
  Eigen::Isometry3f T = Eigen::Isometry3f::Identity();
  T.linear() = q.toRotationMatrix();
  T.translation() = Eigen::Vector3f(
      static_cast<float>(tf.getOrigin().x()),
      static_cast<float>(tf.getOrigin().y()),
      static_cast<float>(tf.getOrigin().z()));
  return T;
}

struct HistoryEntry
{
  int id = 0;
  double stamp = 0.0;
  LGDDescriptor descriptor;
};

class VcfLgdNode
{
public:
  VcfLgdNode() : nh_(), pnh_("~"), tfListener_(ros::Duration(30.0))
  {
    loadParameters();
    selector_.setFixedRate(descriptorFrameRate_);
    odomCache_.setDuration(odomCacheDuration_);
    candidatePub_ = pnh_.advertise<vcf_lgd_ros::LoopCandidates>("loop_candidates", 10);
    setupSubscribers();

    ROS_INFO("VCF-LGD ROS node initialized. input_type=%s point_topic=%s odom_topic=%s descriptor_rate=%.3f Hz",
             inputType_.c_str(), pointsTopic_.c_str(), odomTopic_.c_str(), descriptorFrameRate_);
    ROS_INFO("VCF-LGD effective params | virtual_mode=%s sectors=%d vertical_layers=%d perturb_step=%.3fdeg half_steps=%d confidence=piecewise(frame_mean_raw_variance,eta=%.6f) variance_weight_c=%.6f empty_mode=1 distance_metric=cosine confidence_pair=%s",
             lgdVirtualRotationMode_.c_str(), lgdSectors_, lgdRings_, 360.0 / static_cast<double>(lgdSectors_), lgdAngleSearchSteps_,
             lgdConfidenceEta_, lgdVarianceWeightC_,
             lgdConfidencePairMode_ == LGDConfidencePairMode::kMin ? "min" : "max");
    ROS_INFO("VCF-LGD additions | gravity=%s imu=%s gravity_window=%.3fs/%d samples layers=[%d,%d] feature=median variance_confidence=ON",
             enableGravityAlignment_ ? "ON" : "OFF", imuTopic_.c_str(), gravityInitDuration_, gravityMinSamples_,
             lgdVerticalLayerMin_, lgdVerticalLayerMax_);
    ROS_INFO("Deterministic input timing | odom_cache=%.3fs odom_max_dt=%.3fs pending_queue=%d fixed_descriptor_grid=ON odom_callback_separate=ON",
             odomCacheDuration_, odomMaxTimeDiff_, inputPendingQueueSize_);
  }

  ~VcfLgdNode()
  {
    if(odomSpinner_) odomSpinner_->stop();
  }

private:
  void loadParameters()
  {
    pnh_.param("input_type", inputType_, std::string("pointcloud2"));
    pnh_.param("points_topic", pointsTopic_, std::string("/points"));
    pnh_.param("scan_topic", scanTopic_, std::string("/scan"));
    pnh_.param("odom_topic", odomTopic_, std::string("/Odometry"));
    pnh_.param("imu_topic", imuTopic_, std::string("/imu/data"));

    pnh_.param("frame_id", frameId_, std::string("base_link"));
    pnh_.param("wait_for_transform", waitForTransform_, true);
    pnh_.param("wait_for_transform_duration", waitForTransformDuration_, 3.0);
    pnh_.param("transform_input_to_base", transformInputToBase_, true);
    pnh_.param("allow_identity_if_tf_missing", allowIdentityIfTfMissing_, false);

    // approx_sync_queue_size is retained only for backward-compatible YAML files.
    // LGD no longer uses message_filters::ApproximateTime for laser+odometry.
    pnh_.param("approx_sync_queue_size", approxSyncQueueSize_, 60);
    pnh_.param("odom_cache_duration", odomCacheDuration_, 10.0);
    pnh_.param("odom_max_time_diff", odomMaxTimeDiff_, 0.10);
    pnh_.param("input_pending_queue_size", inputPendingQueueSize_, 200);

    // VCF 重力对齐：使用 IMU 初始时间窗估计一个固定的 W->G 旋转。
    // 不逐帧更新，避免运动加速度导致虚拟坐标系抖动。
    pnh_.param("enable_gravity_alignment", enableGravityAlignment_, false);
    pnh_.param("gravity_init_duration", gravityInitDuration_, 1.0);
    pnh_.param("gravity_min_samples", gravityMinSamples_, 50);
    pnh_.param("gravity_accel_sign", gravityAccelSign_, 0.0f); // 0=自动，+1/-1=强制
    pnh_.param("gravity_imu_to_body_roll_deg", gravityImuToBodyRollDeg_, 0.0f);
    pnh_.param("gravity_imu_to_body_pitch_deg", gravityImuToBodyPitchDeg_, 0.0f);
    pnh_.param("gravity_imu_to_body_yaw_deg", gravityImuToBodyYawDeg_, 0.0f);

    pnh_.param("descriptor_frame_rate", descriptorFrameRate_, 1.0);


    pnh_.param("lgd_sectors", lgdSectors_, 60);
    if(pnh_.hasParam("lgd_vertical_layers")) pnh_.getParam("lgd_vertical_layers", lgdRings_);
    else pnh_.param("lgd_rings", lgdRings_, 30); // 兼容旧配置名
    pnh_.param("lgd_max_range", lgdMaxRange_, 80.0f);
    pnh_.param("lgd_virtual_rotation_mode", lgdVirtualRotationMode_, std::string("full_3d"));
    pnh_.param("lgd_vertical_layer_min", lgdVerticalLayerMin_, 1);
    pnh_.param("lgd_vertical_layer_max", lgdVerticalLayerMax_, lgdRings_);
    if(pnh_.hasParam("lgd_perturbation_half_steps")) pnh_.getParam("lgd_perturbation_half_steps", lgdAngleSearchSteps_);
    else pnh_.param("lgd_angle_search_steps", lgdAngleSearchSteps_, 3); // 兼容旧配置名

    // Fixed mode=1 and weighted cosine; reference e is computed per descriptor.
    pnh_.param("lgd_variance_weight_c", lgdVarianceWeightC_, 2.0f);
    pnh_.param("lgd_confidence_eta", lgdConfidenceEta_, 0.2f);
    pnh_.param("lgd_start_compare_id", lgdStartCompareId_, 0);
    pnh_.param("lgd_recent_exclude_k", lgdRecentExcludeK_, 0);
    pnh_.param("candidate_min_time_diff", candidateMinTimeDiff_, 10.0);


    pnh_.param("min_range", minRange_, 0.0f);
    pnh_.param("max_range", maxRange_, lgdMaxRange_);
    pnh_.param("use_z_filter", useZFilter_, false);
    pnh_.param("z_min", zMin_, -2.0f);
    pnh_.param("z_max", zMax_, 2.0f);
    pnh_.param("voxel_leaf_size", voxelLeafSize_, 0.0f);

    pnh_.param("top_k", topK_, 3);
    pnh_.param("similarity_threshold", similarityThreshold_, 0.98f);
    topK_ = std::max(1, topK_);
    similarityThreshold_ = std::max(0.0f, std::min(1.0f, similarityThreshold_));

    lgdSectors_ = std::max(1, lgdSectors_);
    lgdRings_ = std::max(1, lgdRings_);
    lgdMaxRange_ = std::max(0.1f, lgdMaxRange_);
    lgdVerticalLayerMin_ = std::max(1, std::min(lgdRings_, lgdVerticalLayerMin_));
    lgdVerticalLayerMax_ = std::max(lgdVerticalLayerMin_, std::min(lgdRings_, lgdVerticalLayerMax_));
    gravityInitDuration_ = std::max(0.0, gravityInitDuration_);
    gravityMinSamples_ = std::max(1, gravityMinSamples_);
    odomCacheDuration_ = std::max(1.0, odomCacheDuration_);
    odomMaxTimeDiff_ = std::max(0.0, odomMaxTimeDiff_);
    inputPendingQueueSize_ = std::max(10, inputPendingQueueSize_);
    lgdAngleSearchSteps_ = std::max(0, lgdAngleSearchSteps_);
    // One perturbation step is exactly one horizontal sector (no free-angle parameter).
    lgdAngleSearchSteps_ = std::min(lgdAngleSearchSteps_, (lgdSectors_ - 1) / 2);
    if(lgdVirtualRotationMode_ != "yaw_only" && lgdVirtualRotationMode_ != "full_3d")
    {
      ROS_WARN("Unknown lgd_virtual_rotation_mode='%s'; falling back to full_3d.",
               lgdVirtualRotationMode_.c_str());
      lgdVirtualRotationMode_ = "full_3d";
    }
    if(!std::isfinite(lgdVarianceWeightC_) || lgdVarianceWeightC_ < 0.0f)
    {
      ROS_WARN("lgd_variance_weight_c must be finite and >= 0; resetting to 0.");
      lgdVarianceWeightC_ = 0.0f;
    }
    if(!std::isfinite(lgdConfidenceEta_) || lgdConfidenceEta_ < 0.0f)
    {
      ROS_WARN("lgd_confidence_eta must be finite and >= 0; resetting to 0.15.");
      lgdConfidenceEta_ = 0.15f;
    }

    gravityEstimator_.configure(enableGravityAlignment_, gravityInitDuration_, gravityMinSamples_,
                                gravityAccelSign_, gravityImuToBodyRollDeg_, gravityImuToBodyPitchDeg_,
                                gravityImuToBodyYawDeg_);
    if(enableGravityAlignment_ && lgdVirtualRotationMode_ != "full_3d")
    {
      ROS_WARN("Gravity-aligned VCF is defined for full_3d attitude. Current virtual mode is '%s'; "
               "this combination is kept for diagnostic control, but full_3d is recommended.",
               lgdVirtualRotationMode_.c_str());
    }
  }

  Eigen::Matrix3f virtualRotationFromOdom(const Eigen::Isometry3f & odomPose) const
  {
    Eigen::Matrix3f baseRotation = Eigen::Matrix3f::Identity();
    if(lgdVirtualRotationMode_ == "full_3d")
    {
      // Full VCF orientation: p_W = R_WC * p_C.
      baseRotation = odomPose.rotation();
    }
    else
    {
      // Compatibility/diagnostic mode retained for manual experiments.
      const float yaw = yawFromIsometry(odomPose);
      baseRotation = Eigen::AngleAxisf(yaw, Eigen::Vector3f::UnitZ()).toRotationMatrix();
    }

    if(enableGravityAlignment_ && gravityEstimator_.ready())
    {
      // R_GW * R_WC: first express the point in FAST-LIO world W, then
      // level that fixed world frame to gravity-aligned frame G.
      return gravityEstimator_.worldToGravityRotation() * baseRotation;
    }
    return baseRotation;
  }

  void setupSubscribers()
  {
    if(enableGravityAlignment_)
    {
      imuSub_ = nh_.subscribe(imuTopic_, 5000, &VcfLgdNode::imuCallback, this);
      ROS_INFO("VCF gravity alignment enabled: subscribing IMU topic %s", imuTopic_.c_str());
    }

    // Deterministic laser/odometry association: odometry is cached by its data
    // timestamp and every laser frame queries/interpolates that cache.  This
    // removes message_filters::ApproximateTime callback-order dependence.
    // Keep odometry cache updates responsive while the main ROS queue is
    // computing long descriptor matches. All odometry cache access is locked.
    odomNh_ = nh_;
    odomNh_.setCallbackQueue(&odomCallbackQueue_);
    odomSub_ = odomNh_.subscribe(odomTopic_, 5000, &VcfLgdNode::odomCallback, this);
    odomSpinner_.reset(new ros::AsyncSpinner(1, &odomCallbackQueue_));
    odomSpinner_->start();
    // Main callback queue periodically drains selected queries when odom arrives.
    pendingTimer_ = nh_.createWallTimer(ros::WallDuration(0.05), &VcfLgdNode::pendingTimerCallback, this);
    if(inputType_ == "laserscan")
    {
      scanDirectSub_ = nh_.subscribe(scanTopic_, 300, &VcfLgdNode::scanInputCallback, this);
      ROS_INFO("Subscribed LaserScan + independent Odometry cache; deterministic timestamp association enabled.");
    }
    else
    {
      cloudDirectSub_ = nh_.subscribe(pointsTopic_, 300, &VcfLgdNode::cloudInputCallback, this);
      ROS_INFO("Subscribed PointCloud2 + independent Odometry cache; deterministic timestamp association enabled.");
    }
  }

  void imuCallback(const sensor_msgs::ImuConstPtr & imuMsg)
  {
    gravityEstimator_.addImu(imuMsg);
    tryFinalizeGravity();
    processPendingInputs();
  }

  void odomCallback(const nav_msgs::OdometryConstPtr & odomMsg)
  {
    if(!odomMsg || odomMsg->header.stamp.toSec() <= 0.0)
    {
      return;
    }
    Pose3 p;
    p.stamp = odomMsg->header.stamp.toSec();
    p.T = poseMsgToEigen(odomMsg->pose.pose);
    // The dedicated odom callback thread only updates its cache; it never
    // touches descriptor/gravity state (owned by the main ROS queue).
    std::lock_guard<std::mutex> lock(odomMutex_);
    odomCache_.add(p);
    lastOdomHeaderFrame_ = odomMsg->header.frame_id;
    lastOdomChildFrame_ = odomMsg->child_frame_id;
  }

  void pendingTimerCallback(const ros::WallTimerEvent &)
  {
    tryFinalizeGravity();
    processPendingInputs();
  }

  bool odometryHasReached(double stamp) const
  {
    std::lock_guard<std::mutex> lock(odomMutex_);
    return !odomCache_.empty() && odomCache_.latestStamp() + 1e-9 >= stamp;
  }

  void getLastOdomFrames(std::string & header, std::string & child) const
  {
    std::lock_guard<std::mutex> lock(odomMutex_);
    header = lastOdomHeaderFrame_;
    child = lastOdomChildFrame_;
  }

  void tryFinalizeGravity()
  {
    if(!enableGravityAlignment_ || gravityEstimator_.ready() || !gravityEstimator_.canFinalize())
    {
      return;
    }

    const double refStamp = gravityEstimator_.gravityReferenceStamp();
    if(!odometryHasReached(refStamp)) return;

    Pose3 refOdom;
    bool foundOdom = false;
    {
      std::lock_guard<std::mutex> lock(odomMutex_);
      foundOdom = odomCache_.interpolate(refStamp, odomMaxTimeDiff_, refOdom);
    }
    if(!foundOdom)
    {
      ROS_WARN_THROTTLE(2.0,
                        "VCF gravity fixed window is frozen but no odometry pose is available at reference stamp %.6f within %.3fs (interpolation or nearest-neighbor fallback).",
                        refStamp, odomMaxTimeDiff_);
      return;
    }

    if(gravityEstimator_.tryFinalize(refOdom.T.rotation()))
    {
      ROS_INFO("VCF gravity alignment initialized | imu_frame='%s' samples=%d fixed_window=[%.6f, %.6f] last_sample=%.6f sample_span=%.3fs ref_odom=%.6f avg_accel_norm=%.4f estimated_world_tilt=%.3fdeg",
               gravityEstimator_.imuFrameId().c_str(), gravityEstimator_.sampleCount(),
               gravityEstimator_.windowStartStamp(), gravityEstimator_.windowEndStamp(),
               gravityEstimator_.lastIncludedStamp(), gravityEstimator_.sampleSpan(), refOdom.stamp,
               gravityEstimator_.avgAccelNorm(), gravityEstimator_.tiltDeg());
      if(selector_.hasOrigin())
      {
        ROS_INFO("Descriptor fixed grid | origin=%.6f first_eligible_target>=%.6f rate=%.3fHz",
                 selector_.originStamp(), selector_.originStamp() + gravityInitDuration_, descriptorFrameRate_);
      }
    }
  }

  template<typename MsgPtrT>
  void pushPendingByStamp(std::deque<MsgPtrT> & queue, const MsgPtrT & msg)
  {
    if(!msg || msg->header.stamp.toSec() <= 0.0)
    {
      return;
    }
    const double stamp = msg->header.stamp.toSec();
    if(queue.empty() || queue.back()->header.stamp.toSec() <= stamp + 1e-9)
    {
      queue.push_back(msg);
    }
    else
    {
      typename std::deque<MsgPtrT>::iterator it = queue.begin();
      while(it != queue.end() && (*it)->header.stamp.toSec() <= stamp)
      {
        ++it;
      }
      queue.insert(it, msg);
    }

    if(static_cast<int>(queue.size()) > inputPendingQueueSize_)
    {
      ROS_WARN("LGD pending input queue exceeded %d frames; dropping oldest frame at %.6f. Reduce rosbag rate or increase input_pending_queue_size.",
               inputPendingQueueSize_, queue.front()->header.stamp.toSec());
      queue.pop_front();
    }
  }

  void cloudInputCallback(const sensor_msgs::PointCloud2ConstPtr & cloudMsg)
  {
    if(!cloudMsg) return;
    // Select on the original laser timeline BEFORE waiting for odometry.
    // This preserves the fixed 1 Hz target grid while buffering only actual
    // query frames, not all ~10 Hz scans.
    selector_.observe(cloudMsg->header.stamp.toSec());
    if(!selector_.accept(cloudMsg->header.stamp.toSec(), descriptorNotBeforeStamp())) return;
    pushPendingByStamp(pendingClouds_, cloudMsg);
    processPendingClouds();
  }

  void scanInputCallback(const sensor_msgs::LaserScanConstPtr & scanMsg)
  {
    if(!scanMsg) return;
    selector_.observe(scanMsg->header.stamp.toSec());
    if(!selector_.accept(scanMsg->header.stamp.toSec(), descriptorNotBeforeStamp())) return;
    pushPendingByStamp(pendingScans_, scanMsg);
    processPendingScans();
  }

  double descriptorNotBeforeStamp() const
  {
    if(enableGravityAlignment_ && selector_.hasOrigin())
    {
      // Keep the descriptor grid anchored to the laser stream.  With a 1 s
      // gravity initialization, this preserves a deterministic first target at
      // laser_origin + 1 s instead of making it depend on IMU/cloud callback phase.
      return selector_.originStamp() + gravityInitDuration_;
    }
    return -std::numeric_limits<double>::infinity();
  }

  bool shouldHoldForGravity(double stamp) const
  {
    if(!enableGravityAlignment_ || gravityEstimator_.ready())
    {
      return false;
    }
    // Keep the first descriptor target and later frames pending until the
    // fixed gravity rotation is ready, then process them in timestamp order.
    const double start = descriptorNotBeforeStamp();
    return std::isfinite(start) && stamp + 1e-9 >= start;
  }

  bool lookupOdomForInput(double stamp, Pose3 & odomPose)
  {
    std::lock_guard<std::mutex> lock(odomMutex_);
    if(odomCache_.empty() || odomCache_.latestStamp() + 1e-9 < stamp) return false;
    return odomCache_.interpolate(stamp, odomMaxTimeDiff_, odomPose);
  }

  void processPendingClouds()
  {
    while(!pendingClouds_.empty())
    {
      const sensor_msgs::PointCloud2ConstPtr msg = pendingClouds_.front();
      const double stamp = msg->header.stamp.toSec();
      if(shouldHoldForGravity(stamp))
      {
        break;
      }

      if(!odometryHasReached(stamp))
      {
        break;
      }

      Pose3 odomPose;
      if(!lookupOdomForInput(stamp, odomPose))
      {
        ROS_WARN_THROTTLE(2.0, "No odometry pose within %.3f s for cloud stamp %.6f; frame skipped.",
                          odomMaxTimeDiff_, stamp);
        pendingClouds_.pop_front();
        continue;
      }

      pendingClouds_.pop_front();
      if(!inputFrameDiagnosticPrinted_)
      {
        std::string odomHeaderFrame, odomChildFrame;
        getLastOdomFrames(odomHeaderFrame, odomChildFrame);
        inputFrameDiagnosticPrinted_ = true;
        ROS_INFO("LGD frame diagnostic | cloud_frame='%s' odom_header='%s' odom_child='%s' configured_frame='%s' transform_input_to_base=%s sync=odom_cache_interpolation_or_nearest",
                 msg->header.frame_id.c_str(), odomHeaderFrame.c_str(), odomChildFrame.c_str(),
                 frameId_.c_str(), transformInputToBase_ ? "true" : "false");
      }

      if(!framesCompatible(msg->header.frame_id)) continue;
      // VCF-LGD is now strictly single-frame: select the fixed-grid query first,
      // then convert only that frame. No high-rate support-frame buffering remains.
      if(enableGravityAlignment_ && !gravityEstimator_.ready())
      {
        continue;
      }


      std::vector<LGDPoint3D> pointsBase;
      if(!pointCloud2ToBasePoints(*msg, pointsBase))
      {
        continue;
      }
      processFrame(msg->header.stamp, pointsBase, odomPose);
    }
  }

  void processPendingScans()
  {
    while(!pendingScans_.empty())
    {
      const sensor_msgs::LaserScanConstPtr msg = pendingScans_.front();
      const double stamp = msg->header.stamp.toSec();
      if(shouldHoldForGravity(stamp))
      {
        break;
      }

      if(!odometryHasReached(stamp))
      {
        break;
      }

      Pose3 odomPose;
      if(!lookupOdomForInput(stamp, odomPose))
      {
        ROS_WARN_THROTTLE(2.0, "No odometry pose within %.3f s for scan stamp %.6f; frame skipped.",
                          odomMaxTimeDiff_, stamp);
        pendingScans_.pop_front();
        continue;
      }

      pendingScans_.pop_front();
      if(!inputFrameDiagnosticPrinted_)
      {
        std::string odomHeaderFrame, odomChildFrame;
        getLastOdomFrames(odomHeaderFrame, odomChildFrame);
        inputFrameDiagnosticPrinted_ = true;
        ROS_INFO("LGD frame diagnostic | scan_frame='%s' odom_header='%s' odom_child='%s' configured_frame='%s' transform_input_to_base=%s sync=odom_cache_interpolation_or_nearest",
                 msg->header.frame_id.c_str(), odomHeaderFrame.c_str(), odomChildFrame.c_str(),
                 frameId_.c_str(), transformInputToBase_ ? "true" : "false");
      }

      if(!framesCompatible(msg->header.frame_id)) continue;
      if(enableGravityAlignment_ && !gravityEstimator_.ready())
      {
        continue;
      }


      std::vector<LGDPoint3D> pointsBase;
      if(!laserScanToBasePoints(*msg, pointsBase))
      {
        continue;
      }
      processFrame(msg->header.stamp, pointsBase, odomPose);
    }
  }

  void processPendingInputs()
  {
    if(inputType_ == "laserscan") processPendingScans();
    else processPendingClouds();
  }

  Eigen::Isometry3f lookupSensorToBase(const std::string & sourceFrame, const ros::Time & stamp, bool * ok)
  {
    *ok = true;
    if(!transformInputToBase_ || sourceFrame.empty() || sourceFrame == frameId_)
    {
      return Eigen::Isometry3f::Identity();
    }

    tf::StampedTransform tfTransform;
    try
    {
      tfListener_.waitForTransform(frameId_, sourceFrame, stamp, ros::Duration(waitForTransform_ ? waitForTransformDuration_ : 0.0));
      tfListener_.lookupTransform(frameId_, sourceFrame, stamp, tfTransform);
      return tfToEigen(tfTransform);
    }
    catch(const tf::TransformException & e)
    {
      if(allowIdentityIfTfMissing_)
      {
        ROS_WARN_THROTTLE(2.0, "TF %s <- %s unavailable at %.6f, using identity: %s", frameId_.c_str(), sourceFrame.c_str(), stamp.toSec(), e.what());
        return Eigen::Isometry3f::Identity();
      }
      ROS_WARN_THROTTLE(2.0, "TF %s <- %s unavailable at %.6f, frame skipped: %s", frameId_.c_str(), sourceFrame.c_str(), stamp.toSec(), e.what());
      *ok = false;
      return Eigen::Isometry3f::Identity();
    }
  }

  bool pointCloud2ToBasePoints(const sensor_msgs::PointCloud2 & msg, std::vector<LGDPoint3D> & out)
  {
    bool tfOk = true;
    const Eigen::Isometry3f sensorToBase = lookupSensorToBase(msg.header.frame_id, msg.header.stamp, &tfOk);
    if(!tfOk)
    {
      return false;
    }

    pcl::PointCloud<pcl::PointXYZ>::Ptr cloud(new pcl::PointCloud<pcl::PointXYZ>);
    pcl::fromROSMsg(msg, *cloud);
    if(!cloud || cloud->empty())
    {
      return false;
    }

    if(voxelLeafSize_ > 0.0f)
    {
      pcl::VoxelGrid<pcl::PointXYZ> voxel;
      voxel.setInputCloud(cloud);
      voxel.setLeafSize(voxelLeafSize_, voxelLeafSize_, voxelLeafSize_);
      pcl::PointCloud<pcl::PointXYZ>::Ptr filtered(new pcl::PointCloud<pcl::PointXYZ>);
      voxel.filter(*filtered);
      cloud = filtered;
    }

    out.reserve(cloud->size());
    for(size_t i=0; i<cloud->size(); ++i)
    {
      const pcl::PointXYZ & p = cloud->at(i);
      if(!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z))
      {
        continue;
      }
      Eigen::Vector3f q = sensorToBase * Eigen::Vector3f(p.x, p.y, p.z);
      appendPreprocessedPoint(q, out);
    }
    return !out.empty();
  }

  bool laserScanToBasePoints(const sensor_msgs::LaserScan & msg, std::vector<LGDPoint3D> & out)
  {
    bool tfOk = true;
    const Eigen::Isometry3f sensorToBase = lookupSensorToBase(msg.header.frame_id, msg.header.stamp, &tfOk);
    if(!tfOk)
    {
      return false;
    }

    out.reserve(msg.ranges.size());
    for(size_t i=0; i<msg.ranges.size(); ++i)
    {
      const float r = msg.ranges[i];
      if(!std::isfinite(r) || r <= 0.0f)
      {
        continue;
      }
      if(r < msg.range_min || r > msg.range_max)
      {
        continue;
      }
      const float angle = msg.angle_min + static_cast<float>(i) * msg.angle_increment;
      const Eigen::Vector3f q = sensorToBase * Eigen::Vector3f(r * std::cos(angle), r * std::sin(angle), 0.0f);
      appendPreprocessedPoint(q, out);
    }
    return !out.empty();
  }

  void appendPreprocessedPoint(const Eigen::Vector3f & q, std::vector<LGDPoint3D> & out) const
  {
    const float x = q.x();
    const float y = q.y();
    const float z = q.z();
    if(!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z))
    {
      return;
    }
    if(useZFilter_ && (z < zMin_ || z > zMax_))
    {
      return;
    }
    const float r = std::sqrt(x*x + y*y + z*z);
    if(!std::isfinite(r) || r <= 0.0f)
    {
      return;
    }
    if(minRange_ > 0.0f && r < minRange_)
    {
      return;
    }
    const float rangeMax = maxRange_ > 0.0f ? maxRange_ : lgdMaxRange_;
    if(rangeMax > 0.0f && r > rangeMax)
    {
      return;
    }
    out.push_back(LGDPoint3D(x, y, z));
  }

  bool framesCompatible(const std::string & cloudFrame) const
  {
    std::string parent, child;
    getLastOdomFrames(parent, child);
    const std::string expected = transformInputToBase_ ? frameId_ : cloudFrame;
    if(cloudFrame.empty() || expected.empty() || child.empty() || expected != child)
    {
      ROS_WARN_THROTTLE(2.0, "VCF-LGD frame mismatch: point reference '%s', odometry child '%s'. Supply a correctly transformed pose or set frame_id/TF.", expected.c_str(), child.c_str());
      return false;
    }
    return true;
  }

  void processFrame(const ros::Time & stamp,
                    const std::vector<LGDPoint3D> & pointsBase,
                    const Pose3 & odomPose)
  {
    if(stamp.toSec() <= 0.0 || pointsBase.empty()) return;
    ++currentId_;
    const Eigen::Matrix3f rotation = virtualRotationFromOdom(odomPose.T);
    LGDDescriptor current = buildLGDDescriptor(pointsBase, rotation, 0.0f,
        lgdRings_, lgdSectors_, lgdMaxRange_, lgdVerticalLayerMin_, lgdVerticalLayerMax_);
    evaluateLGDConfidence(current, lgdVarianceWeightC_, lgdConfidenceEta_);
    vcf_lgd_ros::LoopCandidates output;
    output.header.stamp = stamp;
    std::string parent, child;
    getLastOdomFrames(parent, child);
    output.header.frame_id = child;
    output.current_id = currentId_;
    const bool enabled = lgdStartCompareId_ <= 0 || currentId_ >= lgdStartCompareId_;
    for(const HistoryEntry & hist : descriptorDb_)
    {
      if(!enabled) break;
      if(lgdRecentExcludeK_ > 0 && hist.id >= currentId_ - lgdRecentExcludeK_) continue;
      const double dt = stamp.toSec() - hist.stamp;
      if(dt <= 0.0 || dt < candidateMinTimeDiff_) continue;
      float bestScore = 0.0f;
      int bestShift = -lgdAngleSearchSteps_;
      bool first = true;
      for(int shift = -lgdAngleSearchSteps_; shift <= lgdAngleSearchSteps_; ++shift)
      {
        const float score = compareLGDDescriptors(current, hist.descriptor, nullptr,
            LGDConfidencePairMode::kMin, true, shift);
        if(first || score > bestScore)
        {
          first = false;
          bestScore = score;
          bestShift = shift;
        }
      }
      if(!std::isfinite(bestScore) || bestScore <= 0.0f || bestScore < similarityThreshold_) continue;
      vcf_lgd_ros::LoopCandidate candidate;
      candidate.current_id = currentId_;
      candidate.historical_id = hist.id;
      candidate.current_stamp = stamp;
      candidate.historical_stamp.fromSec(hist.stamp);
      candidate.similarity = bestScore;
      candidate.best_shift = bestShift;
      candidate.best_angle_deg = bestShift * (360.0f / static_cast<float>(lgdSectors_));
      output.candidates.push_back(candidate);
    }
    std::sort(output.candidates.begin(), output.candidates.end(),
        [](const vcf_lgd_ros::LoopCandidate & a, const vcf_lgd_ros::LoopCandidate & b) {
          if(a.similarity != b.similarity) return a.similarity > b.similarity;
          return a.historical_id < b.historical_id;
        });
    if(output.candidates.size() > static_cast<size_t>(topK_)) output.candidates.resize(topK_);
    HistoryEntry entry;
    entry.id = currentId_;
    entry.stamp = stamp.toSec();
    entry.descriptor = std::move(current);
    descriptorDb_.push_back(std::move(entry));
    candidatePub_.publish(output);
  }

  ros::NodeHandle nh_;
  ros::NodeHandle pnh_;
  tf::TransformListener tfListener_;
  ros::CallbackQueue odomCallbackQueue_;
  ros::NodeHandle odomNh_;
  std::unique_ptr<ros::AsyncSpinner> odomSpinner_;
  ros::WallTimer pendingTimer_;
  mutable std::mutex odomMutex_;

  std::string inputType_;
  std::string pointsTopic_;
  std::string scanTopic_;
  std::string odomTopic_;
  std::string imuTopic_;
  std::string frameId_;
  bool waitForTransform_ = true;
  double waitForTransformDuration_ = 3.0;
  bool transformInputToBase_ = true;
  bool allowIdentityIfTfMissing_ = false;
  int approxSyncQueueSize_ = 60; // deprecated; kept for YAML compatibility
  double odomCacheDuration_ = 10.0;
  double odomMaxTimeDiff_ = 0.10;
  int inputPendingQueueSize_ = 200;

  bool enableGravityAlignment_ = false;
  double gravityInitDuration_ = 1.0;
  int gravityMinSamples_ = 50;
  float gravityAccelSign_ = 0.0f;
  float gravityImuToBodyRollDeg_ = 0.0f;
  float gravityImuToBodyPitchDeg_ = 0.0f;
  float gravityImuToBodyYawDeg_ = 0.0f;
  GravityAlignmentEstimator gravityEstimator_;

  double descriptorFrameRate_ = 1.0;

  int lgdSectors_ = 60;
  int lgdRings_ = 30;
  float lgdMaxRange_ = 30.0f;
  std::string lgdVirtualRotationMode_ = "full_3d";
  int lgdVerticalLayerMin_ = 1;
  int lgdVerticalLayerMax_ = 30;
  int lgdAngleSearchSteps_ = 10;
  // Physical angle per index step is derived as 360 / lgdSectors_.
  float lgdVarianceWeightC_ = 2.0f;
  float lgdConfidenceEta_ = 0.15f;
  LGDConfidencePairMode lgdConfidencePairMode_ = LGDConfidencePairMode::kMin;
  int lgdStartCompareId_ = 6;
  int lgdRecentExcludeK_ = 5;
  double candidateMinTimeDiff_ = 0.0;


  float minRange_ = 0.0f;
  float maxRange_ = 30.0f;
  bool useZFilter_ = false;
  float zMin_ = -2.0f;
  float zMax_ = 2.0f;
  float voxelLeafSize_ = 0.0f;

  bool inputFrameDiagnosticPrinted_ = false;

  int currentId_ = 0;
  DescriptorFrameSelector selector_;
  std::vector<HistoryEntry> descriptorDb_;
  ros::Publisher candidatePub_;
  int topK_ = 3;
  float similarityThreshold_ = 0.98f;
  PoseCache odomCache_;
  ros::Subscriber imuSub_;
  ros::Subscriber odomSub_;
  ros::Subscriber cloudDirectSub_;
  ros::Subscriber scanDirectSub_;
  std::deque<sensor_msgs::PointCloud2ConstPtr> pendingClouds_;
  std::deque<sensor_msgs::LaserScanConstPtr> pendingScans_;
  std::string lastOdomHeaderFrame_;
  std::string lastOdomChildFrame_;
};

} // namespace vcf_lgd

int main(int argc, char ** argv)
{
  ros::init(argc, argv, "vcf_lgd_node");
  vcf_lgd::VcfLgdNode node;
  ros::spin();
  return 0;
}
