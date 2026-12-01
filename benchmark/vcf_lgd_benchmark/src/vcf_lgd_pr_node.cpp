#include <ros/ros.h>
#include <ros/package.h>
#include <stdexcept>
#include <ros/callback_queue.h>
#include <ros/spinner.h>
#include <sensor_msgs/PointCloud2.h>
#include <sensor_msgs/LaserScan.h>
#include <sensor_msgs/Imu.h>
#include <nav_msgs/Odometry.h>
#include <geometry_msgs/PoseStamped.h>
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

#include <vcf_lgd/csv_writer.h>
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

static std::string f2s(float v)
{
  return csvFloat(v);
}

static std::string d2s(double v)
{
  std::ostringstream oss;
  oss << std::setprecision(12) << v;
  return oss.str();
}

struct DescriptorEntry
{
  int id = 0;
  double stamp = 0.0;
  Pose3 odomPose;
  Pose3 gtPose;
  LGDDescriptor descriptor;
};

struct PairRow
{
  int queryId = 0;
  int candidateId = 0;
  double queryStamp = 0.0;
  double candidateStamp = 0.0;
  double timeDiff = 0.0;
  float gtDistance = 0.0f;
  float gtYawDiff = 0.0f;
  int label = -1;
  int queryHasPositive = 0;
  float score = 0.0f;
  LGDMatchStats stats;
  int scoreRankAll = -1;
  int bestCandidateAll = 0;
  int currentTotalPoints = 0;
  int historyTotalPoints = 0;
  int currentNonEmptyCells = 0;
  int historyNonEmptyCells = 0;
  Pose3 queryOdom;
  Pose3 candidateOdom;
  Pose3 queryGt;
  Pose3 candidateGt;
};

class VcfLgdPrNode
{
public:
  VcfLgdPrNode() : nh_(), pnh_("~"), tfListener_(ros::Duration(30.0))
  {
    loadParameters();
    selector_.setFixedRate(descriptorFrameRate_);
    gtCache_.setDuration(gtCacheDuration_);
    odomCache_.setDuration(odomCacheDuration_);
    openCsvFiles();
    setupSubscribers();

    ROS_INFO("LGD PR node initialized. input_type=%s point_topic=%s odom_topic=%s gt_topic=%s descriptor_rate=%.3f Hz",
             inputType_.c_str(), pointsTopic_.c_str(), odomTopic_.c_str(), gtTopic_.c_str(), descriptorFrameRate_);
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

  ~VcfLgdPrNode()
  {
    if(odomSpinner_) odomSpinner_->stop();
    pairWriter_.flush();
    frameWriter_.flush();
  }

private:
  void loadParameters()
  {
    pnh_.param("input_type", inputType_, std::string("pointcloud2"));
    pnh_.param("points_topic", pointsTopic_, std::string("/points"));
    pnh_.param("scan_topic", scanTopic_, std::string("/scan"));
    pnh_.param("odom_topic", odomTopic_, std::string("/Odometry"));
    pnh_.param("gt_topic", gtTopic_, std::string("/ground_truth/pose"));
    pnh_.param("gt_message_type", gtMessageType_, std::string("pose_stamped"));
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
    pnh_.param("gt_cache_duration", gtCacheDuration_, 600.0);
    pnh_.param("gt_max_time_diff", gtMaxTimeDiff_, 0.10);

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

    pnh_.param("positive_radius", positiveRadius_, 1.0f);
    pnh_.param("negative_radius", negativeRadius_, 2.0f);
    pnh_.param("label_min_time_diff", labelMinTimeDiff_, 10.0);
    pnh_.param("label_use_yaw", labelUseYaw_, false);
    pnh_.param("positive_yaw_diff_deg", positiveYawDiffDeg_, 180.0f);

    pnh_.param("min_range", minRange_, 0.0f);
    pnh_.param("max_range", maxRange_, lgdMaxRange_);
    pnh_.param("use_z_filter", useZFilter_, false);
    pnh_.param("z_min", zMin_, -2.0f);
    pnh_.param("z_max", zMax_, 2.0f);
    pnh_.param("voxel_leaf_size", voxelLeafSize_, 0.0f);

    std::string outputDir;
    const std::string packagePath = ros::package::getPath("vcf_lgd_benchmark");
    if(packagePath.empty()) throw std::runtime_error("Cannot locate vcf_lgd_benchmark package");
    pnh_.param("output_dir", outputDir, packagePath + "/results/Dynamic01");
    if(outputDir.empty() || outputDir[0] != '/') throw std::runtime_error("output_dir must resolve to an absolute path");
    pairScoresCsv_ = outputDir + "/lgd_pair_scores.csv";
    descriptorFramesCsv_ = outputDir + "/lgd_descriptor_frames.csv";
    pnh_.param("overwrite_output", overwriteOutput_, true);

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

  void openCsvFiles()
  {
    const std::string pairHeader =
        "query_id,candidate_id,query_stamp,candidate_stamp,time_diff,gt_distance,gt_yaw_diff,label,query_has_positive,"
        "lgd_score,confidence,total_difference,diff_median_unweighted,current_mean_variance,current_max_variance,history_mean_variance,history_max_variance,best_shift_deg,score_rank_all,"
        "best_candidate_all,current_total_points,history_total_points,"
        "current_nonempty_cells,history_nonempty_cells,support_cells,current_only_nonempty_cells,history_only_nonempty_cells,both_empty_cells,"
        "query_odom_x,query_odom_y,query_odom_z,query_odom_yaw,candidate_odom_x,candidate_odom_y,candidate_odom_z,candidate_odom_yaw,"
        "query_gt_x,query_gt_y,query_gt_z,query_gt_yaw,candidate_gt_x,candidate_gt_y,candidate_gt_z,candidate_gt_yaw,"
        "query_reference_variance,history_reference_variance,variance_weight_c,confidence_eta,one_sided_empty_mode,distance_metric,virtual_rotation_mode,vertical_layer_min,vertical_layer_max,gravity_alignment_enabled,gravity_alignment_tilt_deg";

    const std::string frameHeader =
        "id,stamp,odom_x,odom_y,odom_z,odom_yaw,gt_x,gt_y,gt_z,gt_yaw,total_points,nonempty_cells,candidate_count_written,response_time_ms,"
        "gravity_alignment_enabled,gravity_alignment_tilt_deg,vertical_layer_min,vertical_layer_max,reference_variance,variance_weight_c,confidence_eta,one_sided_empty_mode,distance_metric,"
        "gravity_window_start,gravity_window_end,gravity_last_sample,descriptor_grid_origin";

    if(!pairWriter_.open(pairScoresCsv_, pairHeader, overwriteOutput_))
    {
      throw std::runtime_error("Cannot open pair_scores_csv: " + pairScoresCsv_);
    }
    if(!frameWriter_.open(descriptorFramesCsv_, frameHeader, overwriteOutput_))
    {
      throw std::runtime_error("Cannot open descriptor_frames_csv: " + descriptorFramesCsv_);
    }
  }

  void setupSubscribers()
  {
    // GT remains evaluation-only and is cached independently.
    if(gtMessageType_ == "odometry")
    {
      gtSub_ = nh_.subscribe(gtTopic_, 5000, &VcfLgdPrNode::gtOdomCallback, this);
      ROS_INFO("GT input: nav_msgs/Odometry on %s", gtTopic_.c_str());
    }
    else
    {
      if(gtMessageType_ != "pose_stamped")
      {
        ROS_WARN("Unknown gt_message_type='%s'; falling back to pose_stamped.", gtMessageType_.c_str());
        gtMessageType_ = "pose_stamped";
      }
      gtSub_ = nh_.subscribe(gtTopic_, 5000, &VcfLgdPrNode::gtCallback, this);
      ROS_INFO("GT input: geometry_msgs/PoseStamped on %s", gtTopic_.c_str());
    }
    if(enableGravityAlignment_)
    {
      imuSub_ = nh_.subscribe(imuTopic_, 5000, &VcfLgdPrNode::imuCallback, this);
      ROS_INFO("VCF gravity alignment enabled: subscribing IMU topic %s", imuTopic_.c_str());
    }

    // Deterministic laser/odometry association: odometry is cached by its data
    // timestamp and every laser frame queries/interpolates that cache.  This
    // removes message_filters::ApproximateTime callback-order dependence.
    // Keep odometry cache updates responsive while the main ROS queue is
    // computing long descriptor matches. All odometry cache access is locked.
    odomNh_ = nh_;
    odomNh_.setCallbackQueue(&odomCallbackQueue_);
    odomSub_ = odomNh_.subscribe(odomTopic_, 5000, &VcfLgdPrNode::odomCallback, this);
    odomSpinner_.reset(new ros::AsyncSpinner(1, &odomCallbackQueue_));
    odomSpinner_->start();
    // Main callback queue periodically drains selected queries when odom arrives.
    pendingTimer_ = nh_.createWallTimer(ros::WallDuration(0.05), &VcfLgdPrNode::pendingTimerCallback, this);
    if(inputType_ == "laserscan")
    {
      scanDirectSub_ = nh_.subscribe(scanTopic_, 300, &VcfLgdPrNode::scanInputCallback, this);
      ROS_INFO("Subscribed LaserScan + independent Odometry cache; deterministic timestamp association enabled.");
    }
    else
    {
      cloudDirectSub_ = nh_.subscribe(pointsTopic_, 300, &VcfLgdPrNode::cloudInputCallback, this);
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
    // touches descriptor/CSV/gravity state (owned by the main ROS queue).
    std::lock_guard<std::mutex> lock(odomMutex_);
    odomCache_.add(p);
    lastOdomHeaderFrame_ = odomMsg->header.frame_id;
    lastOdomChildFrame_ = odomMsg->child_frame_id;
  }

  void gtCallback(const geometry_msgs::PoseStampedConstPtr & gtMsg)
  {
    if(!gtMsg || gtMsg->header.stamp.toSec() <= 0.0)
    {
      return;
    }
    Pose3 gtPose;
    gtPose.stamp = gtMsg->header.stamp.toSec();
    gtPose.T = poseMsgToEigen(gtMsg->pose);
    gtCache_.add(gtPose);
  }

  void gtOdomCallback(const nav_msgs::OdometryConstPtr & gtMsg)
  {
    if(!gtMsg || gtMsg->header.stamp.toSec() <= 0.0) return;
    Pose3 pose;
    pose.stamp = gtMsg->header.stamp.toSec();
    pose.T = poseMsgToEigen(gtMsg->pose.pose);
    gtCache_.add(pose);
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

  void processFrame(const ros::Time & stamp,
                    const std::vector<LGDPoint3D> & pointsBase,
                    const Pose3 & odomPose)
  {
    if(stamp.toSec() <= 0.0 || pointsBase.empty())
    {
      return;
    }

    Pose3 gtPose;
    if(!gtCache_.nearest(stamp.toSec(), gtMaxTimeDiff_, gtPose))
    {
      ROS_WARN_THROTTLE(2.0, "No GT pose within %.3f s of LGD query stamp %.6f; query skipped.",
                        gtMaxTimeDiff_, stamp.toSec());
      return;
    }

    ++currentId_;

    // Response time is measured for the online single-frame LGD query stage only.
    // It starts after the fixed-grid query frame has been selected and converted,
    // and stops before CSV writing and offline PR post-processing.
    const ros::WallTime responseStart = ros::WallTime::now();

    const std::vector<LGDPoint3D> & currentPoints = pointsBase;

    const Eigen::Matrix3f robotToVirtualRotation = virtualRotationFromOdom(odomPose.T);
    // One original descriptor and one confidence evaluation per query frame.
    // All integer-sector yaw perturbations are logical views during matching.
    LGDDescriptor currentDescriptor = buildLGDDescriptor(
        currentPoints, robotToVirtualRotation, 0.0f,
        lgdRings_, lgdSectors_, lgdMaxRange_,
        lgdVerticalLayerMin_, lgdVerticalLayerMax_);
    evaluateLGDConfidence(currentDescriptor, lgdVarianceWeightC_, lgdConfidenceEta_);

    std::vector<PairRow> rows;
    rows.reserve(descriptorDb_.size());

    // start_compare_id 表示“从第几个当前检索帧开始进行历史比较”，
    // 不是永久排除编号较小的历史帧。
    const bool comparisonEnabled = (lgdStartCompareId_ <= 0 || currentId_ >= lgdStartCompareId_);
    for(size_t i=0; comparisonEnabled && i<descriptorDb_.size(); ++i)
    {
      const DescriptorEntry & hist = descriptorDb_[i];
      if(hist.id <= 0 || hist.id == currentId_)
      {
        continue;
      }
      if(lgdRecentExcludeK_ > 0 && hist.id >= currentId_ - lgdRecentExcludeK_)
      {
        continue;
      }
      const double dt = stamp.toSec() - hist.stamp;
      if(candidateMinTimeDiff_ > 0.0 && dt < candidateMinTimeDiff_)
      {
        continue;
      }

      // Match ONLY the cached per-cell median and confidence over integer
      // column shifts. Run CSV diagnostics ONCE for the selected best shift.
      float bestScore = 0.0f;
      int bestShift = -lgdAngleSearchSteps_;
      bool first = true;
      for(int shift=-lgdAngleSearchSteps_; shift<=lgdAngleSearchSteps_; ++shift)
      {
        const float score = compareLGDDescriptors(
            currentDescriptor, hist.descriptor, nullptr,
            lgdConfidencePairMode_, true, shift);
        if(first || score > bestScore)
        {
          first = false;
          bestScore = score;
          bestShift = shift;
        }
      }
      LGDMatchStats bestStats;
      computeLGDMatchDiagnostics(currentDescriptor, hist.descriptor, bestScore,
                                 bestStats, true, bestShift);
      bestStats.bestShiftDeg = static_cast<float>(bestShift) *
                               (360.0f / static_cast<float>(lgdSectors_));

      PairRow row;
      row.queryId = currentId_;
      row.candidateId = hist.id;
      row.queryStamp = stamp.toSec();
      row.candidateStamp = hist.stamp;
      row.timeDiff = dt;
      // Labels are assigned after the response timer is stopped so that GT
      // evaluation work is not counted as online loop-detection time.
      row.score = bestScore;
      row.stats = bestStats;
      row.currentTotalPoints = currentDescriptor.totalPoints;
      row.historyTotalPoints = hist.descriptor.totalPoints;
      row.currentNonEmptyCells = currentDescriptor.nonEmptyCells;
      row.historyNonEmptyCells = hist.descriptor.nonEmptyCells;
      row.queryOdom = odomPose;
      row.candidateOdom = hist.odomPose;
      row.queryGt = gtPose;
      row.candidateGt = hist.gtPose;
      rows.push_back(row);
    }

    // 一帧在线处理时间到“与全部合法历史候选的相似度均已生成”为止。
    // 候选排序、GT 标签、CSV 写入和历史库稀疏判定均属于评价/记录过程，不计入方法处理时间。
    const double responseTimeMs = (ros::WallTime::now() - responseStart).toSec() * 1000.0;

    finalizeRanks(rows);
    assignLabels(rows);
    writePairRows(rows);

    writeDescriptorFrame(currentId_, stamp.toSec(), odomPose, gtPose, currentDescriptor, static_cast<int>(rows.size()), responseTimeMs);
    flushCsvWriters();

    // Every accepted evaluation frame is inserted after matching. GT is never
    // used to select historical candidates or decide database insertion.
    DescriptorEntry currentEntry;
    currentEntry.id = currentId_;
    currentEntry.stamp = stamp.toSec();
    currentEntry.odomPose = odomPose;
    currentEntry.gtPose = gtPose;
    currentEntry.descriptor = currentDescriptor;
    descriptorDb_.push_back(currentEntry);
    ROS_INFO("LGD descriptor frame id=%d stamp=%.3f points=%d compared=%zu db=%zu",
             currentId_, stamp.toSec(), currentDescriptor.totalPoints, rows.size(), descriptorDb_.size());
  }

  int makeLabel(float gtDistance, float gtYawDiffDeg, double dt) const
  {
    if(labelMinTimeDiff_ > 0.0 && dt < labelMinTimeDiff_)
    {
      return -1;
    }
    if(gtDistance <= positiveRadius_)
    {
      if(labelUseYaw_ && gtYawDiffDeg > positiveYawDiffDeg_)
      {
        return -1;
      }
      return 1;
    }
    if(gtDistance >= negativeRadius_)
    {
      return 0;
    }
    return -1;
  }

  void finalizeRanks(std::vector<PairRow> & rows)
  {
    if(rows.empty())
    {
      return;
    }

    std::vector<size_t> order(rows.size());
    std::iota(order.begin(), order.end(), 0);
    std::sort(order.begin(), order.end(), [&](size_t a, size_t b){
      if(rows[a].score == rows[b].score)
      {
        return rows[a].candidateId < rows[b].candidateId;
      }
      return rows[a].score > rows[b].score;
    });

    for(size_t k=0; k<order.size(); ++k)
    {
      PairRow & r = rows[order[k]];
      r.scoreRankAll = static_cast<int>(k) + 1;
      r.bestCandidateAll = (k == 0) ? 1 : 0;
    }
  }

  void assignLabels(std::vector<PairRow> & rows) const
  {
    bool queryHasPositive = false;
    for(size_t i=0; i<rows.size(); ++i)
    {
      PairRow & r = rows[i];
      r.gtDistance = planarDistance(r.queryGt.T, r.candidateGt.T);
      r.gtYawDiff = std::fabs(normalizeAngle(yawFromIsometry(r.queryGt.T) - yawFromIsometry(r.candidateGt.T))) * 180.0f / static_cast<float>(M_PI);
      r.label = makeLabel(r.gtDistance, r.gtYawDiff, r.timeDiff);
      if(r.label == 1)
      {
        queryHasPositive = true;
      }
    }

    for(size_t i=0; i<rows.size(); ++i)
    {
      rows[i].queryHasPositive = queryHasPositive ? 1 : 0;
    }
  }

  void writePairRows(const std::vector<PairRow> & rows)
  {
    for(size_t i=0; i<rows.size(); ++i)
    {
      writePairRow(rows[i]);
    }
  }

  void writePairRow(const PairRow & r)
  {
    if(!pairWriter_.good())
    {
      return;
    }
    std::ostringstream oss;
    oss << r.queryId << ','
        << r.candidateId << ','
        << d2s(r.queryStamp) << ','
        << d2s(r.candidateStamp) << ','
        << d2s(r.timeDiff) << ','
        << f2s(r.gtDistance) << ','
        << f2s(r.gtYawDiff) << ','
        << r.label << ','
        << r.queryHasPositive << ','
        << f2s(r.score) << ','
        << f2s(r.score) << ','
        << f2s(r.stats.totalDifference) << ','
        << f2s(r.stats.medianDifference) << ','
        << f2s(r.stats.currentMeanVariance) << ','
        << f2s(r.stats.currentMaxVariance) << ','
        << f2s(r.stats.historyMeanVariance) << ','
        << f2s(r.stats.historyMaxVariance) << ','
        << f2s(r.stats.bestShiftDeg) << ','
        << r.scoreRankAll << ','
        << r.bestCandidateAll << ','
        << r.currentTotalPoints << ','
        << r.historyTotalPoints << ','
        << r.currentNonEmptyCells << ','
        << r.historyNonEmptyCells << ','
        << r.stats.supportCells << ','
        << r.stats.currentOnlyNonEmptyCells << ','
        << r.stats.historyOnlyNonEmptyCells << ','
        << r.stats.bothEmptyCells << ','
        << f2s(r.queryOdom.T.translation().x()) << ','
        << f2s(r.queryOdom.T.translation().y()) << ','
        << f2s(r.queryOdom.T.translation().z()) << ','
        << f2s(yawFromIsometry(r.queryOdom.T)) << ','
        << f2s(r.candidateOdom.T.translation().x()) << ','
        << f2s(r.candidateOdom.T.translation().y()) << ','
        << f2s(r.candidateOdom.T.translation().z()) << ','
        << f2s(yawFromIsometry(r.candidateOdom.T)) << ','
        << f2s(r.queryGt.T.translation().x()) << ','
        << f2s(r.queryGt.T.translation().y()) << ','
        << f2s(r.queryGt.T.translation().z()) << ','
        << f2s(yawFromIsometry(r.queryGt.T)) << ','
        << f2s(r.candidateGt.T.translation().x()) << ','
        << f2s(r.candidateGt.T.translation().y()) << ','
        << f2s(r.candidateGt.T.translation().z()) << ','
        << f2s(yawFromIsometry(r.candidateGt.T)) << ','
        << f2s(r.stats.currentReferenceVariance) << ','
        << f2s(r.stats.historyReferenceVariance) << ','
        << f2s(lgdVarianceWeightC_) << ','
        << f2s(lgdConfidenceEta_) << ','
        << 1 << ','
        << "cosine" << ','
        << lgdVirtualRotationMode_ << ',' 
        << lgdVerticalLayerMin_ << ','
        << lgdVerticalLayerMax_ << ','
        << (enableGravityAlignment_ ? 1 : 0) << ','
        << f2s(gravityEstimator_.ready() ? gravityEstimator_.tiltDeg() : 0.0f);
    pairWriter_.writeRawLine(oss.str());
  }

  void writeDescriptorFrame(int id,
                            double stamp,
                            const Pose3 & odom,
                            const Pose3 & gt,
                            const LGDDescriptor & desc,
                            int candidateCountWritten,
                            double responseTimeMs)
  {
    if(!frameWriter_.good())
    {
      return;
    }
    std::ostringstream oss;
    oss << id << ','
        << d2s(stamp) << ','
        << f2s(odom.T.translation().x()) << ','
        << f2s(odom.T.translation().y()) << ','
        << f2s(odom.T.translation().z()) << ','
        << f2s(yawFromIsometry(odom.T)) << ','
        << f2s(gt.T.translation().x()) << ','
        << f2s(gt.T.translation().y()) << ','
        << f2s(gt.T.translation().z()) << ','
        << f2s(yawFromIsometry(gt.T)) << ','
        << desc.totalPoints << ','
        << desc.nonEmptyCells << ','
        << candidateCountWritten << ','
        << d2s(responseTimeMs) << ','
        << (enableGravityAlignment_ ? 1 : 0) << ','
        << f2s(gravityEstimator_.ready() ? gravityEstimator_.tiltDeg() : 0.0f) << ','
        << lgdVerticalLayerMin_ << ','
        << lgdVerticalLayerMax_ << ','
        << f2s(desc.referenceVariance) << ','
        << f2s(lgdVarianceWeightC_) << ','
        << f2s(lgdConfidenceEta_) << ','
        << 1 << ','
        << "cosine" << ','
        << d2s(gravityEstimator_.windowStartStamp()) << ','
        << d2s(gravityEstimator_.windowEndStamp()) << ','
        << d2s(gravityEstimator_.lastIncludedStamp()) << ','
        << d2s(selector_.hasOrigin() ? selector_.originStamp() : 0.0);
    frameWriter_.writeRawLine(oss.str());
  }

  void flushCsvWriters()
  {
    pairWriter_.flush();
    frameWriter_.flush();
  }

private:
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
  std::string gtTopic_;
  std::string gtMessageType_ = "pose_stamped";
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
  double gtCacheDuration_ = 600.0;
  double gtMaxTimeDiff_ = 0.10;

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

  float positiveRadius_ = 0.5f;
  float negativeRadius_ = 2.0f;
  double labelMinTimeDiff_ = 0.0;
  bool labelUseYaw_ = false;
  float positiveYawDiffDeg_ = 180.0f;

  float minRange_ = 0.0f;
  float maxRange_ = 30.0f;
  bool useZFilter_ = false;
  float zMin_ = -2.0f;
  float zMax_ = 2.0f;
  float voxelLeafSize_ = 0.0f;

  std::string pairScoresCsv_;
  std::string descriptorFramesCsv_;
  bool overwriteOutput_ = true;
  bool inputFrameDiagnosticPrinted_ = false;

  int currentId_ = 0;
  DescriptorFrameSelector selector_;
  std::vector<DescriptorEntry> descriptorDb_;
  CsvWriter pairWriter_;
  CsvWriter frameWriter_;
  PoseCache gtCache_;
  PoseCache odomCache_;
  ros::Subscriber gtSub_;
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
  ros::init(argc, argv, "vcf_lgd_pr_node");
  vcf_lgd::VcfLgdPrNode node;
  ros::spin();
  return 0;
}
