#include <ros/ros.h>
#include <nav_msgs/Odometry.h>
#include <Eigen/Core>
#include <Eigen/Geometry>

#include <string>
#include <vector>

namespace
{
Eigen::Isometry3d poseMsgToEigen(const geometry_msgs::Pose & pose)
{
  Eigen::Quaterniond q(pose.orientation.w,
                       pose.orientation.x,
                       pose.orientation.y,
                       pose.orientation.z);
  if(q.norm() < 1e-12)
  {
    q = Eigen::Quaterniond::Identity();
  }
  q.normalize();

  Eigen::Isometry3d T = Eigen::Isometry3d::Identity();
  T.linear() = q.toRotationMatrix();
  T.translation() = Eigen::Vector3d(pose.position.x,
                                    pose.position.y,
                                    pose.position.z);
  return T;
}

void eigenToPoseMsg(const Eigen::Isometry3d & T, geometry_msgs::Pose & pose)
{
  const Eigen::Quaterniond q(T.rotation());
  pose.position.x = T.translation().x();
  pose.position.y = T.translation().y();
  pose.position.z = T.translation().z();
  pose.orientation.x = q.x();
  pose.orientation.y = q.y();
  pose.orientation.z = q.z();
  pose.orientation.w = q.w();
}
}  // namespace

class FastlioOdomToBase
{
public:
  FastlioOdomToBase() : nh_(), pnh_("~")
  {
    pnh_.param("input_topic", inputTopic_, std::string("/Odometry_fastlio_raw"));
    pnh_.param("output_topic", outputTopic_, std::string("/Odometry"));
    pnh_.param("base_frame_id", baseFrameId_, std::string("base_link"));

    std::vector<double> t;
    std::vector<double> r;
    pnh_.getParam("base_to_imu_translation", t);
    pnh_.getParam("base_to_imu_rotation", r);

    if(t.size() != 3 || r.size() != 9)
    {
      ROS_FATAL("fastlio_odom_to_base requires base_to_imu_translation[3] and base_to_imu_rotation[9].");
      ros::shutdown();
      return;
    }

    Eigen::Matrix3d R_BI;
    R_BI << r[0], r[1], r[2],
            r[3], r[4], r[5],
            r[6], r[7], r[8];

    T_BI_.setIdentity();
    T_BI_.linear() = R_BI;
    T_BI_.translation() = Eigen::Vector3d(t[0], t[1], t[2]);
    T_IB_ = T_BI_.inverse();

    pub_ = nh_.advertise<nav_msgs::Odometry>(outputTopic_, 2000);
    sub_ = nh_.subscribe(inputTopic_, 2000, &FastlioOdomToBase::callback, this);

    ROS_INFO("FAST-LIO odom frame converter: %s -> %s, output child=%s",
             inputTopic_.c_str(), outputTopic_.c_str(), baseFrameId_.c_str());
    ROS_INFO("Using ^base T_imu translation=(%.5f, %.5f, %.5f).",
             T_BI_.translation().x(), T_BI_.translation().y(), T_BI_.translation().z());
  }

private:
  void callback(const nav_msgs::OdometryConstPtr & msg)
  {
    if(!msg) return;

    // FAST-LIO state pose is the IMU-body pose in its world frame:
    //   T_WI = input pose.
    // With the calibrated static transform T_BI (IMU pose in base_link),
    // the robot-base pose is:
    //   T_WB = T_WI * T_IB.
    const Eigen::Isometry3d T_WI = poseMsgToEigen(msg->pose.pose);
    const Eigen::Isometry3d T_WB = T_WI * T_IB_;

    nav_msgs::Odometry out = *msg;
    out.child_frame_id = baseFrameId_;
    eigenToPoseMsg(T_WB, out.pose.pose);

    // Twist/covariance are retained because VCF-LGD only consumes pose.
    // No TF is broadcast here: std.bag already contains odom -> base_link from
    // wheel odometry, and broadcasting another parent for base_link would make
    // the TF tree ambiguous. The converted pose is provided only on /Odometry.
    pub_.publish(out);
  }

  ros::NodeHandle nh_;
  ros::NodeHandle pnh_;
  ros::Subscriber sub_;
  ros::Publisher pub_;
  std::string inputTopic_;
  std::string outputTopic_;
  std::string baseFrameId_;
  Eigen::Isometry3d T_BI_ = Eigen::Isometry3d::Identity();
  Eigen::Isometry3d T_IB_ = Eigen::Isometry3d::Identity();
};

int main(int argc, char ** argv)
{
  ros::init(argc, argv, "fastlio_odom_to_base");
  FastlioOdomToBase node;
  ros::spin();
  return 0;
}
