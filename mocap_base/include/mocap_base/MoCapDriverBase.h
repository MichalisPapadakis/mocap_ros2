#ifndef MOCAP_DRIVER_BASE_H
#define MOCAP_DRIVER_BASE_H

#include <map>
#include <memory>
#include <shared_mutex>
#include <string>
#include <vector>

#include <Eigen/Dense>
#include <Eigen/Geometry>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <tf2_ros/transform_broadcaster.h>
#include <mocap_base/KalmanFilter.h>
#include <mocap_base/msg/marker.hpp>
#include <mocap_base/msg/marker_list.hpp>

namespace mocap {
class Subject {
 public:
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
  enum Status { LOST, INITIALIZING, TRACKED };
  Subject(const rclcpp::Node::SharedPtr & node, const std::string & sub_name,
          const std::string & parent_frame);
  const std::string & getName();
  void setName(const std::string & sub_name);
  const Status & getStatus();
  void enable();
  void disable();
  const Eigen::Quaterniond & getAttitude();
  const Eigen::Vector3d & getPosition();
  const Eigen::Vector3d & getAngularVel();
  const Eigen::Vector3d & getLinearVel();
  bool setParameters(const Eigen::Matrix<double, 12, 12> & input_covariance,
                     const Eigen::Matrix<double, 6, 6> & measurement_covariance,
                     const int & frequency);
  void processNewMeasurement(const double & time, const Eigen::Quaterniond & attitude,
                             const Eigen::Vector3d & position);
  using SubjectPtr = std::shared_ptr<Subject>;
 private:
  std::string name;
  KalmanFilter kFilter;
  Status status;
  std::shared_mutex mutex;
  rclcpp::Node::SharedPtr node;
  std::string parent_frame;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr filtered_publisher;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr raw_publisher;
  rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr velocity_publisher;
};

class Markers {
 public:
  void init(const rclcpp::Node::SharedPtr & node, const std::string & parent_frame);
  void processNewMeasurement(const double & time,
                             const std::vector<mocap_base::msg::Marker> & markers);
 private:
  rclcpp::Node::SharedPtr node;
  std::string parent_frame;
  rclcpp::Publisher<mocap_base::msg::MarkerList>::SharedPtr publisher;
};

class MoCapDriverBase {
 public:
  explicit MoCapDriverBase(rclcpp::Node::SharedPtr node);
  virtual ~MoCapDriverBase() = default;
  virtual bool init() = 0;
  virtual bool run() = 0;
  virtual void disconnect() = 0;
 protected:
  virtual void handleFrame() = 0;
  virtual void handleSubject(int subject_index) = 0;
  rclcpp::Node::SharedPtr node;
  std::string server_address;
  unsigned int frame_rate;
  std::vector<std::string> model_list;
  std::map<std::string, Subject::SubjectPtr> subjects;
  Markers markers;
  bool publish_tf;
  std::string fixed_frame_id;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_publisher;
};
}  // namespace mocap
#endif
