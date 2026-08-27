#ifndef VICON_DRIVER_H
#define VICON_DRIVER_H

#include <set>
#include <string>
#include <boost/thread.hpp>
#include <mocap_base/MoCapDriverBase.h>
#include "ViconDataStreamSDK_CPP/DataStreamClient.h"

namespace mocap {
class ViconDriver : public MoCapDriverBase {
 public:
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
  explicit ViconDriver(rclcpp::Node::SharedPtr node)
  : MoCapDriverBase(std::move(node)),
    client(new ViconDataStreamSDK::CPP::Client()), max_accel(10.0),
    frame_interval(0.01), process_noise(Eigen::Matrix<double, 12, 12>::Zero()),
    measurement_noise(Eigen::Matrix<double, 6, 6>::Zero()) {}
  ~ViconDriver() override { disconnect(); delete client; }
  bool init() override;
  bool run() override;
  void disconnect() override;
 private:
  void handleFrame() override;
  void handleSubject(int subject_index) override;
  ViconDataStreamSDK::CPP::Client * client;
  double max_accel;
  double frame_interval;
  std::set<std::string> model_set;
  Eigen::Matrix<double, 12, 12> process_noise;
  Eigen::Matrix<double, 6, 6> measurement_noise;
  boost::shared_mutex mutex;
};
}  // namespace mocap
#endif
