#ifndef QUALISYS_DRIVER_H
#define QUALISYS_DRIVER_H

#include <set>
#include <string>
#include <vector>
#include <boost/asio.hpp>
#include <mocap_base/MoCapDriverBase.h>
#include <mocap_qualisys/RTProtocol.h>

namespace mocap {
class QualisysDriver : public MoCapDriverBase {
 public:
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
  explicit QualisysDriver(rclcpp::Node::SharedPtr node)
  : MoCapDriverBase(std::move(node)),
    max_accel(10.0), frame_interval(0.01), last_packet_time(0),
    process_noise(Eigen::Matrix<double, 12, 12>::Zero()),
    measurement_noise(Eigen::Matrix<double, 6, 6>::Zero()) {}
  ~QualisysDriver() override { disconnect(); }
  bool init() override;
  bool run() override;
  void disconnect() override;
 private:
  void handleFrame() override;
  void handleSubject(int subject_index) override;
  static double deg2rad;
  int base_port;
  unsigned short udp_stream_port;
  int qtm_protocol_version;
  CRTProtocol port_protocol;
  CRTPacket * prt_packet{};
  std::set<std::string> model_set;
  double max_accel;
  double frame_interval;
  bool track_markers{};
  unsigned long last_packet_time;
  Eigen::Matrix<double, 12, 12> process_noise;
  Eigen::Matrix<double, 6, 6> measurement_noise;
  double start_time_local_{0.0};
  double start_time_packet_{0.0};
};
}  // namespace mocap
#endif
