/*
 * Copyright [2015]
 * [Kartik Mohta <kartikmohta@gmail.com>]
 * [Ke Sun <sunke.polyu@gmail.com>]
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 * http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 */

#include <cmath>
#include <climits>
#include <cstdint>
#include <Eigen/Dense>
#include <Eigen/Geometry>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <mocap_qualisys/QualisysDriver.h>

using namespace std;
using namespace Eigen;

namespace {
builtin_interfaces::msg::Time timeFromSeconds(double seconds)
{
  constexpr int64_t nanoseconds_per_second = 1000000000LL;
  const int64_t nanoseconds = static_cast<int64_t>(seconds * nanoseconds_per_second);
  builtin_interfaces::msg::Time message;
  message.sec = static_cast<int32_t>(nanoseconds / nanoseconds_per_second);
  message.nanosec = static_cast<uint32_t>(nanoseconds % nanoseconds_per_second);
  return message;
}
}  // namespace

namespace mocap{

double QualisysDriver::deg2rad = M_PI / 180.0;

bool QualisysDriver::init() {
  // The base port (as entered in QTM, TCP/IP port number, in the RT output tab
  // of the workspace options
  server_address = node->declare_parameter<std::string>("server_address", "");
  base_port = node->declare_parameter<int>("server_base_port", 22222);
  model_list = node->declare_parameter<std::vector<std::string>>(
    "model_list", std::vector<std::string>{});
  int unsigned_frame_rate;
  unsigned_frame_rate = node->declare_parameter<int>("frame_rate", 0);
  frame_rate = unsigned_frame_rate > 0 ? unsigned_frame_rate : 0;
  max_accel = node->declare_parameter<double>("max_accel", 10.0);
  publish_tf = node->declare_parameter<bool>("publish_tf", false);
  fixed_frame_id = node->declare_parameter<std::string>("fixed_frame_id", "mocap");
  int int_udp_port;
  int_udp_port = node->declare_parameter<int>("udp_port", -1);
  qtm_protocol_version = node->declare_parameter<int>("qtm_protocol_version", 18);
  bool track_6_dofs;
  bool track_labeled_markers;
  bool track_unlabeled_markers;
  track_6_dofs = node->declare_parameter<bool>("track_6_dofs", true);
  track_labeled_markers = node->declare_parameter<bool>("track_labeled_markers", false);
  track_unlabeled_markers = node->declare_parameter<bool>("track_unlabeled_markers", false);


  if (server_address.empty()){
    RCLCPP_FATAL(node->get_logger(), "server_address parameter is empty");
    return false;
  }

  udp_stream_port = 0;
  unsigned short* udp_port_ptr = nullptr;
  if (int_udp_port >= 0 && int_udp_port < USHRT_MAX){
    udp_stream_port = static_cast<unsigned short>(int_udp_port);
    udp_port_ptr = &udp_stream_port;
  }
  else if (int_udp_port < -1 || int_udp_port > USHRT_MAX){
    RCLCPP_WARN(node->get_logger(), "Invalid UDP port %i, falling back to TCP", int_udp_port);
  }
  // Connecting to the server
  RCLCPP_INFO(node->get_logger(), "Connecting to QTM server at %s:%d",
              server_address.c_str(), base_port);
  // Major protocol version is always 1, so only the minor version can be set
  const int major_protocol_version = 1;
  int minor_protocol_version = qtm_protocol_version;
  if (!port_protocol.Connect((char *)server_address.data(), 
                             base_port, 
                             udp_port_ptr, 
                             major_protocol_version, 
                             minor_protocol_version)) {
    RCLCPP_FATAL(node->get_logger(), "Connection to QTM server failed: %s",
                 port_protocol.GetErrorString());
    return false;
  }
  RCLCPP_INFO(node->get_logger(), "Connected to QTM server at %s:%d",
              server_address.c_str(), base_port);
  if (udp_stream_port > 0) 
  {
    RCLCPP_INFO(node->get_logger(), "Streaming data to UDP port %i", udp_stream_port);
  }
  bool bDataAvailable = false;
  // Get 6DOF settings
  if(track_6_dofs) {
    port_protocol.Read6DOFSettings(bDataAvailable);
    if (bDataAvailable == false) {
      RCLCPP_FATAL(node->get_logger(), "Reading 6DOF settings failed: %s",
                   port_protocol.GetErrorString());
      return false;
    }
  }
  // Get 3D marker settings
  track_markers = track_labeled_markers || track_unlabeled_markers;
  if(track_markers) {
    markers.init(node, fixed_frame_id);
    bDataAvailable = false;
    port_protocol.Read3DSettings(bDataAvailable);
    if (bDataAvailable == false) {
      RCLCPP_FATAL(node->get_logger(), "Reading 3D settings failed: %s",
                   port_protocol.GetErrorString());
      return false;
    }
  }
  // Read system settings
  if (!port_protocol.ReadCameraSystemSettings()){
    RCLCPP_FATAL(node->get_logger(), "Reading QTM system settings failed: %s",
                 port_protocol.GetErrorString());
    return false;
  }
  // Start streaming data frames
  unsigned int system_frequency = port_protocol.GetSystemFrequency();
  CRTProtocol::EStreamRate stream_rate_mode = CRTProtocol::EStreamRate::RateAllFrames;
  double dt = 1.0/(double)system_frequency;
  if (frame_rate < system_frequency && frame_rate > 0){
    stream_rate_mode = CRTProtocol::EStreamRate::RateFrequency;
    dt = 1.0/frame_rate;
  }
  else {
    if (frame_rate > system_frequency){
      RCLCPP_WARN(node->get_logger(), "Requested rate %i exceeds system rate %i",
                  frame_rate, system_frequency);
            }
    frame_rate = system_frequency;
  }
  bDataAvailable = port_protocol.StreamFrames(
      stream_rate_mode,
      frame_rate, // nRateArg
      udp_stream_port, // nUDPPort
      nullptr, // nUDPAddr
      ( (track_6_dofs ? CRTProtocol::cComponent6d : 0x0) |
        (track_labeled_markers ? CRTProtocol::cComponent3dRes : 0x0) |
        (track_unlabeled_markers ? CRTProtocol::cComponent3dNoLabelsRes : 0x0 )
      ));
  RCLCPP_INFO(node->get_logger(), "Frame rate: %i frames per second", frame_rate);
  // Calculate covariance matrices
  process_noise.topLeftCorner<6, 6>() =
    0.5*Matrix<double, 6, 6>::Identity()*dt*dt*max_accel;
  process_noise.bottomRightCorner<6, 6>() =
    Matrix<double, 6, 6>::Identity()*dt*max_accel;
  process_noise *= process_noise; // Make it a covariance
  measurement_noise =
    Matrix<double, 6, 6>::Identity()*1e-3;
  measurement_noise *= measurement_noise; // Make it a covariance
  model_set.insert(model_list.begin(), model_list.end());
  return true;
}

void QualisysDriver::disconnect() {
  RCLCPP_INFO(node->get_logger(), "Disconnected from QTM server at %s:%d",
              server_address.c_str(), base_port);
  port_protocol.StreamFramesStop();
  port_protocol.Disconnect();
  return;
}

bool QualisysDriver::run() {
  prt_packet = port_protocol.GetRTPacket();
  CRTPacket::EPacketType e_type;
  bool is_ok = false;

  if(port_protocol.ReceiveRTPacket(e_type, true)) {
    switch(e_type) {
      // Case 1 - sHeader.nType 0 indicates an error
      case CRTPacket::PacketError:
        RCLCPP_ERROR(node->get_logger(), "Error when streaming frames: %s",
                     port_protocol.GetRTPacket()->GetErrorString());
        break;

      // Case 2 - No more data
      case CRTPacket::PacketNoMoreData:
        RCLCPP_ERROR(node->get_logger(), "No more data; check whether RT capture is active");
        break;

      // Case 3 - Data received
      case CRTPacket::PacketData:
        handleFrame();
        is_ok = true;
        break;

      //Case 9 - None type, sent on disconnet
      case CRTPacket::PacketNone:
        break;

      default:
        RCLCPP_WARN(node->get_logger(), "Unhandled CRTPacket type: %i", e_type);
        break;
    }
  }
  else { // 
    RCLCPP_ERROR(node->get_logger(), "QTM receive error: %s", port_protocol.GetErrorString());
  }
  return is_ok;
}

void QualisysDriver::handleFrame() {
  // Number of rigid bodies
  int body_count = prt_packet->Get6DOFBodyCount();
  // Compute the timestamp
  static double previous_frame_time = 0.0;
  double current_frame_time = prt_packet->GetTimeStamp() / 1e6;
  if(start_time_local_ == 0)
  {
    start_time_local_ = node->now().seconds();
    start_time_packet_ = current_frame_time;
    previous_frame_time = current_frame_time;
  }
  else if (previous_frame_time > current_frame_time){
    RCLCPP_WARN(node->get_logger(), "Dropped old frame at %f; previous frame was %f",
                current_frame_time, previous_frame_time);
  }
  else {
    previous_frame_time = current_frame_time;
  }
  for (int i = 0; i< body_count; ++i) {
    string subject_name(port_protocol.Get6DOFBodyName(i));

    // Process the subject if required
    if (model_set.empty() || model_set.count(subject_name)) {
      // Create a new subject if it does not exist
      if (subjects.find(subject_name) == subjects.end()) {
        subjects[subject_name] = Subject::SubjectPtr(
            std::make_shared<Subject>(node, subject_name, fixed_frame_id));
        subjects[subject_name]->setParameters(
            process_noise, measurement_noise, frame_rate);
      }
      handleSubject(i);
    }
  }

  // Get markers
  std::vector<mocap_base::msg::Marker> marker_vec;
  const double packet_time = prt_packet->GetTimeStamp() / 1e6;
  const double time = start_time_local_ + (packet_time - start_time_packet_);

  // Number of labeled markers
  int labeled_marker_count = prt_packet->Get3DResidualMarkerCount();
  for(int i = 0; i < labeled_marker_count; ++i) {
    mocap_base::msg::Marker marker;
    const char* label = port_protocol.Get3DLabelName(i);
    if(label == nullptr) {
      RCLCPP_WARN(node->get_logger(), "Unable to read label of marker %d", i);
    } else {
      marker.id = label;
    }
    float x, y, z, r;
    prt_packet->Get3DResidualMarker(i, x, y, z, r);
    marker.position.x = x / 1000.;
    marker.position.y = y / 1000.;
    marker.position.z = z / 1000.;
    marker.residual = r;
    marker.tracked = isfinite(x);
    marker.labeled = true;
    marker_vec.push_back(marker);
  }

  // Number of unlabeled markers
  int unlabeled_marker_count = prt_packet->Get3DNoLabelsResidualMarkerCount();
  for(int i = 0; i < unlabeled_marker_count; ++i) {
    mocap_base::msg::Marker marker;
    float x, y, z, r;
    unsigned int id;
    prt_packet->Get3DNoLabelsResidualMarker(i, x, y, z, id, r);
    marker.position.x = x / 1000.;
    marker.position.y = y / 1000.;
    marker.position.z = z / 1000.;
    marker.residual = r;
    marker.tracked = isfinite(x);
    marker.labeled = false;
    marker.id = "Unlabeled_" + std::to_string(id);
    marker_vec.push_back(marker);
  }

  if(track_markers) {
    markers.processNewMeasurement(time, marker_vec);
  }

  return;
}

void QualisysDriver::handleSubject(int sub_idx) {
  // Name of the subject
  string subject_name(port_protocol.Get6DOFBodyName(sub_idx));
  // Pose of the subject
  const unsigned int matrix_size = 9;
  float x, y, z;
  float rot_array[matrix_size];
  prt_packet->Get6DOFBody(sub_idx, x, y, z, rot_array);

  // Check if the subject is tracked by looking for NaN in the received data
  bool nan_in_matrix = false;
  for (unsigned int i=0; i < matrix_size; i++){
    if (isnan(rot_array[i])) {
      nan_in_matrix = true;
      break;
    }
  }
  if(isnan(x) || isnan(y) || isnan(z) || nan_in_matrix) {
    if(subjects.at(subject_name)->getStatus() != Subject::LOST){
      subjects.at(subject_name)->disable();
    }
    return;
  }
  
  // Convert the rotation matrix to a quaternion
  Eigen::Matrix<float, 3, 3, Eigen::ColMajor> rot_matrix(rot_array);
  Eigen::Quaterniond m_att(rot_matrix.cast<double>());
  // Check if the subject is beeing tracked

  // Convert mm to m
  Eigen::Vector3d m_pos(x/1000.0, y/1000.0, z/1000.0);
  // Re-enable the object if it is lost previously
  if (subjects.at(subject_name)->getStatus() == Subject::LOST) {
    subjects.at(subject_name)->enable();
  }

  const double packet_time = prt_packet->GetTimeStamp() / 1e6;
  const double time = start_time_local_ + (packet_time - start_time_packet_);

  // Feed the new measurement to the subject
  subjects.at(subject_name)->processNewMeasurement(time, m_att, m_pos);

  // Publish tf if requred
  if (publish_tf &&
      subjects.at(subject_name)->getStatus() == Subject::TRACKED) {

    Quaterniond att = subjects.at(subject_name)->getAttitude();
    Vector3d pos = subjects.at(subject_name)->getPosition();
    geometry_msgs::msg::TransformStamped stamped_transform;
    stamped_transform.header.stamp = timeFromSeconds(time);
    stamped_transform.header.frame_id = fixed_frame_id;
    stamped_transform.child_frame_id = subject_name;
    stamped_transform.transform.translation.x = pos.x();
    stamped_transform.transform.translation.y = pos.y();
    stamped_transform.transform.translation.z = pos.z();
    stamped_transform.transform.rotation.x = att.x();
    stamped_transform.transform.rotation.y = att.y();
    stamped_transform.transform.rotation.z = att.z();
    stamped_transform.transform.rotation.w = att.w();
    tf_publisher->sendTransform(stamped_transform);
  }
  return;
}
}
