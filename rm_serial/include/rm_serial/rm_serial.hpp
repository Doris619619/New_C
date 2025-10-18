#ifndef SERIAL_DRIVER__RM_SERIAL_HPP_
#define SERIAL_DRIVER__RM_SERIAL_HPP_
#include <rclcpp/parameter_client.hpp>
#include <rcl_interfaces/msg/set_parameters_result.hpp>
// ---------------------- C++ ----------------------
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

// ---------------------- ROS 2 --------------------
#include <rclcpp/rclcpp.hpp>
#include <rclcpp/publisher.hpp>
#include <rclcpp/subscription.hpp>

// -------------------- Messages -------------------
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <example_interfaces/msg/u_int8.hpp>
#include <auto_aim_interfaces/msg/target.hpp>
#include <pb_rm_interfaces/msg/robot_state_info.hpp>

// -------------------- Project --------------------
#include "rm_serial/serial_driver.hpp"   // Port
#include "rm_serial/packet.hpp"          // SendPacket/DownReceivePacket & helpers
#include "rm_serial/robot_info.hpp"      // RobotModels
#include "rm_serial/crc.hpp"             // CRC helpers

namespace rm_serial_driver
{

// 若你的工程里有心跳发布器，这个前置声明能保证不需要额外包含其头文件也可编译；
// 若没有该类，实现里会把它当作可选功能。
struct HeartBeatPublisher {
  using SharedPtr = std::shared_ptr<HeartBeatPublisher>;
  static SharedPtr create(rclcpp::Node * node);
};

class EXTSerialDriver : public rclcpp::Node
{
public:
  explicit EXTSerialDriver(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());
  ~EXTSerialDriver() override = default;

private:

	void setParam(const rclcpp::Parameter & param);
	bool getDetectColor(uint8_t robot_id, uint8_t & color);
	bool initial_set_param_{false};
	uint8_t previous_receive_color_{255};            // 255 作为未初始化的哨兵值
	std::string detector_node_name_;
	std::shared_ptr<rclcpp::AsyncParametersClient> detector_param_client_;

	// set_parameters 的共享 future（注意类型）
	using SetParamsFuture = std::shared_future<
  	std::vector<rcl_interfaces::msg::SetParametersResult>>;
	SetParamsFuture set_param_future_;


  // ------------------- 接收线程 ---------------------
  void receiveData();

  // ------------------- 上行(PC->电控) ---------------
  void cmdGimbalJointCallback(const sensor_msgs::msg::JointState::SharedPtr msg);
  void visionTargetCallback(const auto_aim_interfaces::msg::Target::SharedPtr msg);
  void cmdShootCallback(const example_interfaces::msg::UInt8::SharedPtr msg);

  // ------------------- 下行(电控->PC) 路由 ----------
  void dispatchToROS(uint8_t id, const uint8_t * payload, size_t len);

private:
  // ------------------- 串口 -------------------------
  std::unique_ptr<Port> port_;  // 在构造函数中初始化

  // ------------------- 发布器 -----------------------
  rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr imu_pub_;
  rclcpp::Publisher<pb_rm_interfaces::msg::RobotStateInfo>::SharedPtr robot_state_info_pub_;
  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr joint_state_pub_;

  // ------------------- 订阅器 -----------------------
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr cmd_gimbal_joint_sub_;
  rclcpp::Subscription<auto_aim_interfaces::msg::Target>::SharedPtr cmd_tracking_sub_;
  rclcpp::Subscription<example_interfaces::msg::UInt8>::SharedPtr cmd_shoot_sub_;

  // ------------------- 状态缓存 ---------------------
  float last_gimbal_pitch_odom_joint_{0.f};
  float last_gimbal_yaw_odom_joint_{0.f};
  RobotModels robot_models_{};

  // ------------------- 心跳(可选) -------------------
  HeartBeatPublisher::SharedPtr heartbeat_;
};

}  // namespace rm_serial_driver

#endif  // SERIAL_DRIVER__RM_SERIAL_HPP_

