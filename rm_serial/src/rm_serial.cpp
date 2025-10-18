#include "rm_serial/rm_serial.hpp"
#include "rm_serial/protocol_v2.hpp"
#include "rm_serial/ring_buffer.hpp"
#include "rm_serial/crc.hpp"
#include <tf2/LinearMath/Quaternion.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

#include <memory>
#include <string>
#include <vector>
#include <map>
#include <future>

#include <rclcpp/rclcpp.hpp>
#include <rclcpp/parameter_client.hpp>

#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <example_interfaces/msg/u_int8.hpp>
#include <auto_aim_interfaces/msg/target.hpp>
#include <pb_rm_interfaces/msg/robot_state_info.hpp>

namespace rm_serial_driver
{
    EXTSerialDriver::EXTSerialDriver(const rclcpp::NodeOptions &options)
        : Node("rm_serial_ext", options), port_{new Port(2)}
    {
        RCLCPP_INFO(get_logger(), "Start EXTSerialDriver!");

        // 声明参数
        declare_parameter("device_name", "/dev/ttyUSB0");
        declare_parameter("baud_rate", 921600);
        declare_parameter("parity", "none");
        declare_parameter("data_bits", 8);
        declare_parameter("stop_bits", 1);
        this->declare_parameter<std::string>("protocol", "v1");

        // 从参数服务器读取参数
        std::string device_name = this->get_parameter("device_name").as_string();
        uint32_t baud_rate = this->get_parameter("baud_rate").as_int();
        std::string parity = this->get_parameter("parity").as_string();
        std::string stop_bits = std::to_string(this->get_parameter("stop_bits").as_int());

        // Create Publisher
        imu_pub_ = this->create_publisher<sensor_msgs::msg::Imu>("serial/imu", 10);
        robot_state_info_pub_ =
            this->create_publisher<pb_rm_interfaces::msg::RobotStateInfo>("serial/robot_state_info", 10);
        joint_state_pub_ =
            this->create_publisher<sensor_msgs::msg::JointState>("serial/gimbal_joint_state", 10);

        // Subscribers
        cmd_gimbal_joint_sub_ = this->create_subscription<sensor_msgs::msg::JointState>(
            "cmd_gimbal_joint", 10,
            std::bind(&EXTSerialDriver::cmdGimbalJointCallback, this, std::placeholders::_1));

        cmd_tracking_sub_ = this->create_subscription<auto_aim_interfaces::msg::Target>(
            "tracker/target", 10,
            std::bind(&EXTSerialDriver::visionTargetCallback, this, std::placeholders::_1));
        
        cmd_shoot_sub_ = this->create_subscription<example_interfaces::msg::UInt8>(
            "cmd_shoot", 10,
            std::bind(&EXTSerialDriver::cmdShootCallback, this, std::placeholders::_1));
            
        try
        {
            // 关键修复：先调用 getParams 初始化 device_config_
            port_->getParams(device_name, baud_rate, "none", parity, stop_bits);
            
            // 现在 device_config_ 已经初始化，可以安全使用
            port_->serial_driver_->init_port(port_->device_name_, *port_->device_config_);
            if (!port_->serial_driver_->port()->is_open())
            {
                port_->serial_driver_->port()->open();
                port_->receive_thread_ = std::thread(&EXTSerialDriver::receiveData, this);
                RCLCPP_INFO(get_logger(), "serial open OK!");
            }
        }
        catch (const std::exception &ex)
        {
            RCLCPP_ERROR(
                get_logger(), "Error creating serial port: %s - %s", port_->device_name_.c_str(), ex.what());
            throw ex;
        }

        robot_models_.chassis = {
            {0, "无底盘"}, {1, "麦轮底盘"}, {2, "全向轮底盘"}, {3, "舵轮底盘"}, {4, "平衡底盘"}};
        robot_models_.gimbal = {{0, "无云台"}, {1, "yaw_pitch直连云台"}};
        robot_models_.shoot = {{0, "无发射机构"}, {1, "摩擦轮+拨弹盘"}, {2, "气动+拨弹盘"}};
        robot_models_.arm = {{0, "无机械臂"}, {1, "mini机械臂"}};
        robot_models_.custom_controller = {{0, "无自定义控制器"}, {1, "mini自定义控制器"}};

        // Heartbeat（如需）
        // heartbeat_ = std::make_shared<HeartBeatPublisher>(shared_from_this(), "serial_node_heartbeat", 1.0);
    }

    void EXTSerialDriver::receiveData()
    {
        std::vector<uint8_t> header(1);
        std::vector<uint8_t> data;
        data.reserve(sizeof(DownReceivePacket));

        while (rclcpp::ok())
        {
            try
            {
                port_->serial_driver_->port()->receive(header);

                if (header[0] == 0x5A)
                {
                    data.resize(sizeof(DownReceivePacket) - 1);
                    port_->serial_driver_->port()->receive(data);

                    data.insert(data.begin(), header[0]);
                    DownReceivePacket packet = fromVector<DownReceivePacket>(data);

                    bool crc_ok =
                        crc16::Verify_CRC16_Check_Sum(reinterpret_cast<const uint8_t *>(&packet), sizeof(packet));

                    // 添加详细的CRC校验结果日志
                    if (crc_ok)
                    {
                        RCLCPP_INFO(get_logger(), "✅ CRC PASS - 数据包校验成功");
                        
                        // 添加完整的数据包内容打印 - 用于调试下位机数据传输
                        RCLCPP_INFO(get_logger(),
                            "📊 完整数据包内容:\n"
                            "  yaw: %.2f\n"
                            "  pitch: %.2f\n"
                            "  roll: %.2f\n"
                            "  yaw_odom: %.2f\n"
                            "  pitch_odom: %.2f\n"
                            "  yaw_vel: %.2f\n"
                            "  pitch_vel: %.2f\n"
                            "  roll_vel: %.2f\n"
                            "  aim_x: %.2f\n"
                            "  aim_y: %.2f\n"
                            "  aim_z: %.2f\n"
                            "  robot_id: %d",
                            packet.yaw,
                            packet.pitch,
                            packet.roll,
                            packet.yaw_odom,
                            packet.pitch_odom,
                            packet.yaw_vel,
                            packet.pitch_vel,
                            packet.roll_vel,
                            packet.aim_x,
                            packet.aim_y,
                            packet.aim_z,
                            packet.robot_id);
                        
                        // publishImuData
                        sensor_msgs::msg::JointState joint_msg;
                        sensor_msgs::msg::Imu imu_msg;
                        imu_msg.header.stamp = joint_msg.header.stamp = now();
                        imu_msg.header.frame_id = "gimbal_pitch_odom";
                      
                        // Convert Euler angles to quaternion
                        tf2::Quaternion q2;
                        q2.setRPY(packet.roll, packet.pitch, packet.yaw);
                        imu_msg.orientation = tf2::toMsg(q2);
                        imu_msg.angular_velocity.x = packet.roll;
                        imu_msg.angular_velocity.y = packet.pitch;
                        imu_msg.angular_velocity.z = packet.yaw;
                        imu_pub_->publish(imu_msg);
                        
                        last_gimbal_pitch_odom_joint_ = packet.pitch_odom;
                        last_gimbal_yaw_odom_joint_ = packet.yaw_odom;
                        joint_msg.name = {
                          "gimbal_pitch_joint",
                          "gimbal_yaw_joint",
                          "gimbal_pitch_odom_joint",
                          "gimbal_yaw_odom_joint",
                        };
                        joint_msg.position = {
                            -packet.pitch,
                            packet.yaw,
                            -last_gimbal_pitch_odom_joint_,
                            last_gimbal_yaw_odom_joint_,
                        };
                        joint_state_pub_->publish(joint_msg);

                        // 添加数据内容日志以便调试
                        RCLCPP_DEBUG(get_logger(), 
                                    "接收数据 - roll: %.3f, pitch: %.3f, yaw: %.3f, "
                                    "pitch_odom: %.3f, yaw_odom: %.3f, robot_id: %d",
                                    packet.roll, packet.pitch, packet.yaw,
                                    packet.pitch_odom, packet.yaw_odom, packet.robot_id);

                        uint8_t detect_color;
                        if (getDetectColor(packet.robot_id, detect_color)) {
                          if (!initial_set_param_ || detect_color != previous_receive_color_) {
                            previous_receive_color_ = detect_color;
                            setParam(rclcpp::Parameter("detect_color", detect_color));
                            std::this_thread::sleep_for(std::chrono::milliseconds(500));
                          }
                        }
		            }
                    else
                    {
                        RCLCPP_ERROR(get_logger(), "❌ CRC ERROR! - 数据包校验失败");
                        RCLCPP_ERROR(get_logger(), "请检查: 1. 波特率设置 2. 数据包格式 3. 硬件连接");
                    }
                }
                else
                {
                    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 20, 
                                        "无效数据头: 0x%02X (期望: 0x5A)", header[0]);
                }
            }
            catch (const std::exception &ex)
            {
                RCLCPP_ERROR_THROTTLE(
                    get_logger(), *get_clock(), 20, "接收数据时出错: %s", ex.what());
                port_->reopenPort();
            }
        }
    }

    void EXTSerialDriver::cmdGimbalJointCallback(
        const sensor_msgs::msg::JointState::SharedPtr msg)
    {
        // 添加详细的调试日志
        RCLCPP_INFO(get_logger(), "=== 收到云台控制命令 ===");
        RCLCPP_INFO(get_logger(), "关节数量: %zu", msg->name.size());
        
        for (size_t i = 0; i < msg->name.size(); ++i) {
            RCLCPP_INFO(get_logger(), "关节 %s: 位置 %f", 
                       msg->name[i].c_str(), msg->position[i]);
        }
        
        // 现有的处理代码...
        if (msg->name.size() != msg->position.size()) {
            RCLCPP_ERROR(get_logger(), "关节名和位置数组大小不匹配");
            return;
        }
        
        try
        {
            SendPacket packet;
            for (size_t i = 0; i < msg->name.size(); ++i) {
                if (msg->name[i] == "gimbal_pitch_joint") {
                    packet.pitch = -msg->position[i];
                    RCLCPP_INFO(get_logger(), "设置pitch: %f", packet.pitch);
                } else if (msg->name[i] == "gimbal_yaw_joint") {
                    packet.yaw = msg->position[i];
                    RCLCPP_INFO(get_logger(), "设置yaw: %f", packet.yaw);
                }
            }

            RCLCPP_INFO(get_logger(), "准备发送串口数据...");
            crc16::Append_CRC16_Check_Sum(reinterpret_cast<uint8_t *>(&packet), sizeof(packet));
            std::vector<uint8_t> data = toVector(packet);
            port_->serial_driver_->port()->send(data);
            RCLCPP_INFO(get_logger(), "串口数据发送完成!");
        }
        catch (const std::exception &ex)
        {
            RCLCPP_ERROR(get_logger(), "发送数据时出错: %s", ex.what());
            port_->reopenPort();
        }
    }
      
    void EXTSerialDriver::visionTargetCallback(
        const auto_aim_interfaces::msg::Target::SharedPtr msg)
    {
        try
        {
            SendPacket packet;
            packet.tracking = msg->tracking;

            crc16::Append_CRC16_Check_Sum(reinterpret_cast<uint8_t *>(&packet), sizeof(packet));
            std::vector<uint8_t> data = toVector(packet);
            port_->serial_driver_->port()->send(data);
        }
        catch (const std::exception &ex)
        {
            RCLCPP_ERROR(get_logger(), "Error while sending data: %s", ex.what());
            port_->reopenPort();
        }
    }

    void EXTSerialDriver::cmdShootCallback(const example_interfaces::msg::UInt8::SharedPtr msg)
    {
        try
        {
            SendPacket packet;
            packet.fric_on = true;
            packet.fire = msg->data;

            crc16::Append_CRC16_Check_Sum(reinterpret_cast<uint8_t *>(&packet), sizeof(packet));
            std::vector<uint8_t> data = toVector(packet);
            port_->serial_driver_->port()->send(data);
        }
        catch (const std::exception &ex)
        {
            RCLCPP_ERROR(get_logger(), "Error while sending data: %s", ex.what());
            port_->reopenPort();
        }
    }
      
    void EXTSerialDriver::setParam(const rclcpp::Parameter & param)
    {
      if (!initial_set_param_) {
        auto node_graph = this->get_node_graph_interface();
        auto node_names = node_graph->get_node_names();
        std::vector<std::string> possible_detectors = {
          "armor_detector_openvino", "armor_detector_opencv"};
    
        for (const auto & name : possible_detectors) {
          for (const auto & node_name : node_names) {
            if (node_name.find(name) != std::string::npos) {
              detector_node_name_ = node_name;
              break;
            }
          }
          if (!detector_node_name_.empty()) {
            break;
          }
        }
    
        if (detector_node_name_.empty()) {
          RCLCPP_WARN_THROTTLE(get_logger(), *this->get_clock(), 1000, "No detector node found!");
          return;
        }
    
        detector_param_client_ =
          std::make_shared<rclcpp::AsyncParametersClient>(this, detector_node_name_);
        if (!detector_param_client_->service_is_ready()) {
          RCLCPP_WARN_THROTTLE(
            get_logger(), *this->get_clock(), 1000, "Service not ready, skipping parameter set");
          return;
        }
      }
    
      RCLCPP_INFO(get_logger(), "Setting detect_color to %ld...", param.as_int());
      
      // 使用回调版本，不再使用 ResultFuturePtr
      detector_param_client_->set_parameters(
        {param},
        [this, param](std::shared_future<std::vector<rcl_interfaces::msg::SetParametersResult>> results) {
          try {
            auto result_vec = results.get();
            for (const auto & result : result_vec) {
              if (!result.successful) {
                RCLCPP_ERROR(get_logger(), "Failed to set parameter: %s", result.reason.c_str());
                return;
              }
            }
            RCLCPP_INFO(get_logger(), "Successfully set detect_color to %ld!", param.as_int());
            initial_set_param_ = true;
          } catch (const std::exception & e) {
            RCLCPP_ERROR(get_logger(), "Exception while setting parameter: %s", e.what());
          }
        });
    }
    
    bool EXTSerialDriver::getDetectColor(uint8_t robot_id, uint8_t & color)
    {
      if (robot_id == 0 || (robot_id > 11 && robot_id < 101)) {
        RCLCPP_WARN_THROTTLE(
          get_logger(), *this->get_clock(), 1000, "Invalid robot ID: %d. Color not set.", robot_id);
        return false;
      }
      color = (robot_id >= 100) ? 0 : 1;
      return true;
    }
}

#include "rclcpp_components/register_node_macro.hpp"

RCLCPP_COMPONENTS_REGISTER_NODE(rm_serial_driver::EXTSerialDriver)
