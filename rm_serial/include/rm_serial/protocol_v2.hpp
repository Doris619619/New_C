#pragma once
#include <cstdint>
#include <vector>
#include <cstring>

#include "rm_serial/crc.hpp"  // 使用 crc16::Get_CRC16_Check_Sum

namespace rm_serial
{
// ========== 常量 ==========
constexpr uint8_t PROTOCOL_V1_SOF = 0x5A;  // 旧协议帧头，便于 v1 回退
constexpr uint8_t PROTOCOL_V2_SOF = 0xA5;  // 新协议帧头
constexpr uint8_t FRAME_HEAD      = PROTOCOL_V2_SOF;

// ========== V2 帧头 ==========
struct ProtocolV2Header
{
  uint8_t  sof;        // 固定 0xA5
  uint8_t  len;        // payload 长度
  uint8_t  id;         // 消息 ID
  uint16_t header_crc; // 只对 sof,len,id 三字节做 CRC16，初值 0xFFFF
} __attribute__((packed));

// ========== 消息 ID ==========
// 只保留你 rm_serial.cpp 里真正用到的集合，方便先通过编译
enum : uint8_t
{
  // 下行（MCU -> 上位机）
  V2_ID_IMU_EULER   = 0x01,
  V2_ID_GIMBAL_ODOM = 0x02,
  V2_ID_ROBOT_INFO  = 0x03,

  // 上行（上位机 -> MCU）
  V2_ID_CMD_GIMBAL  = 0x81,
  V2_ID_CMD_TRACKER = 0x82,
  V2_ID_CMD_SHOOT   = 0x83,
};

// ========== 载荷结构体 ==========
struct V2PayloadImuEuler   { float roll;  float pitch; float yaw; } __attribute__((packed));
struct V2PayloadGimbalOdom { float pitch_odom; float yaw_odom;    } __attribute__((packed));
struct V2PayloadRobotInfo  { uint8_t robot_id;                    } __attribute__((packed));

struct V2PayloadCmdGimbal  { float  pitch; float  yaw;            } __attribute__((packed));
struct V2PayloadCmdTracker { uint8_t tracking;                    } __attribute__((packed));
struct V2PayloadCmdShoot   { uint8_t fric_on; uint8_t fire;       } __attribute__((packed));

// ========== 组帧工具函数 ==========
// 生成：| hdr(4B+2B CRC) | payload(len) | CRC16(2B, little-endian) |
inline std::vector<uint8_t> make_v2_frame(uint8_t id, const void* payload, size_t payload_len)
{
  ProtocolV2Header h{};
  h.sof = PROTOCOL_V2_SOF;
  h.len = static_cast<uint8_t>(payload_len);
  h.id  = id;
  h.header_crc = crc16::Get_CRC16_Check_Sum(reinterpret_cast<const uint8_t*>(&h), 3, 0xFFFF);

  const size_t total = sizeof(ProtocolV2Header) + payload_len + 2;
  std::vector<uint8_t> buf(total);

  // header
  std::memcpy(buf.data(), &h, sizeof(h));
  // payload
  if (payload_len && payload) {
    std::memcpy(buf.data() + sizeof(h), payload, payload_len);
  }
  // tail CRC（对 header+payload 做 CRC16，初值 0xFFFF；小端存放）
  const uint16_t crc = crc16::Get_CRC16_Check_Sum(buf.data(), static_cast<uint32_t>(total - 2), 0xFFFF);
  buf[total - 2] = static_cast<uint8_t>(crc & 0xFF);
  buf[total - 1] = static_cast<uint8_t>((crc >> 8) & 0xFF);

  return buf;
}

} // namespace rm_serial

