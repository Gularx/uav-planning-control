#pragma once

// RMUC 2027 实机部署接口适配模板 (Header-only Stub)
// 说明:
// 1. 机载飞控通信: 可对接 PX4 (MAVLink SET_ATTITUDE_TARGET / MAVROS)
//    或 Betaflight/iNav (MSP_SET_RAW_RC / 串口自定义角速度协议)
// 2. 机库通信边界 (严格遵循 RMUC 2027 规则):
//    - 机库内: 通过触点串口/CAN 或 NFC 近场通信加载任务航点与高度层
//    - 起飞后: 禁止 WiFi/蓝牙/UWB/2.4G数传，仅允许可见光 (VLC, <=300Lux) 接收更新

#include <cstdint>
#include <functional>

#include "uav_pc/common/types.hpp"

namespace uav_pc {

struct HangarPreLaunchPacket {
  uint8_t drone_id{0};
  uint8_t mission_type{0};        // 0: 巡航侦察, 1: 装甲板打击, 2: 反制飞镖
  float launch_delay_s{0.0f};
  float cruise_altitude_m{2.0f};
  float target_hint_xyz[3]{0.0f, 0.0f, 0.5f};
  uint16_t crc16{0};
};

struct VisibleLightOpticalPacket {
  uint8_t target_valid{0};
  uint8_t force_rtl{0};           // 指挥手经机库可见光下发的返航指令
  float target_world_xyz[3]{0.0f, 0.0f, 0.5f};
};

class IOnboardFlightBridge {
 public:
  virtual ~IOnboardFlightBridge() = default;

  // 从 VIO / 光流+ToF+IMU 获取当前位姿与 4Wh 电池电压
  virtual bool ReadUavState(UavState& out_state) = 0;

  // 下发 SE(3) 控制器计算得到的 [归一化油门 + 机体系三轴角速度] 给底层飞控
  // PX4 对应 SET_ATTITUDE_TARGET (type_mask 忽略姿态仅控 body_rate + thrust)
  virtual bool SendBodyRateThrust(const BodyRateCommand& cmd) = 0;

  // 机库内有线/NFC 加载任务 (起飞前调用)
  virtual bool ReceiveHangarPreLaunchPacket(HangarPreLaunchPacket& pkt) = 0;

  // 飞行期间通过机载光敏/高速相机解码机库或友机可见光指令 (非射频)
  virtual bool PollVisibleLightPacket(VisibleLightOpticalPacket& pkt) = 0;
};

}  // namespace uav_pc
