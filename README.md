# uav-planning-control (RMUC 2027 初版规控框架)

面向 **RoboMaster 2027 超级对抗赛（RMUC 2027）空中系统**（机库 + 最多 4 架 4Wh 微型自主无人机）的轻量级、**零外部依赖 C++17** 规划与控制基础代码库。核心算法可直接移植至轻量机载算力板（RDK / OrangePi / Jetson / STM32H7 等）或封装为 ROS/ROS2 节点。

---

## 一、针对 RMUC 2027 无人机新规的核心设计

| RMUC 2027 新规约束 | 本仓库对应模块与实现 |
| :--- | :--- |
| **单机供电 ≤ 4Wh**（约 2S 540mAh） | `QuadrotorModel` 内置旋翼动量功耗 + 航电功耗 + 电池电压压降模型；`Se3DfbcController` 实现电压压降油门补偿；`Rmuc2027Fsm` 内置低电自动返航回库阈值 |
| **起飞后禁止 WiFi/蓝牙/UWB 等射频通信** | `SwarmCoordinator` 在机库内起飞前完成 **4 机高度分层 + 错峰起飞 + 时空防撞预规划**；`onboard_bridge_stub.hpp` 区分机库内有线/NFC 预加载与飞行中可见光（VLC）接口 |
| **取消专职云台手操作，全自主任务** | `Rmuc2027Fsm` 闭环覆盖：机库弹射起飞（校验 ≤15° 竖直锥角）→ 3D A\* + Minimum Snap 绕障巡航 → 动目标 EKF + 3D PNG 末制导拦截 → 精准回库降落 |
| **安全员一键紧急停桨** | `QuadrotorModel::TriggerEmergencyStop()` 与状态机 `EMERGENCY_STOP` 即时切断电机输出 |

---

## 二、目录结构

```text
uav-planning-control/
├── CMakeLists.txt
├── config/
│   └── micro_uav_4wh.yaml                # 4Wh 微型无人机物理参数与控制参数参考
├── include/uav_pc/
│   ├── common/
│   │   ├── math_types.hpp                # Vec3 / Mat3 / Quat / SO(3) 轻量数学库
│   │   ├── linear_solver.hpp             # 局部主元高斯消元 (Minimum Snap 求解)
│   │   └── types.hpp                     # 状态量、微分平坦参考量、控制指令、障碍物定义
│   ├── dynamics/quadrotor_model.hpp      # 6-DoF 微型四旋翼动力学 (RK4 + 阻力 + 4Wh 电池)
│   ├── estimation/target_ekf.hpp         # 6 状态常速度卡尔曼滤波 (动目标位置/速度估计)
│   ├── mapping/voxel_grid.hpp            # 3D 占据栅格地图 + 障碍物膨胀 + 射线碰撞检测
│   ├── planning/
│   │   ├── astar_3d.hpp                  # 26 邻域 3D A* + 视线剪枝
│   │   ├── min_snap_traj.hpp             # 7 阶多项式 C^4 连续 Minimum Snap + 动力学时间缩放
│   │   ├── terminal_guidance.hpp         # 3D 真比例导引 (PNG) 末段拦截制导
│   │   └── swarm_coordinator.hpp         # 机库端 4 机无射频通信高度分层 + 错峰预规划
│   ├── control/
│   │   ├── se3_dfbc_controller.hpp       # 微分平坦 + SE(3) 几何轨迹跟踪控制 (对标 px4ctrl)
│   │   └── indi_rate_controller.hpp      # 底层角速度控制与陀螺耦合解耦
│   └── mission/rmuc2027_fsm.hpp          # RMUC 2027 全流程自主任务状态机
├── src/                                  # 核心模块实现
├── apps/
│   ├── sim_rmuc2027_mission.cpp          # 单机全流程 + 4 机协同 6-DoF 闭环仿真主程序
│   └── onboard_bridge_stub.hpp           # 实机 PX4 / Betaflight / 机库 NFC+VLC 硬件抽象层
├── tests/test_uav_pc.cpp                 # 单元测试套件 (14 项核心断言)
└── scripts/generate_report.py            # 零依赖 Python 遥测可视化报告生成器
```

---

## 三、快速编译与运行

只需 `CMake >= 3.16` 与支持 C++17 的编译器（无需安装 Eigen / ROS / Gazebo 即可先跑通算法闭环）：

```bash
# 1. 编译核心库、单元测试与仿真程序
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j

# 2. 运行全部单元测试
ctest --test-dir build --output-on-failure

# 3. 运行 RMUC 2027 单机全流程 & 4 机无射频协同仿真
./build/sim_rmuc2027_mission

# 4. 生成交互式 HTML 飞行遥测分析面板 (logs/flight_report.html)
python3 scripts/generate_report.py
```

### 初版仿真基准结果（默认参数）
- **场景 1（单机全流程自主出击）**：
  - 巡航绕障轨迹平均跟踪误差：`~0.28 m`（含侧风扰动与状态切换）
  - 敌方机动目标末制导命中速度：`6.89 m/s`，脱靶量：`0.25 m`
  - 回库精准降落水平误差：`0.023 m`
  - 单次完整出击耗电：`0.23 Wh / 4.00 Wh`
- **场景 2（机库 4 机无射频通信协同）**：
  - 4 架机分配 4 个独立高度层（`1.60m / 2.25m / 2.90m / 3.55m`）与错峰起飞延迟
  - 6-DoF 闭环实飞全程最小机间距离：`0.79 m`

---

## 四、后续实机迭代路线（v0.2 → 上场）

1. **接入实机飞控接口**：继承 `apps/onboard_bridge_stub.hpp` 中的 `IOnboardFlightBridge`，对接 PX4（MAVLink `SET_ATTITUDE_TARGET`）或 Betaflight（MSP）。
2. **接入机载定位与视觉**：将 VIO（VINS-Fusion）或轻量光流 + ToF 位姿注入 `UavState`，将机载检测到的装甲板/AprilTag 坐标输入 `TargetEKF`。
3. **升级规划后端**：在现有 `MinSnapTrajectory` 基础上，可进一步引入 **MINCO / GCOPTER** 安全飞行走廊（SFC）时空联合优化，提升高密度障碍穿越速度。
4. **完善机库通信协议**：实现机库有线/NFC 预加载包（`HangarPreLaunchPacket`）与起飞后可见光通信（`VisibleLightOpticalPacket`，注意满足 40mm 内照度 ≤ 300Lux 规范）。
