# robotics

Unitree 机器人相关的多子项目集合，涵盖远程操控、动作生成、仿真训练和官方 SDK。

## 仓库结构与功能
- `avp_teleoperate`：Apple Vision Pro + TeleVision 的远程操控，实现头/腕相机流、手势输入、G1/H1 手臂与手爪控制。详细见 `avp_teleoperate/README.md`。
- `motion_gen`：将 AMASS 数据重定向到 G1/H1 的动作生成流水线，含数据处理、SMPL 仿真与 MJCF 资源。流程见 `motion_gen/README.md`。
- `dancing`：基于 Isaac Gym 的跳舞模仿训练与回放，使用 `legged_gym` + `rsl_rl` 环境和机器人网格资源。说明见 `dancing/README.md`。
- `stand`：G1 起立/翻滚等站起策略训练，含两阶段发现与可部署跟踪策略，见 `stand/README.md`。
- `walk`：行走与多动作策略（行走、舞蹈、武术等）的仿真与真机部署，状态机与策略权重位于 `policy/`，见 `walk/README_zh.md`。
- `unitree_sdk2`：官方 C++ SDK（头文件、预编译库与示例），构建与安装方式见 `unitree_sdk2/README.md`。

## 使用建议
- 各子项目依赖差异较大（Python 3.8/conda、Isaac Gym、Mujoco、GPU/CUDA 等），请按对应子目录 README 安装环境。
- 大体流程：使用 `motion_gen` 生成/重定向动作 → 在 `dancing`/`stand`/`walk` 中训练或回放策略 → 使用 `avp_teleoperate`/`walk` 的部署脚本在仿真或真机上运行。
- 资源文件体积较大（URDF/STL/网格、预处理动作），请保证磁盘空间，并根据需要下载或生成数据。
