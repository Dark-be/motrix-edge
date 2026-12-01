# 单臂、推理动作、Pose 示教与电机遥测实施计划

## 摘要

本计划按当前 `layout + arms`、多频采集和薄 Adapter 架构重建四项用户可见能力；各项独立验证、独立
提交，不引入旧版兼容字段。

## TODO

- [x] 增加 `single_piper` Edge Adapter、entry point、能力与发现回归测试。
- [x] 为策略配置增加 `output_layout` / `output_arms`，在会话绑定时校验并贯通单步、连续与 RTC 下发。
- [x] 增加可中断的 `chunk` rollout：执行一段 RTC execution horizon 后自动回到 READY。
- [x] 贯通 teleop 的 `follow_space` / `follow_axes` HTTP、状态和 Console 契约。
- [x] 在 robot-pipeline 实现 Pose absolute / delta 映射、轴锁定、失败原子性和机型能力校验。
- [x] 用 `streams.motor.enabled` 采集 joint velocity、实测 torque 与实际 tau_ff，并写入 MCAP 和信号布局元数据。
- [x] 更新内置配置与 Console 表单，删除不再支持的旧推理 preset 字段。
- [ ] 运行格式化、静态检查、后端/robot-pipeline/Console 测试并记录尚待实机验收项。
