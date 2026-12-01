# robot-pipeline 全机型多流迁移计划

## 摘要

把 dev 已经真机验证的全机型多频录制行为迁移到 master 的源时间与诊断架构上，并删除整帧兼容调度。

## TODO

-   [ ] 让 dual Alicia + Piper、single Piper 和 test robot 实现独立相机读取与源时间契约。
-   [ ] 为所有内置机型提供显式多频配置；single Piper 恢复 dev 已验证的左主右从 + 头部/右腕相机拓扑。
-   [ ] 删除 `BaseEnv` 的兼容调度与 recorder 的 `collect()` 回退，只保留逐流事件路径。
-   [ ] 增加机型配置、逐流时间、运行时和 MCAP 回读回归测试。
-   [ ] 运行 robot-pipeline 完整测试与 lint，通过后删除本计划并更新索引。
