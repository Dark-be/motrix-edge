# robot-pipeline 笛卡尔动作栈实施计划

## 摘要

按 [Piper 笛卡尔运动学](../design/robot_pipeline_cartesian.md) 的约定，将原 MR !69 拆成四层
可独立审查的 robot 侧契约增量。MotrixSim 运动学基础已由 !72 合入 `master`；当前依次收敛
状态分段、同步回执、关节/夹爪作用域布局和 Piper 笛卡尔布局。每层合并后将下一层 rebase 到
`master`；整栈合入后删除本计划并更新索引。

## 状态

| 层级 | 范围                                  | Issue / MR | 合并后状态 |
| ---- | ------------------------------------- | ---------- | ---------- |
| 1/4  | joint / gripper 状态与目标分段        | #66        | 已完成     |
| 2/4  | 同步运动回执与 caller deadline        | #67        | 已完成     |
| 3/4  | scoped joint / gripper action layouts | #68 / !76  | 已完成     |
| 4/4  | Piper `pose` / `pose_delta` layouts   | #69 / !77  | 待处理     |

## TODO

-   [x] #66：分离 joint / gripper 状态与目标段，同时保持公开逐臂交错向量兼容。
-   [x] #67：增加同步运动回执和 caller deadline，超时调用方不得导致延迟运动。
-   [x] #68 / !76：增加 `layout + arms`、原子 scoped 提交及 Edge `joint+gripper` 兼容转换。
-   [ ] #69 / !77：在 !76 合并后 rebase 到 `master`，使用既有 MotrixSim 后端接入 Piper
        `pose` / `pose_delta` 布局和同采样位姿观测。
-   [ ] 整栈验收：四层契约全部落地、最终测试通过后，删除本计划并从 `wiki/plan/index.md` 移除入口。
