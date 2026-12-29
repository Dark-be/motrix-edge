# Piper 重力前馈

## 摘要

Piper 执行臂可在 MIT 下发时根据实测关节角计算重力力矩前馈。每个控制器独立配置补偿参数；主臂和只读臂不装载执行臂前馈。

## 参数与配置

重力模型、MJCF 指纹和标定参数由 `robot.dynamics.gravity` 管理。每个执行臂的配置位于其 `control.gravity`：

```yaml
robot:
    controllers:
        arm/left:
            driver: piper
            role: follower
            port: can_left
            control:
                mode: mit
                max_joint_speed_rad_s: 3.0
                gravity:
                    enabled: true
                    alpha: 1.0
                    t_ff_limit: 16.0
                    params: gravity/piper_6dof.json
```

参数路径先查运行根配置，再查随包只读配置。`alpha` 控制补偿比例，`t_ff_limit` 收紧前馈上限。参数文件与当前运动学模型不匹配时拒绝装载；采样缺失或数值无效时本拍降为零前馈。

## 现场流程

用 `scripts/verify_gravity.py` 先只读检查力矩，再使用 `--hold` 核对符号；标定时用 `--sweep` 采集正反向样本，随后由 `scripts/fit_gravity.py` 拟合和安装参数。现场从较小的 `alpha` 开始验证保持效果，逐档增加。机械臂的实际 SDK 下发仍只有 `PiperController.set_joint()` 一处边界。

重力数学和参数装载由 `tests/test_gravity.py` 与 Piper 控制器测试覆盖；真实负载与伺服效果需要真机验证。
