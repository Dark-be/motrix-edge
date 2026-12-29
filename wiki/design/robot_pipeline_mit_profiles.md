# Piper MIT 参数档案

## 摘要

每个 Piper 控制器独立选择 MIT 参数档案。解析发生在连接硬件前；控制器把六个关节的增益和参考项交给底层 `PiperController`，并可与重力前馈组合。

## 配置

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
                mit: { profile: default }
```

内置 `default` 档案只有一份六关节参数定义。自定义档案必须完整提供六关节的 `vel_ref`、`kp`、`kd` 和 `t_ref`，由控制器的 `control.mit` 解析。不同臂可以选择不同档案，无需机器人级 `robot.mit` 总表。

MIT 档案只决定固件位置环的参数，不改变 `joint_target`、`pose_target` 等操作。重力前馈配置属于同一控制器的 `control.gravity`，见 [重力前馈](./robot_pipeline_impedance.md)。
