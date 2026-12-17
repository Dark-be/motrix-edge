# robot-pipeline 机器档案

## 摘要

机型配置描述设备拓扑与默认控制参数；机器档案只填现场差异，如 CAN 口、串口、相机序列号和底盘地址。服务器加载机型配置后按映射深合并机器档案，再构造具体机型。

## 路径与选择

运行根由 `MOTRIX_ROBOT_PIPELINE_DIR` 指定，未设置时为当前工作目录下的 `motrix-robot-pipeline/`。现场机型配置放在 `<运行根>/config/<机型>.yml`，找不到时读取包内 `src/config/<机型>.yml` 示例。机器档案放在 `<运行根>/config/robot/<机器>.yml`。

机型必须通过 `--config` 或 `MOTRIX_ROBOT_PIPELINE_CFG` 指定；启动脚本在交互终端提供菜单。机器档案可通过 `--machine` 或 `MOTRIX_ROBOT_PIPELINE_MACHINE` 指定；未指定时使用目录中唯一一份档案，多份时要求明确选择。文件名可省略 `.yml`，不接受目录路径或 `.yaml`。

## 合并语义

映射递归合并，标量和列表由档案整体覆盖。档案可以只覆盖一个设备，无需复制其余组件。示例：

```yaml
robot:
    controllers:
        master/left: { port: can_master_left }
        arm/left: { port: can_left, control: { init_joint: [0, 0.2, 0, 0, 0, 0] } }
        base: { host: 192.168.1.10 }
    sensors:
        camera/head: { serial: "123456" }
```

机型类决定组件类型，控制器与传感器分别解析自己的配置。缺少必需端口或序列号时在构造阶段报错，避免连接到错误设备。配置契约见 [机器人装配](./robot_assembly.md)。

执行臂的 `control.init_joint` 在机型配置中给出默认复位姿态；机器档案按组件覆盖，列表整体替换。Edge 转发复位请求，不另存姿态。
