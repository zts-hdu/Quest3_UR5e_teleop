# Quest3_UR5e_teleop

## 0710--v1: Quest3 浏览器 WebXR 遥操流程

已完成：遥操

未完成：

1. 夹爪适配；
2. 完成动作比较奇怪；
3. 数采脚本；
4. 结合开源 GitHub 改。

## 启动环境

UR 机械臂上电，初始化完成，按按钮可以拖动。

手机开热点，PC Ubuntu 通过网线连接 UR 控制箱，同时 WIFI 无线网卡连接手机热点，Quest3 也连接手机热点（不用挂代理）。

PC 终端启动：

1. UR 驱动
2. MoveIt Servo
3. Bridge

PC 端启动完 UR 驱动后，在示教器上点击远程，安全那里选择 `External Control`，点击下面的播放按钮，选择显示已连接。

UR 激活，联网，进入连接：

```text
https://192.168.145.218/v-buttons
```

连接、使能，进入 VR，按住手柄的 trigger 可遥操。

## 报错与修复

检查 `forward_position_controller` 是否开启：

```bash
ros2 control switch_controllers \
  -c /controller_manager \
  --activate forward_position_controller \
  --strict
```

[图片]

然后检查：

```bash
ros2 control list_controllers --controller-manager /controller_manager
```

目标是看到：

```text
forward_position_controller ... active
```

关键修复其实是两步：

### 1. 激活真正接收 Servo 输出的控制器

之前 `forward_position_controller` 是 `inactive`，所以 Servo 就算发到了：

```text
/forward_position_controller/commands
```

机械臂也不会执行。

修复命令是：

```bash
ros2 control switch_controllers \
  -c /controller_manager \
  --activate forward_position_controller \
  --strict
```

或者用 service 方式激活。

### 2. 启动/解除暂停 MoveIt Servo

`servo_node` 虽然启动了，也订阅了 Quest 发来的：

```text
/servo_node/delta_twist_cmds
```

但它没有真正开始往 `/forward_position_controller/commands` 输出。

修复是：

```bash
ros2 service call /servo_node/reset_servo_status std_srvs/srv/Empty "{}"
ros2 service call /servo_node/start_servo std_srvs/srv/Trigger "{}"
ros2 service call /servo_node/unpause_servo std_srvs/srv/Trigger "{}"
```

所以完整结论是：

Quest/WebXR 本身没坏，UR External Control 也已经接上了。真正卡住的是 `ros2_control` 的 `forward_position_controller` 没 active，以及 MoveIt Servo 没 start/unpause。

以后启动顺序可以记成：

```bash
# 1. 启动 UR driver
ros2 launch ur_robot_driver ur5e.launch.py \
  robot_ip:=192.168.1.18 \
  initial_joint_controller:=forward_position_controller

# 2. 启动 MoveIt Servo
ros2 launch ur_moveit_config ur_moveit.launch.py \
  ur_type:=ur5e \
  launch_servo:=true \
  launch_rviz:=false

# 3. 启动 Quest WebXR
ros2 launch quest3_webxr_teleop quest3_webxr_teleop.launch.py \
  certfile:=$HOME/.quest3_webxr_teleop/cert.pem \
  keyfile:=$HOME/.quest3_webxr_teleop/key.pem \
  frame_id:=base_link

# 4. 确认/激活 controller
ros2 control switch_controllers \
  -c /controller_manager \
  --activate forward_position_controller \
  --strict

# 5. 启动 Servo
ros2 service call /servo_node/reset_servo_status std_srvs/srv/Empty "{}"
ros2 service call /servo_node/start_servo std_srvs/srv/Trigger "{}"
ros2 service call /servo_node/unpause_servo std_srvs/srv/Trigger "{}"
```

这就是能用起来的关键。
