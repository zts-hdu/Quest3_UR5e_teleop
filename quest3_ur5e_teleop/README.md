# Quest 3 WebXR -> UR5e Teleop

这个目录是在 `UR10_Teleop` 内新建的 Quest3/UR5e 遥操作包，不改动
`/home/robot/quest_ur5e_ws/src` 下的 UR 驱动、MoveIt 或 ROS-TCP 包。

它借鉴 `UR10_Teleop` 的核心遥操作逻辑：

1. 按住 deadman 时记录手柄位姿锚点和机器人控制锚点。
2. 手柄相对锚点的平移/旋转映射为末端运动命令。
3. 输出前做平滑、限速和 watchdog 停止。
4. 松开 deadman 立即停止并清除锚点。

实现方式改成 Quest Browser WebXR 页面 + ROS 2 节点。后端发布
`geometry_msgs/TwistStamped` 到 MoveIt Servo，默认话题是
`/servo_node/delta_twist_cmds`。

## 当前硬件默认值

```text
UR5e Servo frame: base_link
Quest hand: right
Deadman: 右手柄下方 Grip/Squeeze
Gripper: 右手柄上方 Trigger
Gripper mode: proportional，松开全开，逐渐按下逐渐闭合
Gripper serial: /dev/ttyUSB0
Camera: auto，优先 /dev/video4、/dev/video2 等 RealSense 彩色流
Web port: 8443
```

真机首次试用的默认速度已经调得保守：

```text
max_linear_speed: 0.03 m/s
max_angular_speed: 0.12 rad/s
linear_scale: 1.0
angular_scale: 1.0
```

网页里还有速度滑条，最终输出会再乘以页面 gain。

## 构建

只构建这个新包，避免把工作区里的其它驱动包卷进来：

```bash
cd /home/robot/quest_ur5e_ws
source /opt/ros/humble/setup.bash
colcon build --base-paths /home/robot/quest_ur5e_ws/UR10_Teleop/quest3_ur5e_teleop --symlink-install
source install/setup.bash
```

如果要启用 `/dev/ttyUSB0` 夹爪，确认当前用户在 `dialout` 组；缺串口库时安装：

```bash
sudo apt install python3-serial
```

## HTTPS 证书

Quest Browser 进入 WebXR 需要 HTTPS。先查 PC 在 Quest 同一局域网里的 IP：

```bash
hostname -I
```

然后生成本地证书：

```bash
/home/robot/quest_ur5e_ws/UR10_Teleop/quest3_ur5e_teleop/tools/generate_https_cert.sh <PC-IP>
```

证书会生成到：

```text
$HOME/.quest3_ur5e_teleop/cert.pem
$HOME/.quest3_ur5e_teleop/key.pem
```

## 启动顺序

先启动你现有的 UR5e driver、MoveIt Servo 和控制器。这个包不负责修改或启动驱动。
Servo 侧准备好后，通常需要确保 Servo 已 reset/start/unpause：

```bash
ros2 service call /servo_node/reset_servo_status std_srvs/srv/Empty "{}"
ros2 service call /servo_node/start_servo std_srvs/srv/Trigger "{}"
ros2 service call /servo_node/unpause_servo std_srvs/srv/Trigger "{}"
```

启动 Quest3 WebXR bridge，不启用夹爪时：

```bash
ros2 launch quest3_ur5e_teleop quest3_ur5e_teleop.launch.py \
  certfile:=$HOME/.quest3_ur5e_teleop/cert.pem \
  keyfile:=$HOME/.quest3_ur5e_teleop/key.pem \
  camera_device:=auto \
  lerobot_root:=/home/robot/quest_ur5e_ws/lerobot_datasets \
  lerobot_repo_id:=local/quest3_ur5e
```

启用 Robotiq 2F/USB-RS485 夹爪：

```bash
ros2 launch quest3_ur5e_teleop quest3_ur5e_teleop.launch.py \
  certfile:=$HOME/.quest3_ur5e_teleop/cert.pem \
  keyfile:=$HOME/.quest3_ur5e_teleop/key.pem \
  gripper_enabled:=true \
  gripper_port:=/dev/ttyUSB0 \
  gripper_protocol:=robotiq_2f \
  gripper_mode:=proportional
```

比例控制下，右手柄上方 Trigger 是绝对开度命令：松开对应
`gripper_open_position`，按到底对应 `gripper_close_position`。默认
`gripper_trigger_threshold: 0.05` 只作为起始死区，避免轻触误动；如果要恢复
旧的“按一下开/合切换”，启动时加 `gripper_mode:=toggle`，并把
`gripper_trigger_threshold:=0.5` 作为按下判定阈值。

如果你的夹爪协议不是 Robotiq 2F，可以先用十六进制串口命令模式：

```bash
ros2 launch quest3_ur5e_teleop quest3_ur5e_teleop.launch.py \
  certfile:=$HOME/.quest3_ur5e_teleop/cert.pem \
  keyfile:=$HOME/.quest3_ur5e_teleop/key.pem \
  gripper_enabled:=true \
  gripper_protocol:=serial_hex \
  gripper_mode:=toggle \
  gripper_port:=/dev/ttyUSB0 \
  gripper_serial_open_command:="01 02 03" \
  gripper_serial_close_command:="04 05 06"
```

## Quest3 操作

1. Quest Browser 打开 `https://<PC-IP>:8443/`。
2. 在主页创建或加载数据集；页面日志会打印数据集 path。
3. 可选填写 Ready 动作 URL。进入采集后按 A/X 或 HUD 的 Ready 按钮会让
   bridge 从 PC 侧 POST 这个 URL；未填写时不会发送机械臂运动命令。
4. 点击连接，再点击进入采集。Quest Browser 优先使用 `immersive-ar`
   passthrough；如果浏览器不支持 AR，则回退到 VR 内 RealSense 背景。
5. 不做三点标定时，直接使用默认固定坐标映射。需要三点标定时，在开始采集前
   用 HUD 的“标定”按钮或摇杆按下依次采集 base 原点、+X 点、+Y 点。
6. 点击主页或 HUD 的使能按钮后，按住右手柄 Grip/Squeeze，UR5e 根据手柄相对
   锚点运动；松开 Grip/Squeeze 立即停止。
7. 右手柄上方 Trigger 控制夹爪开度：松开全开，按得越深闭合越多。
8. 进入采集后，A/X 触发 Ready，B/Y 开始采集。HUD 提供保存、丢弃、继续下一条、
   结束采集、急停、复位和退出采集按钮。
9. 急停锁存后按摇杆或 HUD 复位按钮可复位，复位后需重新使能。

三点标定是可选功能，不是 `UR10_Teleop` 原项目的必需流程。只有发现 Quest 空间方向和 UR5e `base_link` 方向明显不一致时，才需要在未使能状态下采集 `base 原点`、`base +X`、`base +Y` 三点。

## 相机和采集

后端会优先尝试 RealSense 彩色流，例如你当前机器上的：

```text
/dev/video4
/dev/video2
/dev/video6
```

网页和 VR 背景通过 `/camera.jpg` 显示相机画面。若进入 VR 后是纯色背景，先在 PC 浏览器打开：

```text
https://<PC-IP>:8443/camera.jpg
```

页面中保留 LeRobot 数据采集面板：prompt、创建/加载数据集、启动采集、保存、
丢弃、继续下一条、标记 success/fail、结束采集、导出数据集。创建、加载和导出
都会在底部 log 打印路径。未安装 `lerobot` 时会写入 `local_jsonl` 兼容目录，
方便先跑通链路。

## 验证

先只看输出，不让机械臂运动：

```bash
ros2 topic echo /servo_node/delta_twist_cmds
ros2 topic hz /servo_node/delta_twist_cmds
```

Quest 页面连接后，按住 Grip/Squeeze 并轻微移动/旋转手柄，应该看到 `linear` 或 `angular` 非零。真正让机械臂动之前，请确认急停、工作空间、末端工具和周围人员安全。
