# Quest 3 WebXR → UR5e MoveIt Servo（版本 2）

这个包用 Quest Browser 原生 WebXR 读取 Touch 控制器位姿和按钮，通过同源
WebSocket JSON 发到 PC。ROS 2 Bridge 校验、限速并发布
`geometry_msgs/msg/TwistStamped`：

```text
Quest Browser / WebXR
  └─ HTTPS + WSS JSON
      └─ quest3_webxr_bridge
          └─ /servo_node/delta_twist_cmds
              └─ MoveIt Servo → UR5e
```

它不使用 `ros_tcp_endpoint`、`quest2ros` 自定义消息或 ROS binary
serialization，因此与第一版的反序列化错位问题相互隔离。

## 1. 构建

`aiohttp` 是服务网页和 WebSocket 的唯一额外 Python 依赖：

```bash
sudo apt install python3-aiohttp
cd /home/robot/quest_ur5e_ws
source /opt/ros/humble/setup.bash
colcon build --packages-select quest3_webxr_teleop
source install/setup.bash
```

如果 shell 处于 Conda 环境，先执行 `conda deactivate`，确保 `python3` 能加载
ROS 2 Humble 的 `rclpy`。

## 2. HTTPS 证书

WebXR 在 Quest 上要求安全上下文。先查 PC 的局域网 IP（示例
`192.168.1.50`），再生成证书：

```bash
bash src/quest3_webxr_teleop/tools/generate_https_cert.sh 192.168.1.50
```

自签名证书适合局域网原型。第一次在 Quest Browser 打开页面时需要确认证书；
如浏览器仍显示“不安全上下文”，应给服务配置受 Quest 信任的证书（或在 Quest
安装自己的 CA），不能退回 HTTP。

## 3. 启动

先启动 UR 驱动、MoveIt 与 Servo，并确认 Servo 已进入运行状态。然后：

```bash
source /opt/ros/humble/setup.bash
source /home/robot/quest_ur5e_ws/install/setup.bash
ros2 launch quest3_webxr_teleop quest3_webxr_teleop.launch.py \
  certfile:=$HOME/.quest3_webxr_teleop/cert.pem \
  keyfile:=$HOME/.quest3_webxr_teleop/key.pem \
  frame_id:=base_link
```

若只在 PC 浏览器验证页面/点动，可不传证书，以 HTTP 启动；HTTP 模式不能在
Quest 上进入 immersive WebXR。

确保防火墙允许 TCP 8443，并让 PC 与 Quest 3 在同一个可互访的局域网：

```bash
sudo ufw allow 8443/tcp
```

## 4. Quest 3 操作

1. 在 Quest Browser 打开 `https://<PC-IP>:8443/`，处理第一次证书提示。
2. 页面应显示“安全上下文：安全”和“WebXR：可用”。
3. 点击“连接”，再点击“进入 VR”，允许 VR 权限。
4. 保持机器人附近无人，确认速度为 5%～25%，点击“使能”。
5. **按住右 Trigger** 并缓慢移动/旋转右控制器。松开 Trigger 立即输出零；
   再按下时会在当前位置重锚定。
6. “急停”会在 PC Bridge 内锁存；复位后还必须重新使能。

若当前 Quest Browser 没有显示 WebXR DOM Overlay，请先在二维页面完成“连接”
和“使能”，再点击“进入 VR”。Bridge 仍会强制要求 Trigger deadman。

页面的六方向按钮用于低速联调：按钮按下期间持续发包，松开立即停止。它不会
替代机器人实体急停。

## 5. 坐标与安全策略

默认坐标映射：

```text
WebXR -Z（前） → ROS +X（前）
WebXR -X（左） → ROS +Y（左）
WebXR +Y（上） → ROS +Z（上）
```

Bridge 集中执行：

- `enable=false`、Trigger ≤ 0.5、跟踪丢失：输出零并清除锚点；
- 超过 0.2 秒未收到有效包：watchdog 输出零；
- WebSocket 断开：立即输出零并释放控制权；
- 线速度模长限制为 0.08 m/s，角速度模长限制为 0.3 rad/s；
- 拒绝 NaN、Inf、异常位置和异常四元数；
- 软件急停锁存；
- 同一时刻只允许一个浏览器持有控制权；
- ROS 消息时间戳由 PC 生成，不信任浏览器时钟。

这些参数可通过 ROS 参数修改。真机首次联调建议把
`max_linear_speed` 临时降到 `0.02`。

## 6. JSON 协议

WebXR 每帧发送：

```json
{
  "version": 2,
  "type": "controller_state",
  "seq": 42,
  "timestamp_ms": 123456.7,
  "handedness": "right",
  "tracking": true,
  "enable": true,
  "gain": 0.25,
  "pose": {
    "position": {"x": 0.1, "y": 1.2, "z": -0.4},
    "orientation": {"x": 0, "y": 0, "z": 0, "w": 1}
  },
  "buttons": {
    "trigger": 0.8,
    "squeeze": 0.0,
    "primary": false,
    "secondary": false
  }
}
```

Bridge 还接受页面六方向点动使用的 `type: "twist"`，以及 `estop` /
`reset_estop`。协议版本不等于 2、结构错误或非有限数值会被拒绝。

## 7. 验证

不上电时先观察输出：

```bash
ros2 topic echo /servo_node/delta_twist_cmds
ros2 topic hz /servo_node/delta_twist_cmds
curl -k https://localhost:8443/health
```

应看到约 50 Hz 的 `TwistStamped`；未使能时六个分量全为零。再检查
`frame_id` 必须与 MoveIt Servo 的 planning frame 一致。若 Servo 的输入话题
被 remap，请修改 `command_topic` 参数。
