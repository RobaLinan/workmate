# WorkMate

4 轴桌面机械臂（RK3588 + ESP32-S3 总线舵机 + USB 摄像头）：Isaac Lab 强化学习训练、
ONNX 策略部署、语音/表情/视觉凝视。

## Gaze 视觉凝视部署（v7 真机验证参数，2026-12-03）

数据链路：
```
face_detector_node（RetinaFace, NPU, z=瞳距）   npu_tracker_node（YOLOv5 RKNN，找猫）
        └── /person_detection_2d ──► run_gaze.py --detect ──► /cmd/joint1..4
                                              │                    └── bridge ──► ESP32
                                              └── 策略：src/workmate_rl ... 或 rl/exports/workmate_gaze_v7.onnx
```

运行（两个终端，检测节点二选一）：

```bash
# A. 人脸检测（推荐 = bringup 默认：face_retina_node，节点名 face_detector_node）
ros2 run npu_tracker_node face_retina_node             # 调试画面加 -p show_image:=true
#    YuNet 备选：ros2 run npu_tracker_node face_detector_node（此时 --person-height 改回 0.15）
# B. 或人体/其他 COCO 类检测
ros2 run npu_tracker_node npu_tracker_node

# 凝视策略（参数已固化为默认值，只需 --detect）
python3 ~/workmate_ws/models/run_gaze.py --detect
```

已验证参数（均已设为脚本默认）：

| 参数 | 值 | 说明 |
|---|---|---|
| model | `workmate_gaze_v7.onnx` | 脚本同目录自动查找 |
| `--j4-bias` | 0.0 | v7 按 1.01 rad 平视标定训练，无需补偿 |
| `--action-alpha` | 0.6 | 策略动作一阶低通（抑制真机积分振荡） |
| `--detect-alpha` | 0.25 | 检测目标低通（慢滤波防"逼近-后退"环） |
| `--depth-max` | 1.2 | 框宽（脸宽≈0.15m）估深度的上限 |
| `--v-center` | 160 | 俯仰零点（相机安装/坐姿标定，默认 240 是画面几何中心） |
| `--sleep-pose` | `0,1.48,-0.18,-0.20` | 睡姿关节角（模型帧）；IDLE/SLEEP 直接锁到这组角，不走策略 |

关键行为：

- `--detect` 保留为显式开关：`make simgaze` 的 8 字 demo 依赖它关闭
- 找猫开关：`--cat-mode`（默认开）；运行中切换：
  `ros2 topic pub --once /robot/cat_mode std_msgs/msg/Bool "{data: false}"`
  关闭后空闲态回正前方待机（IDLE），唤醒追脸不受影响
- 深度分区（`--depth-zones` 默认开）：按基座系距离 `base_dist` 滞回（0.45/0.55），
  近档目标 0.30m / 远档 0.55m；`--no-depth-zones` 回退固定 `--target-depth 0.50`
- 丢检测 0.5s 内在最后目标点驻留，不会弹回默认点
- 输出节拍 = `move_time`（默认 200ms），保持区静默让 ESP32 有空闲窗口回读位置

已知边界：

- 尺寸测距的观测者反馈环：深度只做**分区级**控制（不连续伺服距离），连续伺服会自激摆动
- 贴近时的"退让"来自基座锚定目标的距离奖励，空间只有几厘米（基座固定，无底盘）

## Makefile

`make sync`（rl/→thinkoffice）、`train`、`eval`、`deploy`（导出→机器人+本地 rl/exports）、
`rundemo`/`run`/`track`（真机）、`sim`/`simgaze`（本地 RViz，域 87 隔离）。
