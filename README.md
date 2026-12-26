# WorkMate

4 轴桌面机械臂（RK3588 + ESP32-S3 总线舵机 + USB 摄像头）：Isaac Lab 强化学习训练、
ONNX 策略部署、语音/表情/视觉凝视与人脸识别。

## 功能特性

- **4 轴机械臂控制**：URDF / MoveIt / ROS 2 Humble bringup，总线舵机 + micro-ROS
- **Gaze 视觉凝视**：Isaac Lab + rsl_rl 强化学习训练，导出 ONNX 策略部署到 RK3588
- **人脸识别**：RetinaFace + ArcFace RKNN(NPU) 检测识别，陌生人抓拍、多帧投票、网页认领与照片登记
- **语音交互**：Home Assistant Cloud ASR/TTS、DeepSeek 对话、语音问好与 TTS 本地缓存
- **ESP32-S3 固件**：`esp32_code/` 下 Arduino 版总线舵机控制与 micro-ROS 桥接

## 实机展示

|  |  |
|:---:|:---:|
| ![Workmate 微笑表情](docs/images/workmate-1.jpg) | ![Workmate 办公室实机](docs/images/workmate-2.jpg) |
| ![Workmate 绿色灯环](docs/images/workmate-3.jpg) | ![Workmate 侧面姿态](docs/images/workmate-4.jpg) |

## 仓库结构

| 路径 | 说明 |
|---|---|
| `config/` | URDF、ROS 2 launch 与控制器配置 |
| `src/` | ROS 2 功能包：`npu_tracker_node`、`workmate_control`、`workmate_rl`、`workmate_bringup`、`workmate_description`、`workmate_moveit_config`、`robot_expression`、`mpp_cam_ros2` 等 |
| `rl/` | Isaac Lab 强化学习环境、训练/评估/导出脚本与 ONNX 策略 |
| `models/` | 机器人端部署的凝视策略与 `run_gaze.py` |
| `esp32_code/` | ESP32-S3 总线舵机控制固件（Arduino） |
| `cad/` | 机械臂结构 CAD 源文件（FreeCAD / 3MF / 外购件 STEP 模型） |
| `test_py_node/` | 语音/对话/HTTP 桥接等实验节点 |
| `deploy/`、`robotup.sh`、`Makefile` | systemd 服务、启动脚本与训练/部署命令 |
| `docs/images/` | 实机照片 |

## 快速开始

### 机器人端（ROS 2 Humble）

```bash
colcon build
source install/setup.bash
ros2 launch workmate_bringup workmate.launch.py
```

> 首次使用前请按实际环境修改 `esp32_code/config.cpp` 中的 WiFi SSID/密码与 micro-ROS Agent IP，
> 并确认各节点参数（Home Assistant 地址 `ha_url`、模型路径、摄像头设备号等）。
> `Makefile` 默认使用 SSH 别名 `thinkoffice`（训练机）与 `workmate`（机器人），请按需调整 `TRAIN_HOST` / `BOT_HOST`。

### 配置与密钥

- 不要提交真实密钥；以下本地文件已被 `.gitignore` 忽略：
  - `~/secrets/ha.token`：Home Assistant 长期访问令牌
  - `~/secrets/ds.api`：DeepSeek API Key
- 默认 Home Assistant 地址为 `http://homeassistant.local:8123/`，可通过 ROS 2 参数 `-p ha_url:=...` 覆盖。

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
# A. 人脸检测（bringup 默认：face_retina_node，RetinaFace NPU）
ros2 run npu_tracker_node face_retina_node             # 调试画面加 -p show_image:=true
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
| `--action-alpha` | 0.8 | 策略动作一阶低通（抑制真机积分振荡） |
| `--detect-alpha` | 0.5 | 检测目标低通（慢滤波防"逼近-后退"环） |
| `--depth-max` | 1.2 | 框宽（脸宽≈0.15m）估深度的上限 |
| `--v-center` | 160 | 俯仰零点（相机安装/坐姿标定，默认 240 是画面几何中心） |
| `--sleep-pose` | `0,2.0,-2.0,1.005` | 睡姿关节角（模型帧）；IDLE/SLEEP 锁到该位姿，不走策略 |
| `--sleep-ramp` | `3.0` | 进入睡姿的 smoothstep 斜坡时长 [s]（0=直接跳） |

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

## 人脸识别（ArcFace RKNN，2026-12-17）

`face_retina_node` 在原有 `/person_detection_2d`（供凝视策略，行为不变）之外新增识别链路：

```
RetinaFace(NPU) → 5 点对齐 112×112 → ArcFace w600k_mbf RKNN(NPU, 512 维特征) → 余弦比对/多帧投票
        └── /person_detection_2d（原有）
        └── /face_recognition（新增，npu_tracker_node/msg/FaceRecognition）
```

`/face_recognition` 字段：最大人脸框 `x1 y1 x2 y2`、`score`、`landmarks[10]`（左眼/右眼/鼻尖/左嘴角/右嘴角，xy 交替，倒装纠正后的正向坐标）、
`known`、`name`（未匹配为 `""`）、`similarity`（与最相似已登记人脸的余弦相似度）。
多帧投票：`vote_window`（默认 3）帧里至少 `vote_min`（默认 2）帧命中同一人才输出名字。

### 陌生人拍照 → 网页认领（Google Photos 风格）

机器人遇到不认识的人（库为空时所有人也算“不认识”）会自动抓拍：按 `pending_threshold` 聚类成待认领面孔
（缩略图存 `~/.workmate_faces/pending/p<id>.jpg`），网页打开：

```
http://<机器人IP>:8765/
```

页面内容：
- **待认领的面孔**：按最近出现排序（显示出现次数/时间），卡片输入框填名字点“登记”
  （输入已有名字 = 合并到该人）或“忽略”
- **已登记的人**：头像缩略图 + 名字 + 特征数，支持**改名**（改成已有名字会合并两个人，历史记录同步改名）、**删除**，
  以及**上传照片登记**：输入姓名选一张或多张照片（可多选；已有名字会追加特征/补头像）→ 浏览器端自动按 EXIF 摆正并缩到最长边 ≤1280 的 JPEG 上传（≤6MB）→ 节点检测最大人脸、对齐、ArcFace 提特征入库；照片中无人脸/人脸太小/多张脸会返回明确提示（多张脸取最大）
- **识别记录**：已登记的人每次出现自动留痕（头像、名字、时间、相似度），最新在前（节点保留最近 200 条）

`face_id_web` 节点随 bringup 启动（`workmate_control/face_id_web.py`，仅标准库 + rclpy），也可单独跑：
`ros2 run workmate_control face_id_web --ros-args -p port:=8765`。

数据目录 `~/.workmate_faces/`：`gallery.yml` 已登记人脸库（含头像文件名）、`pending.yml` 待认领聚类、
`events.yml` 识别记录、`state.json` 网页状态（原子写入）、`pending/` 待认领缩略图、`people/` 已登记头像。
节点重启后自动恢复待认领、人脸库与记录。

也保留了话题操作（可选）：

```bash
ros2 topic pub --once /face_id/enroll std_msgs/msg/String "{data: roba}"   # 正对摄像头 1~2 秒采 6 帧
ros2 topic pub --once /face_id/forget std_msgs/msg/String "{data: roba}"
ros2 topic pub --once /face_id/assign std_msgs/msg/String "{data: '3 roba'}"  # 把待认领 #3 认领为 roba
ros2 topic pub --once /face_id/dismiss std_msgs/msg/String "{data: '3'}"      # 忽略待认领 #3
ros2 topic pub --once /face_id/rename std_msgs/msg/String '{data: "roba\tRoba"}'  # 改名为 Roba（旧名\t新名）
ros2 topic echo /face_id/event                                                # 出现事件（问好用）
ros2 topic echo /face_recognition
ros2 run npu_tracker_node face_retina_node -p show_image:=true                 # 调试图
```

| 参数 | 默认 | 说明 |
|---|---|---|
| `faces_dir` | `~/.workmate_faces` | 数据目录（人脸库/待认领/状态/缩略图） |
| `face_topic` | `/face_recognition` | 识别结果话题（自定义 msg） |
| `enable_face_id` | `true` | 关闭后仍发检测框/关键点，`known=false`，也不抓拍 |
| `arcface_model_path` | 包内 `model/ArcFace_w600k_mbf.rknn` | ArcFace RKNN 模型 |
| `face_threshold` | `0.35` | 余弦相似度进入阈值（LFW 实测：同人 p5≈0.41，异人 p99≈0.18；可在线调） |
| `face_threshold_exit` | `0.25` | 滞回回退阈值：身份确认后只要相似度不低于此值就保持（防阈值附近抖动） |
| `known_hold_s` | `1.0` | 相似度跌破回退阈值后，仍保留已确认身份的时间 [s] |
| `unknown_greet_delay_s` | `1.0` | 陌生人连续保持未知多久才视为“出现”并触发播报/记录 [s] |
| `greet_cooldown_s` | `8.0` | 同一身份（含陌生人）两次问候事件/识别记录的最小间隔 [s] |
| `gallery_file` | `<faces_dir>/gallery.yml` | 已登记人脸库（可传绝对路径覆盖） |
| `unknown_capture` | `true` | 陌生人自动拍照/聚类 |
| `capture_min_frames` | `2` | 连续多少帧未匹配才抓拍（防抖，200ms/帧） |
| `capture_min_eye` | `20` | 瞳距像素下限（太小/太远不抓拍） |
| `pending_threshold` | `0.45` | 待认领聚类合并阈值（同一人不同帧达到才并到一张卡；可在线调） |
| `max_pending` / `max_pending_embeddings` | `30` / `8` | 最多待认领人数（超出丢最久未见）/ 每张卡最多存的特征条数 |
| `enroll_topic` / `forget_topic` / `assign_topic` / `dismiss_topic` / `rename_topic` | `/face_id/enroll` `/face_id/forget` `/face_id/assign` `/face_id/dismiss` `/face_id/rename` | 人脸库维护话题（std_msgs/String；rename 为 `旧名\t新名`） |
| `enroll_photo_topic` / `enroll_result_topic` | `/face_id/enroll_photo` / `/face_id/enroll_result` | 上传照片登记：CompressedImage（`header.frame_id = "<请求id>\t<姓名>"`，data=图片字节）；结果 String `"<请求id>\t<ok|err>\t<消息>"` |
| `event_topic` | `/face_id/event` | 出现事件（`known:<姓名>` / `unknown`，留给语音问好） |
| `enroll_samples` | `6` | 话题录入采样帧数（8 秒内采不够自动取消） |
| `vote_window` / `vote_min` | `3` / `2` | 多帧投票窗口 / 最少命中帧数（`vote_min:=1` 为逐帧输出） |

### 语音问好（`face_greeter`，TTS 缓存本地）

`face_retina_node` 在确认的“出现”状态切换时向 `/face_id/event` 发事件：

- 已登记的人：`known:<姓名>` → `face_greeter` 播报「你好，<姓名>」
- 不认识的人：`unknown` → 播报「你好，你是谁啊？」

防抖动/防刷屏机制（解决相似度在阈值附近晃动时“一秒认出、一秒认不出”反复触发语音）：
- 采集阈值 `face_threshold`（0.35）+ 回退阈值 `face_threshold_exit`（0.25）滞回：确认身份后相似度不跌破回退阈值就一直保持；
  跌破后还要持续超过 `known_hold_s`（1s）才清空身份
- 陌生人需连续保持未知 `unknown_greet_delay_s`（1s）才算“出现”，偶发漏识别不会立刻改口
- 同一身份（含 `unknown`）两次问候事件/识别记录至少间隔 `greet_cooldown_s`（8s）
- 离开画面超过 3 秒才清空出现状态，下次出现重新触发

`voice_router` 的回复与问好共用 `workmate_control/tts_cache.py`：HA TTS 合成一次后把**原始音频**
（HA Cloud TTS 返回 mp3）直接缓存在 `~/.workmate_tts_cache/<sha1>.<ext>`（旁边 `.txt` 为文本，方便排查），
后续同文本直接播本地缓存，不再访问网络；播放用 `ffplay -nodisp -autoexit` 直接解码播原始音频，
不再做 ffmpeg 转 wav 的转码步骤（旧缓存里的 `.wav` 也能直接播；`player` 可改 paplay/aplay，仅适合 wav）。
`face_greeter` 随 bringup 启动；关键参数：

| 参数 | 默认 | 说明 |
|---|---|---|
| `event_topic` | `/face_id/event` | 出现事件话题 |
| `known_greeting` / `unknown_greeting` | `你好，{name}` / `你好，你是谁啊？` | 播报文案 |
| `tts_cache_dir` | `~/.workmate_tts_cache` | 语音缓存目录（`voice_router` 同名参数，同一目录） |
| `ha_url` / `ha_token_file` / `tts_voice` / `player` 等 | 同 `voice_router` | HA TTS 与播放器配置 |

模型：InsightFace `buffalo_s` 里的 `w600k_mbf.onnx`（MobileFaceNet）；用 `rknn-toolkit2 2.5.0`（`src/npu_tracker_node/model/convert_arcface.py`，
RK3588 int8，校准集 300 张 LFW 对齐人脸）转出 `model/ArcFace_w600k_mbf.rknn`；PC 模拟器 vs ONNX 特征余弦均值 0.985，阈值区分度基本不变。
编译需要 `ros-humble-rosidl-default-generators`（自定义 msg，ROS 桌面版自带）。

## Makefile

`make sync`（rl/→thinkoffice）、`train`、`eval`、`deploy`（导出→机器人+本地 rl/exports）、
`rundemo`/`run`/`track`（真机）、`sim`/`simgaze`（本地 RViz，域 87 隔离）。

## License

本项目采用 MIT License，详见 [LICENSE](LICENSE)。第三方组件、预编译库与模型文件遵循各自原始许可证。
