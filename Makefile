TRAIN_HOST := thinkoffice
BOT_HOST   := workmate
RL_DIR     := rl

TASK       := gaze
RUN        := v7
ITER       := 1000
MODEL_NAME := workmate_$(TASK)_$(RUN)
BOX        := ros2-humble
SIM_ARGS   :=

.PHONY: sync train eval deploy rundemo run track sim simgaze play

MODEL_PATH ?= $(abspath $(RL_DIR)/exports/$(MODEL_NAME).onnx)

# 1. 只把 rl/ 同步到训练机的 ~/workmate_rl/（跳过大日志、旧导出和缓存）
sync:
	rsync -avz --delete --no-o --no-g \
		--exclude='logs' --exclude='exports' --exclude='export' \
		--exclude='assets' \
		--exclude='__pycache__' --exclude='*.mp4' \
		$(RL_DIR)/ $(TRAIN_HOST):~/workmate_rl/

# 2. 同步代码 -> 远程 Docker 开训
train: sync
	ssh -t $(TRAIN_HOST) "docker exec -it -e PYTHONUNBUFFERED=1 workmate-rl bash -lc \
		'cd /workspace/workmate_rl && /isaac-sim/python.sh scripts/train.py \
		--headless --task $(TASK) --num_envs 2048 --max_iterations $(ITER) --run_name $(RUN)'"

# 3. 训练机评估 + 录视频，拉回本地 rl/ 目录直接看
# 注意：-e PYTHONUNBUFFERED=1 不能省。docker exec 无 TTY 时 Python 输出是块缓冲，
# Kit 退出不 flush，[eval] 评分会整体丢失（训练日志同理）
eval:
	ssh $(TRAIN_HOST) "docker exec -e PYTHONUNBUFFERED=1 workmate-rl bash -lc \
		'cd /workspace/workmate_rl && \
		CKPT=\$$(ls -t logs/rsl_rl/workmate_$(TASK)/*_$(RUN)/model_*.pt | head -n1) && \
		/isaac-sim/python.sh scripts/eval.py --headless --task $(TASK) --checkpoint \"\$$CKPT\" --num_envs 128 --steps 160 && \
		/isaac-sim/python.sh scripts/eval.py --headless --task $(TASK) --checkpoint \"\$$CKPT\" --num_envs 1 --steps 200 --video eval_$(RUN).mp4'"
	scp $(TRAIN_HOST):~/workmate_rl/eval_$(RUN).mp4 $(RL_DIR)/

# 4. 训练机导出 ONNX+JSON -> 推到实机 + 留一份到本地 rl/exports，同时推送 run_gaze.py
deploy:
	ssh $(TRAIN_HOST) "docker exec workmate-rl bash -lc \
		'cd /workspace/workmate_rl && \
		CKPT=\$$(ls -t logs/rsl_rl/workmate_$(TASK)/*_$(RUN)/model_*.pt | head -n1) && \
		/isaac-sim/python.sh scripts/export_onnx.py --headless --task $(TASK) --checkpoint \"\$$CKPT\" --out exports/$(MODEL_NAME).onnx'"
	scp -3 $(TRAIN_HOST):~/workmate_rl/exports/$(MODEL_NAME).onnx $(BOT_HOST):~/workmate_ws/models/
	scp -3 $(TRAIN_HOST):~/workmate_rl/exports/$(MODEL_NAME).json $(BOT_HOST):~/workmate_ws/models/
	scp $(TRAIN_HOST):~/workmate_rl/exports/$(MODEL_NAME).onnx $(TRAIN_HOST):~/workmate_rl/exports/$(MODEL_NAME).json $(RL_DIR)/exports/
	rsync -avz $(RL_DIR)/scripts/run_gaze.py $(BOT_HOST):~/workmate_ws/models/

# 5. 一键在实机拉起测试（非交互 ssh 不会加载 .bashrc，必须显式 source ROS）
rundemo:
	ssh -t $(BOT_HOST) "source /opt/ros/humble/setup.bash && export ROS_DOMAIN_ID=42 && \
		python3 ~/workmate_ws/models/run_gaze.py --model ~/workmate_ws/models/$(MODEL_NAME).onnx --demo"
run:
	ssh -t $(BOT_HOST) "source /opt/ros/humble/setup.bash && export ROS_DOMAIN_ID=42 && \
		python3 ~/workmate_ws/models/run_gaze.py --model ~/workmate_ws/models/$(MODEL_NAME).onnx"

# 5.5 视觉追踪验证（需另开终端先跑检测节点）：
#   ssh workmate 'source /opt/ros/humble/setup.bash && export ROS_DOMAIN_ID=42 && ros2 run npu_tracker_node npu_tracker_node'
track:
	ssh -t $(BOT_HOST) "source /opt/ros/humble/setup.bash && export ROS_DOMAIN_ID=42 && \
		python3 ~/workmate_ws/models/run_gaze.py --model ~/workmate_ws/models/$(MODEL_NAME).onnx --detect"

# 6. 在本地 distrobox (ros2-humble) 中启动 RViz 仿真（height 策略）
sim:
	distrobox enter $(BOX) -- bash -lc "\
		source /opt/ros/humble/setup.bash && \
		source install/setup.bash && \
		ros2 launch workmate_rl sim.launch.py $(SIM_ARGS)"

# 7. 本地 RViz 仿真 gaze 策略（run_gaze --sim，自动 8 字目标）
# 模型默认取 rl/exports/$(MODEL_NAME).onnx；不存在时可覆盖：
#   make simgaze MODEL_PATH=$(RL_DIR)/exports/workmate_gaze_v3.onnx
simgaze:
	distrobox enter $(BOX) -- bash -lc "\
		source /opt/ros/humble/setup.bash && \
		source install/setup.bash && \
		ros2 launch workmate_rl sim.launch.py gaze:=true model:=$(MODEL_PATH)"

play:
	cvlc $(RL_DIR)/eval_$(RUN).mp4
