COMPOSE_PJ_NAME    := diegobot
UNAME_M            := $(shell uname -m)
# docker-compose.gpu-*.ymlは開発機(x86_64、GUI/シミュレーション用イメージ)専用のoverride。
# ラズパイ実機(arm64)にはGPUパススルーが不要な上、BASE_IMAGE=osrf/ros:jazzy-desktopはamd64
# ビルドしか無くarm64では動かないため、arm64では一切適用しない(=Dockerfile側のデフォルト
# であるros:jazzy-ros-baseのままビルドされる)。
ifeq ($(UNAME_M),$(filter $(UNAME_M),aarch64 arm64))
GPU_COMPOSE_FILE   :=
# WSL2かネイティブLinuxかでGPUパススルーの構成が別物になる(edge/docker/docker-compose.gpu-*.yml参照)
# ため、/proc/versionで自動判定してoverrideファイルを差し替える。
else ifneq ($(shell grep -qi microsoft /proc/version 2>/dev/null && echo wsl),)
GPU_COMPOSE_FILE   := edge/docker/docker-compose.gpu-wsl.yml
else
GPU_COMPOSE_FILE   := edge/docker/docker-compose.gpu-native.yml
endif
# 無いデバイスパスをdocker composeにマウントさせようとするとコンテナ起動自体が失敗するため、
# 実際に接続されているハードウェアだけをoverrideで足す。micro-ROS/アームはedge/.envのデバイスパスが
# 存在するかで、LiDARは本体のシリアル番号が見つかるかで自動判定する。ROBOT_ATTACHED=0で全て外す(個別に*_ATTACHED=0/1で上書きも可)。
ROBOT_ATTACHED     ?= 1
# edge(ロボット側のROS一式)のコンテナが使う環境変数(デバイスパス・ROS_DOMAIN_ID等)。
EDGE_ENV           := edge/.env
_HOST_DEVICE_EXISTS = $(if $(filter 1,$(ROBOT_ATTACHED)),$(shell . ./$(EDGE_ENV) 2>/dev/null; [ -e "$${$(1)}" ] && echo 1 || echo 0),0)
# LiDARの変換基板は2台とも同じシリアル番号で見分けられないため、本体のシリアル番号から挿さっているポートを探す。
_LIDAR_PORTS := $(if $(filter 1,$(ROBOT_ATTACHED)),$(shell . ./$(EDGE_ENV) 2>/dev/null; python3 edge/provisioning/scripts/find_lidar_ports.py "$$LIDAR_FRONT_RIGHT_SERIAL" "$$LIDAR_REAR_LEFT_SERIAL" 2>/dev/null))
export HOST_LIDAR_FRONT_RIGHT_PORT := $(word 1,$(_LIDAR_PORTS))
export HOST_LIDAR_REAR_LEFT_PORT   := $(word 2,$(_LIDAR_PORTS))
LIDAR_FRONT_RIGHT_ATTACHED ?= $(if $(filter-out -,$(HOST_LIDAR_FRONT_RIGHT_PORT)),1,0)
LIDAR_REAR_LEFT_ATTACHED   ?= $(if $(filter-out -,$(HOST_LIDAR_REAR_LEFT_PORT)),1,0)
MICRO_ROS_ATTACHED ?= $(call _HOST_DEVICE_EXISTS,HOST_MICRO_ROS_PORT)
ARM_ATTACHED       ?= $(call _HOST_DEVICE_EXISTS,HOST_ARM_PORT)
LEADER_ARM_ATTACHED ?= $(call _HOST_DEVICE_EXISTS,HOST_LEADER_ARM_PORT)
# HP60CとGemini 335Lは機体ごとに変わるパスが無いため、USBのベンダー/プロダクトIDで判定する。
HP60C_ATTACHED     ?= $(if $(filter 1,$(ROBOT_ATTACHED)),$(shell lsusb -d 3482:6723 >/dev/null 2>&1 && echo 1 || echo 0),0)
GEMINI_ATTACHED    ?= $(if $(filter 1,$(ROBOT_ATTACHED)),$(shell lsusb -d 2bc5:0804 >/dev/null 2>&1 && echo 1 || echo 0),0)
LIDAR_FRONT_RIGHT_COMPOSE_FILE := $(if $(filter 1,$(LIDAR_FRONT_RIGHT_ATTACHED)),edge/docker/docker-compose.lidar-front-right-attached.yml,)
LIDAR_REAR_LEFT_COMPOSE_FILE   := $(if $(filter 1,$(LIDAR_REAR_LEFT_ATTACHED)),edge/docker/docker-compose.lidar-rear-left-attached.yml,)
MICRO_ROS_COMPOSE_FILE := $(if $(filter 1,$(MICRO_ROS_ATTACHED)),edge/docker/docker-compose.micro-ros-attached.yml,)
ARM_COMPOSE_FILE       := $(if $(filter 1,$(ARM_ATTACHED)),edge/docker/docker-compose.arm-attached.yml,)
LEADER_ARM_COMPOSE_FILE := $(if $(filter 1,$(LEADER_ARM_ATTACHED)),edge/docker/docker-compose.leader-arm-attached.yml,)
HP60C_COMPOSE_FILE     := $(if $(filter 1,$(HP60C_ATTACHED)),edge/docker/docker-compose.hp60c-attached.yml,)
GEMINI_COMPOSE_FILE    := $(if $(filter 1,$(GEMINI_ATTACHED)),edge/docker/docker-compose.gemini-attached.yml,)
BASE_COMPOSE_FILE      := $(if $(filter 1,$(LIDAR_FRONT_RIGHT_ATTACHED) $(LIDAR_REAR_LEFT_ATTACHED) $(MICRO_ROS_ATTACHED) $(ARM_ATTACHED) $(HP60C_ATTACHED) $(GEMINI_ATTACHED)),edge/docker/docker-compose.base.yml,)

# 物体検出等のサーバー側処理用コンテナ(NVIDIA GPU前提)。ラズパイでは動かさない。
ifeq ($(UNAME_M),$(filter $(UNAME_M),aarch64 arm64))
PERCEPTION_COMPOSE_FILE :=
else
PERCEPTION_COMPOSE_FILE := edge/docker/docker-compose.perception.yml
endif

COMPOSE            := docker compose -f edge/docker/docker-compose.yml $(if $(GPU_COMPOSE_FILE),-f $(GPU_COMPOSE_FILE)) $(if $(PERCEPTION_COMPOSE_FILE),-f $(PERCEPTION_COMPOSE_FILE)) $(if $(LIDAR_FRONT_RIGHT_COMPOSE_FILE),-f $(LIDAR_FRONT_RIGHT_COMPOSE_FILE)) $(if $(LIDAR_REAR_LEFT_COMPOSE_FILE),-f $(LIDAR_REAR_LEFT_COMPOSE_FILE)) $(if $(MICRO_ROS_COMPOSE_FILE),-f $(MICRO_ROS_COMPOSE_FILE)) $(if $(ARM_COMPOSE_FILE),-f $(ARM_COMPOSE_FILE)) $(if $(LEADER_ARM_COMPOSE_FILE),-f $(LEADER_ARM_COMPOSE_FILE)) $(if $(HP60C_COMPOSE_FILE),-f $(HP60C_COMPOSE_FILE)) $(if $(GEMINI_COMPOSE_FILE),-f $(GEMINI_COMPOSE_FILE)) $(if $(BASE_COMPOSE_FILE),-f $(BASE_COMPOSE_FILE)) -p $(COMPOSE_PJ_NAME)
RUN                := $(COMPOSE) run --rm --remove-orphans
EXEC               := $(COMPOSE) exec
ROS2_SERVICE       := diegobot
ROS2_CONTAINER     := diegobot_container
ROS2_WS            := /workspace
ROS_DISTRO         := jazzy
ROS_INSTALL_PREFIX := /opt/ros/$(ROS_DISTRO)
MOBILE_DIR         := mobile
PKG                ?=
PKG_NAME           := $(if $(PKG),$(notdir $(PKG)),)
# サーバー側でだけ動かすパッケージ。ラズパイではビルド・依存導入の対象から外す
# (edge/docker/Dockerfileのrosdep段にも同じ除外がある)。
SERVER_PKGS        := amr_perception amr_moveit_config amr_manipulation amr_behaviors amr_robot_tools amr_teleop amr_navigation
PI_WS_SRC_PATHS    := $(patsubst edge/workspace/%,%,$(filter-out $(addprefix edge/workspace/src/,$(SERVER_PKGS)),$(wildcard edge/workspace/src/*)))
ifeq ($(UNAME_M),$(filter $(UNAME_M),aarch64 arm64))
WS_SRC_PATHS       := $(PI_WS_SRC_PATHS)
# ラズパイではPCL/rclcppを含むC++の1ファイルのコンパイルにDebugで約1.5GB、Releaseで約1GB要り、
# 並列に走らせたりDebugにするとスワップで固まる。パッケージは1つずつ、コンパイラはBUILD_JOBS個まで、Releaseでビルドする。
BUILD_JOBS         ?= 1
COLCON_BUILD_TYPE  := Release
COLCON_BUILD_LIMIT := MAKEFLAGS=-j$(BUILD_JOBS)
COLCON_BUILD_LIMIT_ARGS := --parallel-workers 1
else
WS_SRC_PATHS       := src
COLCON_BUILD_TYPE  := Debug
endif
COLCON_SELECT      := $(if $(PKG_NAME),--packages-select $(PKG_NAME),)
CMD_ROS2_SOURCE    := source $(ROS_INSTALL_PREFIX)/setup.bash && source /opt/ros2_controllers_ws/install/setup.bash && source /usr/share/colcon_argcomplete/hook/colcon-argcomplete.bash
CMD_ROS2_WS_SOURCE := test -f $(ROS2_WS)/install/setup.bash && source $(ROS2_WS)/install/setup.bash || true

up:
	@test -f $(EDGE_ENV) || cp $(EDGE_ENV).example $(EDGE_ENV)
	$(COMPOSE) --env-file $(EDGE_ENV) up -d
	$(MAKE) install-packages

up-debug:
	@test -f $(EDGE_ENV) || cp $(EDGE_ENV).example $(EDGE_ENV)
	$(COMPOSE) --env-file $(EDGE_ENV) up
	$(MAKE) install-packages

# カメラ・LiDAR・Picoのいずれも未接続な開発機から、ラズパイ実機のtopicをrviz2等で
# 見るだけの用途向け。
up-remote:
	$(MAKE) up ROBOT_ATTACHED=0

# 開発機にPicoだけをUSB接続してmicro-ROSファームウェアを検証する用途向け
# (カメラ・LiDARは実機側のものなので開発機には無い)。
up-pico-remote:
	$(MAKE) up ROBOT_ATTACHED=0 MICRO_ROS_ATTACHED=1

# ラズパイ起動時にsystemd(edge/provisioning/diegobot.service.template)から呼ばれる。
# Wi-Fi未接続でも起動できるようinstall-packagesは行わない。
up-boot:
	@test -f $(EDGE_ENV) || cp $(EDGE_ENV).example $(EDGE_ENV)
	$(COMPOSE) --env-file $(EDGE_ENV) up -d

down:
	$(COMPOSE) --env-file $(EDGE_ENV) down

build:
	$(COMPOSE) --env-file $(EDGE_ENV) build

login:
	$(EXEC) $(ROS2_SERVICE) bash

# サーバー側の処理(点群生成・物体検出)を起動する。ノード本体はdiegobotコンテナでcolcon buildしたものを使う。
# object_resolver(名前で指定された物をVLMに選ばせる)が使うANTHROPIC_API_KEYは、起動のたびにedge/.envの値を渡す。
# 見分けた物を覚えておくデータベース(server/object_db)も立ち上げ、その接続先を渡す。
# DETECTOR=1で全フレームを推論し続けるobject_detectorも起動し、MODELでそのモデルを差し替えられる
# (例: make perception DETECTOR=1 MODEL=yoloe-26s-seg-pf.engine)。
DETECTOR ?=
MODEL ?=
perception:
	@. ./$(EDGE_ENV) && export OBJECT_DB_PASSWORD && docker compose -f server/object_db/docker-compose.yml up -d --quiet-pull
	@. ./$(EDGE_ENV) && $(EXEC) -e ANTHROPIC_API_KEY="$$ANTHROPIC_API_KEY" \
	  -e OBJECT_DB_URL="postgresql://diegobot:$$OBJECT_DB_PASSWORD@127.0.0.1:5433/objects" perception bash -c "source $(ROS_INSTALL_PREFIX)/setup.bash && source $(ROS2_WS)/install/local_setup.bash && ros2 launch amr_perception perception.launch.py $(if $(filter 1,$(DETECTOR)),detector:=true) $(if $(MODEL),model:=$(MODEL))"

# 実機のアームを開発機のMoveItで計画し、カメラで見つけた物をつかむ・置くアクション(/manipulator/pick, /manipulator/place)を出す。
# 物を探すため、先にmake perceptionも起動しておく。
manipulation:
	$(EXEC) $(ROS2_SERVICE) bash -c "$(CMD_ROS2_SOURCE) && $(CMD_ROS2_WS_SOURCE) && ros2 launch amr_manipulation manipulation.launch.py $(if $(RVIZ),use_rviz:=true)"

# 開発機に挿したSO-101のリーダーアームで実機のアームを動かす。Ctrl+CでMoveIt用のコントローラに戻す。
# 先にcheck_armで、止まっている実機のハードウェアとコントローラを動く状態に戻す。
teleop:
	$(EXEC) $(ROS2_SERVICE) bash -c "$(CMD_ROS2_SOURCE) && $(CMD_ROS2_WS_SOURCE) && ros2 run amr_teleop check_arm && ros2 launch amr_teleop leader_teleop.launch.py"

# テレオペをエピソードごとに/data/vla/raw/<DATASET>へ記録する(Enterで開始/保存)。TASKは学習に使う指示文。
# 記録を始める前に頭部をHEAD_POSE(パン,チルト[rad])に動かす。HEAD_POSE=を空にすると、その時点の向き(make adjust-head-cameraで合わせた向き)のまま使う。
# OBJECTを渡すと、始める時に頭部カメラで物の位置・向き・大きさを測って残す(先にmake perceptionを起動しておく)。
# SCENEは場面のメモ(物の名前・床・照明など)。どちらも記録中にn/sで変えられる。
DATASET   ?= test
TASK      ?=
HEAD_POSE ?= -0.077,-0.86
OBJECT    ?=
SCENE     ?=
vla-collect-manual:
	$(if $(TASK),,$(error TASK に学習に使う指示文を渡してください(例: make vla-collect-manual TASK="Pick up the block")))
	$(EXEC) $(ROS2_SERVICE) bash -c "$(CMD_ROS2_SOURCE) && $(CMD_ROS2_WS_SOURCE) && ros2 run amr_teleop record_episodes --ros-args -p dataset:=$(DATASET) -p task:='$(TASK)' -p object:='$(OBJECT)' -p scene:='$(SCENE)' $(if $(HEAD_POSE),-p head_pose:=[$(HEAD_POSE)])"

# MoveItのつかむ・置く動作で、積み木をランダムな場所・向きに置いてはつかむのを繰り返し、つかむ所をCOUNT本記録する。
# 記録の形・保存先・DATASET/TASK/OBJECT/SCENE/HEAD_POSEはmake vla-collect-manualと同じ(OBJECTは必須で、つかむ物の言い方にも使う)。
# 先にmake perceptionとmake manipulationを起動しておく。Ctrl+Cで中断。
# 記録の間の頭部|手首カメラを、データセット名・何本目か・段階を書き込んだmp4でdata/vla/collect_videos/<DATASET>/に残す。
COUNT ?= 50
vla-collect-automatic:
	$(if $(TASK),,$(error TASK に学習に使う指示文を渡してください(例: make vla-collect-automatic TASK="Pick up the block" OBJECT="blue block")))
	$(if $(OBJECT),,$(error OBJECT につかむ物を渡してください(例: OBJECT="blue block")))
	$(EXEC) -e TZ=Asia/Tokyo $(ROS2_SERVICE) bash -c "$(CMD_ROS2_SOURCE) && $(CMD_ROS2_WS_SOURCE) && ros2 run amr_teleop check_arm && ros2 run amr_teleop auto_collect --ros-args -p dataset:=$(DATASET) -p task:='$(TASK)' -p object:='$(OBJECT)' -p scene:='$(SCENE)' -p count:=$(COUNT) $(if $(HEAD_POSE),-p head_pose:=[$(HEAD_POSE)])"

# 強化学習のROUND回目の経験を集める。RL_POLICY(学習の名前)に、ランダムに置いた積み木をCOUNT本つかませて、
# 成功・失敗のどちらもdata/vla/raw/rollout_c1_r<ROUND>に記録する(数回に分けて集めると番号が続く)。
# 行き詰まるとMoveItでつかみ直し、それも記録する(episode.jsonのkindがpolicy・intervention)。COLORは検出の色の絞り込み(空なら絞らない)。
# MoveItでもつかめないとdata/vla/rollout/<DATASET>/need_humanを作って待つ。積み木を寝かせて置き、そのファイルを消すと続く。
# ROLLOUT_ARGSでauto_rolloutのパラメータを足す(例: "-p hard_ratio:=0.5"で半分の本を車体に近い場所に横向きで置く)。
# 赤い積み木は手首カメラでorangeと判定されるため、COLORの既定はOBJECTの最初の語で、redなら絞らない。
COLOR ?= $(filter-out red,$(firstword $(OBJECT)))
ROLLOUT_ARGS ?=
ROLLOUT_TASK  = $(or $(TASK),Pick up the block)
vla-rl-rollout: DATASET = rollout_c1_r$(ROUND)
vla-rl-rollout: POLICY = $(RL_CHECKPOINT)
vla-rl-rollout: TASK = $(if $(filter %_adv,$(RL_POLICY)),$(ADV_TASK))
vla-rl-rollout:
	$(if $(OBJECT),,$(error OBJECT につかむ物を渡してください(例: OBJECT="red block")))
	$(VLA_PYTHON) server/vla/serve_policies.py $(POLICY) --policy-args='$(POLICY_ARGS)' --first-port 5555 \
	  --watch data/vla/rollout/$(DATASET) --restart-camera '$(RESTART_WRIST_CAMERA)' -- \
	  $(EXEC) -e TZ=Asia/Tokyo $(ROS2_SERVICE) bash -c "$(CMD_ROS2_SOURCE) && $(CMD_ROS2_WS_SOURCE) && ros2 run amr_teleop check_arm && \
	  ros2 run amr_teleop auto_rollout --ros-args -p dataset:=$(DATASET) -p task:='\"$(ROLLOUT_TASK)\"' \
	  -p object:='$(OBJECT)' -p color:='\"$(COLOR)\"' -p count:=$(COUNT) -p head_pose:='[$(or $(HEAD_POSE),-0.077$(comma)-0.86)]' \
	  -p policy_names:='[$(word 4,$(subst /, ,$(POLICY)))]' -p policy_ports:='[5555]' -p eval_dir:=/data/vla/rollout/$(DATASET) $(ROLLOUT_ARGS)"

# お手本とmake vla-rl-rolloutの記録(VALUE_RAW、data/vla/raw/からのフォルダを空白区切り)で価値関数を学習し、
# 各エピソードにadvantage.json(コマごとの有利さ)を書く。価値関数はdata/vla/value/<VALUE>。
VALUE     ?= value
VALUE_RAW ?=
vla-value:
	$(if $(VALUE_RAW),,$(error VALUE_RAW にお手本とロールアウトのデータセット名を空白区切りで渡してください))
	cd server/vla && $(VLA_PYTHON) value.py $(addprefix $(CURDIR)/data/vla/raw/,$(VALUE_RAW)) --out $(CURDIR)/data/vla/value/$(VALUE)

# make vla-collect-manualで記録したデータセットの一覧(DATASETを渡すとそのエピソードの一覧)。日時・本数・物・メモを出す。
# lessで開く(画面に収まればそのまま出す。長ければスクロール、/で検索、qで抜ける)。
vla-list:
	@python3 server/vla/list_episodes.py data/vla/raw $(if $(filter command line,$(origin DATASET)),$(DATASET)) | less -FRXS

# make vla-collect-manualで記録したエピソードを見る。DATASETの全エピソード、EPISODE=<番号>でその1本、FAILED=1で失敗として保存した方。
# vla-videoは頭部|手首カメラを並べたmp4をdata/vla/videos/<DATASET>/に作って再生する(作った後に記録が変わっていなければ作り直さない)。
# vla-imagesは始める時の画像(物を測っていれば枠で囲んだ画像と切り出し)を開く。EPISODEなしでは1本につき1枚ずつめくる。
EPISODE      ?=
FAILED       ?=
VIDEO_PLAYER ?= totem
IMAGE_VIEWER ?= eog
VLA_RAW_DIR   = data/vla/raw/$(DATASET)$(if $(filter 1,$(FAILED)),_failed)
vla-video:
	@test -d $(VLA_RAW_DIR) || { echo "$(VLA_RAW_DIR) が無い(DATASET=<記録したデータセット名>を渡す)"; exit 1; }
	@videos=$$($(VLA_PYTHON) server/vla/episode_video.py $(VLA_RAW_DIR) --out data/vla/videos/$(notdir $(VLA_RAW_DIR)) \
	  $(if $(EPISODE),--episodes $(EPISODE)) | grep '\.mp4$$') && echo "$$videos" && $(VIDEO_PLAYER) $$videos

vla-images:
	@test -d $(VLA_RAW_DIR) || { echo "$(VLA_RAW_DIR) が無い(DATASET=<記録したデータセット名>を渡す)"; exit 1; }
	@if [ -n "$(EPISODE)" ]; then \
	  files=$$(ls $(VLA_RAW_DIR)/episode_$$(printf %06d $(EPISODE))/*.jpg 2>/dev/null); \
	else \
	  files=$$(for d in $(VLA_RAW_DIR)/episode_*; do ls $$d/object_head.jpg $$d/start_head.jpg 2>/dev/null | head -1; done); \
	fi; \
	if [ -z "$$files" ]; then echo "画像が無い(物の画像を残すようにする前に記録したエピソードは make vla-video で見る)"; exit 1; fi; \
	echo "$$files"; $(IMAGE_VIEWER) $$files

# 実機の頭部(パン・チルト)をスライダーで動かす。
adjust-head-camera:
	$(MAKE) colcon CMD_RUN="ros2 run amr_teleop head_slider"

# 学習したポリシーで実機のアームを動かす(Enterで開始/停止)。LeRobot(torch)がROSのコンテナに無いため、
# 推論サーバーは開発機のPython(VLA_PYTHON)で動かし、コンテナのpolicy_runnerがTCPで使う。
VLA_PYTHON ?= $(HOME)/.platformio/penv/bin/python
VLA_BIN     = $(dir $(VLA_PYTHON))
space := $(subst ,, )
comma := ,
POLICY     ?= data/vla/train/act_pick_block/checkpoints/last/pretrained_model
# 推論の出し方を変える引数(例: POLICY_ARGS="--temporal-ensemble 0.01"、"--n-action-steps 10")。
POLICY_ARGS ?=
run-policy:
	@$(VLA_PYTHON) server/vla/policy_server.py $(POLICY) $(POLICY_ARGS) & server=$$!; \
	trap "kill $$server 2>/dev/null" EXIT INT TERM; \
	$(VLA_PYTHON) -c "import socket,sys,time; end=time.time()+120; ok=lambda: socket.socket().connect_ex(('127.0.0.1',5555))==0; \
	[time.sleep(1) for _ in iter(lambda: ok() or time.time()>end, True)]; sys.exit(0 if ok() else 'policy server did not start')" && \
	$(EXEC) $(ROS2_SERVICE) bash -c "$(CMD_ROS2_SOURCE) && $(CMD_ROS2_WS_SOURCE) && ros2 run amr_teleop check_arm && ros2 run amr_teleop policy_runner $(if $(TASK),--ros-args -p task:='$(TASK)')"

# make vla-collect-manual・vla-collect-automaticの記録(data/vla/raw/<DATASET>)をLeRobotデータセットdata/vla/lerobot/<DATASET>に変える。
# RAWSにdata/vla/raw/からのフォルダを空白区切りで並べると、それらをまとめて変える。CONVERT_ARGSの例:
# "--only-success"(ロールアウトの失敗を入れない)、"--advantage"(make vla-valueの有利さを指示文に足す)。
RAWS ?=
CONVERT_ARGS ?=
vla-convert:
	$(VLA_PYTHON) server/vla/convert_episodes.py $(addprefix data/vla/raw/,$(or $(RAWS),$(DATASET))) data/vla/lerobot/$(DATASET) $(CONVERT_ARGS)

# LeRobotデータセットをまとめる(例: make vla-merge DATASET=pick_block_v2_mimic DATASETS="pick_block_v2 pick_block_sim_l500")。
DATASETS ?=
vla-merge:
	$(if $(DATASETS),,$(error DATASETS にまとめるデータセット名を空白区切りで渡してください))
	$(VLA_BIN)lerobot-edit-dataset --repo_id diegobot/$(DATASET) --operation.type merge \
	  --operation.repo_ids "[$(subst $(space),$(comma) ,$(addprefix diegobot/,$(DATASETS)))]" \
	  --operation.roots "[$(subst $(space),$(comma) ,$(addprefix data/vla/lerobot/,$(DATASETS)))]" \
	  --new_repo_id diegobot/$(DATASET) --new_root data/vla/lerobot/$(DATASET)

# LeRobotデータセットdata/vla/lerobot/<DATASET>で学習し、data/vla/train/<JOB>に出す(ログはdata/vla/train_<JOB>.log)。
# POLICY_TYPEはsmolvla(SmolVLAから学習、約3時間)かact。STEPSを空にすると、それぞれの既定(smolvla 20000・act 30000)。
# EXCLUDE_EPISODES(例: "41" や "3,41")に挙げたエピソードは学習に使わない。
POLICY_TYPE ?= smolvla
STEPS       ?=
EXCLUDE_EPISODES ?=
JOB         ?= $(POLICY_TYPE)_$(DATASET)
TRAIN_ARGS_smolvla = --policy.path=lerobot/smolvla_base --policy.empty_cameras=1 --batch_size=32 --steps=$(or $(STEPS),20000) \
  '--rename_map={"observation.images.head": "observation.images.camera1", "observation.images.wrist": "observation.images.camera2"}'
TRAIN_ARGS_act = --policy.type=act --policy.chunk_size=30 --policy.n_action_steps=30 --batch_size=16 --steps=$(or $(STEPS),30000)
vla-train:
	@test -d data/vla/lerobot/$(DATASET) || { echo "data/vla/lerobot/$(DATASET) が無い(make vla-convert・vla-sim-convert・vla-mergeで作る)"; exit 1; }
	@test ! -e data/vla/train/$(JOB) || { echo "data/vla/train/$(JOB) が既にある(JOB=<別の名前>を渡す)"; exit 1; }
	$(VLA_BIN)lerobot-train $(TRAIN_ARGS_$(POLICY_TYPE)) \
	  --dataset.repo_id=diegobot/$(DATASET) --dataset.root=data/vla/lerobot/$(DATASET) --dataset.image_transforms.enable=true \
	  --policy.device=cuda --policy.push_to_hub=false --wandb.enable=false \
	  $(if $(EXCLUDE_EPISODES),--dataset.exclude_episodes='[$(EXCLUDE_EPISODES)]') \
	  --output_dir=data/vla/train/$(JOB) --job_name=$(JOB) 2>&1 | tee data/vla/train_$(JOB).log

# 学習したポリシー(EVAL_JOBS、data/vla/train/からの学習の名前を空白区切り)を、MoveItで積み木を置いた同じ場所で続けて試す。
# 頭部・手首カメラのコマと成否の推定をdata/vla/eval/<EVAL_RUN>/r<回>/<学習の名前>/pos<N>/に残す。ROUNDSの回だけ全部の場所を回す。
# 続きから回すにはROUNDSとTRIALS(場所の番号、カンマ区切り)を残りだけにする。EVAL_TASKSは学習の名前と同じ順の指示文を
# 「|」で区切ったもの(空の所はTASK)。先にmake perceptionとmake behaviorsを起動しておく。
# EVAL_JOBSにmoveitを入れると、比べる元としてポリシーの代わりにMoveItでつかむ(推論サーバーは起動しない)。
# EVAL_ARGSでauto_evalのパラメータを足す(例: "-p back_up_before_policy:=true"で車体のすぐ前の積み木は下がってから試す)。
EVAL_JOBS      ?=
EVAL_TASKS     ?=
EVAL_RUN       ?=
ROUNDS         ?= 1 2
TRIALS         ?=
EVAL_POSITIONS ?= 0.126,0.138,66.0,0.164,0.073,-75.0,0.111,0.053,-39.0,0.181,0.128,39.0,0.199,0.099,-5.0
EVAL_PORT      ?= 5560
EVAL_ARGS      ?=
EVAL_SERVED     = $(filter-out moveit,$(EVAL_JOBS))
EVAL_PORTS      = $(shell p=$(EVAL_PORT); for j in $(EVAL_JOBS); do if [ $$j = moveit ]; then printf '0,'; else printf "$$p,"; p=$$((p+1)); fi; done | sed 's/,$$//')
RESTART_WRIST_CAMERA = ssh $(PI_USER)@$(PI_HOST) docker restart diegobot_hp60c
vla-eval:
	$(if $(EVAL_JOBS),,$(error EVAL_JOBS に比べる学習の名前を空白区切りで渡してください))
	$(if $(EVAL_RUN),,$(error EVAL_RUN に評価の名前を渡してください(例: EVAL_RUN=smolvla_red_50v100_$(shell date +%Y%m%d))))
	$(if $(OBJECT),,$(error OBJECT につかむ物を渡してください(例: OBJECT="red block")))
	$(VLA_PYTHON) server/vla/serve_policies.py $(foreach j,$(EVAL_SERVED),data/vla/train/$(j)/checkpoints/last/pretrained_model) \
	  --policy-args='$(POLICY_ARGS)' --first-port $(EVAL_PORT) --watch data/vla/eval/$(EVAL_RUN) --restart-camera '$(RESTART_WRIST_CAMERA)' -- \
	  $(EXEC) -e TZ=Asia/Tokyo $(ROS2_SERVICE) bash -c "$(CMD_ROS2_SOURCE) && $(CMD_ROS2_WS_SOURCE) && ros2 run amr_teleop check_arm && \
	  ros2 run amr_teleop auto_eval --ros-args -p object:='$(OBJECT)' -p color:='\"$(COLOR)\"' \
	  -p task:='\"$(or $(TASK),Pick up the block)\"' -p policy_tasks:='\"$(EVAL_TASKS)\"' \
	  -p head_pose:='[$(or $(HEAD_POSE),-0.077$(comma)-0.86)]' -p eval_dir:=/data/vla/eval/$(EVAL_RUN) \
	  -p policy_names:='[$(subst $(space),$(comma),$(strip $(EVAL_JOBS)))]' -p policy_ports:='[$(EVAL_PORTS)]' -p port:=$(EVAL_PORT) \
	  -p rounds:='[$(subst $(space),$(comma),$(strip $(ROUNDS)))]' -p positions:='[$(EVAL_POSITIONS)]' \
	  $(if $(TRIALS),-p trials:='[$(TRIALS)]') $(EVAL_ARGS)"

# 実機の経験での強化学習(C1、RECAPに近い形)を、回(ROUND)ごとに次の順で回す。名前は回の番号から決まる。
#   make vla-rl-rollout ROUND=1 OBJECT="red block" COUNT=30  経験を集める(data/vla/raw/rollout_c1_r<ROUND>)
#   make vla-rl-train ROUND=1  価値関数→FBC・C1のデータセット→学習(smolvla_c1_r<ROUND>_fbc・_adv)。1回目からROUND回目までの全部の経験を使う
#   make vla-rl-eval ROUND=1 OBJECT="red block"  B(RL_BASE)・FBC・C1を同じ回のauto_evalで比べる。C1だけ指示文にADV_TASKを使う
# 経験はRL_POLICYで集める(既定はB。前の回のC1で集めるならRL_POLICY=smolvla_c1_r1_adv)。
ROUND         ?= 1
RL_BASE       ?= smolvla_pick_block_auto_black_100
RL_DEMOS      ?= pick_block_auto_black
RL_POLICY     ?= $(RL_BASE)
ADV_TASK      := Pick up the block. Advantage: positive
RL_CHECKPOINT  = data/vla/train/$(RL_POLICY)/checkpoints/last/pretrained_model
RL_RAWS        = $(RL_DEMOS) $(foreach n,$(shell seq 1 $(ROUND)),rollout_c1_r$(n))
RL_NAME        = c1_r$(ROUND)
# SmolVLAの学習は約11GB使う。物体検出(make perception)と一緒だと16GBに収まらず途中で止まる。
RL_TRAIN_FREE_MIB ?= 12500

vla-rl-train:
	@free=$$(nvidia-smi --query-gpu=memory.free --format=csv,noheader,nounits | head -n 1); \
	test $$free -ge $(RL_TRAIN_FREE_MIB) || { echo "GPUの空きが$${free}MiBしかない。make perception・推論サーバーなどGPUを使うものを止めてから回す"; exit 1; }
	@echo "使う記録: $(RL_RAWS)"
	@if test -d data/vla/lerobot/pick_block_$(RL_NAME)_adv; then echo "pick_block_$(RL_NAME)_adv は既にあるので価値関数を飛ばす"; \
	else $(MAKE) vla-value VALUE=$(RL_NAME) VALUE_RAW="$(RL_RAWS)"; fi
	@for kind in fbc adv; do \
	  if test -d data/vla/lerobot/pick_block_$(RL_NAME)_$$kind; then echo "pick_block_$(RL_NAME)_$$kind は既にあるので変換を飛ばす"; \
	  else $(MAKE) vla-convert DATASET=pick_block_$(RL_NAME)_$$kind RAWS="$(RL_RAWS)" \
	    CONVERT_ARGS=$$(test $$kind = fbc && echo --only-success || echo --advantage) || exit 1; fi; \
	done
	@for kind in fbc adv; do \
	  job=smolvla_$(RL_NAME)_$$kind; \
	  if test -d data/vla/train/$$job/checkpoints/last; then echo "$$job は学習済みなので飛ばす"; continue; fi; \
	  $(MAKE) vla-train POLICY_TYPE=smolvla DATASET=pick_block_$(RL_NAME)_$$kind JOB=$$job; \
	  test -d data/vla/train/$$job/checkpoints/last || { echo "$$job の学習が終わらなかった(data/vla/train_$$job.log を見る)"; exit 1; }; \
	done

vla-rl-eval:
	$(MAKE) vla-eval EVAL_JOBS="$(RL_BASE) smolvla_$(RL_NAME)_fbc smolvla_$(RL_NAME)_adv" EVAL_TASKS="||$(ADV_TASK)" \
	  EVAL_RUN=$(or $(EVAL_RUN),$(RL_NAME)_$(firstword $(OBJECT))_$(shell date +%Y%m%d))

# シミュレーター(Isaac Lab)の記録(HDF5)を画面で再生し、頭部|手首カメラの動画もdata/vla/isaac/videosに保存する。
# SIM_DEMOSで本を選ぶ(例: SIM_DEMOS="demo_0 demo_13"、空なら全部)。SIM_VIEW=0なら画面を出さず動画だけ作る。
ISAAC_BIN   ?= $(HOME)/miniforge3/envs/isaaclab/bin
ISAACLAB    ?= $(HOME)/IsaacLab
SIM_DATASET ?= data/vla/isaac/demos/pick_block_v2_generated_test.hdf5
SIM_DEMOS   ?=
SIM_VIEW    ?= 1
vla-sim-replay:
	cd $(ISAACLAB) && PATH="$(ISAAC_BIN):$$(echo "$$PATH" | tr ':' '\n' | grep -v platformio | paste -sd:)" OMNI_KIT_ACCEPT_EULA=yes \
	  python $(CURDIR)/server/vla/isaac/render_demos.py $(CURDIR)/$(SIM_DATASET) --out $(CURDIR)/data/vla/isaac/videos \
	  $(if $(SIM_DEMOS),--demos $(SIM_DEMOS)) $(if $(filter 1,$(SIM_VIEW)),--viz kit --realtime)

# Isaac Labの環境で動かす(platformioのPythonをPATHから外す)。
ISAAC_ENV = cd $(ISAACLAB) && export PATH="$(ISAAC_BIN):$$(echo "$$PATH" | tr ':' '\n' | grep -v platformio | paste -sd:)" OMNI_KIT_ACCEPT_EULA=yes PYTHONPATH=$(CURDIR)/server/vla/isaac
MIMIC = scripts/imitation_learning/isaaclab_mimic
SIM_RAW = data/vla/isaac/raw

# make vla-collect-manualのシミュレーター版。SO-101リーダーアーム(開発機のUSB)でシミュレーターの腕を動かし、Mimicの元の記録を作る。
# DATASET・TASK・SCENEとキー(Enter・f・x・n・q)はmake vla-collect-manualと同じ。積み木は1本ごとに置き直す。
# 同じDATASETなら続きとして足し、違うDATASETなら別のデータセットになる。起動ごとにdata/vla/isaac/raw/<DATASET>/<開始日時>.hdf5
# (失敗は<開始日時>_failed.hdf5)に保存し、終わるたびに成功の全部をdata/vla/isaac/raw/<DATASET>.hdf5へまとめ直す。
vla-sim-collect-manual:
	$(if $(TASK),,$(error TASK に学習に使う指示文を渡してください(例: make vla-sim-collect-manual DATASET=pick_block_sim TASK="Pick up the block")))
	$(ISAAC_ENV); \
	  python $(CURDIR)/server/vla/isaac/record_teleop.py --viz kit --dataset_dir $(CURDIR)/$(SIM_RAW)/$(DATASET) --task '$(TASK)' --scene '$(SCENE)'; \
	  parts=$$(ls $(CURDIR)/$(SIM_RAW)/$(DATASET)/*[0-9].hdf5 2>/dev/null); \
	  [ -z "$$parts" ] || python $(CURDIR)/server/vla/isaac/merge_sessions.py $(CURDIR)/$(SIM_RAW)/$(DATASET).hdf5 $$parts

# make vla-sim-collect-manualの記録(DATASET)からMimicで置き場所を変えた記録を作る(頭部・手首カメラの画像と見た目の散らし付き)。
# 区切りの注釈を付け直してから、成功をNUM本集める(途中で失敗したら出力を消す)。LIGHTは照明の明るさ。出力はdata/vla/isaac/mimic/<DATASET>_light<LIGHT>.hdf5。
NUM      ?= 50
LIGHT    ?= 600
NUM_ENVS ?= 4
SIM_MIMIC_OUT = $(CURDIR)/data/vla/isaac/mimic/$(DATASET)_light$(LIGHT).hdf5
vla-sim-collect-mimic:
	@test -f $(SIM_RAW)/$(DATASET).hdf5 || { echo "$(SIM_RAW)/$(DATASET).hdf5 が無い(先に make vla-sim-collect-manual DATASET=$(DATASET))"; exit 1; }
	@test ! -e $(SIM_MIMIC_OUT) || { echo "$(SIM_MIMIC_OUT) が既にある(消すかLIGHT・DATASETを変える)"; exit 1; }
	$(ISAAC_ENV) && mkdir -p $(dir $(SIM_MIMIC_OUT)) && \
	  python $(MIMIC)/annotate_demos.py --task Diegobot-PickBlock-Joint-Mimic-v0 --external_callback diegobot_tasks.register --auto \
	    --input_file $(CURDIR)/$(SIM_RAW)/$(DATASET).hdf5 --output_file $(CURDIR)/$(SIM_RAW)/$(DATASET)_annotated.hdf5 && \
	  DIEGOBOT_LIGHT=$(LIGHT) python $(MIMIC)/generate_dataset.py --task Diegobot-PickBlock-Joint-Mimic-Visual-v0 \
	    --external_callback diegobot_tasks.register --input_file $(CURDIR)/$(SIM_RAW)/$(DATASET)_annotated.hdf5 \
	    --output_file $(SIM_MIMIC_OUT) --generation_num_trials $(NUM) --num_envs $(NUM_ENVS) && \
	  python $(CURDIR)/server/vla/isaac/copy_task.py $(CURDIR)/$(SIM_RAW)/$(DATASET).hdf5 $(SIM_MIMIC_OUT) \
	  || { rm -f $(SIM_MIMIC_OUT); exit 1; }

# make vla-sim-collect-manualの記録(DATASET)そのものに、頭部・手首カメラの画像を付ける(Mimicを使わない場合と比べるため)。
# 記録の動きをそのまま再生し、見た目はvla-sim-collect-mimicと同じように散らす。出力はdata/vla/isaac/rendered/<DATASET>_light<LIGHT>.hdf5。
SIM_RENDER_OUT = $(CURDIR)/data/vla/isaac/rendered/$(DATASET)_light$(LIGHT).hdf5
vla-sim-render:
	@test -f $(SIM_RAW)/$(DATASET).hdf5 || { echo "$(SIM_RAW)/$(DATASET).hdf5 が無い(先に make vla-sim-collect-manual DATASET=$(DATASET))"; exit 1; }
	@test ! -e $(SIM_RENDER_OUT) || { echo "$(SIM_RENDER_OUT) が既にある(消すかLIGHT・DATASETを変える)"; exit 1; }
	$(ISAAC_ENV) && mkdir -p $(dir $(SIM_RENDER_OUT)) && \
	  DIEGOBOT_LIGHT=$(LIGHT) python $(CURDIR)/server/vla/isaac/render_sources.py $(CURDIR)/$(SIM_RAW)/$(DATASET).hdf5 --dataset $(SIM_RENDER_OUT) && \
	  python $(CURDIR)/server/vla/isaac/copy_task.py $(CURDIR)/$(SIM_RAW)/$(DATASET).hdf5 $(SIM_RENDER_OUT) \
	  || { rm -f $(SIM_RENDER_OUT); exit 1; }

# シミュレーターの記録(HDF5、画像付き)をLeRobotデータセットdata/vla/lerobot/<DATASET>に変える(SIM_DATASETは複数可)。
# 指示文は記録に残したものを使う(残っていない記録ではTASKを渡す)。
vla-sim-convert:
	$(VLA_PYTHON) server/vla/isaac/hdf5_to_lerobot.py $(SIM_DATASET) data/vla/lerobot/$(DATASET) $(if $(TASK),--task '$(TASK)')

# シミュレーター(Isaac Lab)で、積み木の位置が分かる画像なしの先生をPPOで学習する(環境はserver/vla/isaac/pick_block_rl.py)。
# 学習の記録とチェックポイントは$(ISAACLAB)/logs/rsl_rl/diegobot_pick_block_teacher/<日時>/。RL_ITERSで回数を変える。
# TEACHER_FROMにチェックポイント(model_<回>.pt)を渡すと、そこから続けて学習する(報酬を変えた時など)。
# rsl_rlが学習の記録にgitの差分を残す時、git-lfsが無いと失敗するので、lfsのフィルターを外して呼ぶ。
RL_ITERS     ?= 3000
TEACHER_FROM ?=
vla-rl-sim-train-teacher:
	$(ISAAC_ENV) GIT_CONFIG_COUNT=2 GIT_CONFIG_KEY_0=filter.lfs.process GIT_CONFIG_VALUE_0= \
	  GIT_CONFIG_KEY_1=filter.lfs.required GIT_CONFIG_VALUE_1=false && \
	  python scripts/reinforcement_learning/train.py --rl_library rsl_rl --task Diegobot-PickBlock-Teacher-v0 \
	    --external_callback diegobot_tasks.register --max_iterations $(RL_ITERS) $(if $(TEACHER_FROM),--checkpoint $(TEACHER_FROM))

# 先生のチェックポイント(TEACHER、model_<回>.pt)を動かしてmp4に撮る。動画はチェックポイントと同じフォルダのvideos/play/。
# PLAY_ENVSで並べる環境の数、PLAY_STEPSで撮る歩数(1回が8秒・240歩)を変える。
# 視点は並んだ環境の全体を遠くの斜め上から見る(pick_block_rl.pyのPickBlockTeacherPlayEnvCfg)。
# mp4と同じ名前のGIFも作る(PLAY_GIF_FPS・PLAY_GIF_WIDTHで大きさを変える)。
PLAY_ENVS      ?= 16
PLAY_STEPS     ?= 480
PLAY_GIF_FPS   ?= 15
PLAY_GIF_WIDTH ?= 640
vla-rl-sim-play:
	$(if $(TEACHER),,$(error TEACHER に先生のチェックポイント(model_<回>.pt)を渡してください))
	$(ISAAC_ENV) && python scripts/reinforcement_learning/play.py --rl_library rsl_rl --task Diegobot-PickBlock-Teacher-Play-v0 \
	  --external_callback diegobot_tasks.register --checkpoint $(abspath $(TEACHER)) \
	  --num_envs $(PLAY_ENVS) --video --video_length $(PLAY_STEPS) --headless
	mp4=$$(ls -t $(dir $(abspath $(TEACHER)))videos/play/clip_$(basename $(notdir $(TEACHER)))_*.mp4 | head -n 1) && \
	  ffmpeg -v error -y -i $$mp4 -vf "fps=$(PLAY_GIF_FPS),scale=$(PLAY_GIF_WIDTH):-1:flags=lanczos,split[a][b];[a]palettegen[p];[b][p]paletteuse" \
	    $${mp4%.mp4}.gif && ls -la $$mp4 $${mp4%.mp4}.gif

# 先生(TEACHER、make vla-rl-sim-train-teacherのmodel_<回>.pt)を動かして持ち上げた回を記録し、照明500と750で
# 頭部・手首カメラと見た目の散らしを付けて再生し直し、LeRobotデータセットdata/vla/lerobot/pick_block_sim_teacher
# (指示文はTASK)とpick_block_sim_teacher_adv(指示文はADV_TASK、C1と混ぜる用)にする。
# 先生は実機の腕のおよそ2倍の速さで動くので、目標値を時間方向に2倍に引き伸ばして記録する。
# 再生し直すと持ち上がらない回があり捨てるので、照明ごとにSIM_COUNTより多めに記録する。
TEACHER   ?=
SIM_COUNT ?= 100
SIM_TEACHER = pick_block_teacher
vla-rl-sim-collect:
	$(if $(TEACHER),,$(error TEACHER に先生のチェックポイント(model_<回>.pt)を渡してください))
	for light in 500 750; do \
	  test -f $(SIM_RAW)/$(SIM_TEACHER)_l$$light.hdf5 || ( $(ISAAC_ENV) && python $(CURDIR)/server/vla/isaac/record_teacher.py $(TEACHER) \
	    --out $(CURDIR)/$(SIM_RAW)/$(SIM_TEACHER)_l$$light.hdf5 --episodes $$(( $(SIM_COUNT) * 13 / 10 )) --slow 2 \
	    --task '$(or $(TASK),Pick up the block)' --seed $$light ) || exit 1; \
	  test -f data/vla/isaac/rendered/$(SIM_TEACHER)_l$${light}_light$$light.hdf5 || \
	    $(MAKE) vla-sim-render DATASET=$(SIM_TEACHER)_l$$light LIGHT=$$light || exit 1; \
	done
	$(MAKE) vla-sim-convert DATASET=pick_block_sim_teacher \
	  SIM_DATASET="$(foreach l,500 750,data/vla/isaac/rendered/$(SIM_TEACHER)_l$(l)_light$(l).hdf5)"
	$(VLA_PYTHON) server/vla/isaac/hdf5_to_lerobot.py $(foreach l,500 750,data/vla/isaac/rendered/$(SIM_TEACHER)_l$(l)_light$(l).hdf5) \
	  data/vla/lerobot/pick_block_sim_teacher_adv --force-task '$(ADV_TASK)'

# C2(実機のお手本RL_DEMOS_DATASET＋先生の記録pick_block_sim_teacher)と、C1+C2(C1のROUND回目のadvのデータセット
# ＋指示文にAdvantage: positiveを付けた先生の記録)のSmolVLAを、それぞれまとめたデータセットから学習する(先にmake vla-rl-sim-collect)。
RL_DEMOS_DATASET ?= pick_block_auto_black_100
vla-rl-sim-train:
	@free=$$(nvidia-smi --query-gpu=memory.free --format=csv,noheader,nounits | head -n 1); \
	test $$free -ge $(RL_TRAIN_FREE_MIB) || { echo "GPUの空きが$${free}MiBしかない。make perception・推論サーバーなどGPUを使うものを止めてから回す"; exit 1; }
	test -d data/vla/lerobot/pick_block_c2 || $(MAKE) vla-merge DATASET=pick_block_c2 DATASETS="$(RL_DEMOS_DATASET) pick_block_sim_teacher"
	test -d data/vla/lerobot/pick_block_c1_r$(ROUND)_c2 || \
	  $(MAKE) vla-merge DATASET=pick_block_c1_r$(ROUND)_c2 DATASETS="pick_block_c1_r$(ROUND)_adv pick_block_sim_teacher_adv"
	test -d data/vla/train/smolvla_c2/checkpoints/last || $(MAKE) vla-train POLICY_TYPE=smolvla DATASET=pick_block_c2 JOB=smolvla_c2
	test -d data/vla/train/smolvla_c1_r$(ROUND)_c2/checkpoints/last || \
	  $(MAKE) vla-train POLICY_TYPE=smolvla DATASET=pick_block_c1_r$(ROUND)_c2 JOB=smolvla_c1_r$(ROUND)_c2

# 学習したポリシーをシミュレーターで動かし、積み木をつかめた回数を数える(推論サーバーはmake run-policyと同じもの)。
# 既定は3×3の置き場所×積み木の向き2通り。SIM_EVAL_ARGSで変える(例: "--random 20"、"--look random"、"--save_video")。
# 結果はdata/vla/isaac/eval/<POLICYの学習の名前>/results.json。
SIM_EVAL_ARGS ?=
vla-sim-eval:
	@$(VLA_PYTHON) server/vla/policy_server.py $(POLICY) $(POLICY_ARGS) & server=$$!; \
	trap "kill $$server 2>/dev/null" EXIT INT TERM; \
	$(VLA_PYTHON) -c "import socket,sys,time; end=time.time()+120; ok=lambda: socket.socket().connect_ex(('127.0.0.1',5555))==0; \
	[time.sleep(1) for _ in iter(lambda: ok() or time.time()>end, True)]; sys.exit(0 if ok() else 'policy server did not start')" && \
	cd $(ISAACLAB) && PATH="$(ISAAC_BIN):$$(echo "$$PATH" | tr ':' '\n' | grep -v platformio | paste -sd:)" OMNI_KIT_ACCEPT_EULA=yes \
	  python $(CURDIR)/server/vla/isaac/evaluate_policy.py --out $(CURDIR)/data/vla/isaac/eval/$(word 4,$(subst /, ,$(POLICY))) $(SIM_EVAL_ARGS)

# manipulationに加え、探す・近づくアクション(/behavior_server/search, /behavior_server/approach)を出す。
# 車体が動くため、周りに物が無い床で使う。先にmake perceptionも起動しておく。
behaviors:
	$(EXEC) $(ROS2_SERVICE) bash -c "$(CMD_ROS2_SOURCE) && $(CMD_ROS2_WS_SOURCE) && ros2 launch amr_behaviors behaviors.launch.py $(if $(RVIZ),use_rviz:=true)"

# 見回して地図を作る(開発機でslam_toolboxとnav_mapを動かす)。スマホの地図のタブで見回し・保存する。
# 保存先はdata/nav/maps/<MAP_NAME>/(元の地図・壁に合わせた角度・最後の位置・進入禁止の長方形・行き先・AprilTagの位置・
# slam_toolboxのポーズグラフ)。ポーズグラフがある名前で始めると、前の地図のどこにいるかをAprilTag(見えなければスキャン)で決めて
# 続きから作る。作り直す時は別のMAP_NAMEにする。
MAP_NAME ?= myhome
nav-map:
	$(EXEC) $(ROS2_SERVICE) bash -c "$(CMD_ROS2_SOURCE) && $(CMD_ROS2_WS_SOURCE) && ros2 launch amr_navigation mapping.launch.py map_name:=$(MAP_NAME)"

# 保存した地図(make nav-mapで作ったMAP_NAME)の上で、AMCLで位置を推定し、Nav2で行き先へ行く。
# スマホの地図のタブで進入禁止の長方形と行き先を編集できる。make nav-mapとは同時に動かさない(どちらもmap→odomを出す)。
nav-run:
	$(EXEC) $(ROS2_SERVICE) bash -c "$(CMD_ROS2_SOURCE) && $(CMD_ROS2_WS_SOURCE) && ros2 launch amr_navigation navigation.launch.py map_name:=$(MAP_NAME)"

# 地図を作る(nav-map)か保存した地図で走る(nav-run)かを、スマホの地図のタブから選んで切り替える。
# 起動した時はNAV_MODE(mapping・navigation・stopped)とMAP_NAMEで始める。make server-upでも起動する。
NAV_MODE ?= navigation
nav-manager:
	$(EXEC) $(ROS2_SERVICE) bash -c "$(CMD_ROS2_SOURCE) && $(CMD_ROS2_WS_SOURCE) && ros2 run amr_navigation nav_manager --ros-args -p mode:=$(NAV_MODE) -p map_name:=$(MAP_NAME)"

# Difyからロボットを動かすのに要る3つ(perception・behaviors・robot-tools)を1つの端末でまとめて起動する。
# PICK=vlaなら、つかむ動作を学習したポリシー(make vla-pick)で行う。
PICK ?= moveit
robot-agent:
	@EXEC_NO_TTY='$(EXEC) -T' PICK=$(PICK) bash scripts/robot-agent.sh

# アプリ・Difyから使う開発機側の仕組みを全部起動する: Dify、ROSのコンテナ(diegobot・perception・rosbridge)、
# perception・behaviors・robot-tools・nav-run(保存した地図MAP_NAMEで行き先へ行く。NAV=0で外す)。
# ROSの部分はこの端末で動き、Ctrl+Cで止まる(Difyとコンテナは残る)。make upと違い、コンテナを作り直さず
# install-packagesもしない(作り直すと、コンテナに手で入れたパッケージが消える)。地図を作る時はNAV=0にしてmake nav-mapを別に動かす。
NAV ?= 1
server-up: dify-up
	$(COMPOSE) --env-file $(EDGE_ENV) up -d --no-recreate $(ROS2_SERVICE) perception rosbridge
	@EXEC_NO_TTY='$(EXEC) -T' PICK=$(PICK) NAV=$(NAV) MAP_NAME=$(MAP_NAME) NAV_MODE=$(NAV_MODE) bash scripts/robot-agent.sh

server-down: dify-down
	docker compose -f server/object_db/docker-compose.yml down

# Dify(LLM)から探す・近づく・つかむ・置く・地図の行き先へ行く(go_to)を呼ぶHTTP API(/openapi.jsonがスキーマ)。
# make perceptionとmake behaviorsも起動しておく。go_toを使うならmake nav-runも。
# edge/.envはコンテナを作るときにしか読まれないため、起動のたびにその時点の値を渡す。
robot-tools:
	@. ./$(EDGE_ENV) && $(EXEC) -e ROBOT_TOOLS_PUBLIC_URL="$$ROBOT_TOOLS_PUBLIC_URL" -e ROBOT_TOOLS_API_KEY="$$ROBOT_TOOLS_API_KEY" \
	  $(ROS2_SERVICE) bash -c "$(CMD_ROS2_SOURCE) && $(CMD_ROS2_WS_SOURCE) && ros2 run amr_robot_tools robot_tools --ros-args -p pick_method:=$(PICK)"

# 学習したポリシーでつかむアクション(/vla/pick)を出す。make robot-agent PICK=vlaがDifyのpickからこれを呼ぶ。
VLA_PICK_POLICY ?= data/vla/train/smolvla_pick_block_auto_black_100/checkpoints/last/pretrained_model
vla-pick:
	@$(VLA_PYTHON) server/vla/policy_server.py $(VLA_PICK_POLICY) $(POLICY_ARGS) & server=$$!; \
	trap "kill $$server 2>/dev/null" EXIT INT TERM; \
	$(VLA_PYTHON) -c "import socket,sys,time; end=time.time()+120; ok=lambda: socket.socket().connect_ex(('127.0.0.1',5555))==0; \
	[time.sleep(1) for _ in iter(lambda: ok() or time.time()>end, True)]; sys.exit(0 if ok() else 'policy server did not start')" && \
	$(EXEC) $(ROS2_SERVICE) bash -c "$(CMD_ROS2_SOURCE) && $(CMD_ROS2_WS_SOURCE) && ros2 run amr_teleop vla_pick"

# 実機のロボットモデル・TF・センサーを開発機のRVizで見る。
view-robot:
	$(EXEC) $(ROS2_SERVICE) bash -c "$(CMD_ROS2_SOURCE) && $(CMD_ROS2_WS_SOURCE) && ros2 launch amr_bringup view_robot.launch.xml"

# ros2 launchで起動したプロセスをCtrl+Cせず再起動すると、gz sim(rubyラッパー)や
# ros_gz_bridge系ノードが孤児化して残り続けることがある(SIGINTがlaunchの子孫全員に
# 伝播しないケース)。それらをまとめてSIGKILLで掃除する。
# docker-compose.ymlのpid: hostによりホストとPID空間を共有しているため、コンテナ内の
# プロセスとホスト側の一般プロセス(make自体等)が同じUIDで見分けが付かない。
# 代わりにdocker topでこのコンテナに属するPIDだけを正確に特定してkillする。
KILL_ROS_PATTERN := (ros2|gz sim|gzserver|gzclient|ros_gz|rviz2|robot_state_publisher|nav2|component_container|ascamera_node|teleop_twist_keyboard|ruby.*gz_tools)
kill-ros:
	@pids="$$(docker top $(ROS2_CONTAINER) -eo pid,args 2>/dev/null | grep -E '$(KILL_ROS_PATTERN)' | awk '{print $$1}' | tr '\n' ' ')"; \
	if [ -n "$$pids" ]; then \
	  $(EXEC) $(ROS2_SERVICE) bash -c "kill -9 $$pids" || true; \
	fi

# 次の行の `-e CMAKE_PREFIX_PATH=...` について:
# iceoryx_binding_c等、amentに登録されない素のCMakeパッケージ($(ROS_INSTALL_PREFIX)/lib/<arch>/cmake/配下)は
# setup.bashだけではCMAKE_PREFIX_PATHに入らないため、execで直接環境変数として注入する。
colcon:
	$(EXEC) -e CMAKE_PREFIX_PATH=$(ROS_INSTALL_PREFIX) $(ROS2_SERVICE) bash -c \
	  "$(CMD_ROS2_SOURCE) && $(CMD_ROS2_WS_SOURCE) && \
	   cd $(ROS2_WS) && $(CMD_RUN)"

# bear(edge/workspace/.clangdが参照する/workspace/compile_commands.jsonを生成)。
# --appendが無いと--packages-select時に他パッケージ分が上書きで消えるため必須。
# CLEAN=1でbuild/install/log/compile_commands.jsonを削除してからビルドする。
COLCON_BUILD_CLEAN := $(if $(CLEAN),rm -rf build/ install/ log/ compile_commands.json &&,)
COLCON_BUILD_WARN := -DCMAKE_WARN_DEPRECATED=$(if $(WARN),ON,OFF)
# status-は進行状況の行表示を切る。colcon-notification 0.3.2以降はこの表示の消去処理が再入して
# TypeErrorになり、ビルドが途中で打ち切られることがある。
colcon-build:
	$(MAKE) colcon CMD_RUN="$(COLCON_BUILD_CLEAN) $(COLCON_BUILD_LIMIT) bear --append -- colcon build --event-handlers status- $(COLCON_BUILD_LIMIT_ARGS) --symlink-install --base-paths $(WS_SRC_PATHS) --cmake-args -DCMAKE_BUILD_TYPE=$(COLCON_BUILD_TYPE) -DCMAKE_EXPORT_COMPILE_COMMANDS=ON $(COLCON_BUILD_WARN) --no-warn-unused-cli $(COLCON_SELECT)"
colcon-build-clean:
	$(MAKE) colcon-build CLEAN=1
colcon-build-clean-warn:
	$(MAKE) colcon-build CLEAN=1 WARN=1

# roscpp/rospy/catkinはvendor/angstrong/ascamera(HP60Cドライバ)のpackage.xmlに残るROS 1の宣言で、
# Jazzyでは解決できずrosdepが失敗するため除外する。
install-packages:
	$(MAKE) colcon CMD_RUN="sudo -E apt-get update && sudo -E rosdep install --from-paths $(WS_SRC_PATHS) --ignore-src -r -y --skip-keys='roscpp rospy catkin'"

# 詳細はedge/workspace/vendor.repos参照。
vendor-import:
	$(EXEC) $(ROS2_SERVICE) bash -c "cd $(ROS2_WS) && vcs import src < vendor.repos"

rqt-graph:
	$(MAKE) colcon CMD_RUN="rqt_graph"
# 頭部と手首のカラー画像だけを見る。view-robotは深度も購読し、ラズパイに深度の圧縮と送信をさせてしまう。
HEAD_IMAGE_TOPIC  ?= /head_camera/color/image_raw/compressed
WRIST_IMAGE_TOPIC ?= /camera/camera/color/image_raw/compressed
view-cameras:
	$(MAKE) colcon CMD_RUN="{ ros2 run rqt_image_view rqt_image_view $(HEAD_IMAGE_TOPIC) & ros2 run rqt_image_view rqt_image_view $(WRIST_IMAGE_TOPIC); wait; }"
# ロボットのモデルとTFを、スライダーで関節を動かしながらRVizで見る。偽の/joint_statesと/tfを出すため、
# 実機の通信に混ざらないよう別のROS_DOMAIN_IDで起動する。URDF=<urdf/内のファイル名>で部品だけも見られる。
URDF_VIEW_DOMAIN_ID ?= 99
URDF ?= amr.urdf.xacro
view-urdf:
	$(EXEC) -e ROS_DOMAIN_ID=$(URDF_VIEW_DOMAIN_ID) $(ROS2_SERVICE) bash -c "$(CMD_ROS2_SOURCE) && $(CMD_ROS2_WS_SOURCE) && ros2 launch amr_description display.launch.xml model:=$(URDF)"

tf-tree:
	$(MAKE) colcon CMD_RUN="ros2 run rqt_tf_tree rqt_tf_tree"
# 実機はTwistの/cmd_velで走る。SIM=1のときはGazeboのdiff_drive_controllerへTwistStampedで送る。
teleop-twist-keyboard:
	$(MAKE) colcon CMD_RUN="ros2 run teleop_twist_keyboard teleop_twist_keyboard $(if $(SIM),--ros-args -r /cmd_vel:=/diff_drive_controller/cmd_vel -p stamped:=true)"
PI_HOST ?= diegobot.local
PI_USER ?= daigo
pi-rsync:
	rsync -avz \
	  --exclude=edge/workspace/build/ \
	  --exclude=edge/workspace/install/ \
	  --exclude=edge/workspace/log/ \
	  --exclude=edge/workspace/build-arm64/ \
	  --exclude=server/ \
	  --exclude=edge/workspace/core \
	  --exclude=edge/workspace/core.* \
	  --include=edge/workspace/src/vendor/ \
	  --include=edge/workspace/src/vendor/angstrong/*** \
	  --exclude=edge/workspace/src/vendor/* \
	  ./ $(PI_USER)@$(PI_HOST):~/diegobot
	@echo "vendor/のうちvcstool管理の外部パッケージは転送していません。ラズパイ側で 'make vendor-import' を実行してください"
pi-ssh:
	ssh $(PI_USER)@$(PI_HOST)
pi-diagnose:
	ssh $(PI_USER)@$(PI_HOST) bash -s < edge/provisioning/scripts/pi-diagnose.sh
# 手首カメラ(HP60C)はUSBが一度抜けると、挿し直ってもドライバがつなぎ直さないため、コンテナごと起動し直す。
pi-restart-wrist-camera:
	ssh $(PI_USER)@$(PI_HOST) docker restart diegobot_hp60c
# 初回のラズパイにはmakeが無いことがあるため、ラズパイ上ではなく開発機からssh越しに実行する。
# -tはsudoのパスワード入力用。
pi-setup:
	ssh -t $(PI_USER)@$(PI_HOST) 'cd ~/diegobot/edge/provisioning && sudo ./setup.sh'
pi-setup-dev:
	ssh -t $(PI_USER)@$(PI_HOST) 'cd ~/diegobot/edge/provisioning && sudo ./setup.dev.sh'
# ESP32のファームを開発機でビルドし、ラズパイに挿したままesptoolで書き込む。
# ポートはmicro-ROS agentが開いているため、書き込む間だけagentのコンテナを止める。
# 2回目以降はアプリ本体だけ書く。ブートローダー・パーティション表も書き直すときはFULL=1。
PIO ?= $(HOME)/.platformio/penv/bin/pio
ESP32_BUILD := edge/esp32/.pio/build/esp32dev
ESP32_FLASH_DIR := /tmp/esp32-flash
pi-flash-esp32:
	cd edge/esp32 && $(PIO) run
	ssh $(PI_SSH_OPTS) $(PI_USER)@$(PI_HOST) 'mkdir -p $(ESP32_FLASH_DIR) && \
	  { [ -x ~/.venvs/esptool/bin/esptool.py ] || { python3 -m venv ~/.venvs/esptool && ~/.venvs/esptool/bin/pip install -q "esptool>=4.11,<5"; }; }'
	scp $(PI_SSH_OPTS) $(ESP32_BUILD)/firmware.bin $(if $(filter 1,$(FULL)),$(ESP32_BUILD)/bootloader.bin $(ESP32_BUILD)/partitions.bin $(HOME)/.platformio/packages/framework-arduinoespressif32/tools/partitions/boot_app0.bin) \
	  $(PI_USER)@$(PI_HOST):$(ESP32_FLASH_DIR)/
	ssh $(PI_SSH_OPTS) $(PI_USER)@$(PI_HOST) 'set -e; . ~/diegobot/edge/.env; cd $(ESP32_FLASH_DIR); \
	  trap "docker start diegobot_micro_ros_agent >/dev/null" EXIT; \
	  docker stop diegobot_micro_ros_agent >/dev/null; \
	  ~/.venvs/esptool/bin/esptool.py --chip esp32 --port "$$HOST_MICRO_ROS_PORT" --baud 460800 write_flash -z \
	    --flash_mode dio --flash_freq 40m --flash_size detect \
	    $(if $(filter 1,$(FULL)),0x1000 bootloader.bin 0x8000 partitions.bin 0xe000 boot_app0.bin) 0x10000 firmware.bin'

FILE ?=
pi-fetch:
	scp $(PI_SSH_OPTS) $(PI_USER)@$(PI_HOST):$(FILE) .

# ラズパイ上でのイメージビルドが遅い/メモリ不足になりがちな場合に、開発機側でarm64向けに
# クロスビルドしてイメージそのものを転送する。QEMUエミュレーション経由のためネイティブ
# ビルドより遅くなり得るが、ラズパイのCPU/RAMやネットワーク帯域(apt-get/git clone)を使わずに済む。
# diegobot:latestではなく専用タグにする(makeをdiegobot:latestで上書きしてしまい、
# 開発機のmake upが誤ってarm64イメージを掴むのを防ぐため)。
PI_IMAGE_TAG := diegobot:latest-arm64
PI_IMAGE_TAR := /tmp/diegobot-arm64.tar.gz

# QEMU binfmtエミュレーションを登録し、x86ホストでarm64コンテナをビルドできるようにする。
ensure-arm64-emulation:
	docker run --privileged --rm tonistiigi/binfmt --install arm64

pi-build-image: ensure-arm64-emulation
	docker buildx build --platform linux/arm64 -f edge/docker/Dockerfile --build-context workspace=edge/workspace -t $(PI_IMAGE_TAG) --load edge/docker

# rsyncとsshを別々に叩くと毎回パスワード入力が要るため、ControlMasterで最初の接続を
# 使い回す(ControlPersistの間はマスター接続が生きたままになり、以降のrsync/sshはパスワード不要)。
PI_SSH_OPTS := -o ControlMaster=auto -o ControlPath=/tmp/ssh-diegobot-%r@%h:%p -o ControlPersist=10m
pi-push-image: pi-build-image
	docker save $(PI_IMAGE_TAG) | gzip > $(PI_IMAGE_TAR)
	rsync -avz --progress -e "ssh $(PI_SSH_OPTS)" $(PI_IMAGE_TAR) $(PI_USER)@$(PI_HOST):/tmp/
	ssh $(PI_SSH_OPTS) $(PI_USER)@$(PI_HOST) '\
	  docker load < $(PI_IMAGE_TAR) && \
	  docker tag $(PI_IMAGE_TAG) diegobot:latest && \
	  rm -f $(PI_IMAGE_TAR) && \
	  cd ~/diegobot && \
	  make up-boot \
	'
	rm -f $(PI_IMAGE_TAR)

# ラズパイでC++パッケージをビルドするとメモリ不足で止まるため、開発機でarm64イメージを使って
# ビルドし、PKGのinstallだけをラズパイの同じ場所へ送る。PI_IMAGE_TAGはラズパイのイメージと同じ版であること。
# --symlink-installを付けない(リンク先のbuild/がラズパイに無いため)。送った後は、ラズパイ側でコンテナを再起動する。
PI_CROSS_DIR := edge/workspace/build-arm64
pi-cross-build: ensure-arm64-emulation
	@test -n "$(PKG_NAME)" || { echo "PKG=<パッケージ名> を指定してください"; exit 1; }
	mkdir -p $(PI_CROSS_DIR)/build $(PI_CROSS_DIR)/install $(PI_CROSS_DIR)/log
	docker run --rm --platform linux/arm64 --user $$(id -u):$$(id -g) -e HOME=/tmp \
	  -v $(CURDIR)/edge/workspace/src:$(ROS2_WS)/src:ro \
	  -v $(CURDIR)/$(PI_CROSS_DIR)/build:$(ROS2_WS)/build \
	  -v $(CURDIR)/$(PI_CROSS_DIR)/install:$(ROS2_WS)/install \
	  -v $(CURDIR)/$(PI_CROSS_DIR)/log:$(ROS2_WS)/log \
	  -w $(ROS2_WS) $(PI_IMAGE_TAG) bash -c "$(CMD_ROS2_SOURCE) && colcon build --event-handlers status- --base-paths $(PI_WS_SRC_PATHS) --cmake-args -DCMAKE_BUILD_TYPE=Release --no-warn-unused-cli --packages-up-to $(PKG_NAME)"
	rsync -az --delete -e "ssh $(PI_SSH_OPTS)" $(PI_CROSS_DIR)/install/$(PKG_NAME)/ $(PI_USER)@$(PI_HOST):~/diegobot/edge/workspace/install/$(PKG_NAME)/

# サーバー機で動かすDify(LLMアプリ基盤)。公式リポジトリのdocker/だけを版を固定して取得し、設定はserver/dify/.envに置く。
DIFY_VERSION := 1.18.0
DIFY_DIR     := server/dify
DIFY_DOCKER  := $(DIFY_DIR)/vendor/docker
DIFY_COMPOSE := docker compose --project-directory $(DIFY_DOCKER) -f $(DIFY_DOCKER)/docker-compose.yaml --env-file $(DIFY_DOCKER)/.env -p dify
dify-fetch:
	@if [ ! -d $(DIFY_DIR)/vendor/.git ]; then \
	  git clone --depth 1 --branch $(DIFY_VERSION) --filter=blob:none --sparse https://github.com/langgenius/dify.git $(DIFY_DIR)/vendor && \
	  git -C $(DIFY_DIR)/vendor sparse-checkout set docker; \
	elif [ "$$(git -C $(DIFY_DIR)/vendor describe --tags)" != "$(DIFY_VERSION)" ]; then \
	  git -C $(DIFY_DIR)/vendor fetch --depth 1 origin tag $(DIFY_VERSION) && git -C $(DIFY_DIR)/vendor checkout $(DIFY_VERSION); \
	fi
# server/dify/.envには変える値だけを置く。local_sandboxとagent_backendは認証トークンが空だと起動しない
# (公式の見本では空)ため、無ければ作って足す。
# DB_HOST等は渡さないとlocalhostになるため、公式の見本(起動に要る項目の一覧)の同じ名前の行をserver/dify/.envの値で
# 置き換えたものを、公式のcomposeが各サービスのenv_fileで読むvendor/docker/.envとして起動のたびに作る。
dify-up: dify-fetch
	@test -f $(DIFY_DIR)/.env || cp $(DIFY_DIR)/.env.example $(DIFY_DIR)/.env
	@grep -q '^DIFY_AGENT_LOCAL_SANDBOX_AUTH_TOKEN=.' $(DIFY_DIR)/.env || \
	  echo "DIFY_AGENT_LOCAL_SANDBOX_AUTH_TOKEN=$$(openssl rand -hex 32)" >> $(DIFY_DIR)/.env
	@test -f $(DIFY_DOCKER)/envs/core-services/shared.env || \
	  cp $(DIFY_DOCKER)/envs/core-services/shared.env.example $(DIFY_DOCKER)/envs/core-services/shared.env
	@rm -f $(DIFY_DOCKER)/.env
	@awk ' \
	  NR == FNR { if ($$0 ~ /^[A-Za-z_][A-Za-z0-9_]*=/) { k = substr($$0, 1, index($$0, "=") - 1); o[k] = $$0 } next } \
	  { k = substr($$0, 1, index($$0, "=") - 1); if (index($$0, "=") > 1 && k in o) { print o[k]; delete o[k] } else print } \
	  END { for (k in o) print o[k] }' $(DIFY_DIR)/.env $(DIFY_DOCKER)/.env.example > $(DIFY_DOCKER)/.env
	$(DIFY_COMPOSE) up -d
dify-down:
	$(DIFY_COMPOSE) down

# flutterはsnap経由でインストールされ/snap/binに入るが、呼び出し元シェルのPATHに
# /snap/binが無いと"flutter: not found"になるため、ここで明示的に足す。
# flutter installは入れる前に必ず古い版をアンインストールし、アプリの設定まで消えるため、adb install -rで上書きする。
# -dでUSBの実機に入れる(止まったエミュレーターが一覧に残っていると、指定しないと入れる先を決められない)。
android-install:
	cd $(MOBILE_DIR) && PATH="$$PATH:/snap/bin" flutter build apk --release && adb -d install -r build/app/outputs/flutter-apk/app-release.apk
