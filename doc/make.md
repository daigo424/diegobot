# makeのコマンド

操作はすべてリポジトリ直下の`make <ターゲット> [変数=値 ...]`で行う。名前は大まかな分野から細かい動作の順に並べてあるので(`vla-` → `vla-rl-` → `vla-rl-train`)、`make vla-<Tab>`のように入力補完で絞り込める。各ターゲットの細かい挙動と変数の既定値は、Makefileのターゲットの上のコメントに書いてある。例の`<...>`は自分の環境のパス・名前に置き換える。

特に書いていないものは開発機で動かす。ROSのコマンドは`diegobot`コンテナの中で動く。

## よく使う流れ

| やりたいこと | コマンド |
|---|---|
| アプリ・Difyから使う仕組みを全部起動する | `make server-up`(Ctrl-Cで止め、そのあと`make server-down`) |
| 地図を作る | `make server-up NAV=0`と`make nav-map MAP_NAME=<名前>`。または`make server-up`のまま、アプリの地図のタブで切り替える |
| 実機でつかむ記録を自動で集め、VLAを学習する | `make perception`・`make behaviors` → `make vla-collect-automatic` → `make vla-convert` → `make vla-train` |
| 学習したポリシーを実機で比べる | `make perception`・`make behaviors` → `make vla-eval` |

## コンテナ

| ターゲット | 内容 |
|---|---|
| `build` | ROS 2のイメージをビルドする |
| `up` | コンテナを起動し、ROSの依存パッケージを入れる。つながっている機器(マイコン・アーム・LiDAR・カメラ)だけを見つけてコンテナに渡す。`ROBOT_ATTACHED=0`で全部外す |
| `up-debug` | `up`と同じだが、ログを前に出したまま起動する |
| `up-remote` | 機器を何もつながずに起動する(ラズパイのトピックを開発機のRVizで見るだけの時) |
| `up-pico-remote` | 開発機にPicoだけをつないで起動する(micro-ROSのファームの確認用) |
| `up-boot` | ラズパイの起動時にsystemdから呼ばれる。Wi-Fiが無くても起動できるよう、依存パッケージは入れない |
| `down` | コンテナを止める |
| `login` | `diegobot`コンテナに入る |

## ROS 2のビルドと確かめる道具

| ターゲット | 内容 |
|---|---|
| `colcon-build` | ワークスペースをビルドする。`PKG=<パッケージ>`で1つだけ。`CLEAN=1`で消してからビルドする<br>例: `make colcon-build PKG=amr_manipulation` |
| `colcon-build-clean` / `colcon-build-clean-warn` | 消してからビルドする(`-warn`は非推奨の警告も出す) |
| `colcon` | コンテナの中で`CMD_RUN`のコマンドを動かす(他のターゲットの土台)<br>例: `make colcon CMD_RUN="ros2 topic list"` |
| `install-packages` | rosdepで依存パッケージを入れる |
| `vendor-import` | `edge/workspace/vendor.repos`の外部パッケージを取ってくる(cloneした直後・`vendor.repos`を変えた時) |
| `kill-ros` | Ctrl-Cで止めずに残ったROS・Gazeboのプロセスを片付ける |
| `view-robot` | 実機のロボットモデル・TF・センサーをRVizで見る |
| `view-cameras` | 頭部と手首のカメラのカラー画像だけを見る |
| `view-urdf` | ロボットのモデルを、スライダーで関節を動かしながらRVizで見る(実機と混ざらないよう別の`ROS_DOMAIN_ID`で動く)<br>例: `make view-urdf URDF=so101_new_calib.urdf.xacro` |
| `tf-tree` / `rqt-graph` | TFの木・ノードのつながりを見る |
| `teleop-twist-keyboard` | キーボードから`/cmd_vel`を送って走らせる。`SIM=1`でGazeboへ送る<br>例: `make teleop-twist-keyboard SIM=1` |
| `adjust-head-camera` | 頭部のパン・チルトをスライダーで動かす |

## 認識・つかむ・移動・Dify

| ターゲット | 内容 |
|---|---|
| `perception` | 物体検出(YOLOE)と、名前で指定された物を選ぶVLM、物の記憶のデータベースを起動する<br>例: `make perception DETECTOR=1 MODEL=yoloe-26s-seg-pf.engine`(全部のコマで検出し続ける) |
| `manipulation` | MoveItで、見つけた物をつかむ・置くアクションを出す |
| `behaviors` | `manipulation`に加え、探す・近づく・下がるアクションを出す(車体が動く)<br>例: `make behaviors RVIZ=1` |
| `robot-tools` | Difyから探す・近づく・つかむ・置く・行き先へ行くを呼ぶHTTP APIを出す |
| `robot-agent` | `perception`・`behaviors`・`robot-tools`を1つの端末でまとめて起動する。`PICK=vla`でつかむ動作を学習したポリシーにする<br>例: `make robot-agent PICK=vla` |
| `server-up` | Dify・ROSのコンテナ・`robot-agent`・移動をまとめて起動する。`NAV=0`で移動を外す。`MAP_NAME`で地図を選ぶ<br>例: `make server-up MAP_NAME=myhome`、`make server-up NAV=0` |
| `server-down` | Difyと物の記憶のデータベースを止める |
| `dify-up` / `dify-down` | Difyを起動する・止める。`dify-fetch`で公式の`docker/`を版を固定して取ってくる |
| `nav-map` | 見回して地図を作る(slam_toolbox)。同じ`MAP_NAME`で始めると前の地図の続きから作る<br>例: `make nav-map MAP_NAME=office` |
| `nav-run` | 保存した地図の上で、位置を推定(AMCL)してNav2で行き先へ行く。`nav-map`と同時には動かさない<br>例: `make nav-run MAP_NAME=office` |
| `nav-manager` | 地図作りと走るのを、アプリの地図のタブから切り替える(`server-up`でも起動する)<br>例: `make nav-manager NAV_MODE=mapping MAP_NAME=office` |

## VLA(実機)

| ターゲット | 内容 |
|---|---|
| `teleop` | 開発機に挿したSO-101のリーダーアームで、実機のアームを動かす |
| `vla-collect-manual` | テレオペを1本ずつ記録する(Enterで開始・保存)。`TASK`は学習に使う指示文<br>例: `make vla-collect-manual DATASET=pick_block TASK="Pick up the block" OBJECT="blue block"` |
| `vla-collect-automatic` | MoveItで積み木をランダムな場所・向きに置いてはつかみ、つかむ所を`COUNT`本記録する。頭部と手首のカメラの動画も残す<br>例: `make vla-collect-automatic DATASET=pick_block_auto TASK="Pick up the block" OBJECT="blue block" COUNT=50` |
| `vla-list` / `vla-video` / `vla-images` | 記録の一覧を見る・動画で見る・始めの画像を見る<br>例: `make vla-list DATASET=pick_block_auto`、`make vla-video DATASET=pick_block_auto EPISODE=3` |
| `vla-convert` | 記録をLeRobotのデータセットにする<br>例: `make vla-convert DATASET=pick_block_auto`、`make vla-convert DATASET=pick_block_all RAWS="pick_block pick_block_auto"` |
| `vla-merge` | LeRobotのデータセットを1つにまとめる(`DATASETS`)<br>例: `make vla-merge DATASET=pick_block_mix DATASETS="pick_block_auto pick_block_sim_mimic"` |
| `vla-train` | 学習する。`POLICY_TYPE=smolvla`(既定)か`act`<br>例: `make vla-train DATASET=pick_block_auto POLICY_TYPE=act`(学習の名前は`act_pick_block_auto`になる。`JOB`で変えられる) |
| `run-policy` | 学習したポリシーで実機のアームを動かす(Enterで開始・停止)<br>例: `make run-policy POLICY=<学習の出力>/checkpoints/last/pretrained_model TASK="Pick up the block"` |
| `vla-pick` | 学習したポリシーでつかむアクションを出す(`robot-agent PICK=vla`が使う)<br>例: `make vla-pick VLA_PICK_POLICY=<学習の出力>/checkpoints/last/pretrained_model` |
| `vla-eval` | 学習したポリシーを、MoveItで積み木を置いた同じ場所で続けて試して比べる(人の手が要らない)。`EVAL_JOBS`に学習の名前を並べ、`moveit`を入れるとMoveItと比べる<br>例: `make vla-eval EVAL_JOBS="moveit smolvla_pick_block_auto act_pick_block_auto" EVAL_RUN=red_test OBJECT="red block" ROUNDS="1 2"` |

## VLA(シミュレーター、Isaac Lab)

| ターゲット | 内容 |
|---|---|
| `vla-sim-collect-manual` | SO-101のリーダーアームでシミュレーターの腕を動かして記録する<br>例: `make vla-sim-collect-manual DATASET=pick_block_sim TASK="Pick up the block"` |
| `vla-sim-collect-mimic` | Isaac Lab Mimicで、積み木の置き場所と見た目(床・色)を変えた記録を`NUM`本作る。`LIGHT`は照明の明るさ<br>例: `make vla-sim-collect-mimic DATASET=pick_block_sim NUM=50 LIGHT=500` |
| `vla-sim-render` | 記録をそのまま再生して、カメラの画像を付ける(Mimicを使わない場合と比べる用)<br>例: `make vla-sim-render DATASET=pick_block_sim LIGHT=500` |
| `vla-sim-replay` | 記録を画面で再生し、頭部と手首のカメラの動画を作る<br>例: `make vla-sim-replay SIM_DATASET=<記録のhdf5> SIM_DEMOS="demo_0 demo_13" SIM_VIEW=0` |
| `vla-sim-convert` | シミュレーターの記録をLeRobotのデータセットにする<br>例: `make vla-sim-convert DATASET=pick_block_sim_mimic SIM_DATASET="<照明500のhdf5> <照明750のhdf5>"` |
| `vla-sim-eval` | 学習したポリシーをシミュレーターで動かして、つかめた回数を数える。`SIM_EVAL_ARGS="--random 20 --look random"`で置き場所と見た目をランダムにする<br>例: `make vla-sim-eval POLICY=<学習の出力>/checkpoints/last/pretrained_model SIM_EVAL_ARGS="--random 20 --look random"` |

## 強化学習

| ターゲット | 内容 |
|---|---|
| `vla-rl-rollout` | ポリシーに積み木をつかませ、成功も失敗も記録する(行き詰まるとMoveItでつかみ直し、それも記録する)<br>例: `make vla-rl-rollout ROUND=1 OBJECT="red block" COUNT=30` |
| `vla-value` | 記録から価値関数を学び、各コマの有利さ(advantage)を書く<br>例: `make vla-value VALUE=c1_r1 VALUE_RAW="pick_block_auto rollout_c1_r1"` |
| `vla-rl-train` | 価値関数→データセット→学習を`ROUND`回目の記録までで回す(成功だけで学ぶものと、有利さを指示文に足して学ぶものの2つ)<br>例: `make vla-rl-train ROUND=1` |
| `vla-rl-eval` | 元のポリシーと、上の2つを`vla-eval`で比べる<br>例: `make vla-rl-eval ROUND=1 OBJECT="red block"` |
| `vla-rl-sim-train-teacher` | シミュレーターで、積み木の位置が分かる先生をPPOで学ぶ(`RL_ITERS`回)。`TEACHER_FROM`で続きから<br>例: `make vla-rl-sim-train-teacher RL_ITERS=1000 TEACHER_FROM=<前の学習>/model_1000.pt` |
| `vla-rl-sim-play` | 先生のチェックポイント(`TEACHER`)を動かしてmp4とGIFに撮る。`PLAY_ENVS`台を引きで撮る<br>例: `make vla-rl-sim-play TEACHER=<学習の出力>/model_1999.pt PLAY_ENVS=16` |
| `vla-rl-sim-collect` | 先生が持ち上げた回を記録し、カメラの画像と見た目の変化を付けてデータセットにする<br>例: `make vla-rl-sim-collect TEACHER=<学習の出力>/model_1999.pt SIM_COUNT=100` |
| `vla-rl-sim-train` | 実機の記録と先生の記録をまとめて学習する<br>例: `make vla-rl-sim-train ROUND=3` |

## ラズパイ

| ターゲット | 内容 |
|---|---|
| `pi-setup` / `pi-setup-dev` | ラズパイの初回のセットアップを、開発機からssh越しに行う([edge/provisioning/README.md](../edge/provisioning/README.md)) |
| `pi-rsync` | コードをラズパイへ送る(`vendor/`の外部パッケージは送らないので、ラズパイ側で`make vendor-import`) |
| `pi-ssh` | ラズパイにsshで入る |
| `pi-diagnose` | ラズパイの電源(電圧不足・スロットリング)・温度・クロックをまとめて見る |
| `pi-build-image` / `pi-push-image` | arm64のイメージを開発機でクロスビルドし、ラズパイへ送って起動し直す |
| `pi-cross-build` | C++のパッケージ(`PKG`)を開発機でarm64向けにビルドし、できた物だけラズパイへ送る(ラズパイでビルドするとメモリが足りない)<br>例: `make pi-cross-build PKG=ascamera` |
| `pi-flash-esp32` | ESP32のファームを開発機でビルドし、ラズパイに挿したまま書き込む。`FULL=1`でブートローダーも書く<br>例: `make pi-flash-esp32 FULL=1` |
| `pi-restart-wrist-camera` | 手首カメラのコンテナを起動し直す(USBが一度抜けると、ドライバがつなぎ直さない) |
| `pi-fetch` | ラズパイのファイル(`FILE`)を開発機へ持ってくる<br>例: `make pi-fetch FILE="~/.ros/log/latest/launch.log"` |

## アプリ

| ターゲット | 内容 |
|---|---|
| `android-install` | Flutterアプリをリリースでビルドし、USBでつないだAndroidに上書きで入れる(アプリの設定は消えない) |
