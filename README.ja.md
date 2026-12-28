# Diegobot

[English version here](README.md)

SO-101のアームを載せた、自作の差動二輪AMR（自律移動ロボット）。Raspberry Pi 4BでROS 2 Jazzyを動かし、ESP32がmicro-ROS経由で車輪を回す。スマホのアプリから次のことができる。

- LLMのエージェント(Dify)とチャットし、名前で指定した物を探して近づき、つかんで、登録した場所へ運んで置く
- 地図を作り、進入禁止の範囲を描き、行き先を登録して、Nav2でそこへ移動させる
- 頭部・手首のカメラ(RGB・深度・検出結果)を見て、ジョイスティックで操縦する

つかむ動作は、MoveItか、学習したVLAのポリシー(ACT・SmolVLA、LeRobot)で動かせる。ポリシーは、実機で自動で集めた記録と、Isaac Labで作った記録で学習している。

ハードウェア詳細は [doc/hardware.md](doc/hardware.md)、電源の回路図は [KiCadのPDF](doc/schematic.pdf)、配線図は [WireViz](doc/wiring/)、`make`のコマンドの説明は [doc/make.md](doc/make.md) を参照。

## デモ

左が実機、右がスマホのアプリの画面。画像をクリックするとYouTubeで動画を見られる。

[![デモ動画](https://img.youtube.com/vi/aFV2J4blO_0/maxresdefault.jpg)](https://youtu.be/aFV2J4blO_0)

| 外観 | 下の段: 電源と駆動 | 上の段: 制御 |
|-|-|-|
| <img src="doc/images/exterior.jpg" /> | <img src="doc/images/lower-deck.jpg" /> | <img src="doc/images/upper-deck.jpg" /> |

下の段にはバッテリー・車輪のモーター・DC/DCコンバーター、上の段にはラズパイ・ESP32・IMU・モータードライバーが入っている。

![RVizで見た2台のLiDARと合成したスキャン](doc/images/lidar-rviz.png)

LiDARを前右と後ろ左の角に1台ずつ置き、2台で車体の周り全部を見ている。オレンジが前右、水色が後ろ左、紫が2台を1つの`/scan`に合成したもので、SLAMとNav2はこれを使う(`make view-robot`)。2台は、SLAMとNav2が車体の基準にしている車体の中心の座標系(`base_link`)にまとめているため、合成したスキャンは車体の土台の高さに表示され、他の2つより下にずれて見える。使うのは平面上の位置だけなので、このずれは表示の上だけのもの。

## VLA

| 学習したポリシーが実機で積み木をつかむ様子(4倍速) | シミュレーターで作った記録(30倍速) |
| - | - |
| ![実機でのVLAのポリシーの評価](doc/images/vla-real-test.gif) | ![Isaac Lab Mimicで作った記録](doc/images/mimic.gif) |

- 実機: 学習の記録は人の操作なしで集める。MoveItが積み木をランダムな場所に置いてはつかみ、そのつかむ動作を記録する。
- シミュレーター: Isaac Labの中で人が操作した20本を、Isaac Lab Mimicで100本に増やした。1本ごとに床の模様(36種類から1つ)・模様の向きと大きさ・積み木の色を変え、照明は2通り。

### 結果

タスクはどれも「床の積み木をつかんで持ち上げる」。SmolVLAへの指示文は`Pick up the block`の1種類で、色は入れていない(RECAP風だけ、後ろに有利さ`Advantage: positive`を足す)。ACTは指示文を使わず、カメラの画像と関節の角度だけで動く。

同じ行のポリシーは同じ場所で試し、1行目(別の日)以外は同じ回に続けて試した。

| 比べたもの | 結果 | 分かったこと |
|-|-|-|
| 記録: テレオペ20本 vs MoveItで自動で集めた50本(ACT、5か所) | 3/5 vs 5/5 | 自動で集めると、テレオペでは少なかった横向きの積み木も記録に入る |
| 記録の本数: 25本 vs 50本(ACT、青い積み木) | 4/10 vs 10/10 | 本数は効く |
| 記録の本数: 50本 vs 100本(ACT、学習に無い赤い積み木) | 7/10 vs 4/10 | 差は偶然の範囲で、赤に強くなる傾向は見えなかった。仮説: 足した50本も青だけなので、形より色に頼りやすくなった。課題: 同じ本数で色を混ぜた記録と比べて確かめる |
| モデル: SmolVLA vs ACT(同じ100本、赤い積み木) | 9/10 vs 5/10 | SmolVLAの方が、色が変わっても落ちにくい傾向。仮説: SmolVLAは言語と画像の事前学習を固定して使うので、「block」を青に限らず捉えられた。ACTは言語が無く、青い記録の見た目に頼りやすい。課題: 指示文を変えて、言語が効いているかを確かめる |
| シミュレーターの記録を足す(SmolVLA) | シミュレーター3/20→13/20、実機1/5→1/5 | シミュレーターと実機の差が大きい |
| 強化学習: 元・RECAP風・PPOの先生・両方(SmolVLA、赤と青) | 19・18・17・18/20 | 元のポリシーがすでにほとんど成功していて、差は偶然の範囲。後から、RECAP風と両方の学習データの一部で、指示文の有利さが二重に付く不具合が見つかった。課題: 直して学習し直し、比べ直す |
| 積み木が車体のすぐ前の時は先に下がる(MoveIt・SmolVLA・RECAP風、赤) | 8・10・10/10 | 車体を動かして届く範囲に入れるのが一番効いた |

評価は人の手なしで回る。MoveItが積み木を各場所に置き、ポリシーを30秒動かし、頭部・手首カメラのコマを残して成否を確かめる。積み木が車体に近すぎてMoveItで拾い直せない時は、車体を下げてつかみ直す。`back_up_before_policy:=true`を付けると、積み木がとても近い時は、ポリシーを動かす前にも下がる。

```sh
make perception    # 1つ目の端末
make behaviors     # 2つ目の端末(MoveIt・つかむ動作・下がる動作)
make vla-eval EVAL_JOBS="smolvla_pick_block_auto_black_100 act_pick_block_auto_black_100" \
  EVAL_RUN=smolvla_vs_act_red OBJECT="red block" ROUNDS="1 2" \
  EVAL_ARGS="-p back_up_before_policy:=true"
```

## VLAのための強化学習

| PPOの更新の回数 | 0 | 500 | 2000 |
| - | - | - | - |
| | ![更新0回のPPOの先生](doc/images/clip_model_0.gif) | ![更新500回のPPOの先生](doc/images/clip_model_500.gif) | ![更新2000回のPPOの先生](doc/images/clip_model_2000.gif) |

PPOの先生(rsl_rl)が、Isaac Labで1024台を並べて積み木のつかみ方を学ぶ。1回の更新で、シミュレーターの24,576ステップを使う。先生が成功した動きを記録にして、SmolVLAの学習に足す。実機では、ポリシーに試させた経験をRECAPに近い形でも使う。価値関数で各ステップを評価し、その有利さを指示文に足して学び直す。

実機での結果は、VLAの節の表にまとめた。

## 構成

```text
diegobot/
├── edge/
│   ├── docker/         # ROS 2 Jazzyイメージ・rosbridge・micro-ROS Agentのcompose定義
│   ├── workspace/      # ROS 2ワークスペース(colcon)
│   ├── esp32/          # ESP32ファームウェア(PlatformIO)。本番/動作確認テスト一式(現在使用中)
│   ├── pico/           # Picoファームウェア(PlatformIO)。本番/動作確認テスト一式 → edge/pico/README.md
│   └── provisioning/   # ラズパイの初期セットアップ自動化 + BLE Wi-Fiプロビジョニングデーモン → edge/provisioning/README.md
├── server/
│   ├── vla/            # VLAのデータ集め・学習・実行(LeRobot、Isaac Lab) → server/vla/README.md
│   ├── dify/           # Dify(LLMのエージェント)の設定。make dify-upで取得して起動する
│   └── object_db/      # 物体の記憶に使うPostgreSQL + pgvector
├── mobile/              # Flutterアプリ「diegoctl」(チャット・カメラ・地図・ジョイスティック・BLEプロビジョニング)
├── scripts/             # ロボットのエージェントの起動スクリプト、makeのTab補完
├── doc/                 # 配線・回路図などハードウェアドキュメント
└── Makefile             # 開発・デプロイの各種操作をまとめたエントリポイント
```

## 開発機での基本操作

```sh
make build          # ROS 2イメージをビルド
make up             # コンテナ群を起動 (diegobot / rosbridge / micro-ros-agent)
make down           # 停止
make login          # diegobotコンテナへ入る
make vendor-import  # edge/workspace/vendor.reposに書かれたサードパーティパッケージを取得(新規clone直後やvendor.repos更新時に実行)
```

アプリに必要なもの(Dify・認識・つかむ動作・移動・ロボットのツールのAPI)を開発機でまとめて起動する:

```sh
make server-up      # Ctrl-Cで止め、そのあとmake server-down
```

モーター動作確認:

```sh
make teleop-twist-keyboard   # キーボードで/cmd_velを送って走行確認
```

`edge/docker/docker-compose.yml`の`micro-ros-agent`サービスは、ホストのUSBシリアルポート(マイコン)を環境変数`HOST_MICRO_ROS_PORT`(見本は`edge/.env.example`)で指定する。`/dev/ttyUSB*`等の番号は抜き差しの順序でLiDARと入れ替わることがあるため、`/dev/serial/by-id/`配下のパスで指定する(`ls -l /dev/serial/by-id/`で確認)。

## マイコンファームウェア

現在はESP32(`edge/esp32/`)で動かしている。`edge/pico/`は同等機能のRaspberry Pi Pico版で、代替ターゲットとして残している。どちらも同じ構成のPlatformIOプロジェクトで、`src/production/main.hpp`が本番用、`src/motor/`・`src/imu/`が動作確認用ファームウェア(`src/main.cpp`の`#include`を切り替えて使う)。各テストの内容は [edge/pico/README.md](edge/pico/README.md) を参照。

```sh
cd edge/esp32
pio run -t upload
```

## ラズパイへのデプロイ

```sh
make pi-rsync   # コード転送(vendor/はvcstool管理の外部パッケージのため転送対象外)
make pi-ssh     # ラズパイへSSH
```

`vendor/`は`pi-rsync`で転送されないため、ラズパイ上でも初回・`vendor.repos`更新時に`make vendor-import`を実行すること。

ラズパイ上での初回セットアップ(Docker導入・BLEプロビジョニングデーモン常駐化など)は [edge/provisioning/README.md](edge/provisioning/README.md) を参照。

コンテナイメージを開発機側でクロスビルドしてラズパイへ転送したい場合(ラズパイ上でのビルドが遅い/メモリ不足になりがちな場合向け):

```sh
make pi-push-image
```

## モバイルアプリ (diegoctl)

`mobile/` にFlutterアプリがある。Difyのエージェントとのチャット画面、rosbridge経由のカメラ・地図・ジョイスティック操縦の画面、BLE経由のWi-Fiプロビジョニング画面を持つ。

```sh
make android-install   # リリースAPKをビルドして接続中の実機へインストール
```
