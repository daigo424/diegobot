# Diegobot

[English version here](README.md)

自作の差動二輪AMR（自律移動ロボット）。ROS 2 Jazzy + micro-ROSで足回りを制御し、スマホから遠隔操縦できる。

最終的にはTurtleBot3 Waffleのような自律移動ロボットの自作を目指す。

ハードウェア詳細は [doc/README.md](doc/README.md)、電源の回路図は [KiCadのPDF](doc/schematic.pdf)、配線図は [WireViz](doc/wiring/) を参照。

## 構成

```text
diegobot/
├── edge/
│   ├── docker/         # ROS 2 Jazzyイメージ・rosbridge・micro-ROS Agentのcompose定義
│   ├── workspace/      # ROS 2ワークスペース(colcon)
│   ├── esp32/          # ESP32ファームウェア(PlatformIO)。本番/動作確認テスト一式(現在使用中)
│   ├── pico/           # Picoファームウェア(PlatformIO)。本番/動作確認テスト一式 → edge/pico/README.md
│   └── provisioning/   # ラズパイの初期セットアップ自動化 + BLE Wi-Fiプロビジョニングデーモン → edge/provisioning/README.md
├── server/vla/          # VLAのデータ集め・学習・実行(LeRobot、Isaac Lab) → server/vla/README.md
├── mobile/              # Flutterアプリ「diegoctl」(BLEプロビジョニング + ジョイスティック操縦)
├── doc/                 # 配線などハードウェアドキュメント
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

`mobile/` にFlutterアプリがある。BLE経由のWi-Fiプロビジョニング画面と、rosbridge経由で`/cmd_vel`を送るジョイスティック操縦画面を持つ。

```sh
make android-install   # リリースAPKをビルドして接続中の実機へインストール
```
