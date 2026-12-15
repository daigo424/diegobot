# diegobot 配線設計

自作AMR「diegobot」の電源・信号配線まとめ。実装は `edge/esp32/src/pins.hpp` のピン定義に準拠。

## 1. システム全体構成

電気的な設計(電源A・Bの分け方、保護素子・コンデンサの値とその理由、TB6612まわり)は[KiCadの回路図(PDF)](schematic.pdf)に描いている。元は`diegobot/diegobot.kicad_sch`。コネクタ・線の色など実物の配線は下のWireVizの図が担当する。

ピンごとの配線図は[WireViz](https://github.com/wireviz/WireViz)で書いている(3枚まとめて見るなら[wiring/README.md](wiring/README.md))。元は`wiring/*.yml`で、`wireviz wiring/power.yml wiring/chassis.yml wiring/arm.yml`でSVGを作り直す。

- [電源A・USB](wiring/power.svg)
- [車体(ESP32・TB6612・IMU・モーター)](wiring/chassis.svg)
- [電源B・手首のアームと頭部のサーボ](wiring/arm.svg)

```mermaid
graph LR
    subgraph power[電源系統]
        BATT["電源A: 18650 ×3 直列(3S)<br/>+ 3S 40A BMS"]
        FUSE["ヒューズ 10A"]
        SW["電源スイッチ"]
        DCPI["DC/DC-A 5.3V<br/>(ラズパイ用)"]
        DCHUB["DC/DC-B 5V<br/>(USBハブ用)"]
        BATTB["電源B: 18650 ×3 ホルダー(3S)<br/>+ 3S 40A BMS"]
    end

    subgraph compute[制御]
        PI["Raspberry Pi 4 Model B 2GB"]
        ESP["ESP32<br/>(ESP32-DevKit / DOIT V1)"]
        TB["TB6612FNG<br/>デュアルHブリッジ"]
        IMU["GY-521<br/>(MPU6050)"]
        HUB["USBハブ SC1636<br/>(セルフパワー)"]
    end

    subgraph arm[アーム・頭部]
        SDRV["シリアルバスサーボドライバー<br/>(Waveshare)"]
        ARM["手首のアーム STS3215 ×6<br/>(ID 1〜6)"]
        HEAD["頭部のアーム STS3215 ×2<br/>(ID 11・12)"]
    end

    subgraph actuators[足回り]
        ML["左モーター<br/>JGB37-520 DC12V<br/>(エンコーダ付き)"]
        MR["右モーター<br/>JGB37-520 DC12V<br/>(エンコーダ付き)"]
    end

    BATT --> FUSE --> SW
    SW --> DCPI
    SW --> DCHUB
    SW -- VM --> TB
    DCPI -- USB-C 5V --> PI
    DCHUB -- 5V --> HUB
    PI -- USBケーブル --> HUB
    HUB -- USB --> SDRV
    BATTB --> FUSEB["ヒューズ 5A"] --> SWB["電源スイッチ"] --> SCHOTTKY["ショットキー<br/>45V 10A"] --> SDRV
    SDRV -- ポート1つ --> ARM
    SDRV -- もう1つのポート --> HEAD
    PI -- USBケーブル<br/>micro-ROS serial --> ESP
    ESP -- AIN1/AIN2/PWMA --> TB
    ESP -- BIN1/BIN2/PWMB --> TB
    ESP -- "3V3 (VCC/STBY)" --> TB
    ESP -- "I2C (SDA/SCL)" --> IMU
    ML -- "エンコーダ A/B" --> ESP
    MR -- "エンコーダ A/B" --> ESP
    TB -- AO1/AO2 --> ML
    TB -- BO1/BO2 --> MR
```

## 2. 電源系統

| 系統 | 電源 | 供給先 | 電圧 | 備考 |
|---|---|---|---|---|
| ラズパイ系 | 電源A → DC/DC-A | Raspberry Pi 4B の USB-C | 5.3V | ESP32にはラズパイのUSBから給電 |
| USBハブ系 | 電源A → DC/DC-B | USBハブ（Raspberry Pi USB 3 Hub SC1636、セルフパワー、USB-Cで給電、USB 3 Type-A×4。ラズパイのUSB 2.0ポートにつないでいる） | 5V | ラズパイ用とは別のDC/DC |
| モーター系 | 電源A | TB6612FNG の VM | 公称11.1V / 満充電12.6V | 降圧せずに供給。TB6612FNGのVM許容範囲(2.7〜13.5V)内 |
| サーボ系 | 電源B | シリアルバスサーボドライバー（Waveshare） | 公称11.1V / 満充電12.6V | 手首のアームと頭部のアームのサーボ(STS3215 12V版)だけに使う |
| ロジック系 | ESP32 の 3V3 | TB6612FNG の VCC・STBY、GY-521、エンコーダ | 3.3V | STBYはGPIO制御せずVCCへ直結、常時イネーブル |

電源は2つあり、どちらも18650×3(3S)に3S 40AのBMS(0V・4.2V・8.4V・12.6Vの端子でセルごとの電圧を見る)を付けたもの。セルは保護回路の無いKEEPPOWER IMR 18650 NH1835(3500mAh)で、モーターやサーボの瞬間的な大電流でセルの保護回路が電流を絞らないよう、保護はBMSにまとめている。電源Aはヒューズ・電源スイッチを通った後に上の3系統（ラズパイ・USBハブ・モーター）へ分岐し、スイッチを切ると3系統とも切れる。電源Bもヒューズ(5A)・電源スイッチを通り、サーボ専用。電源Bにはスイッチの後に直列のショットキーダイオード(45V 10A)を入れ、満充電の12.6Vを0.4〜0.5Vほど下げてサーボの公称12Vに近づけている(逆接続とサーボからの逆流の保護も兼ねる)。その先にTVS(P4KE15A)と25V 220µFを入れている。

DC/DC-AはOKL-T/6-W12N-C(出力可変、最大6A)を5.3Vに合わせて使い、ラズパイへはUSB-Cのオス端子付きのネジ端子アダプタで給電している。DC/DC-A・Bの入力には、それぞれTVS(P4KE15A)と25V 220µFを入れている。P4KE15Aは満充電の12.6Vでは電流を流さず(スタンドオフ電圧12.8V)、モーターのサージだけを逃がす。出力にはDC/DCが壊れて入力の電圧がそのまま出た時に5V側を守るTVS(P4KE6.8A)と、負荷の急な変化に備えたコンデンサを入れている(ラズパイ側は10V 220µF、ハブ側はLiDARのモーターの始動に備えて16V 470µF)。

## 3. Raspberry Pi 4B ⟷ ESP32

- 接続: USBケーブル1本（ESP32のUSB-Cポート ⟷ ラズパイのUSB-Aポート）
- 通信: micro-ROS（ESP32ボード上のUSB-UARTブリッジ経由のシリアル、460800baud。ファームの`MICRO_ROS_BAUD`と`micro-ros-agent`の`-b`を揃える）
- Linux側デバイスパス: `/dev/ttyUSB*`。LiDARも同じ `/dev/ttyUSB*` 系で列挙されるため、抜き差しの順序で番号が入れ替わる。環境変数(見本は`edge/.env.example`)の `HOST_MICRO_ROS_PORT` には番号が変わらない `/dev/serial/by-id/` 配下のパスを指定する(LiDARは本体のシリアル番号 `LIDAR_FRONT_RIGHT_SERIAL` / `LIDAR_REAR_LEFT_SERIAL` で指定する)
- ESP32への給電: このUSBケーブル経由のバスパワー（別電源不要）
- 将来、USBを使わずラズパイのGPIO UARTと直結する場合に備え、**GPIO1(TXD0)・GPIO3(RXD0)は他の用途に割り当てず空けてある**

## 4. Raspberry Pi 4B ⟷ カメラ

- カメラ: Yahboom Nuwa-HP60C（RGB-D、USB `3482:6723`）。アームのグリッパーにマウントで取り付ける
- 接続: USBケーブルでUSBハブへ接続（給電もUSBから）
- 頭部カメラ（Orbbec Gemini 335L）はラズパイのUSB 3.0ポートに直結。ラズパイのUSBは、USB 3.0にOSのフラッシュメモリとGemini、USB 2.0にUSBハブとESP32

## 5. ESP32 ピン割当

`edge/esp32/src/pins.hpp` のピン定義準拠。

### TB6612FNG（モーター）

| 役割 | ESP32 GPIO | TB6612FNG |
|---|---|---|
| 左モーター PWM | GPIO13 | PWMA |
| 左モーター 制御1 | GPIO14 | AIN1 |
| 左モーター 制御2 | GPIO12 | AIN2 |
| 右モーター PWM | GPIO25 | PWMB |
| 右モーター 制御1 | GPIO27 | BIN1 |
| 右モーター 制御2 | GPIO26 | BIN2 |
| ロジック電源 | 3V3 | VCC・STBY |
| GND | GND | GND |

PWMはLEDC（左=チャンネル0、右=チャンネル1）、20kHz・8bit(0-255)。

### エンコーダ

| 役割 | ESP32 GPIO |
|---|---|
| 左エンコーダ A相 | GPIO18 |
| 左エンコーダ B相 | GPIO19 |
| 右エンコーダ A相 | GPIO16 |
| 右エンコーダ B相 | GPIO17 |

4ピンとも内部プルアップ有効・エッジ両方(CHANGE)割り込みで4逓倍デコードし、`/odom`・`/joint_states` の元データにする。

### IMU（GY-521 / MPU6050）

| 役割 | ESP32 GPIO |
|---|---|
| I2C SDA | GPIO21 |
| I2C SCL | GPIO22 |
| VCC | 3V3 |

I2Cアドレスは 0x68（AD0=LOW）。

### 使用しない（予約）GPIO

| GPIO | 理由 |
|---|---|
| GPIO1 (TXD0) / GPIO3 (RXD0) | 将来のラズパイとのUART直結用に空けておく |
| GPIO6〜11 | 内蔵フラッシュに接続されており使用不可 |
| GPIO34〜39 | 入力専用（出力・PWM不可） |

## 6. モーター仕様

左右輪とも **JGB37-520 DC12V** ギアードモーター。TB6612FNGのVMは18650×3(3S)由来の公称11.1V/満充電12.6Vのため、モーター定格12Vに対しほぼ整合（フル充電直後は定格をわずかに超えるが実用上問題になりにくい範囲）。

## 7. TB6612FNG ピン配線まとめ

| ピン | 接続先 |
|---|---|
| VM | 18650×3 電池パック（+）（ヒューズ・電源スイッチ経由） |
| VCC | ESP32 3V3 |
| GND | ESP32 GND ・ 電池パック（−）共通 |
| STBY | VCC に直結（常時イネーブル、GPIO制御なし） |
| AIN1 / AIN2 / PWMA | ESP32 GPIO14 / GPIO12 / GPIO13 |
| BIN1 / BIN2 / PWMB | ESP32 GPIO27 / GPIO26 / GPIO25 |
| AO1 / AO2 | 左モーター |
| BO1 / BO2 | 右モーター |

VMとGNDの間には、モーターの急な電流の変化を補う330µF 25Vの電解コンデンサを入れている。AO1–AO2間とBO1–BO2間に、モーターのノイズ対策として0.1µF 50Vのセラミックコンデンサを入れている。

## 8. 既知の制約・注意点

- STBYをVCCへ直結しているため、ESP32側からドライバを無効化する手段が無い。`production/main.hpp` の `AGENT_DISCONNECTED` 時のモーター停止は、STBY遮断ではなくAIN/BIN/PWMを全てLOWにする（ショートブレーキ）方式で実現している。
- TB6612のVMには電源スイッチを入れた時点で通電するが、ロジック電源(VCC)はESP32の3V3から取っている。ESP32のUSBケーブルを抜いたまま電源を入れると、TB6612はロジック電源が無い状態でVMだけ通電する点に注意。
- USBシリアルのデバイスパス(`/dev/ttyUSB*`)は固定されないため、Docker起動前に実機の番号を確認すること。
- GPIO12はESP32のブートストラップピン（フラッシュ電圧選択）。起動時にHIGHに引かれるとブートに失敗することがあるため、AIN2にはプルアップ等を追加しないこと。
