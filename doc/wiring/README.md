# 配線図

[WireViz](https://github.com/wireviz/WireViz)で書いた、コネクタ・ピン・線の色までの実物の配線。電気的な設計(電源の分け方・保護素子・コンデンサの値)は[回路図(PDF)](../schematic.pdf)、全体の構成とピン割り当ての表は[hardware.md](../hardware.md)にある。

元は同じ名前の`.yml`で、このフォルダで`wireviz power.yml chassis.yml arm.yml`を動かすとSVGを作り直す。

## 電源A・USB

電源A(3S)からラズパイ・USBハブ・モータードライバーへの電源と、ラズパイ・USBハブにつなぐ機器(カメラ2台・LiDAR 2台・ESP32・サーボのドライバー)。

[![電源A・USBの配線図](power.svg)](power.svg)

## 車体

ESP32・モータードライバー(TB6612FNG)・IMU(GY-521)・車輪のモーターとエンコーダー。

[![車体の配線図](chassis.svg)](chassis.svg)

## 電源B・アームと頭部のサーボ

アーム(SO-101)と頭部のパン・チルトのサーボへの電源と信号。

[![電源B・アームと頭部のサーボの配線図](arm.svg)](arm.svg)
