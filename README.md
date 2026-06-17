# kendo_man

ESP32 ベースのオムニホイール・ロボット。PS4 コントローラで操作する。

- **[code/](code/)** … ファームウェア（PlatformIO / Arduino-ESP32）。エントリは [code/kendo_man.cpp](code/kendo_man.cpp)。
- **[pcb/](pcb/)** … 基板設計（KiCad 10、プロジェクト名 `ESP32_MPU6050_DRV8825`）。本体回路図は [pcb/kendo_man.kicad_sch](pcb/kendo_man.kicad_sch)。

---

## ピンアサイン（SSOT / Single Source of Truth）

本表が **ピン割当の唯一の正本** です。ファームウェアと回路図のどちらかを変更する場合は、まず本表を更新し、両者を本表に合わせること。

- 「GPIO」= ESP32 の IO 番号。「ファーム定義」= [code/kendo_man.cpp](code/kendo_man.cpp) の `#define`。
- 「ネット名 / 接続先」= [pcb/kendo_man.kicad_sch](pcb/kendo_man.kicad_sch) の実結線（kicad-cli ネットリストで確認）。
- 「FW使用」= 現行ファームウェアがそのピンを駆動/読み取りしているか。

### ファームウェアが使用しているピン

| GPIO | ファーム定義 | ネット名 | 接続先 | FW使用 |
|------|-------------|---------|--------|:------:|
| IO32 | `DIR_A`  | `Net-(DRV1-DIR)`  | DRV8825 #1 (DRV1) DIR → モーター M1 | ✅ |
| IO25 | `STEP_A` | `Net-(DRV1-STEP)` | DRV8825 #1 (DRV1) STEP → モーター M1 | ✅ |
| IO27 | `DIR_B`  | `Net-(DRV2-DIR)`  | DRV8825 #2 (DRV2) DIR → モーター M2 | ✅ |
| IO33 | `STEP_B` | `Net-(DRV2-STEP)` | DRV8825 #2 (DRV2) STEP → モーター M2 | ✅ |
| IO26 | `DIR_C`  | `Net-(DRV3-DIR)`  | DRV8825 #3 (DRV3) DIR → モーター M3 | ✅ |
| IO14 | `STEP_C` | `Net-(DRV3-STEP)` | DRV8825 #3 (DRV3) STEP → モーター M3 | ✅ |
| IO13 | `EN`     | `EN`   | DRV8825 #1/#2/#3 の ENABLE（3台共通、LOW=有効） | ✅ |
| IO21 | `SDA`    | `SDA`  | I2C SDA → OLED(SSD1306) ＋ MPU6050 ＋ コネクタ J5 | ✅ |
| IO22 | `SCL`    | `SCL`  | I2C SCL → OLED(SSD1306) ＋ MPU6050 ＋ コネクタ J5 | ✅ |

> ステッパ軸とドライバの対応は `A=DRV1=M1` / `B=DRV2=M2` / `C=DRV3=M3`。

### 回路図で定義済みだが現行ファームウェアが未使用のピン

将来機能（サーボ／ライントレーサ／IR 等）用に基板側で配線済み。現行ファームでは未駆動。

| GPIO | ネット名 | 接続先 | 用途（想定） | FW使用 |
|------|---------|--------|------------|:------:|
| IO16 | `PWM1` | 直列抵抗 → `PWM1_S` → コネクタ J6 pin3 | サーボ1 PWM | ❌ |
| IO17 | `PWM2` | 直列抵抗 → `PWM2_S` → コネクタ J7 pin3 | サーボ2 PWM | ❌ |
| IO34 | `LINE_L` | 直列抵抗 → `LINE_L_S` → コネクタ J8 pin4 | ライントレーサ左（ADC, 入力専用ピン） | ❌ |
| IO35 | `LINE_R` | 直列抵抗 → `LINE_R_S` → コネクタ J8 pin3 | ライントレーサ右（ADC, 入力専用ピン） | ❌ |
| IO19 | `RMT` | コネクタ J4 pin1 | RMT 出力（IR/シリアル LED 等） | ❌ |
| IO4  | `BAT_MON` | 分圧抵抗 R4/R6 → VBAT | 電池電圧モニタ（ADC） | ❌ |

### システム / 書き込み系ピン（基板の自動書き込み回路）

ファームのアプリコードでは直接触らないが、基板上の機能に割当済み。

| ピン | ネット名 | 接続先 |
|------|---------|--------|
| TXD0 (IO1) | `TXD` | 直列抵抗 R1 → FT232RL TX（書き込み／シリアルコンソール） |
| RXD0 (IO3) | `RXD` | FT232RL RX（書き込み／シリアルコンソール） |
| IO0        | `IO0` | 自動書き込み回路（Q1/Q2 + DTR/RTS）。BOOT |
| EN(リセット) | `ENABLE` | 自動書き込み回路（Q1/Q2 + DTR/RTS）。チップリセット |

### 未接続（空き）GPIO

`IO2` / `IO5` / `IO12` / `IO15` / `IO18` / `IO23` / `IO36(A0)` / `IO39(A3)` は回路図上で未接続（拡張用）。

---

## I2C デバイス（バス: SDA=IO21, SCL=IO22）

| デバイス | アドレス | 役割 | FW使用 |
|---------|---------|------|:------:|
| OLED SSD1306 | `0x3C` | 表示（[code/kendo_man.cpp](code/kendo_man.cpp) `SSD1306 display(0x3c, 21, 22)`）。`USE_OLED` で有効/無効切替 | ✅ |
| MPU6050 | `0x68` | 6軸IMU。基板に実装されI2Cバスに接続済みだが、現行ファームは未読み取り | ❌ |

> OLED は基板の I2C コネクタ **J5**（GND/3V3/SCL/SDA）経由で接続する。MPU6050(`MPU1`)は基板上で同一バスに直結。プルアップは MPU6050 モジュール側（2.2k）に依存し、基板側追加プルアップは無し。

---

## コネクタ一覧（[pcb/kendo_man.kicad_sch](pcb/kendo_man.kicad_sch)）

| コネクタ | ピン構成 | 接続先 |
|---------|---------|--------|
| **J1** | VBAT / GND / 5V / GND | 電源入力（電池 VBAT と MP1584 出力 5V レール） |
| **J2** | (Pin_1) / GND | 2ピン（電源スイッチ系） |
| **J3** | GND / RTS / 3V3 / RXD / TXD / DTR | 書き込み用（FT232RL モジュール、6ピン） |
| **J4** | RMT(IO19) / GND / 3V3 | RMT 出力 |
| **J5** | GND / 3V3 / SCL / SDA | **I2C**（OLED 表示器、MPU6050 と同一バス） |
| **J6** | GND / 5V / PWM1(IO16) | サーボ1 |
| **J7** | GND / 5V / PWM2(IO17) | サーボ2 |
| **J8** | GND / 3V3 / LINE_R(IO35) / LINE_L(IO34) | ライントレーサ（アナログ2ch） |

> J5/J6/J7/J8 の信号は、ESP32 GPIO 保護のため各々 **直列抵抗**を介してコネクタに出る（回路図上 `_S` 接尾辞ネット）。サーボ電源は VBAT ではなく **MP1584 の 5V**。

---

## 電源レール

| レール | 生成元 | 主な供給先 |
|--------|--------|-----------|
| VBAT (約6.0〜7.4V) | リチウムイオン電池 2直列（J1, SW2 経由） | DRV8825 VMOT、MP1584 入力 |
| 5V | MP1584 降圧モジュール | サーボ（J6/J7） |
| 3V3 | ESP32 ボード LDO | ESP32、MPU6050、OLED、各センサコネクタ |

---

## ビルド / 書き込み

```sh
# code/ で実行（pio は PATH 外: C:\Users\taiishii\.platformio\penv\Scripts\pio.exe）
pio run                 # ビルド
pio run -t upload       # 書き込み（upload_port=COM7 / FTDI 0403:6001）
pio device monitor      # シリアルモニタ
```

- 書き込み時、自動リセットが不安定な場合は BOOT(IO0) を押しながら `Connecting...` を通す。**シリアルモニタを開いたままだと書き込みに失敗する**。
- OLED 未接続で運用するときは `USE_OLED 0`（接続済み I2C を叩いて待ちが入りループが激重化するのを防ぐ）。
