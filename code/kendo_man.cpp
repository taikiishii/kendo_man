// ============================================================================
//  ESP32 オムニホイール ロボット : PS4コントローラ操作対応版
// ----------------------------------------------------------------------------
//  ・右スティック  : 機体基準で前後左右に並進移動
//  ・左スティックX : 旋回を加算（右に倒す=時計回り）
//                    各ホイールは「右スティック由来の並進」＋「左スティック由来の旋回」
//                    の合算値で回る（フィールド指向の補正はしない素直な機体基準操作）
//  ・OPTIONS ボタン: デモモード開始
//  ・CROSS   ボタン: デモモード中断（手動に復帰）
//
//  必要ライブラリ（Arduino IDE のライブラリマネージャ / ZIP導入）:
//    - PS4Controller  : https://github.com/aed3/PS4-esp32
//    - ESP8266 and ESP32 OLED driver for SSD1306 (ThingPulse)
//
//  接続: PS4.begin() にはこのESP32のBluetooth MACを指定する。
//        コントローラ側にも同じMACをペアリング先として書き込んでおくこと
//        （SixaxisPairTool 等）。詳細は PS4-ESP32-Controller の運用メモ参照。
// ============================================================================

// PlatformIO で .cpp としてビルドするため Arduino フレームワークを明示インクルードする
// （Arduino IDE の .ino は自動で挿入されるが、.cpp では明示が必要）。
#include <Arduino.h>
#include <Wire.h>
#include "SSD1306.h"
#include <PS4Controller.h>   // aed3/PS4-esp32
#include <math.h>

#define DIR_A   32
#define STEP_A  25
#define DIR_B   27
#define STEP_B  33
#define DIR_C   26
#define STEP_C  14
#define EN      13
#define SDA     21
#define SCL     22

#define LIMIT 250          // ステッピングモータの最大スピード（motor値の上限）脱調限界は約250
#define STEPS 120          // 1回転のSTEPS
#define MICRO_STEP 1       // ステッピングモータのマイクロステップの逆数 (1/4 -> 4)

// --- パルス生成: LEDC(ハードウェアPWM)で各STEPピンに方形波を出力 ---
//  割込みを一切使わずハードウェアだけでパルス列を生成するためBluetoothを邪魔しない。
//  motor値 → ステップ周波数[Hz] の換算は従来のタイマ実装と同一に保つ:
//    f_step = 1.25 * MICRO_STEP * |motor値| [step/s]
//   （旧実装 count += M*MICRO_STEP*STEPS/96 を10kHzで積分し5000で1トグル=半周期、と等価）
#define STEP_HZ_PER_UNIT  (1.25f * MICRO_STEP)  // motor値1あたりのステップ周波数[Hz]
#define LEDC_RES_BITS     10                    // LEDC分解能(10bit。デューティ50%で方形波)
// 各STEPピンを独立周波数で鳴らすため、別タイマになる偶数chに割り当てる
#define CH_A 0             // STEP_A → LEDC ch0 (timer0)
#define CH_B 2             // STEP_B → LEDC ch2 (timer1)
#define CH_C 4             // STEP_C → LEDC ch4 (timer2)
// 走行中の周波数変更の最小間隔[ms]。ledcWriteTone はタイマをリセットするため、
// 毎ループ呼ぶと低速側のパルスが完成せずステップが欠落する。間隔を空けて各設定を
// 数パルス分持続させる（50Hz更新でも旋回補正には十分滑らか）。停止/発進/反転は即時。
#define LEDC_MIN_UPDATE_MS 20

// 自動走行（デモ）のスピードと各動作の継続時間
#define MOVE_SPEED 250     // 並進スピード（0〜LIMIT）
#define TURN_SPEED 200     // 回転スピード（0〜LIMIT）
#define MOVE_MS    2000    // 各動作の継続時間 ms
#define PAUSE_MS   500     // 動作間の停止時間 ms

// ===== PS4 / 手動操作パラメータ =====
#define PS4_HOST_MAC      "34:AB:95:5A:9B:AA"  // このESP32のBT MAC（受信側）
#define STICK_MAX         127.0f               // スティック値の正規化基準
#define STICK_DEADZONE    12                   // 中央付近の不感帯
#define MANUAL_MOVE_SPEED 250                  // 手動時の最大並進スピード（0〜LIMIT）
#define MANUAL_TURN_SPEED 200                  // 手動時の最大旋回スピード（0〜LIMIT）

// 切り分け診断用: 0にするとOLED(I2C)処理を全て無効化する（重さの原因切り分け）
#define USE_OLED 0

SSD1306  display(0x3c, 21, 22);

// 各車輪の現在のステップ周波数[Hz]と最後にLEDCを設定した時刻[ms]
//  （走行中の頻繁な周波数変更でタイマがリセットされパルスが途切れるのを防ぐ）
int32_t  wheelFreq[3]    = { -1, -1, -1 };
uint32_t wheelWriteMs[3] = {  0,  0,  0 };

// ===== 動作モードと状態 =====
enum Mode { MODE_MANUAL, MODE_DEMO, MODE_STALL_TEST };
Mode mode = MODE_MANUAL;

bool  wasConnected = false;     // 前回ループ時のPS4接続状態
bool  prevOptions  = false;     // OPTIONSボタンの立ち上がり検出用
bool  prevL1       = false;     // L1ボタンの立ち上がり検出用
bool  g_abortDemo  = false;     // デモ中断要求フラグ

// 1つの車輪のDIR/STEPを更新する。
//  value: モータ速度指令（符号=回転方向, 大きさ=速度）。
//  ステップ周波数が変化したときだけLEDCを再設定する（無駄な再設定とグリッチを防ぐ）。
void setWheel(int idx, uint8_t ch, uint8_t pin, uint8_t dirPin, int16_t value) {
  digitalWrite(dirPin, (value < 0));
  int32_t freq = (int32_t)(STEP_HZ_PER_UNIT * abs(value) + 0.5f);  // 目標ステップ周波数[Hz]
  if (freq == wheelFreq[idx]) return;       // 変化なしなら触らない
  // 走行中(旧・新ともnonzero)の微小な周波数変更は最小間隔まで待つ。
  // → ledcWriteToneによるタイマリセットを間引き、パルス列を途切れさせない。
  //   停止(→0)・発進(0→)・方向反転(0をまたぐ)は即時反映される。
  uint32_t now = millis();
  if (freq > 0 && wheelFreq[idx] > 0 && (now - wheelWriteMs[idx]) < LEDC_MIN_UPDATE_MS)
    return;
  wheelFreq[idx]    = freq;
  wheelWriteMs[idx] = now;
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  if (freq <= 0) ledcWrite(pin, 0);         // 停止（デューティ0=STEPはLOW固定）
  else           ledcWriteTone(pin, freq);  // freq[Hz]の50%方形波を出力
#else
  if (freq <= 0) ledcWrite(ch, 0);
  else           ledcWriteTone(ch, freq);
#endif
}

// オムニホイールの速度指令（ロボット座標系）
//  vx: 右方向スピード（正で右、負で左）
//  vy: 前方向スピード（正で前進、負で後退）
//  vw: 旋回スピード（正で反時計回り）
// 車輪配置: A=前左(60°), B=前右(300°), C=後ろ(180°)
void setVelocity(float vx, float vy, float vw) {
  // --- 正面の付け替え: 「いまの左方向」を新しい正面とする ---
  //  指令フレームを反時計回りに90°回転。前進指令(vy>0)は旧・左方向へ、
  //  右指令(vx>0)は旧・前方向への動きになる。旋回(vw)はフレーム非依存で不変。
  float nvx = vx, nvy = vy;   // 新フレームの指令（vx=新右, vy=新前）
  vx = -nvy;                  // 旧フレームの右 ← -(新・前)
  vy =  nvx;                  // 旧フレームの前 ←  (新・右)

  int16_t a = -0.866 * vx + 0.5 * vy + vw;
  int16_t b = +0.866 * vx + 0.5 * vy + vw;
  int16_t c =                  - vy + vw;

  a = constrain(a, -LIMIT * MICRO_STEP, LIMIT * MICRO_STEP);
  b = constrain(b, -LIMIT * MICRO_STEP, LIMIT * MICRO_STEP);
  c = constrain(c, -LIMIT * MICRO_STEP, LIMIT * MICRO_STEP);

  // 全輪停止ならドライバを無効化(EN=HIGH)して発熱・消費電力・振動を抑える。
  // いずれかが動くならパルスを出す前に有効化(EN=LOW)する。
  //  ※無効化中は保持トルクが失われ、停止時に手で車輪を回せる状態になる。
  bool active = (a != 0 || b != 0 || c != 0);
  digitalWrite(EN, active ? LOW : HIGH);

  setWheel(0, CH_A, STEP_A, DIR_A, a);
  setWheel(1, CH_B, STEP_B, DIR_B, b);
  setWheel(2, CH_C, STEP_C, DIR_C, c);
}

void showStatus(const char* label) {
#if USE_OLED
  display.clear();
  display.drawStringMaxWidth(0, 0, 128, label);
  display.display();
#endif
  Serial.println(label);
}

// ----------------------------------------------------------------------------
//  デモ用ヘルパ：待機しつつ中断要求を監視する
//   ・CROSS押下、またはPS4切断で中断要求(g_abortDemo)を立て true を返す
//   ・既に中断要求が立っていれば即 true（後続のデモ処理を素早く抜けるため）
// ----------------------------------------------------------------------------
bool demoSleep(uint32_t ms) {
  if (g_abortDemo) return true;
  const uint32_t step = 10;
  uint32_t e = 0;
  while (e < ms) {
    uint32_t d = (ms - e < step) ? (ms - e) : step;
    delay(d);
    e += d;
    if (!PS4.isConnected() || PS4.Cross()) {
      g_abortDemo = true;
      return true;
    }
  }
  return false;
}

// 一定速度で指定時間だけ動かす
void move(float vx, float vy, float vw, uint32_t ms) {
  setVelocity(vx, vy, vw);
  demoSleep(ms);
}

// 速度を 0 → target → 0 に台形プロファイルで変化させて滑らかに動かす
void moveSmooth(float vx, float vy, float vw, uint32_t ms) {
  const uint32_t step = 20;            // 20ms刻みで速度更新
  const uint32_t ramp = min<uint32_t>(400, ms / 3);
  uint32_t elapsed = 0;
  while (elapsed < ms) {
    float k;
    if (elapsed < ramp)            k = (float)elapsed / ramp;
    else if (elapsed > ms - ramp)  k = (float)(ms - elapsed) / ramp;
    else                           k = 1.0;
    setVelocity(vx * k, vy * k, vw * k);
    if (demoSleep(step)) break;        // 中断要求なら抜ける
    elapsed += step;
  }
  setVelocity(0, 0, 0);
}

// 並進方向ベクトルを連続的に回して円を描く（向きは固定のまま円軌道を平行移動で描く）
//   speed: 並進スピード, periodMs: 1周にかける時間, laps: 周回数, ccw: 反時計回りで進むか
void translateCircle(float speed, uint32_t periodMs, float laps, bool ccw) {
  const uint32_t step = 20;
  uint32_t totalMs = (uint32_t)(periodMs * laps);
  uint32_t elapsed = 0;
  while (elapsed < totalMs) {
    float phase = 2.0 * PI * elapsed / periodMs;
    if (!ccw) phase = -phase;
    float vx = speed * sin(phase);
    float vy = speed * cos(phase);
    setVelocity(vx, vy, 0);
    if (demoSleep(step)) break;        // 中断要求なら抜ける
    elapsed += step;
  }
  setVelocity(0, 0, 0);
}

// 回転と前進を同時に行ってカーブを描く
void arc(float vy, float vw, uint32_t ms) {
  setVelocity(0, vy, vw);
  demoSleep(ms);
  setVelocity(0, 0, 0);
}

// 横並進と回転を同時に行ってその場で円弧サイドステップ
void spinAndStrafe(float vx, float vw, uint32_t ms) {
  setVelocity(vx, 0, vw);
  demoSleep(ms);
  setVelocity(0, 0, 0);
}

// ----------------------------------------------------------------------------
//  デモ走行（旧 loop() の自動走行シーケンス）。CROSSで中断可能。
// ----------------------------------------------------------------------------
void runDemo() {
  const float V = MOVE_SPEED;
  const float W = TURN_SPEED;
  const float D = V * 0.707;  // 斜め成分（ベクトル長を合わせる）

  // ---- 1) 基本：前後左右 ----
  showStatus("DEMO 1: FORWARD");
  moveSmooth(0,  V, 0, 2400);
  demoSleep(PAUSE_MS);

  showStatus("DEMO 1: BACKWARD");
  moveSmooth(0, -V, 0, 2400);
  demoSleep(PAUSE_MS);

  showStatus("DEMO 1: RIGHT");
  moveSmooth( V, 0, 0, 2400);
  demoSleep(PAUSE_MS);

  showStatus("DEMO 1: LEFT");
  moveSmooth(-V, 0, 0, 2400);
  demoSleep(PAUSE_MS);
  if (g_abortDemo) return;

  // ---- 2) 斜め4方向（オムニホイールならではの全方位移動）----
  showStatus("DEMO 2: DIAGONAL");
  moveSmooth( D,  D, 0, 1800);  // 右前
  moveSmooth(-D, -D, 0, 1800);  // 左後
  moveSmooth(-D,  D, 0, 1800);  // 左前
  moveSmooth( D, -D, 0, 1800);  // 右後
  demoSleep(PAUSE_MS);
  if (g_abortDemo) return;

  // ---- 3) 平行四角形（向きを変えずに四角を描く）----
  showStatus("DEMO 3: SQUARE");
  move(0,  V, 0, 1600);  // 前
  move( V, 0, 0, 1600);  // 右
  move(0, -V, 0, 1600);  // 後
  move(-V, 0, 0, 1600);  // 左
  setVelocity(0, 0, 0);
  demoSleep(PAUSE_MS);
  if (g_abortDemo) return;

  // ---- 4) その場回転（左右）----
  showStatus("DEMO 4: SPIN CCW");
  moveSmooth(0, 0,  W, 3000);
  demoSleep(300);
  showStatus("DEMO 4: SPIN CW");
  moveSmooth(0, 0, -W, 3000);
  demoSleep(PAUSE_MS);
  if (g_abortDemo) return;

  // ---- 5) 並進円運動（向きを保ったまま円を描く）----
  showStatus("DEMO 5: CIRCLE CCW");
  translateCircle(V * 0.8, 3000, 2.0, true);
  demoSleep(PAUSE_MS);

  showStatus("DEMO 5: CIRCLE CW");
  translateCircle(V * 0.8, 3000, 2.0, false);
  demoSleep(PAUSE_MS);
  if (g_abortDemo) return;

  // ---- 6) 前進＋旋回（カーブ）----
  showStatus("DEMO 6: ARC LEFT");
  arc( V * 0.7,  W * 0.6, 3600);
  demoSleep(300);
  showStatus("DEMO 6: ARC RIGHT");
  arc( V * 0.7, -W * 0.6, 3600);
  demoSleep(PAUSE_MS);
  if (g_abortDemo) return;

  // ---- 7) 横移動しながらスピン（オムニ最大の見せ場）----
  showStatus("DEMO 7: STRAFE+SPIN");
  spinAndStrafe( V * 0.7,  W * 0.6, 3600);
  spinAndStrafe(-V * 0.7,  W * 0.6, 3600);
  demoSleep(PAUSE_MS);
  if (g_abortDemo) return;

  // ---- 8) ジグザグ（左右に揺れながら前進）----
  showStatus("DEMO 8: ZIGZAG");
  for (int i = 0; i < 4; i++) {
    moveSmooth( V * 0.7, V * 0.7, 0, 1200);
    moveSmooth(-V * 0.7, V * 0.7, 0, 1200);
    if (g_abortDemo) return;
  }
  demoSleep(PAUSE_MS);
  if (g_abortDemo) return;

  // ---- 9) フィナーレ：高速スピン ----
  showStatus("DEMO 9: FINALE");
  moveSmooth(0, 0,  W, 4000);
  demoSleep(200);
  moveSmooth(0, 0, -W, 4000);
  demoSleep(PAUSE_MS);

  showStatus("DEMO END");
  demoSleep(1000);
}

// ----------------------------------------------------------------------------
//  脱調テスト: 回転速度を段階的に上げていき、各段階でのPPS値を表示して脱調限界を調べる
//  L1ボタンで開始、各段階で停止→回転を繰り返し、CROSSで中止可能
// ----------------------------------------------------------------------------
void runStallTest() {
  const int SPEED_INCREMENT = 10;     // 毎段階でのスピード増加量
  const int MAX_TEST_SPEED = 500;     // テストの最大スピード（限界を探るため LIMIT より上）
  const int ROTATE_MS = 1000;         // 各段階での回転時間
  const int STOP_MS = 500;            // 回転と停止の間隔
  const int REPEAT_COUNT = 3;         // 各段階での停止→回転の繰り返し回数

  Serial.println("\n===== STALL TEST START =====");
  Serial.println("All 3 wheels (A, B, C) rotating simultaneously with stop-rotate pattern...");
  Serial.println("Press CROSS to abort. Format: [SPEED] Motor value | Wheel Freq[Hz] | PPS[pps]");
  Serial.println();

  for (int speed = SPEED_INCREMENT; speed <= MAX_TEST_SPEED; speed += SPEED_INCREMENT) {
    // 周波数を計算
    float freq = STEP_HZ_PER_UNIT * speed;
    float pps = freq * STEPS / MICRO_STEP;  // PPS = 周波数[Hz] × STEPs/revolution

    Serial.printf("[SPEED %d] Motor value: %d | Wheel Freq: %.1f Hz | PPS: %.1f pps\n",
                  speed, speed, freq, pps);

    // 同じスピードで「停止→回転」を REPEAT_COUNT 回繰り返す
    for (int rep = 0; rep < REPEAT_COUNT; rep++) {
      // 停止
      setVelocity(0, 0, 0);
      delay(STOP_MS);

      // 回転（3輪全部が同じスピードで同方向に回転）
      setVelocity(0, 0, speed);
      delay(ROTATE_MS);

      // ボタン入力監視
      if (PS4.Cross()) {
        Serial.println(">>> STALL TEST ABORTED <<<");
        setVelocity(0, 0, 0);
        return;
      }

      if (!PS4.isConnected()) {
        Serial.println(">>> PS4 Disconnected, STALL TEST ENDED <<<");
        setVelocity(0, 0, 0);
        return;
      }
    }

    Serial.println();  // 各段階の区切り
  }

  // 全テスト完了
  Serial.println("===== STALL TEST COMPLETE =====");
  Serial.println("Motor behavior observed above. Check if motor lost sync at higher speeds.");
  setVelocity(0, 0, 0);
}



// 不感帯処理：中央付近のノイズを0にする
float applyDeadzone(int v) {
  if (v > -STICK_DEADZONE && v < STICK_DEADZONE) return 0.0f;
  return (float)v;
}

void loopManual() {
  // スティック読み取り（約 -127..127、X:右が正 / Y:上が正）
  float rx = applyDeadzone(PS4.RStickX());   // 右スティック左右
  float ry = applyDeadzone(PS4.RStickY());   // 右スティック上下
  float lx = applyDeadzone(PS4.LStickX());   // 左スティック左右

  // 機体基準の速度指令へ正規化（フィールド変換なし。並進と旋回を素直に合算する）
  float vx = rx / STICK_MAX * MANUAL_MOVE_SPEED;   // 機体右方向（右スティック左右）
  float vy = ry / STICK_MAX * MANUAL_MOVE_SPEED;   // 機体前方向（右スティック上下）
  float vw = -lx / STICK_MAX * MANUAL_TURN_SPEED;  // 旋回（右に倒す=時計回り=vw負）

  // 各ホイールは setVelocity 内で (並進成分 + 旋回成分) の合算値で回る
  setVelocity(vx, vy, vw);
}

// 手動モードのOLED表示（呼び出し側で間引く）
void showManual() {
#if USE_OLED
  char buf[24];

  display.clear();
  display.drawString(0, 0, "MODE: MANUAL");
  snprintf(buf, sizeof(buf), "R(%d,%d)", PS4.RStickX(), PS4.RStickY());
  display.drawString(0, 16, buf);
  snprintf(buf, sizeof(buf), "turn Lx%d", PS4.LStickX());
  display.drawString(0, 30, buf);
  display.drawString(0, 46, "OPTIONS: DEMO");
  display.display();
#endif
}

// ----------------------------------------------------------------------------
//  デバッグ: PS4から受信した入力（押されたボタン/動いたスティック）をシリアル表示
//   ・約120ms間隔に間引き、何か操作されている時だけ1行出力する
//   ・[PS4] CROSS L1 LS(-90,12) RS(0,-110) ... のように出る
// ----------------------------------------------------------------------------
void printPs4Debug() {
  static uint32_t lastDbg = 0;
  if (millis() - lastDbg < 120) return;   // 出力間隔を間引く

  String s = "";

  // --- デジタルボタン ---
  if (PS4.Cross())    s += "CROSS ";
  if (PS4.Circle())   s += "CIRCLE ";
  if (PS4.Square())   s += "SQUARE ";
  if (PS4.Triangle()) s += "TRIANGLE ";
  if (PS4.Up())       s += "UP ";
  if (PS4.Down())     s += "DOWN ";
  if (PS4.Left())     s += "LEFT ";
  if (PS4.Right())    s += "RIGHT ";
  if (PS4.L1())       s += "L1 ";
  if (PS4.R1())       s += "R1 ";
  if (PS4.L3())       s += "L3 ";
  if (PS4.R3())       s += "R3 ";
  if (PS4.Share())    s += "SHARE ";
  if (PS4.Options())  s += "OPTIONS ";
  if (PS4.PSButton()) s += "PS ";
  if (PS4.Touchpad()) s += "TOUCHPAD ";

  // --- アナログトリガ（押下時のみ値付き）---
  if (PS4.L2()) { s += "L2="; s += PS4.L2Value(); s += " "; }
  if (PS4.R2()) { s += "R2="; s += PS4.R2Value(); s += " "; }

  // --- アナログスティック（不感帯を超えたら値を表示）---
  int lx = PS4.LStickX(), ly = PS4.LStickY();
  int rx = PS4.RStickX(), ry = PS4.RStickY();
  if (abs(lx) > STICK_DEADZONE || abs(ly) > STICK_DEADZONE) {
    s += "LS("; s += lx; s += ","; s += ly; s += ") ";
  }
  if (abs(rx) > STICK_DEADZONE || abs(ry) > STICK_DEADZONE) {
    s += "RS("; s += rx; s += ","; s += ry; s += ") ";
  }

  // 何か操作されている時だけ出力（無操作時はログを汚さない）
  if (s.length() > 0) {
    lastDbg = millis();
    Serial.print("[PS4] ");
    Serial.println(s);
  }
}

void setup() {
  Serial.begin(115200);
  Serial.println("*******************RESTARTED********************");
  Serial.println("*********** omniwheel + PS4 control ***********");

#if USE_OLED
  display.init();
  display.setFont(ArialMT_Plain_10);
#endif

  // モータードライバ制御用ピンの初期化（DIR/ENは通常GPIO、STEPはLEDCが管理）
  pinMode(DIR_A, OUTPUT);
  pinMode(DIR_B, OUTPUT);
  pinMode(DIR_C, OUTPUT);
  pinMode(EN, OUTPUT);
  digitalWrite(EN, HIGH); // モータードライバを無効化（起動完了まで）

  // パルス生成: 各STEPピンをLEDC(ハードウェアPWM)に割り当てる
  // ESP32 Arduino Core 3.x と 2.x でLEDC APIが異なるため両対応にする
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcAttach(STEP_A, 1000, LEDC_RES_BITS);   // (pin, 初期freq, 分解能bit)
  ledcAttach(STEP_B, 1000, LEDC_RES_BITS);
  ledcAttach(STEP_C, 1000, LEDC_RES_BITS);
  ledcWrite(STEP_A, 0); ledcWrite(STEP_B, 0); ledcWrite(STEP_C, 0); // 出力停止
#else
  ledcSetup(CH_A, 1000, LEDC_RES_BITS); ledcAttachPin(STEP_A, CH_A);
  ledcSetup(CH_B, 1000, LEDC_RES_BITS); ledcAttachPin(STEP_B, CH_B);
  ledcSetup(CH_C, 1000, LEDC_RES_BITS); ledcAttachPin(STEP_C, CH_C);
  ledcWrite(CH_A, 0); ledcWrite(CH_B, 0); ledcWrite(CH_C, 0);       // 出力停止
#endif

  // 全輪停止状態を確定（停止中は setVelocity 内で EN=HIGH となりドライバは無効のまま）
  setVelocity(0, 0, 0);

  // PS4コントローラ受信開始（引数はこのESP32のBT MAC）
  PS4.begin(PS4_HOST_MAC);
  Serial.print("PS4.begin(");
  Serial.print(PS4_HOST_MAC);
  Serial.println(") -> press PS button to connect");

  showStatus("WAIT PS4...");
}

void loop() {
  bool connected = PS4.isConnected();

  // --- 接続状態の遷移 ---
  if (connected && !wasConnected) {
    Serial.println("*** PS4 Connected ***");
    setVelocity(0, 0, 0);
    mode = MODE_MANUAL;
    showStatus("PS4 CONNECTED");
  } else if (!connected && wasConnected) {
    Serial.println("*** PS4 Disconnected ***");
    setVelocity(0, 0, 0);       // 安全のため停止
    showStatus("PS4 LOST");
  }
  wasConnected = connected;

  // --- 未接続時は停止して待機 ---
  if (!connected) {
    setVelocity(0, 0, 0);
    static uint32_t tWait = 0;
    if (millis() - tWait > 1500) {
      tWait = millis();
      Serial.println("...still waiting for PS4...");
    }
    delay(100);
    return;
  }

  // --- デバッグ: 受信した操作をシリアルへ表示 ---
  printPs4Debug();

  // --- モード切替（手動時のみ受け付け）---
  if (mode == MODE_MANUAL) {
    bool optNow = PS4.Options();
    if (optNow && !prevOptions) {               // OPTIONS立ち上がりでデモ開始
      mode = MODE_DEMO;
      g_abortDemo = false;
    }
    prevOptions = optNow;

    // L1 立ち上がりでスタルテスト開始
    bool l1Now = PS4.L1();
    if (l1Now && !prevL1) {                     // L1立ち上がりでテスト開始
      mode = MODE_STALL_TEST;
    }
    prevL1 = l1Now;
  }

  // --- モード別処理 ---
  if (mode == MODE_DEMO) {
    runDemo();                  // CROSSまたは切断で中断して戻る
    setVelocity(0, 0, 0);
    mode = MODE_MANUAL;         // 終了/中断後は手動へ
    prevOptions = PS4.Options();
    showStatus("MANUAL");
  } else if (mode == MODE_STALL_TEST) {
    runStallTest();             // テスト完了またはCROSSで戻る
    setVelocity(0, 0, 0);
    mode = MODE_MANUAL;         // 終了/中断後は手動へ
    prevL1 = PS4.L1();          // L1の状態をリセット
    showStatus("MANUAL");
  } else {
    loopManual();
    static uint32_t tDisp = 0;  // OLEDはI2Cが遅いので間引いて更新
    if (millis() - tDisp > 250) {
      tDisp = millis();
      showManual();
    }
    // BluetoothスタックにCPUを譲る（ビジーループを避ける）。
    // 約3ms毎=300Hz超の制御周期は確保できる
    delay(3);
  }
}
