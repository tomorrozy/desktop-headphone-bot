/* ===========================================================================
 * 桌面耳机机器人 · 阶段 1 台架测试固件
 * ---------------------------------------------------------------------------
 * 依赖：只用 Arduino 核心库，零外部库。不需要 OLED / MPU6050 / ToF / 悬崖 /
 *       BLE / 舵机。插上 USB 就能编译、就能跑。
 *
 * 用途：把第一批买到的 5 件硬件（ESP32 + TB6612 + 2×N20 编码器电机 + 霍尔）
 *       逐项验证，并**自动测出**主固件需要的标定常量。
 *
 * 用法：Arduino IDE → 串口监视器 → 115200 波特 → 敲字母回车
 *
 *   h / ?   显示帮助
 *   f       前进 1.5s（测试电机方向 + 编码器计数方向）
 *   b       后退 1.5s
 *   l       左转 1.5s
 *   r       右转 1.5s
 *   s       立即停
 *   c       测左轮脉冲/圈：按提示手动转左轮整 1 圈后再按 c
 *   d       同上，测右轮
 *   m       测速：前进 3s（必须放在地上）→ 输出 MMPS_AT_PWM150
 *   t       直行测试：前进 2s → 输出左右轮补偿系数
 *   H       霍尔测试：持续显示 GPIO39 原始电平（把磁铁靠近模块看变化）
 *   L       LED / 蜂鸣测试
 *   v       打印可直接复制进主固件的标定块
 *
 * 作者注：本文件不参与主固件编译，Arduino IDE 里需与 headphone_bot.ino
 *         分开打开（或把本文件改名为 .ino 单独建工程）。
 * =========================================================================== */

#include <Arduino.h>

// ===========================================================================
//  引脚定义（与主固件完全一致，改这里也要改主固件）
// ===========================================================================
#define PIN_PWM_L   27      // TB6612 PWMA
#define PIN_AIN1    25
#define PIN_AIN2    26
#define PIN_PWM_R   14      // TB6612 PWMB
#define PIN_BIN1    32
#define PIN_BIN2    33
#define PIN_STBY    13
#define PIN_ENC_L   34      // 仅输入脚，无内部上下拉
#define PIN_ENC_R   35      // 仅输入脚，无内部上下拉
#define PIN_HALL    39      // 仅输入脚
#define PIN_LED     18

// ===========================================================================
//  ⚠ 需要你确认的 5 个开关（测完按结果改，改完重新烧录）
// ===========================================================================

// ① 电机方向：轮子装上后，"前进"时该轮该转的方向。
//    如果按 f 前进但车往后跑 → 把 DIR_L 和 DIR_R 都改成 -1
//    如果只有一侧反 → 只改那一侧
#define DIR_L       1
#define DIR_R       1

// ② 编码器方向：前进时该侧计数该增加。
//    如果 f 之后 L 侧计数是负的 → INVERT_ENC_L 改成 1
#define INVERT_ENC_L 0
#define INVERT_ENC_R 0

// ③ 轮径：用卡尺量橡胶轮外径（标称 36mm，实测可能 33~37）。
//    差 1mm 就会带来 3% 的距离误差
#define WHEEL_DIA_MM 36.0f

// ④ 霍尔极性：磁铁靠近时 OUT 拉低 → 1；拉高 → 0
#define HALL_ACTIVE_LOW 1

// ⑤ 测试用 PWM（不要超过 170，TB6612 在 VM=5V 时会过热）
#define TEST_PWM    150

// ===========================================================================
//  内部状态
// ===========================================================================
volatile long g_cntL = 0, g_cntR = 0;
static long g_baseL = 0, g_baseR = 0;

// 标定结果（由 c/d/m/t 命令填入）
static float g_pprL = 0, g_pprR = 0;      // 脉冲 / 圈
static float g_mmPerPulseL = 0, g_mmPerPulseR = 0;
static float g_mmps150 = 0;               // PWM=150 时的 mm/s
static float g_trimL = 1.0f, g_trimR = 1.0f;

// 测速/直行测试的中间量
static float g_runDistL = 0, g_runDistR = 0;
static float g_lastMmps = 0, g_lastTrimL = 1, g_lastTrimR = 1;

// ===========================================================================
//  底层：电机
// ===========================================================================
void applyMotor(int in1, int in2, int pwmPin, float signedPwm) {
  if (signedPwm >= 0) { digitalWrite(in1, HIGH); digitalWrite(in2, LOW); }
  else                { digitalWrite(in1, LOW);  digitalWrite(in2, HIGH); }
  analogWrite(pwmPin, (int)(fabsf(signedPwm) > 255 ? 255 : fabsf(signedPwm)));
}

// 目标速度（mm/s 语义这里只是符号 + 大小，阶段 1 不做闭环）
void driveRaw(float sL, float sR) {
  applyMotor(PIN_AIN1, PIN_AIN2, PIN_PWM_L, sL * DIR_L);
  applyMotor(PIN_BIN1, PIN_BIN2, PIN_PWM_R, sR * DIR_R);
}
void stopMotors() {
  digitalWrite(PIN_STBY, LOW);
  applyMotor(PIN_AIN1, PIN_AIN2, PIN_PWM_L, 0);
  applyMotor(PIN_BIN1, PIN_BIN2, PIN_PWM_R, 0);
  delay(1);
  digitalWrite(PIN_STBY, HIGH);
}

// ===========================================================================
//  编码器中断
// ===========================================================================
void IR_L() { if (INVERT_ENC_L) g_cntL--; else g_cntL++; }
void IR_R() { if (INVERT_ENC_R) g_cntR--; else g_cntR++; }

// ===========================================================================
//  工具
// ===========================================================================
static float mmPerPulse(float ppr) {
  if (ppr <= 0) return 0;
  return 3.14159265f * WHEEL_DIA_MM / ppr;
}
static void printHelp() {
  Serial.println(F("=== 阶段1 台架测试 ==="));
  Serial.println(F("f 前进1.5s | b 后退 | l 左转 | r 右转 | s 停"));
  Serial.println(F("c 测左轮脉冲/圈(手动转1圈) | d 测右轮"));
  Serial.println(F("m 测速(放地上) | t 直行测试 | H 霍尔 | L LED | v 打印标定块"));
}
static void beep(int ms) {
  // 无蜂鸣器也能编译：这里只闪灯
  digitalWrite(PIN_LED, HIGH); delay(ms);
  digitalWrite(PIN_LED, LOW);
}

// ===========================================================================
//  动作
// ===========================================================================
static void timedRun(float sL, float sR, uint32_t ms, const char* label) {
  long l0 = g_cntL, r0 = g_cntR;
  unsigned long t0 = millis();
  driveRaw(sL, sR);
  while (millis() - t0 < ms) { delay(10); }
  stopMotors();
  delay(120);
  long dl = g_cntL - l0, dr = g_cntR - r0;
  Serial.print(F("["));
  Serial.print(label);
  Serial.print(F("] L=")); Serial.print(dl);
  Serial.print(F("  R="));  Serial.print(dr);
  if (dl < 0 || dr < 0) Serial.print(F("   <-- 编码器方向反了"));
  Serial.println();
}

// 手动转轮测脉冲/圈
static void measureTurns(bool left) {
  Serial.println(left ? F("把左轮用手转【整整 1 圈】，然后再按一次 c")
                      : F("把右轮用手转【整整 1 圈】，然后再按一次 d"));
  long l0 = g_cntL, r0 = g_cntR;
  while (!Serial.available()) delay(50);
  Serial.read();
  long pulses = left ? (g_cntL - l0) : (g_cntR - r0);
  if (pulses < 0) pulses = -pulses;
  float ppr = (float)pulses;
  if (left) { g_pprL = ppr; g_mmPerPulseL = mmPerPulse(ppr); }
  else      { g_pprR = ppr; g_mmPerPulseR = mmPerPulse(ppr); }
  Serial.print(left ? F("左轮 ") : F("右轮 "));
  Serial.print(pulses);
  Serial.println(F(" 脉冲/圈"));
  Serial.print(F("  mm/pulse = "));
  Serial.println(left ? g_mmPerPulseL : g_mmPerPulseR, 4);
}

// 测速：前进固定时间，用编码器算实际位移
static void measureSpeed() {
  if (g_mmPerPulseL <= 0 || g_mmPerPulseR <= 0) {
    Serial.println(F("!! 先做 c 和 d 测出脉冲/圈，再测速"));
    return;
  }
  Serial.println(F("测速中：前进 3 秒（把车放在地上）..."));
  long l0 = g_cntL, r0 = g_cntR;
  unsigned long t0 = millis();
  driveRaw(TEST_PWM, TEST_PWM);
  while (millis() - t0 < 3000) { delay(10); }
  stopMotors();
  delay(150);
  long dl = g_cntL - l0, dr = g_cntR - r0;
  float distL = dl * g_mmPerPulseL, distR = dr * g_mmPerPulseR;
  float dist = (fabsf(distL) + fabsf(distR)) / 2.0f;
  float secs = (millis() - t0) / 1000.0f;
  g_mmps150 = dist / secs;
  g_runDistL = distL; g_runDistR = distR;
  Serial.print(F("L 位移 = ")); Serial.print(distL, 1); Serial.println(F(" mm"));
  Serial.print(F("R 位移 = ")); Serial.print(distR, 1); Serial.println(F(" mm"));
  Serial.print(F("MMPS_AT_PWM150 = ")); Serial.println(g_mmps150, 1);
  if (g_mmps150 < 60 || g_mmps150 > 400)
    Serial.println(F("!! 数值离谱，检查：PWM 是否被限流 / 轮子是否蹭地 / 脉冲数是否算错"));
}

// 直行测试：前进固定距离，看左右轮差多少
static void measureStraight() {
  if (g_mmPerPulseL <= 0 || g_mmPerPulseR <= 0) {
    Serial.println(F("!! 先做 c 和 d"));
    return;
  }
  Serial.println(F("直行测试：前进 2 秒（放在地上，走直线）..."));
  long l0 = g_cntL, r0 = g_cntR;
  unsigned long t0 = millis();
  driveRaw(TEST_PWM, TEST_PWM);
  while (millis() - t0 < 2000) { delay(10); }
  stopMotors();
  delay(150);
  float dL = (g_cntL - l0) * g_mmPerPulseL;
  float dR = (g_cntR - r0) * g_mmPerPulseR;
  float avg = (fabsf(dL) + fabsf(dR)) / 2.0f;
  if (avg < 20) { Serial.println(F("!! 走得太少，测不出来")); return; }
  // 若车往左偏 → 右侧走得多 → 右轮需要降速
  g_trimL = avg / fabsf(dL);
  g_trimR = avg / fabsf(dR);
  g_lastTrimL = g_trimL; g_lastTrimR = g_trimR;
  Serial.print(F("L = ")); Serial.print(dL, 1);
  Serial.print(F(" mm   R = ")); Serial.print(dR, 1);
  Serial.println(F(" mm"));
  Serial.print(F("偏差 = ")); Serial.print((fabsf(dL) - fabsf(dR)) / avg * 100.0f, 1);
  Serial.println(F(" %"));
  Serial.print(F("补偿系数  trimL = ")); Serial.print(g_trimL, 4);
  Serial.print(F("   trimR = ")); Serial.println(g_trimR, 4);
  if (fabsf(g_trimL - g_trimR) < 0.02f)
    Serial.println(F("  → 偏差 < 2%，可以不做补偿"));
}

// ===========================================================================
//  标定块输出
// ===========================================================================
static void printCalib() {
  Serial.println();
  Serial.println(F("// ===== 复制这段进 headphone_bot.ino ====="));
  Serial.print(F("#define PULSES_PER_REV    "));
  Serial.println((int)((g_pprL + g_pprR) / 2.0f + 0.5f));
  Serial.print(F("#define MMPS_AT_PWM150    "));
  Serial.println(g_mmps150, 1);
  Serial.print(F("#define WHEEL_DIA_MM      "));
  Serial.println(WHEEL_DIA_MM, 1);
  Serial.print(F("#define MOTOR_TRIM_L      "));
  Serial.println(g_trimL, 4);
  Serial.print(F("#define MOTOR_TRIM_R      "));
  Serial.println(g_trimR, 4);
  Serial.print(F("#define HALL_ACTIVE_LOW   "));
  Serial.println(HALL_ACTIVE_LOW);
  Serial.println(F("// 编码器方向如果反了，改主固件里的 INVERT_ENC_L / INVERT_ENC_R"));
  Serial.println(F("// ========================================="));
}

// ===========================================================================
//  setup / loop
// ===========================================================================
void setup() {
  Serial.begin(115200);
  delay(300);

  pinMode(PIN_STBY, OUTPUT); digitalWrite(PIN_STBY, HIGH);
  pinMode(PIN_PWM_L, OUTPUT);
  pinMode(PIN_AIN1, OUTPUT); pinMode(PIN_AIN2, OUTPUT);
  pinMode(PIN_PWM_R, OUTPUT);
  pinMode(PIN_BIN1, OUTPUT); pinMode(PIN_BIN2, OUTPUT);
  pinMode(PIN_LED, OUTPUT);
  pinMode(PIN_HALL, INPUT_PULLUP);
  pinMode(PIN_ENC_L, INPUT);
  pinMode(PIN_ENC_R, INPUT);

  attachInterrupt(digitalPinToInterrupt(PIN_ENC_L), IR_L, CHANGE);
  attachInterrupt(digitalPinToInterrupt(PIN_ENC_R), IR_R, CHANGE);

  Serial.println();
  Serial.println(F("阶段1 台架测试固件已启动"));
  Serial.println(F("敲 h 看帮助"));
}

void loop() {
  if (!Serial.available()) { delay(10); return; }
  char c = Serial.read();
  switch (c) {
    case 'h': case '?': printHelp(); break;

    case 'f': timedRun(TEST_PWM, TEST_PWM, 1500, "前进"); break;
    case 'b': timedRun(-TEST_PWM, -TEST_PWM, 1500, "后退"); break;
    case 'l': timedRun(-TEST_PWM, TEST_PWM, 1500, "左转"); break;
    case 'r': timedRun(TEST_PWM, -TEST_PWM, 1500, "右转"); break;
    case 's': stopMotors(); Serial.println(F("[停止]")); break;

    case 'c': measureTurns(true);  break;
    case 'd': measureTurns(false); break;
    case 'm': measureSpeed();     break;
    case 't': measureStraight();  break;

    case 'H': {
      Serial.print(F("霍尔 GPIO39 = "));
      Serial.println(digitalRead(PIN_HALL));
      Serial.println(F("  把磁铁靠近模块，再看数值变化"));
      break;
    }
    case 'L':
      digitalWrite(PIN_LED, HIGH); delay(300);
      digitalWrite(PIN_LED, LOW);  delay(300);
      Serial.println(F("[LED] 闪了一下"));
      break;

    case 'v': printCalib(); break;

    default:
      Serial.println(F("未知命令，敲 h 看帮助"));
  }
}
