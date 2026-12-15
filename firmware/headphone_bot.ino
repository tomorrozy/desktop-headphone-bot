/*
 * ============================================================================
 *  桌面耳机机器人 · 完整主固件
 *  Desktop Headphone Bot - Full Firmware
 * ----------------------------------------------------------------------------
 *  功能:  实体按钮 / BLE 挥手指令  →  召唤
 *         差速运动学 + 编码器里程计 + 陀螺仪航向 + 双轮速度 PID
 *         前向 ToF 避障 + 4 路红外悬崖检测
 *         OLED 状态显示 + 电量采样 + 蜂鸣 + 舵机托盘
 *         送达后自动回座（回放出发时记录的位姿轨迹）
 *
 *  硬件:
 *    ESP32 DevKit V1
 *    N20 编码器减速电机 ×2 + N20 橡胶轮 ×2 + 金属万向球轮
 *    TB6612FNG 双路驱动
 *    TCRP5800 红外悬崖模块 ×4        VL53L0X ToF 前向避障 (I2C)
 *    MPU6050 姿态 (I2C)              SSD1306 OLED 0.96" (I2C)
 *    MG90S 舵机 (托盘倾斜)           2S 锂电 7.4V + MP1584 降压 5V
 *
 *  库依赖 (Arduino IDE → 库管理器):
 *    NimBLE-Arduino (2.x)   Adafruit SSD1306 (含 GFX/BusIO)   Pololu VL53L0X
 *
 *  引脚分配: 方案文档 13.7 节为唯一依据
 *
 *  ⚠ 第一次上电前必须做的标定 (见本文末「标定清单」)
 * ============================================================================
 */

#include <Arduino.h>
#include <Wire.h>
#include <NimBLEDevice.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <VL53L0X.h>

// ============================================================================
//  1. 引脚（方案文档 13.7）
// ============================================================================
#define PIN_SDA     21
#define PIN_SCL     22
#define PIN_PWM_L   27      // TB6612 PWMA
#define PIN_AIN1    25
#define PIN_AIN2    26
#define PIN_PWM_R   14      // TB6612 PWMB
#define PIN_BIN1    32
#define PIN_BIN2    33
#define PIN_STBY    13
#define PIN_ENC_L   34
#define PIN_ENC_R   35
#define PIN_CLIFF_1 4
#define PIN_CLIFF_2 5
#define PIN_CLIFF_3 16
#define PIN_CLIFF_4 17
#define PIN_SERVO   19
#define PIN_BTN     23
#define PIN_LED     18      // 状态 LED（绿/红）
#define PIN_BUZZ    15
#define PIN_VBAT    36      // ADC1_CH0
#define PIN_HALL    39      // 霍尔开关输入（仅输入脚，正好）

// ============================================================================
//  2. 参数
// ============================================================================
#define WHEEL_DIA_MM      36.0f
#define PULSES_PER_REV    390      // 13 PPR × 减速比 30
#define TRACK_MM          136.0f   // 轮距

#define CTRL_DT_MS        20       // 50Hz 控制周期

// ---- 速度单位: mm/s（与电机型号解耦）----
// ⚠ 标定: 把 PWM 写成 150，让轮子空转 10 秒，量出走了多少毫米，
//          mm/s = 距离 / 10，然后填进下面这个值。
//          参考值: 1:30 减速 + Ø36 轮 ≈ 174 mm/s
#define MMPS_AT_PWM150    174.0f
#define MOTOR_TRIM_L      1.0000f   // 左右电机差异补偿（台架固件 t 命令测出）
#define MOTOR_TRIM_R      1.0000f
#define PWM_PER_MMPS      (150.0f / MMPS_AT_PWM150)

#define SPEED_CRUISE      85.0f    // 巡航直行 mm/s
#define SPEED_APPROACH    45.0f    // 接近目标 / 转向
#define SPEED_SLOW        35.0f    // 最后一小段
#define SPEED_TURN        45.0f    // 原地转向（单轮）
#define SPEED_REVERSE     55.0f    // 倒退（悬崖撤离）
#define SPEED_CREEP       28.0f

// 速度 PID（误差单位 mm/s，输出 PWM）
#define KP_MMPS           0.65f
#define KI_MMPS           0.025f
#define KD_MMPS           0.0f
#define INT_LIMIT         400.0f

#define HALL_ACTIVE_LOW   1      // 3144 模块：检测到磁场时 OUT 拉低
#define SPEED_CAPTURE      28.0f  // 捕获模式倒车速度 mm/s
#define DOCK_TIMEOUT_MS    10000  // 捕获超时
#define ARRIVE_TOL_MM     18.0f
#define TURN_TOL_DEG      7.0f
#define HEAD_KP           2.6f

#define OBSTACLE_MM       170      // 前方障碍阈值
#define CLIFF_MISS_MIN    2        // 几个传感器判悬空

#define TRAY_TILT_DEG     15
#define ARRIVED_HOLD_MS   10000

// 悬崖模块极性: 多数模块「检测到表面 = 低电平」
#define CLIFF_ACTIVE_LOW  1

// 路径点阵（相对出发位姿，mm）—— 按你的实际桌面布局改
struct Waypoint { float x, y; };
static const Waypoint PATH_TO_HAND[] = {
  {   0.0f,  70.0f },
  {   0.0f, 160.0f },
  {   0.0f, 245.0f },
};
#define PATH_LEN ((int)(sizeof(PATH_TO_HAND) / sizeof(Waypoint)))

#define OLED_ADDR         0x3C
#define OLED_W            128
#define OLED_H            64

#define CMD_SERVICE_UUID  "6e400001-b5a3-f393-e0a9-e50e24dcca9e"
#define CMD_CHAR_UUID     "6e400002-b5a3-f393-e0a9-e50e24dcca9e"
#define CMD_SUMMON        0x01
#define CMD_DOCK          0x02
#define CMD_STOP          0x03

#define RAD2DEG 57.29578f
#define DEG2RAD 0.0174533f

// ============================================================================
//  3. 状态
// ============================================================================
enum State { ST_IDLE, ST_MOVING, ST_ARRIVED, ST_RETURNING,
              ST_CAPTURING, ST_DOCKED, ST_FAULT };
enum UiState { UI_IDLE, UI_MOVING, UI_ARRIVED, UI_ALERT };

// 运动命令（非阻塞）
enum MotionMode { M_NONE, M_GOTO, M_TURN, M_DRIVE };
struct MotionCmd {
  MotionMode mode = M_NONE;
  float    tx = 0, ty = 0;     // GOTO 目标（任务帧 mm）
  float    dist = 0;           // DRIVE 距离 mm
  float    deltaDeg = 0;       // TURN 角度
  float    startYaw = 0;
  long     startCnt = 0;
  long     targetPulses = 0;
  bool     rev = false;      // true = 倒车去这个点
  bool     done = false;
};

State     g_state = ST_IDLE;
UiState   g_ui = UI_IDLE;
uint32_t  g_stateMs = 0;
bool      g_fault = false;
bool      g_pcConnected = false;
float     g_battPct = 100.0f;

// 速度环
float g_tgtL = 0, g_tgtR = 0;      // 目标速度 mm/s
float g_pwmL = 0, g_pwmR = 0;      // PID 输出 PWM
float g_encL = 0, g_encR = 0;      // 实测速度 mm/s
float g_intL = 0, g_intR = 0;
float g_errLPrev = 0, g_errRPrev = 0;
volatile long g_cntL = 0, g_cntR = 0;
long g_lastCntL = 0, g_lastCntR = 0;

// 里程计 / 姿态
float g_x = 0, g_y = 0;            // 任务帧坐标 mm
float g_yawDeg = 0;
float g_gyroBias = 0, g_gyroZ = 0;
bool  g_imuOK = false;
float g_mmPerPulse = 0.0f;

// 路径记录
float g_logX[16], g_logY[16];
int   g_logN = 0;
int   g_wpIdx = 0;

// 避障子序列
int  g_avoidStep = 0;
int  g_avoidCount = 0;
float g_avoidDir = 1.0f;

// 运动命令
MotionCmd g_mc;

// 传感器
VL53L0X g_tof;
bool g_tofReady = false;
int  g_tofMM = 9999;
bool g_tofOK = false;

// 舵机
int g_trayAngle = 0;
uint8_t g_servoCh = 0;

// BLE 指令
volatile bool g_cmdSummon = false, g_cmdDock = false, g_cmdStop = false;

// ============================================================================
//  4. 工具
// ============================================================================
inline float clampf(float v, float lo, float hi) { return v < lo ? lo : (v > hi ? hi : v); }
inline long  mapl(long v, long a, long b, long c, long d) {
  return (b == a) ? c : c + (d - c) * (v - a) / (b - a);
}
float wrapDeg(float d) {
  while (d > 180.0f)  d -= 360.0f;
  while (d < -180.0f) d += 360.0f;
  return d;
}

// ============================================================================
//  5. OLED
// ============================================================================
Adafruit_SSD1306 g_disp(OLED_W, OLED_H, &Wire, -1);

void oledInit() {
  if (!g_disp.begin(SSD1306_SWITCHCAPVCC, OLED_ADDR)) {
    Serial.println("[OLED] init FAILED (try 0x3D)");
    return;
  }
  g_disp.clearDisplay();
  g_disp.setTextColor(SSD1306_WHITE);
  g_disp.setTextSize(1);
  g_disp.setCursor(0, 0);
  g_disp.println("Booting...");
  g_disp.display();
}

void oledBatteryBar(int x, int y, int pct) {
  g_disp.drawRect(x, y, 22, 10, SSD1306_WHITE);
  g_disp.fillRect(x + 22, y + 3, 2, 4, SSD1306_WHITE);
  g_disp.fillRect(x + 2, y + 2, mapl(pct, 0, 100, 0, 18), 6, SSD1306_WHITE);
}

void oledRender() {
  g_disp.clearDisplay();
  int pct = (int)clampf(g_battPct, 0, 100);
  oledBatteryBar(104, 2, pct);

  switch (g_ui) {
    case UI_IDLE:
      g_disp.setTextSize(1);
      g_disp.setCursor(2, 2);
      g_disp.print(g_pcConnected ? "IDLE  PC" : "IDLE");
      g_disp.setTextSize(2);
      g_disp.setCursor(2, 24);
      g_disp.print(pct);
      g_disp.setTextSize(1);
      g_disp.print("%");
      break;
    case UI_MOVING:
      g_disp.setTextSize(1);
      g_disp.setCursor(2, 2);
      g_disp.print("-> ON THE WAY");
      g_disp.setTextSize(2);
      g_disp.setCursor(2, 30);
      g_disp.print(">>>");
      break;
    case UI_ARRIVED:
      g_disp.setTextSize(2);
      g_disp.setCursor(8, 18);
      g_disp.print("OK");
      g_disp.setTextSize(1);
      g_disp.setCursor(8, 44);
      g_disp.print("here you go");
      break;
    case UI_ALERT:
      g_disp.setTextSize(2);
      g_disp.setCursor(8, 18);
      g_disp.print("!!");
      g_disp.setTextSize(1);
      g_disp.setCursor(8, 44);
      g_disp.print("error");
      break;
  }
  g_disp.display();
}

// ============================================================================
//  6. 电池
// ============================================================================
void batteryUpdate() {
  long sum = 0;
  for (int i = 0; i < 8; i++) { sum += analogRead(PIN_VBAT); delay(1); }
  float volt = (sum / 8.0f / 4095.0f) * 3.3f * 2.0f;   // 还原电池电压
  g_battPct = clampf((clampf(volt, 6.0f, 8.4f) - 6.0f) / 2.4f * 100.0f, 0, 100);
}

// ============================================================================
//  7. MPU6050（最小自写驱动）
// ============================================================================
#define MPU_ADDR 0x68
bool imuInit() {
  Wire.beginTransmission(MPU_ADDR); Wire.write(0x6B); Wire.write(0x01);
  if (Wire.endTransmission() != 0) return false;
  delay(100);
  Wire.beginTransmission(MPU_ADDR); Wire.write(0x1B); Wire.write(0x08); Wire.endTransmission(); // ±500°/s
  Wire.beginTransmission(MPU_ADDR); Wire.write(0x1A); Wire.write(0x03); Wire.endTransmission(); // DLPF 44Hz
  delay(10);
  return true;
}
float imuGyroZ() {
  Wire.beginTransmission(MPU_ADDR); Wire.write(0x43);
  if (Wire.endTransmission(false) != 0) return 0;
  if (Wire.requestFrom(MPU_ADDR, 2) != 2) return 0;
  int16_t raw = (int16_t)((Wire.read() << 8) | Wire.read());
  return raw / 131.0f;
}
void imuCalibrate() {
  float sum = 0;
  for (int i = 0; i < 200; i++) { sum += imuGyroZ(); delay(2); }
  g_gyroBias = sum / 200.0f;
}

// ============================================================================
//  8. 电机 / 编码器
// ============================================================================
void applyMotor(int in1, int in2, int pwmPin, float signedPwm) {
  digitalWrite(in1, signedPwm >= 0 ? HIGH : LOW);
  digitalWrite(in2, signedPwm >= 0 ? LOW  : HIGH);
  analogWrite(pwmPin, (int)clampf(fabsf(signedPwm), 0, 255));
}

void motorsTarget(float sL, float sR) { g_tgtL = sL; g_tgtR = sR; }

void motorsBrake() {
  g_tgtL = g_tgtR = 0;
  g_pwmL = g_pwmR = 0; g_intL = g_intR = 0;
  digitalWrite(PIN_AIN1, HIGH); digitalWrite(PIN_AIN2, HIGH);
  digitalWrite(PIN_BIN1, HIGH); digitalWrite(PIN_BIN2, HIGH);
  analogWrite(PIN_PWM_L, 0); analogWrite(PIN_PWM_R, 0);
}

void motorsCoast() {
  g_tgtL = g_tgtR = 0;
  g_pwmL = g_pwmR = 0; g_intL = g_intR = 0;
  analogWrite(PIN_PWM_L, 0); analogWrite(PIN_PWM_R, 0);
}

void IR_L() { g_cntL++; }
void IR_R() { g_cntR++; }

// ============================================================================
//  9. 速度 PID（唯一写 PWM 的地方）
// ============================================================================
void speedPID() {
  long dL = g_cntL - g_lastCntL;
  long dR = g_cntR - g_lastCntR;
  g_lastCntL = g_cntL; g_lastCntR = g_cntR;

  // 脉冲 → mm/s
  const float dt = CTRL_DT_MS / 1000.0f;
  g_encL = dL * g_mmPerPulse / dt;
  g_encR = dR * g_mmPerPulse / dt;

  // 电机个体差异补偿：trim > 1 表示该侧电机偏慢，需要多给一点目标
  float eL = g_tgtL * MOTOR_TRIM_L - g_encL;
  float eR = g_tgtR * MOTOR_TRIM_R - g_encR;

  g_intL = clampf(g_intL + eL, -INT_LIMIT, INT_LIMIT);
  g_intR = clampf(g_intR + eR, -INT_LIMIT, INT_LIMIT);

  float dLterm = eL - g_errLPrev, dRterm = eR - g_errRPrev;
  g_errLPrev = eL; g_errRPrev = eR;

  // 前馈 + PID 修正（前馈让速度一上来就接近目标，PID 只做修正）
  g_pwmL = g_tgtL * MOTOR_TRIM_L * PWM_PER_MMPS + KP_MMPS * eL + KI_MMPS * g_intL + KD_MMPS * dLterm;
  g_pwmR = g_tgtR * MOTOR_TRIM_R * PWM_PER_MMPS + KP_MMPS * eR + KI_MMPS * g_intR + KD_MMPS * dRterm;

  // ⚠ 关键: 输出符号必须与目标一致，否则 PID 抖动会让电机来回反转
  if (g_tgtL >= 0) g_pwmL = clampf(g_pwmL, 0, 255); else g_pwmL = clampf(g_pwmL, -255, 0);
  if (g_tgtR >= 0) g_pwmR = clampf(g_pwmR, 0, 255); else g_pwmR = clampf(g_pwmR, -255, 0);

  applyMotor(PIN_AIN1, PIN_AIN2, PIN_PWM_L, g_pwmL);
  applyMotor(PIN_BIN1, PIN_BIN2, PIN_PWM_R, g_pwmR);
}

// ============================================================================
// 10. 里程计
// ============================================================================
void odomReset() { g_x = 0; g_y = 0; g_yawDeg = 0; g_logN = 0; }

void odomUpdate() {
  // 航向：陀螺仪优先，失败则用两轮差速推算
  if (g_imuOK) {
    g_gyroZ = imuGyroZ() - g_gyroBias;
    g_yawDeg = wrapDeg(g_yawDeg + g_gyroZ * (CTRL_DT_MS / 1000.0f));
  } else {
    long dL = g_cntL - g_lastCntL, dR = g_cntR - g_lastCntR;
    float mL = dL * g_mmPerPulse, mR = dR * g_mmPerPulse;
    g_yawDeg = wrapDeg(g_yawDeg + (mR - mL) / TRACK_MM * RAD2DEG);
  }
  // 位置：在任务帧内增量积分
  long dL = g_cntL - g_lastCntL, dR = g_cntR - g_lastCntR;
  float d = (dL + dR) * 0.5f * g_mmPerPulse;
  g_x += d * cosf(g_yawDeg * DEG2RAD);
  g_y += d * sinf(g_yawDeg * DEG2RAD);
}

// ============================================================================
// 11. 悬崖 / 避障
// ============================================================================
bool cliffDetected() {
  int pins[4] = {PIN_CLIFF_1, PIN_CLIFF_2, PIN_CLIFF_3, PIN_CLIFF_4};
  int miss = 0;
  for (int i = 0; i < 4; i++) {
    int v = digitalRead(pins[i]);
    bool onSurface = CLIFF_ACTIVE_LOW ? (v == LOW) : (v == HIGH);
    if (!onSurface) miss++;
  }
  return miss >= CLIFF_MISS_MIN;
}

void tofInit() {
  g_tof.setTimeout(500);
  if (!g_tof.begin()) { Serial.println("[TOF] not found"); return; }
  g_tof.setMeasurementTimingBudget(20000);
  g_tof.setDistanceMeasurementMode(VL53L0X::Continuous);
  g_tofReady = true;
  Serial.println("[TOF] ready");
}
void tofRead() {
  if (!g_tofReady) { g_tofOK = false; return; }
  int r = g_tof.getRangeMillimeters();
  g_tofOK = (r >= 0);
  if (g_tofOK) g_tofMM = r;
}

// ============================================================================
// 13. 蜂鸣 / 舵机
// ============================================================================
void beep(int ms) { digitalWrite(PIN_BUZZ, HIGH); delay(ms); digitalWrite(PIN_BUZZ, LOW); }
void beep2() { beep(60); delay(90); beep(60); }
void ledOn(bool on) { digitalWrite(PIN_LED, on ? HIGH : LOW); }

void trayTilt(int deg) {
  g_trayAngle = deg;
  uint32_t us = (uint32_t)mapl(deg, 0, 90, 500, 2400);
  ledcWrite(g_servoCh, us * 65535UL / 20000UL);
}

// ============================================================================
// 13. 运动命令（非阻塞，由控制周期驱动）
// ============================================================================
void mcStop() { g_mc.mode = M_NONE; g_mc.done = true; motorsTarget(0, 0); }

void mcGoto(float tx, float ty, bool rev = false) {
  g_mc.mode = M_GOTO; g_mc.tx = tx; g_mc.ty = ty; g_mc.rev = rev; g_mc.done = false;
}
void mcTurn(float deg) {
  g_mc.mode = M_TURN; g_mc.deltaDeg = deg; g_mc.startYaw = g_yawDeg; g_mc.done = false;
}
void mcDrive(float mm) {
  g_mc.mode = M_DRIVE; g_mc.dist = mm;
  g_mc.startCnt = (g_cntL + g_cntR) / 2;
  g_mc.targetPulses = (long)(mm / g_mmPerPulse);
  g_mc.done = false;
}

void motionUpdate() {
  switch (g_mc.mode) {

    case M_NONE:
      motorsTarget(0, 0);
      break;

    case M_TURN: {
      float err = wrapDeg(g_yawDeg - g_mc.startYaw);
      if (fabsf(err) >= fabsf(g_mc.deltaDeg)) { mcStop(); break; }
      float rem  = fabsf(g_mc.deltaDeg) - fabsf(err);
      float sp   = (rem < 25.0f) ? SPEED_TURN * 0.55f : SPEED_TURN;
      // ω = (vR - vL) / L  →  逆时针(delta>0) 需要右轮更快
      if (g_mc.deltaDeg > 0) motorsTarget(-sp, sp);
      else                   motorsTarget(sp, -sp);
      break;
    }

    case M_DRIVE: {
      long moved = (g_cntL + g_cntR) / 2 - g_mc.startCnt;
      if (moved >= g_mc.targetPulses) { mcStop(); break; }
      float remain = (g_mc.targetPulses - moved) * g_mmPerPulse;
      float base   = (remain < 40.0f) ? SPEED_SLOW : SPEED_CRUISE;
      float corr   = clampf(wrapDeg(g_yawDeg - g_mc.startYaw) * HEAD_KP, -30, 30);
      motorsTarget(base - corr, base + corr);
      break;
    }

    case M_GOTO: {
      float dx = g_mc.tx - g_x, dy = g_mc.ty - g_y;
      float dist = sqrtf(dx * dx + dy * dy);
      if (dist < ARRIVE_TOL_MM) { mcStop(); break; }

      // 目标绝对角；倒车时车尾要指向目标 → 期望航向 +180°
      float targetAng = atan2f(dy, dx) * RAD2DEG;
      float desired = g_mc.rev ? wrapDeg(targetAng + 180.0f) : targetAng;
      float err = wrapDeg(desired - g_yawDeg);

      if (fabsf(err) > TURN_TOL_DEG) {
        float sp = (dist < 120.0f) ? SPEED_TURN * 0.6f : SPEED_TURN;
        // err>0 = 需逆时针 = 右轮更快（ω=(vR-vL)/L）
        if (err > 0) motorsTarget(-sp, sp);
        else        motorsTarget(sp, -sp);
      } else {
        float base = (dist < 60.0f) ? SPEED_SLOW : SPEED_CRUISE;
        if (g_mc.rev) base = -base;              // 倒车
        float corr = clampf(err * HEAD_KP, -30, 30);
        motorsTarget(base - corr, base + corr);
      }
      break;
    }
  }
}

// ============================================================================
// 13c. 霍尔物理停靠
// ============================================================================
// 机器人底板后部凹坑里的磁铁，与座上霍尔模块水平对置。
// 倒车进座时磁铁正对模块 → 触发即刹，完成精确定位。
bool hallTriggered() {
  int v = digitalRead(PIN_HALL);
  return HALL_ACTIVE_LOW ? (v == LOW) : (v == HIGH);
}

// ============================================================================
// 14. BLE
// ============================================================================
class ServerCB : public NimBLEServerCallbacks {
  void onConnect(NimBLEServer* s, NimBLEConnInfo& info) override {
    g_pcConnected = true; Serial.println("[BLE] PC connected");
  }
  void onDisconnect(NimBLEServer* s, NimBLEConnInfo& info, int reason) override {
    g_pcConnected = false; s->startAdvertising();
    Serial.println("[BLE] PC disconnected");
  }
};
class CharCB : public NimBLECharacteristicCallbacks {
  void onWrite(NimBLECharacteristic* chr, NimBLEConnInfo& info) override {
    std::string v = chr->getValue();
    if (v.length() < 1) return;
    switch ((uint8_t)v[0]) {
      case CMD_SUMMON: g_cmdSummon = true; break;
      case CMD_DOCK:   g_cmdDock   = true; break;
      case CMD_STOP:   g_cmdStop   = true; break;
    }
  }
};
void bleInit() {
  NimBLEDevice::init("HeadphoneBot");
  NimBLEDevice::setPower(ESP_PWR_LVL_P9);
  NimBLEDevice::setMTU(247);
  NimBLEServer* server = NimBLEDevice::createServer();
  server->setCallbacks(new ServerCB());
  NimBLEService* svc = server->createService(CMD_SERVICE_UUID);
  NimBLECharacteristic* chr = svc->createCharacteristic(
      CMD_CHAR_UUID, NIMBLE_PROPERTY::READ | NIMBLE_PROPERTY::WRITE);
  chr->setCallbacks(new CharCB());
  server->start();
}

// ============================================================================
// 15. 状态机
// ============================================================================
void setState(State s) { g_state = s; g_stateMs = millis(); }

void missionStart() {
  if (g_state != ST_IDLE && g_state != ST_DOCKED) return;
  g_wpIdx = 0; g_avoidStep = 0; g_avoidCount = 0; g_fault = false;
  odomReset();
  g_mc.mode = M_NONE; g_mc.done = false;
  // 把出发位姿（= 座）记为轨迹第 0 点，回座时一路重放回来
  g_logX[0] = 0; g_logY[0] = 0; g_logN = 1;
  setState(ST_MOVING);
  g_ui = UI_MOVING;
  beep(120);
  Serial.println("[ACT] summon");
}

void missionReturn() {
  if (g_state != ST_ARRIVED) return;
  g_ui = UI_MOVING;
  g_mc.mode = M_NONE; g_mc.done = false;
  setState(ST_RETURNING);
  Serial.println("[ACT] return");
}

// 遇障绕行子序列：1 侧转 → 2 前进 → 3 转回
void avoidStart() {
  g_avoidStep = 1;
  g_avoidDir = (g_wpIdx % 2 == 0) ? 1.0f : -1.0f;
  mcTurn(25.0f * g_avoidDir);
}

void emergencyStop(const char* why) {
  motorsBrake();
  g_fault = true;
  g_ui = UI_ALERT;
  setState(ST_FAULT);
  Serial.printf("[FAULT] %s\n", why);
  beep(900);
  // 退后 40mm 脱离危险区（此时 g_state 已是 FAULT，避开悬崖递归）
  long start = g_cntL;
  while ((g_cntL - start) < (long)(40.0f / g_mmPerPulse)) {
    motorsTarget(-SPEED_REVERSE, -SPEED_REVERSE);
    delay(CTRL_DT_MS);
    speedPID();
  }
  motorsBrake();
}

void stateMachine() {
  switch (g_state) {

    case ST_IDLE:
      g_ui = UI_IDLE;
      motorsCoast();
      break;

    case ST_MOVING: {
      // --- 避障子序列优先 ---
      if (g_avoidStep > 0) {
        if (!g_mc.done) break;              // 还在执行绕行动作
        if (g_avoidStep == 1)      { g_avoidStep = 2; mcDrive(70.0f); }
        else if (g_avoidStep == 2) { g_avoidStep = 3; mcTurn(-25.0f * g_avoidDir); }
        else                       { g_avoidStep = 0; }
        break;
      }

      // --- 遇障 ---
      if (g_tofOK && g_tofMM < OBSTACLE_MM) {
        if (++g_avoidCount > 3) { emergencyStop("blocked"); break; }
        motorsBrake();
        avoidStart();
        break;
      }

      // --- 先结算上一段到达，再下发下一段 ---
      if (g_mc.done) {
        g_logX[g_logN] = g_x; g_logY[g_logN] = g_y; g_logN++;
        g_wpIdx++;
        g_mc.done = false;
      }

      if (g_wpIdx < PATH_LEN) {
        if (g_mc.mode != M_GOTO) mcGoto(PATH_TO_HAND[g_wpIdx].x, PATH_TO_HAND[g_wpIdx].y);
      } else {
        motorsBrake();
        trayTilt(TRAY_TILT_DEG);
        beep2();
        g_ui = UI_ARRIVED;
        setState(ST_ARRIVED);
        Serial.println("[ACT] arrived");
      }
      break;
    }

    case ST_ARRIVED:
      if (millis() - g_stateMs > ARRIVED_HOLD_MS) { trayTilt(0); missionReturn(); }
      break;

    case ST_RETURNING: {
      if (g_mc.done) { g_logN--; g_mc.done = false; }
      if (g_logN > 0) {
        if (g_mc.mode != M_GOTO) mcGoto(g_logX[g_logN - 1], g_logY[g_logN - 1]);
      } else {
        motorsBrake();
        g_ui = UI_IDLE;
        setState(ST_IDLE);
        Serial.println("[ACT] docked");
      }
      break;
    }

    case ST_FAULT:
      g_ui = UI_ALERT;
      motorsCoast();
      if (millis() - g_stateMs > 8000) {
        g_fault = false; g_ui = UI_IDLE; setState(ST_IDLE);
      }
      break;
  }
}

// ============================================================================
// 16. 实体按钮
// ============================================================================
void buttonTask() {
  static uint32_t lastMs = 0;
  static bool lastLevel = HIGH;
  bool lvl = digitalRead(PIN_BTN);
  if (lastLevel == HIGH && lvl == LOW && millis() - lastMs > 400) {
    lastMs = millis();
    if (g_state == ST_IDLE)             missionStart();
    else if (g_state == ST_ARRIVED)     missionReturn();
    else if (g_state == ST_MOVING || g_state == ST_RETURNING) {
      motorsBrake(); g_ui = UI_IDLE; setState(ST_IDLE);
    }
  }
  lastLevel = lvl;
}

// ============================================================================
// 17. setup / loop
// ============================================================================
void setup() {
  Serial.begin(115200);
  delay(300);

  pinMode(PIN_STBY, OUTPUT);   digitalWrite(PIN_STBY, HIGH);
  pinMode(PIN_PWM_L, OUTPUT);  pinMode(PIN_AIN1, OUTPUT);  pinMode(PIN_AIN2, OUTPUT);
  pinMode(PIN_PWM_R, OUTPUT);  pinMode(PIN_BIN1, OUTPUT);  pinMode(PIN_BIN2, OUTPUT);
  pinMode(PIN_LED, OUTPUT);
  pinMode(PIN_BUZZ, OUTPUT);
  pinMode(PIN_BTN, INPUT_PULLUP);
  pinMode(PIN_HALL, INPUT_PULLUP);
  pinMode(PIN_CLIFF_1, INPUT_PULLUP);
  pinMode(PIN_CLIFF_2, INPUT_PULLUP);
  pinMode(PIN_CLIFF_3, INPUT_PULLUP);
  pinMode(PIN_CLIFF_4, INPUT_PULLUP);

  g_servoCh = ledcAttach(PIN_SERVO, 50, 16);   // ESP32 core 2.x/3.x 通用
  trayTilt(0);

  Wire.begin(PIN_SDA, PIN_SCL);
  analogReadResolution(12);

  oledInit();

  attachInterrupt(digitalPinToInterrupt(PIN_ENC_L), IR_L, CHANGE);
  attachInterrupt(digitalPinToInterrupt(PIN_ENC_R), IR_R, CHANGE);

  g_mmPerPulse = (3.14159265f * WHEEL_DIA_MM) / PULSES_PER_REV;

  g_imuOK = imuInit();
  if (g_imuOK) { imuCalibrate(); Serial.println("[IMU] ok"); }
  else Serial.println("[IMU] absent -> encoder-only odometry");

  tofInit();
  bleInit();

  setState(ST_IDLE);
  g_ui = UI_IDLE;
  Serial.printf("[BOOT] mm/pulse=%.4f  track=%.1f\n", g_mmPerPulse, TRACK_MM);
  Serial.println("[BOOT] ready");
}

void loop() {
  static uint32_t lastCtrl = 0, tofTick = 0, battTick = 0, uiTick = 0;
  uint32_t now = millis();

  // ---- 控制周期 50Hz ----
  if (now - lastCtrl >= CTRL_DT_MS) {
    lastCtrl = now;
    odomUpdate();
    motionUpdate();
    speedPID();

    // 悬崖检查（仅在移动状态）
    if ((g_state == ST_MOVING || g_state == ST_RETURNING ||
         g_state == ST_CAPTURING) && cliffDetected()) {
      emergencyStop("cliff");
    }

    // 堵转检测：目标速度大但实际不动（顶到挡边 / 卡住）→ 立即停
    static uint32_t stallMs = 0;
    bool stalling = (fabsf(g_tgtL) > 30.0f || fabsf(g_tgtR) > 30.0f) &&
                    (fabsf(g_encL) < 6.0f && fabsf(g_encR) < 6.0f);
    if (stalling) stallMs += CTRL_DT_MS; else stallMs = 0;
    if (stallMs > 400) {
      stallMs = 0;
      emergencyStop("stalled");
    }
  }

  // ---- ToF 30Hz ----
  if (now - tofTick >= 33) { tofTick = now; tofRead(); }

  // ---- 电量 0.5Hz ----
  if (now - battTick >= 2000) { battTick = now; batteryUpdate(); }

  // ---- 指令 ----
  if (g_cmdStop) {
    g_cmdStop = false;
    motorsBrake(); g_ui = UI_IDLE; setState(ST_IDLE);
  }
  if (g_cmdSummon) { g_cmdSummon = false; missionStart(); }
  if (g_cmdDock)   { g_cmdDock   = false; missionReturn(); }

  buttonTask();
  stateMachine();

  // ---- OLED 10Hz ----
  if (now - uiTick >= 100) { uiTick = now; oledRender(); }
}
