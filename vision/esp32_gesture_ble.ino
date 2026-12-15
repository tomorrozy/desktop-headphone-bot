/*
 * esp32_gesture_ble.ino — 桌面耳机机器人 · BLE 手势指令接收端 + OLED 状态显示
 *
 * 配套电脑端: vision/gesture_sender.py
 * 库依赖:
 *   - NimBLE-Arduino 2.x        (库管理器搜 "NimBLE-Arduino")
 *   - Adafruit SSD1306 + GFX    (库管理器搜 "Adafruit SSD1306")
 *
 * 引脚分配以方案文档 13.7 节为唯一依据，请勿随意改动。
 */

#include <Arduino.h>
#include <Wire.h>
#include <NimBLEDevice.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>

// ---------- 引脚（见方案文档 13.7）----------
#define PIN_SDA     21
#define PIN_SCL     22
#define PIN_PWM_L   27
#define PIN_AIN1    25
#define PIN_AIN2    26
#define PIN_PWM_R   14
#define PIN_BIN1    32
#define PIN_BIN2    33
#define PIN_STBY    13
#define PIN_ENC_L   34
#define PIN_ENC_R   35
#define PIN_SERVO   19
#define PIN_BTN     23
#define PIN_LED     18
#define PIN_BUZZ    15
#define PIN_VBAT    36   // ADC1_CH0，电池分压采样

// ---------- OLED ----------
#define SCREEN_WIDTH  128
#define SCREEN_HEIGHT 64
#define OLED_ADDR     0x3C   // 少数模块是 0x3D，全黑屏时先试这个
Adafruit_SSD1306 display(SCREEN_WIDTH, SCREEN_HEIGHT, &Wire, -1);

// ---------- BLE ----------
#define CMD_SERVICE_UUID "6e400001-b5a3-f393-e0a9-e50e24dcca9e"
#define CMD_CHAR_UUID   "6e400002-b5a3-f393-e0a9-e50e24dcca9e"

// 指令
#define CMD_SUMMON  0x01
#define CMD_DOCK    0x02
#define CMD_STOP    0x03

volatile bool summonRequested = false;
volatile bool dockRequested   = false;
volatile bool stopRequested   = false;

// ---------- 电量 ----------
// 7.4V 电池经 2:1 分压 → 3.7V 进 ADC1；ESP32 ADC 满量程 3.3V
float readBatteryPercent() {
  long sum = 0;
  for (int i = 0; i < 16; i++) {
    sum += analogRead(PIN_VBAT);
    delay(2);
  }
  float volt = (sum / 16.0 / 4095.0) * 3.3f * 2.0f;   // 还原电池电压
  if (volt > 8.4f) volt = 8.4f;
  if (volt < 6.0f) volt = 6.0f;
  // 2S 锂电：6.0V → 0%，8.4V → 100%（线性近似，可按实测标定）
  return (volt - 6.0f) / 2.4f * 100.0f;
}

// ---------- OLED 状态显示 ----------
enum UiState { UI_IDLE, UI_MOVING, UI_ARRIVED, UI_ALERT };
UiState uiState = UI_IDLE;
uint32_t uiTick = 0;

void showBatteryBar(int x, int y, int pct) {
  display.drawRect(x, y, 22, 10, SSD1306_WHITE);
  display.fillRect(x + 22, y + 3, 2, 4, SSD1306_WHITE);
  int w = map(pct, 0, 100, 0, 18);
  display.fillRect(x + 2, y + 2, w, 6, SSD1306_WHITE);
}

void renderUi() {
  display.clearDisplay();

  int pct = (int)readBatteryPercent();
  showBatteryBar(104, 2, pct);

  switch (uiState) {
    case UI_IDLE:
      display.setTextSize(1);
      display.setTextColor(SSD1306_WHITE);
      display.setCursor(2, 2);
      display.print("IDLE");
      display.setTextSize(2);
      display.setCursor(2, 26);
      display.print(pct);
      display.setTextSize(1);
      display.print("%");
      break;

    case UI_MOVING:
      display.setTextSize(1);
      display.setCursor(2, 2);
      display.print("-> ON THE WAY");
      display.setTextSize(2);
      display.setCursor(2, 30);
      display.print(">>>");
      break;

    case UI_ARRIVED:
      display.setTextSize(2);
      display.setCursor(8, 22);
      display.print("OK");
      break;

    case UI_ALERT:
      display.setTextSize(2);
      display.setCursor(8, 22);
      display.print("!!");
      break;
  }
  display.display();
}

// ---------- BLE 回调 ----------
class ServerCallbacks : public NimBLEServerCallbacks {
  void onConnect(NimBLEServer* server, NimBLEConnInfo& connInfo) override {
    Serial.println("[BLE] 电脑已连接");
    display.setTextSize(1);
    display.setCursor(2, 50);
    display.print("PC connected");
    display.display();
  }
  void onDisconnect(NimBLEServer* server, NimBLEConnInfo& connInfo, int reason) override {
    Serial.println("[BLE] 电脑断开，恢复广播");
    server->startAdvertising();
    uiState = UI_IDLE;
  }
};

class CharacteristicCallbacks : public NimBLECharacteristicCallbacks {
  void onWrite(NimBLECharacteristic* chr, NimBLEConnInfo& connInfo) override {
    std::string v = chr->getValue();
    if (v.length() < 1) return;
    switch ((uint8_t)v[0]) {
      case CMD_SUMMON: summonRequested = true; Serial.println("[BLE] 召唤"); break;
      case CMD_DOCK:   dockRequested   = true; Serial.println("[BLE] 回座"); break;
      case CMD_STOP:   stopRequested   = true; Serial.println("[BLE] 停止"); break;
    }
  }
};

// ---------- 电机（TB6612） ----------
void setMotor(int in1, int in2, int pwmPin, int speed) {
  digitalWrite(in1, speed >= 0 ? HIGH : LOW);
  digitalWrite(in2, speed >= 0 ? LOW  : HIGH);
  analogWrite(pwmPin, constrain(abs(speed), 0, 255));
}
void drive(int sL, int sR) {
  setMotor(PIN_AIN1, PIN_AIN2, PIN_PWM_L, sL);
  setMotor(PIN_BIN1, PIN_BIN2, PIN_PWM_R, sR);
}
void motorStop() {
  drive(0, 0);
  digitalWrite(PIN_STBY, LOW);   // 进入待机，功耗降到 uA 级
}

void setup() {
  Serial.begin(115200);
  delay(200);

  // OLED
  if (!display.begin(SSD1306_SWITCHCAPVCC, OLED_ADDR)) {
    Serial.println("[OLED] 初始化失败：检查 SDA/SCL 接线，或把地址改成 0x3D");
  } else {
    display.clearDisplay();
    display.setTextColor(SSD1306_WHITE);
    display.setTextSize(1);
    display.setCursor(0, 0);
    display.println("Booting...");
    display.display();
  }

  // 引脚
  pinMode(PIN_STBY, OUTPUT);
  digitalWrite(PIN_STBY, HIGH);
  pinMode(PIN_PWM_L, OUTPUT); pinMode(PIN_AIN1, OUTPUT); pinMode(PIN_AIN2, OUTPUT);
  pinMode(PIN_PWM_R, OUTPUT); pinMode(PIN_BIN1, OUTPUT); pinMode(PIN_BIN2, OUTPUT);
  pinMode(PIN_LED, OUTPUT);
  pinMode(PIN_BUZZ, OUTPUT);
  pinMode(PIN_BTN, INPUT_PULLUP);
  analogReadResolution(12);

  // BLE
  NimBLEDevice::init("HeadphoneBot");
  NimBLEDevice::setPower(ESP_PWR_LVL_P9);
  NimBLEDevice::setMTU(247);
  NimBLEServer* server = NimBLEDevice::createServer();
  server->setCallbacks(new ServerCallbacks());
  NimBLEService* svc = server->createService(CMD_SERVICE_UUID);
  NimBLECharacteristic* chr = svc->createCharacteristic(
      CMD_CHAR_UUID, NIMBLE_PROPERTY::READ | NIMBLE_PROPERTY::WRITE);
  chr->setCallbacks(new CharacteristicCallbacks());
  server->start();

  // ---- 机器人本体初始化（省略，见方案文档第 7 节）----
  // 编码器中断 / 悬崖传感器 / 舵机 / ToF ...

  Serial.println("[BLE] HeadphoneBot 广播中，等待电脑连接");
}

void loop() {
  if (summonRequested) {
    summonRequested = false;
    uiState = UI_MOVING;
    // 接你主工程的状态机：if (state == IDLE) { state = MOVING; moveToTarget(); }
    Serial.println("[ACTION] 开始前往手边");
  }
  if (dockRequested) {
    dockRequested = false;
    uiState = UI_IDLE;
    // returnToDock();
  }
  if (stopRequested) {
    stopRequested = false;
    motorStop();
    uiState = UI_IDLE;
  }

  // OLED 刷新（10Hz 足够，别刷太快占 I2C）
  if (millis() - uiTick > 100) {
    uiTick = millis();
    renderUi();
  }
}
