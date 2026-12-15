# desktop-headphone-bot · 桌面耳机机器人

一台停在桌角的轮式耳机机器人：平时当耳机架，按下桌面按钮滑到手边；托盘空了自动回角落继续当支架。**机器人 = 支架 = 载具**，三合一。

- 底盘：ESP32 + TB6612FNG + 2×N20 编码器电机 + 万向球轮（差速驱动）
- 交互：实体按钮召唤 / 电脑摄像头挥手识别（BLE）→ 滑到手边，托盘倾斜 15° → 摘走耳机 10 秒后自动回位
- 安全：4 路红外悬崖检测、VL53L0X 前向 ToF、MPU6050、OLED 状态显示、掉电/急停蜂鸣
- 预算：约 ¥350，分 3 批采购

> 详细方案见 [`desktop-headphone-bot-plan.md`](desktop-headphone-bot-plan.md)（约 1000 行）；采购见 [`shopping_list.md`](shopping_list.md)。

## 仓库结构

```
desktop-headphone-bot/
├── desktop-headphone-bot-plan.md   完整建造方案（系统框图 / BOM / 运动学 / 状态机 / 装配）
├── shopping_list.md                分 3 批采购清单（含搜索关键词）
├── 桌面耳机机器人-第一批采购清单.docx  第一批采购清单 Word 版
├── brief-compose/                  采购清单 HTML 版
├── 3d/                             参数化 3D 模型
│   ├── build_models.py             改参数重新生成 STL（trimesh + manifold3d）
│   ├── models/                     9 个 STL + headphone_bot.glb + 预览/渲染图
│   ├── ai_concept/                 概念模型（concept.stl / .glb / 预览图）
│   ├── viewer.html                 浏览器 3D 预览
│   └── README.md                   零件表与装配顺序
├── firmware/                       ESP32 固件
│   ├── headphone_bot.ino           主固件（约 760 行，单文件）
│   ├── stage1_bench_test.ino       阶段 1 台架测试（零依赖，标定用）
│   ├── sim_motion.py               运动算法离线仿真（PC 上跑，无需硬件）
│   ├── STAGE1_GUIDE.md             阶段 1 装配与标定指南
│   └── README.md                   库依赖、引脚、开发板说明
└── vision/                         挥手召唤器（PC 侧）
    ├── gesture_sender.py           摄像头识别挥手 → BLE 通知 ESP32
    └── esp32_gesture_ble.ino       ESP32 侧 BLE 接收示例
```

## 快速开始

### 3D 模型

```bash
pip install trimesh manifold3d pillow numpy
python 3d/build_models.py
```

产物输出到 `3d/models/`，打印参数与装配顺序见 [`3d/README.md`](3d/README.md)。

### 固件

> ⚠️ 第一批到货后先烧 `firmware/stage1_bench_test.ino`：主固件依赖悬崖传感器、MPU6050、OLED、ToF、舵机，传感器未接时悬崖引脚悬空会误判坠桌并触发急停。

- 开发板：ESP32 Dev Module（建议 38 脚 DevKit V1）
- 库：NimBLE-Arduino 2.x、Adafruit SSD1306、Pololu VL53L0X
- 标定流程见 [`firmware/STAGE1_GUIDE.md`](firmware/STAGE1_GUIDE.md)

### 挥手召唤（可选）

```bash
pip install mediapipe opencv-python bleak numpy
python vision/gesture_sender.py --esp32 HeadphoneBot
```

判定条件：手在画面中上部 + 手张开 + 横向往复 ≥ 3 次；连续 4 帧确认，触发后冷却 5 秒。

## 采购分批

| 批次 | 内容 | 预算 |
|---|---|---|
| 第 1 批 | 底盘与驱动（电机、轮子、TB6612、ESP32、立柱、磁铁等） | ≈ ¥138 |
| 第 2 批 | 传感器与显示（红外、ToF、MPU6050、OLED） | ≈ ¥47 |
| 第 3 批 | 电源与执行机构（18650×2、保护板、降压、舵机、蜂鸣器、LED 等） | ≈ ¥114 |

**第 1 批没跑通（能直行）之前不要买第 2、3 批。**

## License

MIT
