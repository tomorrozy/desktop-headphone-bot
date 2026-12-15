"""
挥手召唤器 — 电脑摄像头识别挥手 → BLE 通知 ESP32 耳机机器人

依赖:
    pip install mediapipe opencv-python bleak numpy

用法:
    python gesture_sender.py --esp32 HeadphoneBot
    python gesture_sender.py --esp32 HeadphoneBot --cam 1 --debug

说明:
  · 判定条件 = 手在画面中上部 + 手张开 + 横向往复 >= 3 次
  · 连续 4 帧确认才触发，防止误触
  · 触发后 5 秒冷却
  · 实体按钮始终可用，电脑关机不影响机器人本体
"""

import argparse
import asyncio
import time
from collections import deque

import cv2
import mediapipe as mp
import numpy as np
from bleak import BleakClient

DEFAULT_ESP32 = "HeadphoneBot"

# Nordic UART 风格服务，ESP32 端用 NimBLE-Arduino 创建同名 UUID 即可对上
NUS_SERVICE = "6e400001-b5a3-f393-e0a9-e50e24dcca9e"
NUS_CHAR = "6e400002-b5a3-f393-e0a9-e50e24dcca9e"

TIP_IDS = (8, 12, 16, 20)  # 食指/中指/无名指/小指指尖


class WaveDetector:
    """挥手判定：横向往复 + 手张开 + 手悬空（排除桌面上的手）"""

    WINDOW = 1.8          # 分析窗口（秒）
    MIN_TRAVEL = 0.14     # 窗口内累计横向位移（归一化到画面宽度）
    MIN_REVERSALS = 3     # 方向反转次数
    MIN_OPEN = 1.50       # 张开度阈值（指尖到手腕距离 / 掌长）
    MAX_Y = 0.78          # 手在画面中的纵向位置，太靠下视为在桌面上

    def __init__(self):
        self.hist = deque()

    def reset(self):
        self.hist.clear()

    def feed(self, now, x, y, openness):
        self.hist.append((now, x, y))
        while self.hist and now - self.hist[0][0] > self.WINDOW:
            self.hist.popleft()

        if openness < self.MIN_OPEN or y > self.MAX_Y:
            return False

        travel = 0.0
        reversals = 0
        last_dir = 0
        for i in range(1, len(self.hist)):
            dx = self.hist[i][1] - self.hist[i - 1][1]
            if abs(dx) < 0.010:      # 忽略单帧抖动
                continue
            travel += abs(dx)
            d = 1 if dx > 0 else -1
            if d != last_dir:
                if last_dir != 0:
                    reversals += 1
                last_dir = d

        return travel >= self.MIN_TRAVEL and reversals >= self.MIN_REVERSALS


def hand_openness(lm):
    """张开度：指尖到手腕的平均距离 ÷ 掌长。握拳≈1.0，张开≈1.7~1.9"""
    wrist = np.array([lm[0].x, lm[0].y])
    palm = np.linalg.norm(np.array([lm[9].x, lm[9].y]) - wrist)
    tips = [np.array([lm[i].x, lm[i].y]) for i in TIP_IDS]
    return float(np.mean([np.linalg.norm(t - wrist) for t in tips]) / max(palm, 1e-6))


class RobotLink:
    """BLE 连接封装：自动重连，发送单字节指令"""

    def __init__(self, name):
        self.name = name
        self.client = None
        self.char = None

    async def connect(self, timeout=20.0):
        deadline = time.time() + timeout
        while time.time() < deadline:
            try:
                self.client = BleakClient(self.name, timeout=5.0)
                await self.client.connect()
                if self.client.is_connected:
                    for svc in self.client.services:
                        for ch in svc.characteristics:
                            if "write" in ch.properties or "notify" in ch.properties:
                                self.char = ch
                                break
                    uuid = self.char.uuid if self.char else "N/A"
                    print(f"[BLE] 已连接 {self.name}  特征={uuid}")
                    return True
            except Exception:
                pass
            await asyncio.sleep(1.0)
        return False

    async def send(self, data: bytes):
        if self.client is None or self.char is None:
            raise RuntimeError("BLE 未连接")
        await self.client.write_gatt_char(self.char, data)


def open_camera(index, width=640, height=480):
    """
    打开摄像头。
    index 传 "auto"（默认）时依次尝试 0..4，选第一个能真正取到帧的。
    笔记本内置摄像头通常是 0；如果还插了 USB 摄像头，可能是 1。
    """
    if str(index).lower() == "auto":
        candidates = list(range(0, 5))
    else:
        candidates = [int(index)]

    for i in candidates:
        cap = cv2.VideoCapture(i)
        if not cap.isOpened():
            cap.release()
            continue
        cap.set(cv2.CAP_PROP_FRAME_WIDTH, width)
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, height)
        ok, _ = cap.read()
        if ok:
            w = int(cap.get(cv2.CAP_PROP_FRAME_WIDTH))
            h = int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
            print(f"[CAM] 使用摄像头 index={i}  {w}x{h}")
            return cap
        cap.release()
    return None


async def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--esp32", default=DEFAULT_ESP32)
    ap.add_argument("--cam", default="auto", help="摄像头索引，默认 auto 自动探测")
    ap.add_argument("--debug", action="store_true")
    args = ap.parse_args()

    link = RobotLink(args.esp32)
    if not await link.connect():
        print("[BLE] 未连上 ESP32：识别照常运行，但不会下发指令。检查蓝牙配对 / 设备名")

    cap = open_camera(args.cam)
    if cap is None:
        print("[CAM] 打不开摄像头。检查：设备是否被占用 / Windows 隐私设置是否允许桌面应用访问摄像头")
        return

    hands = mp.solutions.hands.Hands(
        static_image_mode=False,
        max_num_hands=1,
        min_detection_confidence=0.6,
        min_tracking_confidence=0.5,
    )
    mp_draw = mp.solutions.drawing_utils

    det = WaveDetector()
    hit = 0
    cooldown_until = 0.0

    while True:
        ok, frame = cap.read()
        if not ok:
            break

        frame = cv2.flip(frame, 1)  # 镜像，操作更直觉
        h, w = frame.shape[:2]
        res = hands.process(cv2.cvtColor(frame, cv2.COLOR_BGR2RGB))
        now = time.time()
        wave = False

        if res.multi_hand_landmarks:
            lm = res.multi_hand_landmarks[0].landmark
            op = hand_openness(lm)
            x = lm[9].x
            y = lm[9].y
            wave = det.feed(now, x, y, op)
            if op < det.MIN_OPEN or y > det.MAX_Y:
                det.reset()
            if args.debug:
                mp_draw.draw_landmarks(frame, res.multi_hand_landmarks[0], hands)
                cv2.putText(frame, f"open={op:.2f} x={x:.2f} y={y:.2f}",
                            (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 220, 0), 2)
        else:
            det.reset()

        hit = hit + 1 if wave else 0
        if hit >= 4 and now > cooldown_until:
            hit = 0
            cooldown_until = now + 5.0
            det.reset()
            print(f"[手势] 检测到挥手 → 召唤   {time.strftime('%H:%M:%S')}")
            try:
                await link.send(b"\x01")
            except Exception as e:
                print("[BLE] 发送失败:", e)
            cv2.putText(frame, "WAVE!", (w // 2 - 90, 90),
                        cv2.FONT_HERSHEY_SIMPLEX, 1.2, (0, 0, 255), 3)

        cv2.putText(frame, "wave" if wave else "idle", (10, h - 20),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 220, 0) if wave else (140, 140, 140), 2)
        cv2.imshow("Wave to Summon", frame)
        if cv2.waitKey(1) & 0xFF == 27:
            break

    cap.release()
    cv2.destroyAllWindows()


if __name__ == "__main__":
    asyncio.run(main())
