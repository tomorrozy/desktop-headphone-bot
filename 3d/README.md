# 桌面耳机机器人 · 3D 模型

参数化生成，**改参数即可重新出模型**，不需要 OpenSCAD。

```bash
pip install trimesh manifold3d pillow numpy
python build_models.py
```

输出在 `models/`：

| 文件 | 说明 | 打印建议 |
|---|---|---|
| `chassis_plate.stl` | 底盘底板 120×112×3 | PLA，0.2mm 层高 |
| `chassis_deck.stl` | 甲板（底盘上表面，z=57–60） | PLA |
| `chassis_skirt_TPU.stl` | 防坠桌裙边，高 6mm | **TPU**，或 PETG 柔性料 |
| `column_base.stl` | 立柱底座法兰（碳杆插座 + 4×M3） | PLA |
| `column_top.stl` | 立柱顶帽 32×16×30，正面 27×27 OLED 凹槽 | PLA |
| `headphone_arm.stl` | 挂臂 + 中鞍挂杆（夹环式，夹 φ8 碳杆） | PLA，0.15mm 层高 |
| `caster_bracket.stl` | 球轮支架（φ17 球杯） | PLA |
| `oled_window.stl` | OLED 保护窗（深色亚克力 0.8mm） | 亚克力切割或薄壁打印 |
| `dock_base.stl` | 停靠座 168×74×25（U 形导轨 + 后挡边 + 霍尔沉槽） | PLA，0.2mm |

预览图：`preview_assembly.png` / `preview_cutaway.png`（去甲板剖视）/ `preview_head.png`（顶帽细节）/ `preview_chassis.png`（底盘俯视）

z-buffer 高质量渲染：`render_assembly.png` / `render_head.png` / `render_dock.png` / `render_dock_docked.png`
可旋转 3D：`headphone_bot.glb`

---

## 装配顺序

```
1  底板 + 电机 + 电池 + 主控 + 编码器板
2  4 根 M3×40 尼龙柱 立起甲板
3  碳杆 φ8 插入 column_base（底座 4×M3 拧到底板/甲板）
   碳杆顶段插入 column_top
4  headphone_arm 夹环卡在碳杆 z=220 处，拧 M2 紧定螺钉
5  OLED 板插入 column_top 正面凹槽，上 oled_cover
6  底板后部 φ11×2 凹坑里贴磁铁（磁面朝下）
7  裙边（TPU）套到底板四周
7  球轮支架装到底板前部，球轮压入 φ17 球杯
```

## 关键尺寸（与方案文档 13.1 一致）

| 部件 | 位置（距桌面） |
|---|---|
| 轮底 | 0 |
| 底板上表面 | 18mm |
| 甲板上表面 | 60mm |
| **挂杆（中鞍）** | **220mm** |
| 耳机头梁最高点 | ~253mm |
| 立柱顶 | 260mm |
| OLED 顶 | ~258mm |
| **限高** | **300mm，余量 37mm** ✓ |

## 打印注意

- **裙边必须用 TPU**。PLA 裙边是硬的，撞到桌沿时耳机会连着机器一起翻。TPU 打印时把外翻唇边朝下、不加支撑。
- `headphone_arm` 夹环开口方向朝后（+Y），装上碳杆后再拧 M2 螺钉。
- 甲板和底板之间用 4 根 **M3×40 尼龙柱**，不要用金属柱——金属导体会让 2.4GHz 的 BLE 和 WiFi 受干扰。
- 电机线从底板后侧的 φ8 走线孔过，甲板后侧也开了对应的缺口。

## 电机安装孔

底板上每侧有一个 **26(Y) × 7(X) 的长条调节孔**，外加上下两个 M2.5 定位孔。不同厂家的 N20 电机安装孔间距不一样，这个长条孔是为了适配不同电机并做侧向微调——**先不拧死，装上轮子后调电机位置让轮子与地面平行**。

## 如果要改

`build_models.py` 顶部「参数区」是唯一的尺寸来源。改完重跑即可，STL 会覆盖更新。

---

## 阶段 1 只打这 5 件

| 零件 | 材料 | 参数 | 用量 |
|---|---|---|---|
| `chassis_plate` | PLA | 0.2mm / 15% 填充 / 无支撑 | ~47g |
| `chassis_deck` | PLA | 同上 | ~49g |
| `chassis_skirt_TPU` | **TPU** | 0.2mm / 15% / 唇边朝下 / 无支撑 | ~8g |
| `caster_bracket` | PLA | 同上 | ~3g |
| `dock_base` | PLA | 同上 | ~72g |

合计约 180g PLA + 8g TPU。

**先只打 `chassis_plate` + `caster_bracket`**（10 分钟），装上电机先验证能转。

TPU 裙边：喷胶水或用低粘胶带防粘床，层高别超 0.25mm。
