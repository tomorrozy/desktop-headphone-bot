# -*- coding: utf-8 -*-
"""
桌面耳机机器人 · 参数化 3D 模型生成器
--------------------------------------------------
输出 models/*.stl（可直接切片）与 models/*.png（预览图）

依赖: pip install trimesh manifold3d pillow numpy
运行: python build_models.py

所有尺寸单位 mm，与方案文档 13.1 / 13.7 / 13.8 保持一致。
改参数即可重新生成，不需要 OpenSCAD。
"""

import os
import math
import numpy as np
import trimesh
from PIL import Image, ImageDraw

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(HERE, "models")
os.makedirs(OUT, exist_ok=True)

# =========================================================
# 参数区（改这里就能改整个模型）
# =========================================================
W, D, T = 120.0, 112.0, 3.0        # 底盘底板 / 甲板 尺寸与厚度
GROUND = 15.0                      # 底板下表面离桌高度（留 15mm 给轮子）
PLATE_Z0, PLATE_Z1 = GROUND, GROUND + T
DECK_Z0, DECK_Z1 = 57.0, 60.0      # 甲板（底盘上表面 60mm）

SKIRT_H, SKIRT_T = 6.0, 2.0        # TPU 裙边高 / 壁厚
SKIRT_LIP = 3.0                    # 裙边外翻高度

WHEEL_D, WHEEL_W = 36.0, 12.0      # N20 轮
AXLE_Z = GROUND + WHEEL_D / 2       # 18mm
TRACK = 136.0                      # 左右轮心距
WHEEL_Y = 30.0

MOTOR_X = 58.0                    # 电机中心 X（板内）
MOTOR_Y = 30.0

COL_W, COL_D = 20.0, 14.0          # 立柱截面
COL_Y = 36.0                       # 立柱中心 Y（靠后）
COL_TOP = 260.0                   # 立柱顶
ROD_D = 8.0                       # 碳纤维杆 / M8 螺杆

HOOK_Z = 220.0                     # 挂杆高度（绝对）
ARM_LEN = 38.0                     # 挂臂从前伸长度
ARM_T = 10.0
BAR_LEN = 34.0                     # 横向中鞍挂杆长度（真实头梁宽 170mm，只能搭中鞍）
BAR_R = 6.0
BAND_R = 85.0                     # 示意用头梁半径（真实头梁约 85mm）

OLED_W, OLED_H, OLED_T = 27.0, 27.0, 4.2   # 0.96" OLED 模块

# ---- 立柱顶帽（OLED 窗口）----
HEAD_W, HEAD_D, HEAD_H = 32.0, 16.0, 30.0   # 顶帽尺寸
OLED_Z = COL_TOP - 15.0                     # OLED 中心高度 245mm

CASTER_Y = -42.0
CASTER_SPAN = 18.0

CLIFF_POS = [(-50, 44), (50, 44), (-50, -44), (50, -44)]

# ---- 磁铁 / 霍尔物理停靠 ----
MAG_X, MAG_Y = 0.0, 50.0          # 机器人底板上的磁铁凹坑中心（任务帧）
MAG_R, MAG_DEPTH = 5.5, 2.0        # φ11 凹坑，深 2mm
DOCK_HALF_W = 84.0                  # 座半宽（比轮子外缘 ±74 多 10mm）
DOCK_Y0, DOCK_Y1 = -10.0, 64.0      # 座前后范围
DOCK_LOW_H = 13.0                   # 低导台高
DOCK_TALL_H = 25.0                  # 中间高挡边高
DOCK_WALL_Y = 56.0                  # 高挡边内面 = 机器人后边缘
DOCK_TALL_HALF_W = 40.0
HALL_X, HALL_Y = 0.0, 50.0          # 霍尔模块在座上的位置
HALL_POCKET_R = 6.0
HALL_POCKET_Z = 8.0                 # 沉槽底 z，模块厚 5mm → 元件面 z=13

# =========================================================
# 几何工具
# =========================================================
def box(x0, x1, y0, y1, z0, z1):
    m = trimesh.creation.box(extents=[x1 - x0, y1 - y0, z1 - z0])
    m.apply_translation([(x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2])
    return m


def cyl(cx, cy, cz, r, h, axis="z", sections=40):
    m = trimesh.creation.cylinder(radius=r, height=h, sections=sections)
    if axis == "x":
        m.apply_transform(trimesh.transformations.rotation_matrix(math.pi / 2, [0, 1, 0]))
    elif axis == "y":
        m.apply_transform(trimesh.transformations.rotation_matrix(math.pi / 2, [1, 0, 0]))
    m.apply_translation([cx, cy, cz])
    return m


def slot(cx, cy, z0, z1, length, width, axis="y"):
    """长条孔：length 沿 axis 方向"""
    if axis == "y":
        return box(cx - width / 2, cx + width / 2, cy - length / 2, cy + length / 2, z0, z1)
    return box(cx - length / 2, cx + length / 2, cy - width / 2, cy + width / 2, z0, z1)


def diff(base, tools):
    for t in tools:
        base = base.difference(t)
    return base


def save(mesh, name):
    path = os.path.join(OUT, name + ".stl")
    mesh.export(path)
    print(f"  [STL] {name}.stl  ({len(mesh.faces)} faces)")
    return path


# =========================================================
# 1) 底盘底板
# =========================================================
def build_chassis_plate():
    m = box(-W / 2, W / 2, -D / 2, D / 2, PLATE_Z0, PLATE_Z1)
    tools = []

    # 电机安装：每侧 1 个 26(Y) × 7(X) 调节长槽 + 2 个 M2.5 定位孔
    for sx in (-1, 1):
        tools.append(slot(sx * MOTOR_X, MOTOR_Y, PLATE_Z0 - 1, PLATE_Z1 + 1, 26, 7, "y"))
        for dy in (-13, 13):
            tools.append(cyl(sx * MOTOR_X, MOTOR_Y + dy, (PLATE_Z0 + PLATE_Z1) / 2,
                             1.4, 6, "z"))

    # 球轮支架 2 × M3，间距 18mm
    for dx in (-CASTER_SPAN / 2, CASTER_SPAN / 2):
        tools.append(cyl(dx, CASTER_Y, (PLATE_Z0 + PLATE_Z1) / 2, 1.7, 6, "z"))

    # 立柱底座 4 × M3
    for dx in (-11, 11):
        for dy in (-8, 8):
            tools.append(cyl(dx, COL_Y + dy, (PLATE_Z0 + PLATE_Z1) / 2, 1.7, 6, "z"))

    # 电池绑带槽 2 条（横向 46mm）
    for y in (-24, -6):
        tools.append(box(-26, 26, y - 1.6, y + 1.6, PLATE_Z0 - 1, PLATE_Z1 + 1))

    # 走线孔 2 × φ8
    for x in (-34, 34):
        tools.append(cyl(x, -50, (PLATE_Z0 + PLATE_Z1) / 2, 4.2, 6, "z"))

    # 编码器/主控板固定孔 4 × M2.5
    for x in (-20, 20):
        for y in (44, 52):
            tools.append(cyl(x, y, (PLATE_Z0 + PLATE_Z1) / 2, 1.3, 6, "z"))

    # 磁铁凹坑（底面往上挖 MAG_DEPTH，磁铁磁面朝下齐平底面）
    tools.append(cyl(MAG_X, MAG_Y, PLATE_Z0 + MAG_DEPTH / 2.0, MAG_R,
                     MAG_DEPTH + 2, "z", sections=48))

    return diff(m, tools)


# =========================================================
# 2) 甲板（底盘上表面）
# =========================================================
def build_chassis_deck():
    m = box(-W / 2, W / 2, -D / 2, D / 2, DECK_Z0, DECK_Z1)
    tools = []

    # 立柱底座 4 × M3
    for dx in (-11, 11):
        for dy in (-8, 8):
            tools.append(cyl(dx, COL_Y + dy, (DECK_Z0 + DECK_Z1) / 2, 1.7, 6, "z"))

    # 悬崖传感器 4 组，每组 2 个 M2.5（间距 11mm，沿 Y）
    for cx, cy in CLIFF_POS:
        for dy in (-5.5, 5.5):
            tools.append(cyl(cx, cy + dy, (DECK_Z0 + DECK_Z1) / 2, 1.3, 6, "z"))

    # 电池/主控仓走线孔
    tools.append(cyl(0, 20, (DECK_Z0 + DECK_Z1) / 2, 7, 6, "z"))

    # 传感器/按钮线缆槽（前后走线口）
    tools.append(box(-W / 2, -W / 2 + 2, -20, 20, DECK_Z0, DECK_Z1))
    tools.append(box(W / 2 - 2, W / 2, -20, 20, DECK_Z0, DECK_Z1))

    return diff(m, tools)


# =========================================================
# 3) TPU 裙边（防坠桌）
# =========================================================
def build_skirt():
    outer = box(-W / 2, W / 2, -D / 2, D / 2, PLATE_Z0, PLATE_Z0 + SKIRT_H)
    inner = box(-W / 2 + SKIRT_T, W / 2 - SKIRT_T,
                -D / 2 + SKIRT_T, D / 2 - SKIRT_T,
                PLATE_Z0 - 1, PLATE_Z0 + SKIRT_H + 1)
    m = outer.difference(inner)

    # 底部外翻 45° 斜边（柔性挡边）
    lip_out = box(-W / 2 - SKIRT_LIP, W / 2 + SKIRT_LIP, -D / 2 - SKIRT_LIP, D / 2 + SKIRT_LIP,
                  PLATE_Z0 - 0.1, PLATE_Z0 + 0.6)
    lip_in = box(-W / 2 + SKIRT_T - SKIRT_LIP, W / 2 - SKIRT_T + SKIRT_LIP,
                 -D / 2 + SKIRT_T - SKIRT_LIP, D / 2 - SKIRT_T + SKIRT_LIP,
                 PLATE_Z0 - 1, PLATE_Z0 + 1.1)
    lip = lip_out.difference(lip_in)
    m = m.union(lip)

    # 4 个 M2.5 固定耳
    tabs = []
    for cx, cy in [(-W / 2 + 6, D / 2 - 6), (W / 2 - 6, D / 2 - 6),
                   (-W / 2 + 6, -D / 2 + 6), (W / 2 - 6, -D / 2 + 6)]:
        t = cyl(cx, cy, PLATE_Z0 + SKIRT_H - 1.5, 1.4, 5, "z")
        tabs.append(t)
    for t in tabs:
        m = m.union(t)
    return m


# =========================================================
# 4) 立柱底座（法兰）
# =========================================================
def build_column_base():
    m = box(-COL_W / 2, COL_W / 2, COL_Y - COL_D / 2, COL_Y + COL_D / 2,
            DECK_Z1, DECK_Z1 + 16)
    tools = []

    # 底面 4 × M3 通孔
    for dx in (-11, 11):
        for dy in (-8, 8):
            tools.append(cyl(dx, COL_Y + dy, DECK_Z1 + 1, 1.7, 6, "z"))

    # 中央竖向 φ8.2 孔（碳杆从这里插进去）
    tools.append(cyl(0, COL_Y, DECK_Z1 + 8, ROD_D / 2 + 0.2, 20, "z"))

    return diff(m, tools)


# =========================================================
#  5) 立柱顶帽（OLED 窗口）
# =========================================================
def build_column_top():
    """32 × 16 × 30mm 顶帽，OLED 竖插在正面凹槽里，屏幕朝前"""
    top = COL_TOP
    m = box(-HEAD_W / 2, HEAD_W / 2, COL_Y - HEAD_D / 2, COL_Y + HEAD_D / 2,
            top - HEAD_H, top)
    tools = []

    # 底部竖向 φ8.2 孔接碳杆
    tools.append(cyl(0, COL_Y, top - HEAD_H / 2, ROD_D / 2 + 0.2, HEAD_H + 4, "z"))

    # 正面 OLED 凹槽：27.4(W) × 27.4(H) × 4.4 深
    tools.append(box(-13.7, 13.7, COL_Y - HEAD_D / 2 - 1, COL_Y - HEAD_D / 2 + 4.4,
                     top - 28, top - 0.6))

    return diff(m, tools)


# =========================================================
#  5e) 停靠座：U 形停车位 + 霍尔模块沉槽
# =========================================================
def build_dock():
    """停车座：两条侧导轨 + 后部低台 + 中间高挡边，台面嵌霍尔模块"""
    parts = [
        box(-DOCK_HALF_W, DOCK_HALF_W, 46.0, DOCK_Y1, 0, DOCK_LOW_H),
        box(-DOCK_TALL_HALF_W, DOCK_TALL_HALF_W, DOCK_WALL_Y, DOCK_Y1,
            DOCK_LOW_H, DOCK_TALL_H),
        box(DOCK_HALF_W - 8, DOCK_HALF_W, DOCK_Y0, 46.0, 0, DOCK_LOW_H),
        box(-DOCK_HALF_W, -DOCK_HALF_W + 8, DOCK_Y0, 46.0, 0, DOCK_LOW_H),
    ]
    m = trimesh.util.concatenate(parts)
    hole = cyl(HALL_X, HALL_Y, (HALL_POCKET_Z + DOCK_LOW_H) / 2.0,
               HALL_POCKET_R, DOCK_LOW_H - HALL_POCKET_Z + 0.4, "z", sections=48)
    return m.difference(hole)



def build_headphone_arm():
    # 夹环：套在 φ8 碳杆上，Y 向开缝 + X 向 M2 紧定螺钉
    collar = cyl(0, COL_Y, HOOK_Z, ROD_D / 2 + 1.6, 12, "z")
    slit = box(-8, 8, COL_Y - 1.2, COL_Y + 1.2, HOOK_Z - 7, HOOK_Z + 7)
    collar = collar.difference(slit)
    screw = cyl(0, COL_Y, HOOK_Z, 1.1, 14, "x")
    collar = collar.difference(screw)

    # 挂臂：从前伸
    arm = box(-7, 7, COL_Y - COL_D / 2 - ARM_LEN, COL_Y - COL_D / 2,
              HOOK_Z - ARM_T / 2, HOOK_Z + ARM_T / 2)
    fillet = cyl(0, COL_Y - COL_D / 2, HOOK_Z, 9, ARM_T, "z")
    arm = arm.union(fillet)

    # 横向挂杆（圆棒），两端挡片
    bar_y = COL_Y - COL_D / 2 - ARM_LEN + 6
    bar = cyl(0, bar_y, HOOK_Z, BAR_R, BAR_LEN, "x")
    for s in (-1, 1):
        bar = bar.union(cyl(s * (BAR_LEN / 2 - 2), bar_y, HOOK_Z, BAR_R + 1.6, 4, "x"))

    # 中间 V 形凹槽：头梁搭在这里（真实头梁宽 170mm，只能骑在中鞍上）
    v = box(-13, 13, bar_y - 4, bar_y + 4, HOOK_Z + BAR_R - 2.4, HOOK_Z + BAR_R + 1)

    m = collar.union(arm).union(bar)
    return m.difference(v)


# =========================================================
# 7) 球轮支架
# =========================================================
def build_caster_bracket():
    m = box(-12, 12, CASTER_Y - 10, CASTER_Y + 10, PLATE_Z1, PLATE_Z1 + 9)
    tools = []
    for dx in (-CASTER_SPAN / 2, CASTER_SPAN / 2):
        tools.append(cyl(dx, CASTER_Y, PLATE_Z1 + 4, 1.7, 8, "z"))
    # 球轮杯：φ17 沉孔
    tools.append(cyl(0, CASTER_Y, PLATE_Z1 + 4.5, 8.5, 9, "z"))
    return diff(m, tools)


# =========================================================
# 8) OLED 保护窗（深色亚克力/云母片，压在 OLED 前面防刮）
# =========================================================
def build_oled_window():
    top = COL_TOP
    m = box(-14.5, 14.5, COL_Y - HEAD_D / 2 - 1.2, COL_Y - HEAD_D / 2 - 0.2,
            OLED_Z - OLED_H / 2 - 0.8, OLED_Z + OLED_H / 2 + 0.8)
    return m


# =========================================================
# 渲染（painter's algorithm + 平面着色）
# =========================================================
def render(parts, path, size=1000, title=None, yaw_deg=38, pitch_deg=24):
    """parts: [(mesh, (r,g,b)), ...]  —— 简化正交投影 + 平面着色"""
    yaw, pitch = math.radians(yaw_deg), math.radians(pitch_deg - 90.0)
    Rz = trimesh.transformations.rotation_matrix(yaw, [0, 0, 1])
    Rx = trimesh.transformations.rotation_matrix(pitch, [1, 0, 0])
    R = (Rz @ Rx)[:3, :3]
    light = np.array([-0.40, -0.50, 0.76])
    light /= np.linalg.norm(light)

    all_v, all_f, all_c = [], [], []
    off = 0
    for mesh, color in parts:
        v = np.asarray(mesh.vertices) @ R.T
        f = np.asarray(mesh.faces) + off
        all_v.append(v)
        all_f.append(f)
        all_c.append(np.tile(np.array(color, dtype=float), (len(mesh.faces), 1)))
        off += len(v)

    if not all_v:
        return
    V = np.vstack(all_v)
    F = np.vstack(all_f)
    C = np.vstack(all_c)

    xs, ys = V[:, 0], V[:, 1]
    minx, maxx = xs.min(), xs.max()
    miny, maxy = ys.min(), ys.max()
    span = max(maxx - minx, maxy - miny) * 1.14
    cx, cy = (minx + maxx) / 2, (miny + maxy) / 2
    sc = size / span
    sx = (V[:, 0] - cx) * sc + size / 2
    sy = size / 2 - (V[:, 1] - cy) * sc

    p0, p1, p2 = V[F[:, 0]], V[F[:, 1]], V[F[:, 2]]
    n = np.cross(p1 - p0, p2 - p0)
    ln = np.linalg.norm(n, axis=1, keepdims=True)
    n = n / np.maximum(ln, 1e-9)
    # 法线统一朝向相机，避免三角面明暗不一致
    flip = (n @ np.array([0, 0, 1.0])) < 0
    n[flip] *= -1
    shade = 0.34 + 0.66 * np.clip(n @ light, 0, 1)
    zavg = (p0[:, 2] + p1[:, 2] + p2[:, 2]) / 3.0
    order = np.argsort(zavg)          # z 小 = 远，先画

    img = Image.new("RGB", (size, size), (247, 246, 243))
    dr = ImageDraw.Draw(img)
    for i in order:
        pts = [(sx[F[i, 0]], sy[F[i, 0]]),
               (sx[F[i, 1]], sy[F[i, 1]]),
               (sx[F[i, 2]], sy[F[i, 2]])]
        col = C[i] * shade[i]
        dr.polygon(pts, fill=tuple(int(max(0, min(255, c))) for c in col))
    if title:
        dr.text((16, 14), title, fill=(90, 90, 88))
    img.save(path)
    print(f"  [PNG] {os.path.basename(path)}")


def build_headphone_ghost(bar_y):
    """示意用耳机：头梁骑在中鞍上，两只耳罩垂在两侧"""
    parts = []
    center_z = HOOK_Z + BAR_R - BAND_R
    segs = 18
    for k in range(segs):
        t0 = math.pi * k / segs
        t1 = math.pi * (k + 1) / segs
        tm = (t0 + t1) / 2
        x = BAND_R * math.cos(tm)
        z = center_z + BAND_R * math.sin(tm)
        p0 = (BAND_R * math.cos(t0), center_z + BAND_R * math.sin(t0))
        p1 = (BAND_R * math.cos(t1), center_z + BAND_R * math.sin(t1))
        mid = np.array([(p0[0] + p1[0]) / 2, 0, (p0[1] + p1[1]) / 2])
        d = np.array([p1[0] - p0[0], 0, p1[1] - p0[1]])
        ln = np.linalg.norm(d)
        seg = trimesh.creation.cylinder(radius=4.0, height=ln * 1.15, sections=12)
        alpha = math.atan2(d[0], d[2])          # 在 XZ 平面内旋转
        seg.apply_transform(trimesh.transformations.rotation_matrix(alpha, [0, 1, 0]))
        seg.apply_translation([mid[0], bar_y, mid[2]])
        parts.append(seg)
    for s in (-1, 1):
        cup = cyl(s * BAND_R, bar_y, center_z + 12, 25, 15, "x")
        parts.append(cup)
    return parts



# =========================================================
# z-buffer 渲染器（正确处理前后遮挡）
# =========================================================
def render_zbuf(parts, path, size=1000, title=None, yaw_deg=38, pitch_deg=24,
                 zoom=1.0, focus=None):
    """parts: [(mesh, (r,g,b)), ...]  focus=(x,y,z) 视点中心"""
    yaw, pitch = math.radians(yaw_deg), math.radians(pitch_deg - 90.0)
    Rz = trimesh.transformations.rotation_matrix(yaw, [0, 0, 1])
    Rx = trimesh.transformations.rotation_matrix(pitch, [1, 0, 0])
    R = (Rz @ Rx)[:3, :3]
    light = np.array([-0.40, -0.50, 0.76]); light /= np.linalg.norm(light)

    all_v, all_f, all_c = [], [], []
    off = 0
    for mesh, color in parts:
        v = np.asarray(mesh.vertices) @ R.T
        f = np.asarray(mesh.faces) + off
        all_v.append(v); all_f.append(f)
        all_c.append(np.tile(np.array(color, dtype=float), (len(mesh.faces), 1)))
        off += len(v)
    V = np.vstack(all_v); F = np.vstack(all_f); C = np.vstack(all_c)

    if focus is None:
        cx = (V[:,0].min()+V[:,0].max())/2; cy = (V[:,1].min()+V[:,1].max())/2
    else:
        fv = np.array(focus) @ R.T
        cx, cy = fv[0], fv[1]
    span = max(V[:,0].max()-V[:,0].min(), V[:,1].max()-V[:,1].min()) * 1.12 / zoom
    sc = size / span
    sx = (V[:,0]-cx)*sc + size/2
    sy = size/2 - (V[:,1]-cy)*sc

    zbuf = np.full((size, size), -1e18)
    img = np.zeros((size, size, 3), dtype=np.uint8)
    img[:,:] = (247, 246, 243)

    p0, p1, p2 = V[F[:,0]], V[F[:,1]], V[F[:,2]]
    n = np.cross(p1-p0, p2-p0)
    n /= np.maximum(np.linalg.norm(n, axis=1, keepdims=True), 1e-9)
    flip = (n @ np.array([0,0,1.0])) < 0
    n[flip] *= -1
    shade = 0.36 + 0.64*np.clip(n @ light, 0, 1)
    cols = np.clip(C * shade[:,None], 0, 255).astype(np.uint8)

    for i in range(len(F)):
        x0,x1,x2 = sx[F[i,0]], sx[F[i,1]], sx[F[i,2]]
        y0,y1,y2 = sy[F[i,0]], sy[F[i,1]], sy[F[i,2]]
        minx = max(int(min(x0,x1,x2)), 0); maxx = min(int(max(x0,x1,x2))+1, size)
        miny = max(int(min(y0,y1,y2)), 0); maxy = min(int(max(y0,y1,y2))+1, size)
        if minx >= maxx or miny >= maxy: continue
        den = (y1-y2)*(x0-x2) + (x2-x1)*(y0-y2)
        if abs(den) < 1e-12: continue
        xs = np.arange(minx, maxx)+0.5; ys = np.arange(miny, maxy)+0.5
        gx, gy = np.meshgrid(xs, ys)
        l1 = ((y1-y2)*(gx-x2) + (x2-x1)*(gy-y2)) / den
        l2 = ((y2-y0)*(gx-x2) + (x0-x2)*(gy-y2)) / den
        l3 = 1.0 - l1 - l2
        m = (l1 >= -1e-6) & (l2 >= -1e-6) & (l3 >= -1e-6)
        if not m.any(): continue
        z = l1*V[F[i,0],2] + l2*V[F[i,1],2] + l3*V[F[i,2],2]
        sub = zbuf[miny:maxy, minx:maxx]
        upd = m & (z > sub)
        if not upd.any(): continue
        sub[upd] = z[upd]
        region = img[miny:maxy, minx:maxx]
        region[upd] = cols[i]

    Image.fromarray(img).save(path)
    print(f"  [PNG] {os.path.basename(path)}  (z-buffer)")

# =========================================================
# 主流程
# =========================================================
if __name__ == "__main__":
    print("生成 3D 模型 ...")
    plate = build_chassis_plate()
    deck = build_chassis_deck()
    skirt = build_skirt()
    col_base = build_column_base()
    head = build_column_top()
    arm = build_headphone_arm()
    caster = build_caster_bracket()
    win = build_oled_window()
    dock = build_dock()

    save(plate, "chassis_plate")
    save(deck, "chassis_deck")
    save(skirt, "chassis_skirt_TPU")
    save(col_base, "column_base")
    save(head, "column_top")
    save(arm, "headphone_arm")
    save(caster, "caster_bracket")
    save(win, "oled_window")
    save(dock, "dock_base")

    # ---------- 装配预览 ----------
    wheels = []
    for s in (-1, 1):
        w = cyl(s * (TRACK / 2), WHEEL_Y, AXLE_Z, WHEEL_D / 2, WHEEL_W, "x")
        wheels.append(w)
    caster_ball = cyl(0, CASTER_Y, PLATE_Z1 + 2, 8, 8, "z")

    rod = cyl(0, COL_Y, (DECK_Z1 + COL_TOP) / 2, ROD_D / 2, COL_TOP - DECK_Z1, "z")
    bar_y = COL_Y - COL_D / 2 - ARM_LEN + 6
    oled = box(-OLED_W / 2, OLED_W / 2, COL_Y - HEAD_D / 2, COL_Y - HEAD_D / 2 + OLED_T,
               OLED_Z - OLED_H / 2, OLED_Z + OLED_H / 2)
    batt = box(-38, 38, -34, 6, PLATE_Z1 + 2, PLATE_Z1 + 20)
    pcb = box(-26, 26, 12, 44, PLATE_Z1 + 2, PLATE_Z1 + 6)

    hp = build_headphone_ghost(bar_y)

    common = [
        (plate, (214, 226, 244)),
        (skirt, (240, 226, 200)),
        (col_base, (150, 199, 232)),
        (head, (150, 199, 232)),
        (arm, (120, 190, 235)),
        (caster, (150, 199, 232)),
        (rod, (60, 60, 58)),
        (oled, (20, 26, 38)),
        (caster_ball, (120, 120, 118)),
    ] + [(w, (60, 62, 66)) for w in wheels]

    render(common + [(deck, (180, 209, 240))] + [(p, (96, 96, 94)) for p in hp],
           os.path.join(OUT, "preview_assembly.png"), 1000,
           "Desktop Headphone Bot - assembly (with headphones)")
    render(common + [(batt, (196, 120, 110)), (pcb, (120, 180, 120))] + [(p, (96, 96, 94)) for p in hp],
           os.path.join(OUT, "preview_cutaway.png"), 1000,
           "Cutaway - deck removed (battery + mainboard)")
    render([(head, (150, 199, 232)), (rod, (60, 60, 58)),
            (oled, (20, 26, 38))],
           os.path.join(OUT, "preview_head.png"), 820,
           "Column top / OLED", yaw_deg=16, pitch_deg=10)
    render([(plate, (214, 226, 244)), (skirt, (240, 226, 200))] +
           [(w, (60, 62, 66)) for w in wheels] + [(caster_ball, (120, 120, 118))],
           os.path.join(OUT, "preview_chassis.png"), 820,
           "Chassis (bottom plate + skirt + wheels)", yaw_deg=0, pitch_deg=62)
    render_zbuf([(dock, (214, 226, 244))],
                os.path.join(OUT, "render_dock.png"), 1000,
                yaw_deg=40, pitch_deg=38, zoom=0.5, focus=(0, 26, 12))
    # 机器人倒着滑进座（只画底盘后半段示意）
    rear = box(-60, 60, 30, 56, 15, 18)
    hall = cyl(0, 50, 15, 5.5, 2, "z", sections=32)
    render_zbuf([(dock, (214, 226, 244)), (rear, (180, 209, 240)),
                 (hall, (60, 62, 66))],
                os.path.join(OUT, "render_dock_docked.png"), 1000,
                yaw_deg=44, pitch_deg=28, zoom=0.6, focus=(0, 34, 12))

    # ---------- z-buffer 高质量渲染 ----------
    render_zbuf(common + [(deck, (180, 209, 240))] + [(p, (96, 96, 94)) for p in hp],
                os.path.join(OUT, "render_assembly.png"), 1100,
                yaw_deg=36, pitch_deg=22)
    render_zbuf([(head, (150, 199, 232)), (rod, (60, 60, 58)),
                 (oled, (20, 26, 38))],
                os.path.join(OUT, "render_head.png"), 1000,
                yaw_deg=14, pitch_deg=8, zoom=2.6, focus=(0, COL_Y - HEAD_D/2, OLED_Z))

    # ---------- 导出可旋转 GLB ----------
    scene = trimesh.Scene()
    for mesh, color in common + [(deck, (180, 209, 240))] + [(p, (96, 96, 94)) for p in hp]:
        m = mesh.copy()
        m.visual.face_colors = np.tile(np.array(list(color) + [255], dtype=np.uint8),
                                       (len(m.faces), 1))
        scene.add_geometry(m, node_name=os.path.basename(str(scene.geometry.__len__())))
    glb = os.path.join(OUT, "headphone_bot.glb")
    scene.export(glb)
    print(f"  [GLB] headphone_bot.glb")

    print("完成。STL 在 models/ 目录。")
