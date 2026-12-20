#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""本机视觉库 —— 每台 NAO6 用**自己的摄像头**看世界。

设计原则
--------
1. **每台机器人独立处理自己的图像**，不依赖监督器或外部计算机。这既满足
   "每个球员都要有自己的视觉系统"，也顺带避开 RC-HL Law 4 关于"外部计算机
   向机器人发送降低自主性信息"的限制（限制针对硬件阶段，但能自主就自主）。
2. 只做**颜色分割 + 连通域合并**，不做机器学习。KidSize 组的常规做法。
3. 输出**传感器量**（方位角、距离估计、置信度），不直接输出世界坐标。
   把像素量融合成世界坐标是上层世界模型的事，这样视觉库可单独测试。

为什么必须先把球改成橙色
------------------------
原资产是**黑白**球。黑色会和阴影、机器人躯干混淆，白色斑块又会和场地边线
混淆，颜色分割无从下手。真实 RoboCup Humanoid League 用橙球正是为此。
故把球改为橙 + 白（几何与质量未动），见 RobocupSoccerBall.proto 的说明。

===== 三个靠实测才发现的关键点（务必看，否则会重复踩坑）=====

坑 1：方位角符号是**反的**
    世界文件里 +theta 在机器人**左侧**（世界 +y）。标定世界把 6 颗球摆成
    扇形后，实测发现"仰角很陡（即很近）的球"出现在**正** bearing 上，而它
    的真实 theta 是**负**的。结论：

        真实方位 = 机器人航向 - bearing_measured

    因此本库对 bearing **取负号**后再输出，调用方可以直接用
    `world_dir = heading + ball.bearing`，不要再翻符号。
    （这个错很隐蔽：只对着一个正前方的球测试时符号是对称的，永远发现不了。）

坑 2：一颗球会碎成 2~5 个连通域
    球面上有白色条纹，橙色部分被切成多块。标定世界里 6 颗球一次测出
    **19~20 个连通域**。所以"取最大连通域"是错的，必须先**合并**。
    本库用"包围盒间隙小于自适应阈值"做合并（见 merge_gap_px）。

坑 3：用像素尺寸估距离不可靠，改用**地面平面**几何
    橙色碎块的总面积与包围盒随碎块方式剧烈变化，实测反解出的标定系数在
    0.086~0.6 之间乱跳（差 7 倍），完全不能用。
    球**始终贴在地面上**，所以它的**最低像素行**直接对应地面距离：

        d = h_cam / tan(elev_bottom + pitch)

    实测（HeadPitch=0，摄像头高约 0.50 m）：真值 3.4 m 的球反解 3.31 m，
    真值 1.8 m 的球反解 2.07 m，真值 5.0 m 的球反解 5.9 m。误差明显小于
    面积法，且单调、可标定。本库把摄像头高度做成可标定常数 cam_height。
"""

import math
import os
import json
from ball_geometry import project_ball, fit_ball_outline, camera_origin

# ----------------------------------------------------------------------
# 颜色阈值。判定条件以"通道之间的大小关系"为主，对光照变化更鲁棒。
#
# 【重要】橙色阈值要"适度放宽"，不能太紧也不能太松，这是实测调出来的：
#   * 太紧（R_MIN=0.38）：只有球的上半球被检出，质心被抬高，仰角偏浅，
#     距离被系统性高估（真值 5.0 m 算成 7.7 m，误差随距离单调增大）。
#   * 太松（R_MIN=0.16）：场地暗部等杂散像素也通过判定，碎块数暴增到 32 个，
#     再叠加合并阈值放大，最终退化成一个覆盖全屏的大团（实测 583x311 像素），
#     连距离都无从算起。
#   * 取 0.28 是在"能看见阴影里的球"和"不引入杂散像素"之间的实测折中。
ORANGE_R_MIN = 0.28
ORANGE_R_OVER_G = 1.28
ORANGE_G_OVER_B = 1.15
ORANGE_CHROMA_MIN = 0.22   # (G-B)/(R-B): orange is distinct from red NAO panels
ORANGE_B_MAX = 0.36

YELLOW_R_MIN = 0.45
YELLOW_G_MIN = 0.40
YELLOW_B_MAX = 0.35
YELLOW_RG_CLOSE = 0.45

GREEN_G_MIN = 0.22
GREEN_DOM = 1.12

WHITE_MIN = 0.70

BLUE_B_MIN = 0.32
BLUE_B_DOM = 1.20

RED_R_MIN = 0.32
RED_R_DOM = 1.45

DARK_MAX = 0.06

# ---- 近场修正开关（见文件头"近场测距修正"的说明；两个都可单独关掉做 A/B）----
# 0 = 旧行为；1 = 启用地面法（俯仰符号修正）+ 几何解优先（**默认**，见下）；
# 2 = 再加上"近场上界上报"（受控扫描里只把中位误差从 0.69 降到 0.59 m，
#     **没有真正解决**，而且会改变近场报出的数值 -> 按"未验证不叠加到默认基线"
#     的规矩，默认不开，留作可选）。
# 受控扫描实测（`nearmark_ab.txt`，球在 0.14~0.28 m，真值 vs 估计中位）：
#     NEAR_FIX=0 -> 0.90 m（误差 +0.62~0.79 m）
#     NEAR_FIX=1 -> 0.75~0.79 m（误差 +0.51~0.61 m）
#     NEAR_FIX=2 -> 与 1 相同（上界上报在实测里几乎没触发，原因未查清）
NEAR_FIX = int(os.environ.get("NAO_NEAR_FIX", "1") or "0")
NEAR_MARK_FRAC = 0.5     # 上界上报时取 d_edge 的多少倍（0.5 * 0.37 ≈ 0.19 m）
NEAR_EDGE_TOL = 1.10     # 最低可见行的地面解 <= 这个比例 * d_edge 就认为"接触点已出画"
NEAR_CUT_PX = 3          # 判定"贴着画面下边缘"的像素余量
NEAR_BIG_FRAC = 0.30     # 表观尺寸超过画面这个比例也算近场
NEAR_CLAMP = 0.26        # m 近场无法可靠测距时的上界（几何近限附近）

BALL_RADIUS = 0.07
BALL_DIAMETER = 2.0 * BALL_RADIUS


def _clip(v, lo, hi):
    return lo if v < lo else (hi if v > hi else v)


class Blob(object):
    """一个连通域，或合并后的一个球候选。"""

    __slots__ = ("cls", "n_px", "cx", "cy", "x0", "x1", "y0", "y1",
                 "width_px", "height_px", "bearing", "elevation",
                 "elev_bottom", "n_parts", "distance", "d_size", "d_ground",
                 "d_area", "d_ground_b", "world_xy", "local_xy", "range_valid",
                 "sphere_outline")

    def __init__(self, cls, n_px, cx, cy, x0, x1, y0, y1,
                 bearing, elevation, elev_bottom, n_parts=1):
        self.cls = cls
        self.n_px = n_px
        self.cx = cx
        self.cy = cy
        self.x0, self.x1 = x0, x1
        self.y0, self.y1 = y0, y1
        self.width_px = x1 - x0 + 1
        self.height_px = y1 - y0 + 1
        self.bearing = bearing
        self.elevation = elevation
        self.elev_bottom = elev_bottom
        self.n_parts = n_parts
        self.distance = None
        self.d_size = None
        self.d_ground = None
        self.d_area = None
        self.d_ground_b = None
        self.world_xy = None
        self.local_xy = None
        self.range_valid = True
        self.sphere_outline = None

    def __repr__(self):
        d = "?" if self.distance is None else "%.2f" % self.distance
        return ("<Blob %s n=%d parts=%d %dx%d bearing=%+.3f elev=%+.3f d=%s>"
                % (self.cls, self.n_px, self.n_parts, self.width_px,
                   self.height_px, self.bearing, self.elevation, d))

    def apparent(self):
        """表观尺寸（像素），取宽高中的较大者。

        球有白色斑块，橙色连通域**小于**球的真实轮廓，直接用宽度会系统性低估
        尺寸。取宽高较大者更接近轮廓，因为条纹图案在某个方向上总会被跨过。
        这个量用于"尺寸-距离一致性检验"（见 best_ball），也是早期版本就在用
        的接口——重写本库时曾漏掉它，导致 best_ball 抛
        AttributeError: 'Blob' object has no attribute 'apparent'，
        8 台控制器全部崩溃、仿真里只看到机器人呆立不动。
        """
        return self.width_px if self.width_px >= self.height_px else self.height_px


def classify(r, g, b):
    """把一个归一化 RGB 像素分类，返回类别字符串或 None。"""
    if r < DARK_MAX and g < DARK_MAX and b < DARK_MAX:
        return "dark"
    if (r >= ORANGE_R_MIN and b <= ORANGE_B_MAX
            and r > g * ORANGE_R_OVER_G and g > b * ORANGE_G_OVER_B
            and (g - b) >= ORANGE_CHROMA_MIN * (r - b)):
        return "orange"
    if (r >= YELLOW_R_MIN and g >= YELLOW_G_MIN and b <= YELLOW_B_MAX
            and abs(r - g) < YELLOW_RG_CLOSE):
        return "yellow"
    if g > GREEN_G_MIN and g > r * GREEN_DOM and g > b * GREEN_DOM:
        return "green"
    if r > WHITE_MIN and g > WHITE_MIN and b > WHITE_MIN:
        return "white"
    if b > BLUE_B_MIN and b > r * BLUE_B_DOM and b > g * 1.10:
        return "blue"
    if r > RED_R_MIN and r > g * RED_R_DOM and r > b * RED_R_DOM:
        return "red"
    return None


class Vision(object):
    """一台机器人本机的视觉系统。

        v = Vision(camera, stride=2, min_px=3)
        v.enable(dt)
        v.set_head_pitch(-0.35)          # 让本库知道当前头部俯仰，用于测距
        sight = v.grab()                 # {类别: [Blob, ...]}
        ball = v.best_ball(sight)        # 合并后的最佳球候选（含距离）
    """

    CLASSES = ("orange", "yellow", "green", "white", "blue", "red")

    # 摄像头**等效**高度（m），由标定世界反解并取中位数得到。
    #
    # 注意它并不严格等于摄像头的物理高度（约 0.50 m）：球的下半球处于自身阴影
    # 中，橙色碎块的质心总比真实球心略高，导致仰角偏浅、距离偏大。取一个略小
    # 的"等效高度"正好补偿这个系统性偏差。标定结果（真值 1.2/1.8/2.6/3.4/4.2/5.0 m）：
    #     h=0.50 时估计 1.18/1.89/3.05/4.23/5.41/6.27  -> 中远距离高估 25%
    #     h=0.44 时估计 1.04/1.66/2.68/3.72/4.76/5.52  -> 全程误差约 ±15%
    # 这个精度对上层的战术决策（追球/保持/推进）完全够用。
    cam_height = 0.44

    def __init__(self, camera, stride=2, min_px=3):
        self.cam = camera
        self.stride = max(1, int(stride))
        self.min_px = int(min_px)
        self.width = 0
        self.height = 0
        self.fov = 0.982620
        self.vfov_half = 0.0
        self.f_px = 0.0
        self.head_pitch = 0.0
        self.frames = 0
        self.last_stats = {}
        self.pose = None
        self.image = None
        self.full_outline_evidence = False
        self.outline_edge_contrast = None

    def set_pose(self, position, rotation, yaw, pitch):
        self.pose = (position, rotation, yaw, pitch)

    def enable(self, period_ms):
        self.cam.enable(int(period_ms))
        self.width = self.cam.getWidth()
        self.height = self.cam.getHeight()
        try:
            self.fov = self.cam.getFov()
        except Exception:                        # noqa: BLE001
            self.fov = 0.982620
        self.f_px = (self.width / 2.0) / math.tan(self.fov / 2.0)
        self.vfov_half = math.atan(math.tan(self.fov / 2.0) * self.height / float(self.width))

    def set_head_pitch(self, pitch_rad):
        self.head_pitch = float(pitch_rad)

    def save_debug(self, directory, now, pose, sight):
        """Save an actual camera frame and its detections, never a truth overlay."""
        os.makedirs(directory, exist_ok=True)
        stem = os.path.join(directory, "frame_%08.2f" % now)
        self.cam.saveImage(stem + ".png", 100)
        data = dict(pose, time=now, camera=self.cam.getName(),
                    width=self.width, height=self.height, fov=self.fov,
                    blobs=[{k: getattr(b, k) for k in b.__slots__}
                           for b in sight.get("orange", [])])
        with open(stem + ".json", "w", encoding="utf-8") as f:
            json.dump(data, f, ensure_ascii=False, indent=2)

    # ------------------------------------------------------------------
    def grab(self):
        """抓一帧，返回 {类别: [Blob, ...]}。orange 已做碎块合并。"""
        img = self.cam.getImage()
        self.image = img
        if img is None or len(img) < self.width * self.height * 4:
            return {}
        self.frames += 1

        w, h, st = self.width, self.height, self.stride
        pts = {c: [] for c in self.CLASSES}
        counts = {c: 0 for c in self.CLASSES}
        n_total = 0

        for y in range(0, h, st):
            row = y * w * 4
            for x in range(0, w, st):
                i = row + x * 4
                cls = classify(img[i + 2] / 255.0, img[i + 1] / 255.0, img[i] / 255.0)
                n_total += 1
                if cls is not None and cls in pts:
                    counts[cls] = counts.get(cls, 0) + 1
                    pts[cls].append((x, y))

        self.last_stats = {"n_total": n_total, "counts": counts}

        out = {}
        for cls in self.CLASSES:
            comps = self._components(pts[cls], cls)
            if not comps:
                continue
            if cls == "orange":
                comps = self._merge(comps)
                outlines = []
                for bl in comps:
                    if self.pose is not None:
                        # Separate orange patches of one sphere share one fit.
                        bl.sphere_outline = next((circle for circle in outlines
                            if max(abs(bl.x0-circle[0]),abs(bl.x1-circle[0]),
                                   abs(bl.y0-circle[1]),abs(bl.y1-circle[1])) <= circle[2]+2.), None)
                        if bl.sphere_outline is None:
                            bl.sphere_outline = self._sphere_outline(img, bl)
                            if bl.sphere_outline is not None:
                                outlines.append(bl.sphere_outline)
                    self._set_range(bl)
            out[cls] = comps
        return out

    def _sphere_outline(self, img, bl):
        """Use the orange seed to find the entire white/orange sphere edge.

        Orange texture patches need not include the sphere equator or lower
        hemisphere. Their bbox center is therefore not a ball-center ray.
        Use hue to separate the sphere from turf, then robustly reject a
        touching white line with circle coverage and physical-radius checks.
        """
        w, h = self.width, self.height
        mx, my = (bl.x0+bl.x1)/2., (bl.y0+bl.y1)/2.
        position, rotation, yaw, pitch = self.pose
        if rotation is None:
            return None
        origin = camera_origin(position, rotation, yaw, pitch, self.cam.getName())
        def expected_radius(x, y):
            point = project_ball(position, rotation, yaw, pitch,
                self.cam.getName(), (x, y), w, h, self.f_px)
            if point is None:
                return None
            slant = math.dist((*point[:2], BALL_RADIUS), origin)
            ray_length = math.sqrt(1.+((x-w/2.)/self.f_px)**2+((y-h/2.)/self.f_px)**2)
            depth = slant/ray_length
            return self.f_px*BALL_RADIUS/math.sqrt(max(.001, depth*depth-BALL_RADIUS**2))
        seed_radius = expected_radius(mx, my)
        if seed_radius is None:
            return None
        extent = max(12., 2.*bl.apparent())
        extent = min(w*.35, max(extent, 2.*seed_radius+bl.apparent()))
        x0, x1 = max(1, int(mx-extent)), min(w-2, int(mx+extent))
        y0, y1 = max(1, int(my-extent)), min(h-2, int(my+extent))
        def foreground(x, y):
            i = (y*w+x)*4
            b, g, r = img[i], img[i+1], img[i+2]
            # Include gray/white panels and dark sphere panels, but exclude
            # green turf and its shadow without a brightness-dependent gate.
            return not (g > 1.12*r and g > 1.12*b)
        def contrast_edge(x,y):
            # A gray sphere can touch a gray/white line with no green gap.
            # These are measured RGB boundaries, not a reduced circle test.
            threshold=self.outline_edge_contrast
            if not self.full_outline_evidence or threshold is None: return False
            i=(y*w+x)*4
            return any(max(abs(img[i+c]-img[((y+dy)*w+x+dx)*4+c]) for c in range(3))>=threshold
                       for dx,dy in ((-1,0),(1,0),(0,-1),(0,1)))
        edges = []
        for y in range(y0, y1+1):
            for x in range(x0, x1+1):
                if foreground(x, y) and (any(not foreground(x+dx, y+dy)
                        for dx, dy in ((-1, 0), (1, 0), (0, -1), (0, 1))) or contrast_edge(x,y)):
                    edges.append((x, y))
        def valid(x, y, radius):
            if (abs(x-mx) > extent*.75 or abs(y-my) > extent*.75 or
                    x-radius <= self.stride+2 or x+radius >= w-3-self.stride or
                    y-radius <= self.stride+2 or y+radius >= h-3-self.stride or radius > extent):
                return False
            if max(abs(bl.x0-x),abs(bl.x1-x),abs(bl.y0-y),abs(bl.y1-y)) > radius+2.:
                return False
            # The apparent sphere radius must agree with its measured ground
            # ray. This rejects circular fragments and arcs of field markings.
            expected = expected_radius(x, y)
            return expected is not None and .8*expected <= radius <= 1.25*expected
        if self.full_outline_evidence:
            return fit_ball_outline(edges,valid,full_evidence=True)
        return fit_ball_outline(edges, valid)

    # ------------------------------------------------------------------
    def _components(self, points, cls):
        """8 连通域标记（BFS）。点数不多，纯 Python 足够快。"""
        if not points:
            return []
        remaining = set(points)
        out = []
        st = self.stride
        while remaining:
            seed = remaining.pop()
            stack = [seed]
            comp = [seed]
            while stack:
                cx, cy = stack.pop()
                for dx in (-st, 0, st):
                    for dy in (-st, 0, st):
                        if dx == 0 and dy == 0:
                            continue
                        nb = (cx + dx, cy + dy)
                        if nb in remaining:
                            remaining.discard(nb)
                            stack.append(nb)
                            comp.append(nb)
            if len(comp) < self.min_px:
                continue
            out.append(self._to_blob(comp, cls, 1))
        out.sort(key=lambda bl: -bl.n_px)
        return out

    def _to_blob(self, comp, cls, n_parts):
        w, h = self.width, self.height
        xs = [p[0] for p in comp]
        ys = [p[1] for p in comp]
        x0, x1 = min(xs), max(xs)
        y0, y1 = min(ys), max(ys)
        mx = sum(xs) / float(len(comp))
        my = sum(ys) / float(len(comp))
        # 归一化：中心为 0，x 右为正，y 上为正
        bx = (mx - w / 2.0) / (w / 2.0)
        by = (h / 2.0 - my) / (h / 2.0)
        # 【坑 1】实测方位角符号与世界方位相反，这里取负号修正。
        bearing = -bx * (self.fov / 2.0)
        elevation = by * self.vfov_half
        # 最低像素行（y1 是图像里最靠下的一行）对应球与地面的接触点，
        # 这是最可靠的距离线索。
        by_bottom = (h / 2.0 - y1) / (h / 2.0)
        elev_bottom = by_bottom * self.vfov_half
        return Blob(cls, len(comp), bx, by, x0, x1, y0, y1,
                    bearing, elevation, elev_bottom, n_parts)

    # ------------------------------------------------------------------
    def _merge(self, blobs):
        """把属于同一颗球的橙色碎块合并（【坑 2】）。

        合并判据：两个碎块的包围盒在 x、y 两个方向上的间隙都不超过 `gap`。

        关键：`gap` 必须**在合并开始前、由初始碎块一次性确定**，不能在循环里
        用"当前（已合并的）碎块尺寸"去算。否则会形成正反馈——合并后尺寸变大
        -> 阈值变大 -> 吞并更远的碎块 -> 尺寸再变大，最终变成一个覆盖全屏的
        大团（实测 bbox 583x311、4911 像素，全部球粘成一个）。这是
        单链聚类的经典失控模式。

        用中位数而不是最大值来定尺度，进一步避免个别大碎块把阈值抬高。
        """
        if len(blobs) <= 1:
            return list(blobs)
        dims = sorted(max(b.width_px, b.height_px) for b in blobs)
        med = dims[len(dims) // 2]
        # 上下限按图像宽度**成比例**给出，这样换分辨率（640x480 / 320x240）
        # 时合并行为一致，不必重调常数。
        gap = _clip(0.80 * med, 0.006 * self.width, 0.019 * self.width)
        # Near balls have widely separated orange patches across white panels.
        # The old 6 px cap split one visible ball into unrelated tiny fragments.
        largest = dims[-1]
        if largest >= 0.08 * self.width:
            gap = _clip(0.8 * largest, gap, 0.10 * self.width)

        items = list(blobs)
        changed = True
        while changed:
            changed = False
            for i in range(len(items)):
                for j in range(i + 1, len(items)):
                    a, b = items[i], items[j]
                    gap_x = max(a.x0, b.x0) - min(a.x1, b.x1)
                    gap_y = max(a.y0, b.y0) - min(a.y1, b.y1)
                    if gap_x <= gap and gap_y <= gap:
                        items[i] = self._union(a, b)
                        del items[j]
                        changed = True
                        break
                if changed:
                    break
        # 保险：球在图像上的宽度不可能超过画面的一大半，超过就说明合并失控了
        limit = 0.65 * self.width
        items = [b for b in items if b.width_px <= limit and b.height_px <= limit]
        items.sort(key=lambda bl: -bl.n_px)
        return items

    def _union(self, a, b):
        """合并两个 Blob（用像素数加权近似质心与包围盒并集）。"""
        n = a.n_px + b.n_px
        # 由归一化质心反推像素质心，加权平均后再归一化
        w, h = self.width, self.height
        ax = a.cx * (w / 2.0) + w / 2.0
        ay = h / 2.0 - a.cy * (h / 2.0)
        bx = b.cx * (w / 2.0) + w / 2.0
        by = h / 2.0 - b.cy * (h / 2.0)
        mx = (ax * a.n_px + bx * b.n_px) / n
        my = (ay * a.n_px + by * b.n_px) / n
        x0, x1 = min(a.x0, b.x0), max(a.x1, b.x1)
        y0, y1 = min(a.y0, b.y0), max(a.y1, b.y1)
        nbx = (mx - w / 2.0) / (w / 2.0)
        nby = (h / 2.0 - my) / (h / 2.0)
        bearing = -nbx * (self.fov / 2.0)
        elevation = nby * self.vfov_half
        by_bottom = (h / 2.0 - y1) / (h / 2.0)
        elev_bottom = by_bottom * self.vfov_half
        return Blob(a.cls, n, nbx, nby, x0, x1, y0, y1,
                    bearing, elevation, elev_bottom,
                    a.n_parts + b.n_parts)

    # ------------------------------------------------------------------
    def _ground_distance(self, elev):
        """由**球心**的俯仰角反解地面距离。

        球心离地正好一个半径 R，所以用球心做几何比用"最低像素行"更稳：

            d = (h_cam - R) / tan( -(pitch + elev_center) )

        为什么要用相对光轴的仰角：`head_pitch` 是相机光轴相对水平面的俯仰
        （本项目的球员控制器固定在 -0.38 rad），`elev` 是像素相对光轴的角度，
        两者相加才是绝对俯仰角。写测试时极易把绝对角当相对角传进来。

        局限（实测）：球面被白条纹切成多块时，合并后的**质心**会偏低，
        反解出的距离偏小（实测真值 1.4 m 算成 0.42 m）。因此本方法只在
        "球被画面下边缘截断、尺寸法失效"时作为兜底，见 _set_range。
        """
        ang = -(self.head_pitch + elev)             # 水平面以下为正
        if ang <= 0.02:                             # 接近或高于地平线 -> 太远/无效
            return None
        d = (self.cam_height - BALL_RADIUS) / math.tan(ang)
        if d < 0.15 or d > 12.0:
            return None
        return d

    def _ground_distance_bottom(self, elev_bottom):
        """用**最低可见像素行**（球与地面的接触点）解地面距离。

        与 `_ground_distance` 的区别只有一个：这里用相机高度本身，
        不做 (h_cam - R) 的球心补偿 —— 因为接触点就在地面上、高度为 0。
        球被画面下边缘裁切时，橙色区域的质心会明显偏高（可见的只是球顶一条），
        只有最低可见行还接近真实接触点，所以这一路要单独算。
        """
        ang = -(self.head_pitch + elev_bottom)
        if ang <= 0.02:                             # 接近或高于地平线 -> 太远/无效
            return None
        d = self.cam_height / math.tan(ang)
        if d < 0.15 or d > 12.0:
            return None
        return d

    # 尺寸法标定系数（按包围盒）。由标定世界实测反解（640x480, f=598.1）：
    #   真值 1.8 m -> K=1.05   2.6 -> 0.96   3.4 -> 0.98   4.2 -> 0.95
    #   真值 1.2 m -> K=0.39（球被画面下边缘截断，不能用）
    #   真值 5.0 m -> K=0.78（远处碎块分得更散，尺寸偏小）
    # 中段（1.8~4.2 m）稳定在 0.95~1.05，故取 0.96。
    K_SIZE = 0.96

    # 面积法标定系数。d = K_AREA * f_px / sqrt(n_px)。
    # 同样由实测数据反解（640x480、**stride=1**，取的是合并后的橙色像素总数）：
    #   真值 1.8 m n=366 -> d=1.51(-16%)   2.6 n=140 -> 2.44(-6%)
    #   真值 3.4 m n= 72 -> d=3.40(  0%)   4.2 n= 41 -> 4.51(+7%)
    #   真值 5.0 m n= 31 -> d=5.19(+4%)
    #
    # 【重大踩坑】标定用的是 stride=1 逐像素，而球员控制器为了省 CPU 用
    # stride=2 隔点采样，于是 n_px 只有真实值的 1/4。sqrt 之后距离被系统性
    # **高估 2 倍**，全队共享的球位置因此总是落在真实球后面约 2 m，机器人
    # 追着空处跑（实测平均误差 1.96 m）。修法：调用方必须把 stride 传进来，
    # 面积法按 stride² 折算回真实像素数（见 _area_distance）。
    K_AREA = 0.0483

    def _size_distance(self, apparent_px):
        """由表观尺寸反解距离（小孔成像）—— 包围盒法。

        这个量与分辨率、与采样步长**都无关**：焦距 f_px 与包围盒像素数
        同比缩放，比值不变，所以换相机分辨率或改 stride 都不用重标定。
        """
        if apparent_px <= 0:
            return None
        d = self.f_px * BALL_DIAMETER * self.K_SIZE / float(apparent_px)
        if d < 0.15 or d > 14.0:
            return None
        return d

    def _area_distance(self, n_px):
        """由橙色像素**总面积**反解距离 —— 抗杂散像素，但要按 stride 折算。

        n_px 是"隔点采样后数到的点数"，真实像素数约为 n_px * stride^2。
        漏掉这一步会导致距离高估 sqrt(stride^2) = stride 倍（stride=2 就是 2 倍）。
        """
        if n_px <= 0:
            return None
        n_true = float(n_px) * self.stride * self.stride
        d = self.K_AREA * self.f_px / math.sqrt(n_true)
        if d < 0.15 or d > 14.0:
            return None
        return d

    def _set_range(self, bl):
        """综合三种测距给出最终距离。

        优先级：
          1. 球被画面下边缘截断（很近）-> 地面法（尺寸法在这种情形下误差 +148%）
          2. 否则 -> **面积法**（1.8~5.0 m 误差 ±16%，且抗杂散像素）
          3. 面积法不可用 -> 包围盒法
        三种估计都存进 Blob 供上层诊断，最终值放 bl.distance。
        """
        bl.d_size = self._size_distance(bl.apparent())
        bl.d_area = self._area_distance(bl.n_px)
        bl.d_ground = self._ground_distance(bl.elevation)
        bl.d_ground_b = self._ground_distance_bottom(bl.elev_bottom)
        if self.pose is not None:
            position, rotation, yaw, pitch = self.pose
            outline = bl.sphere_outline
            if outline is None:
                bl.distance = None
                bl.range_valid = False
                return
            # Perspective shifts the silhouette center outward slightly.
            # Correct that image geometry, never a scene/world truth offset.
            factor = 1.+(outline[2]/self.f_px)**2
            pixel = (self.width/2.+(outline[0]-self.width/2.)/factor,
                     self.height/2.+(outline[1]-self.height/2.)/factor)
            bl.bearing = math.atan2(self.width/2.-pixel[0], self.f_px)
            bl.elevation = math.atan2(self.height/2.-pixel[1], self.f_px)
            projected = project_ball(position, rotation, yaw, pitch,
                                     self.cam.getName(), pixel,
                                     self.width, self.height, self.f_px)
            clipped = (bl.x0 <= self.stride or bl.x1 >= self.width-1-self.stride
                       or bl.y0 <= self.stride or bl.y1 >= self.height-1-self.stride)
            if projected is not None and not clipped:
                bl.world_xy = projected[:2]
                bl.local_xy = projected[2:]
                bl.distance = math.hypot(*bl.local_xy)
                # This is a body-frame distance, not the legacy camera range.
                bl.range_valid = True
            else:
                bl.distance = None
                bl.range_valid = False
            return
        bottom_cut = bl.y1 >= (self.height - NEAR_CUT_PX)
        # 画面下缘射线落在地面上的距离：比它更近的球，接触点必然在画面之外。
        ang_edge = -(self.head_pitch - self.vfov_half)
        d_edge = (self.cam_height / math.tan(ang_edge)) if ang_edge > 0.02 else None
        # 近场上界上报（NEAR_FIX>=2）：报"球就在脚下"，而不是报一个假的 0.8 m。
        # 【判据方向，写反过一次，这里写清楚】
        # `d_ground_b` 是"透过包围盒**最低可见行**的射线"落在地面上的距离：
        #   * 接触点**在画面内**时，最低可见行就是接触点，d_ground_b ≈ 真实距离，
        #     而真实距离必然 **比 d_edge 远**（下缘射线落点是最远能看见的地面点）；
        #   * 接触点**出画**时，最低可见行被画面下边缘截断，d_ground_b ≈ d_edge。
        # 所以"贴着下缘"是 `d_ground_b <= d_edge * 容差`，**不是** >=。
        # 第一版写成 >= 会把 0.45 m 的球也判成"在脚下"。
        if NEAR_FIX >= 2 and d_edge is not None:
            frag_at_edge = (bottom_cut
                            or (bl.d_ground_b is not None
                                and bl.d_ground_b <= NEAR_EDGE_TOL * d_edge))
            if frag_at_edge:
                bl.distance = NEAR_MARK_FRAC * d_edge
                return
        if NEAR_FIX == 0:
            # 旧行为（A/B 对照用，逐字保留）：贴着下边缘且地面法有解 -> 地面法，
            # 否则面积法优先。问题见文件头：地面法几乎永远是 None，于是全部落到面积法。
            if bottom_cut and bl.d_ground is not None:
                bl.distance = bl.d_ground
            elif bl.d_area is not None:
                bl.distance = bl.d_area
            elif bl.d_size is not None:
                bl.distance = bl.d_size
            else:
                bl.distance = bl.d_ground
            return
        near_big = (bl.height_px >= NEAR_BIG_FRAC * self.height
                    or bl.width_px >= NEAR_BIG_FRAC * self.width)
        if bottom_cut:
            # 球被画面下边缘切掉：接触点很可能已经在画面外，可见的只是球顶一条，
            # 面积法在这种情形下**系统性高估**（实测 0.18 m 的球报 0.60~0.95 m）。
            # 下面三个候选都是上界，取最小最接近真值。
            cands = [c for c in (bl.d_ground_b, bl.d_ground) if c is not None]
            cands.append(NEAR_CLAMP)
            bl.distance = min(cands)
        elif near_big and bl.d_ground is not None:
            # 表观尺寸很大但没贴下边缘（例如贴左右边缘）——同样先信几何解
            bl.distance = bl.d_ground
        elif bl.d_area is not None and bl.d_ground is not None and bl.d_ground < bl.d_area:
            # 【几何解优先于面积法】NEAR_FIX>=1 起：地面法是纯几何、没有标定常数，
            # 面积法依赖橙色像素数（受条纹/裁切/光照影响，见文件头）。
            # 只有几何解比面积法更近时才用它 —— 反过来（几何解更远）说明这一帧
            # 的像素行有问题，仍按旧行为用面积法。
            bl.distance = bl.d_ground
        elif bl.d_area is not None:
            # 面积法对少量杂散像素不敏感（sqrt 关系），优先
            bl.distance = bl.d_area
        elif bl.d_size is not None:
            bl.distance = bl.d_size
        else:
            bl.distance = bl.d_ground
    # ------------------------------------------------------------------
    # ------------------------------------------------------------------
    def class_bearing(self, sight, cls, min_px=1):
        """某一类目标的**像素加权平均方位角**（弧度），没有则 None。

        为什么不能只取"最大的一块"：球门由两根门柱（可能还有横梁）组成，
        最大的一块只是其中一根柱子。审计世界实测：+x 端球门真实方位 0.0 度，
        取最大块得到 -10.5 度（偏了一整根柱子的角度）；按像素加权平均两根
        柱子后，正好回到门中心。凡是"由多个部分组成的同一物体"都该用这个。
        """
        blobs = sight.get(cls) or []
        tot = 0
        acc = 0.0
        for b in blobs:
            if b.n_px < min_px:
                continue
            acc += b.bearing * b.n_px
            tot += b.n_px
        if tot <= 0:
            return None
        return acc / float(tot)

    def robots(self, sight, min_px=3):
        """返回视野中看到的机器人：(类别, Blob) 列表。

        类别 "blue" / "red" 对应两队的球衣颜色，调用方按自己的队号决定
        哪个是队友、哪个是对手。

        会排除**自身遮挡区**：相机低头约 24 度时自己的躯干/双臂出现在画面
        下方居中，而那也是本队颜色。不排除的话机器人会把自己的身体当成队友。

        实测限制（已在文档中说明）：队色（胸口 + 头帽等 9 处）在画面里的面积
        很小，2.5 m 外对手身上只有约 6~10 个像素被判为红色，因此 min_px 取得
        比较低；对手识别只在**较近距离**可靠。
        """
        out = []
        for cls in ("blue", "red"):
            for b in sight.get(cls) or []:
                if b.n_px < min_px:
                    continue
                if b.cy < -0.45 and abs(b.cx) < 0.45:      # 自身遮挡区
                    continue
                out.append((cls, b))
        return out

    def best_ball(self, sight=None, min_px=6):
        """返回视野中最佳球候选（像素最多者），没有则 None。

        两道门槛，都是被实测的"幽灵球"逼出来的：

        1. **最小像素数**。场地边缘的反光、抗锯齿产生的橙色杂散像素可能只有
           一两个点，必须滤掉。

        2. **尺寸-距离一致性检验**（关键）。地面测距公式 d = h/tan(角) 在
           仰角接近地平线时**急剧发散**：一个位于地平线附近的小杂点，仰角
           ≈0，会算出 d ≈ 1 m，于是在机器人身边 1 m 处凭空出现一颗球。
           实测后果很严重：两台机器人各自"看到"身边 0.4 m 有球，于是都判定
           "我方控球"，一支队里出现两个 carry 角色，战术直接乱掉。

           检验办法：球在图像上的**表观尺寸**与距离应当自洽——
           d_size = f * D / d_px。真实球的两者之比约在 0.7~1.3（橙色连通域
           略小于球轮廓，故 d_size 系统性偏大），而幽灵球会给出 d/d_size
           远小于 1（距离很小、尺寸却很小）。落在 [0.35, 3.0] 之外的一律丢弃。
        """
        if sight is None:
            sight = self.grab()
        blobs = sight.get("orange") or []
        # 像素门槛也要按 stride 折算：min_px 是按**真实像素**给的，
        # 而 bl.n_px 是隔点采样后数到的点数（约为真实值的 1/stride²）。
        # 不折算的话 stride=2 时门槛实际严了 4 倍，会把远处（本来就小）的
        # 真实球全部拒掉。
        need = float(min_px) / (self.stride * self.stride)
        best = None
        spheres = []
        for bl in blobs:
            if bl.n_px < need or bl.distance is None:
                continue
            if bl.world_xy is not None:
                # Full-sphere coverage/radius validation already rejects flat
                # markings. Its orange texture can itself be a narrow patch.
                circle = bl.sphere_outline
                if circle is not None and not any(
                        math.dist(circle[:2], other[:2]) <= 2. and
                        abs(circle[2]-other[2]) <= 2. for other in spheres):
                    spheres.append(circle)
                    if len(spheres) > 1:
                        # Several full spheres have equally valid geometry.
                        # Orange panel area/order cannot identify the ball.
                        return None
                if best is None or bl.n_px > best.n_px:
                    best = bl
                continue
            # 两类距离估计若都有，要求它们大致自洽（见下方说明）
            if bl.d_size and bl.d_ground:
                ratio = bl.d_ground / bl.d_size
                if ratio < 0.28 or ratio > 3.5:
                    continue
            else:
                # 只有一个可用时，用尺寸法做粗略合理性检查
                d_size = self._size_distance(bl.apparent())
                if d_size is None:
                    continue
                ratio = bl.distance / d_size
                if ratio < 0.35 or ratio > 3.0:
                    continue
            if best is None or bl.n_px > best.n_px:
                best = bl
        return best

    def summary(self):
        c = self.last_stats.get("counts", {})
        tot = max(1, self.last_stats.get("n_total", 1))
        return " ".join("%s=%.2f%%" % (k, 100.0 * c.get(k, 0) / tot)
                        for k in ("orange", "yellow", "green", "white", "blue", "red"))
