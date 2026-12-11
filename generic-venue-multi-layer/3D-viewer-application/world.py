"""scene.json(自由配置・複数フロア対応)からワールド座標系(単位 m, Z上向き)の線分ジオメトリとカメラを構築する。

generic-venue-with-72camera との違い:
  - カメラの(x,y)は壁沿いの自動生成ではなく、コンフィグで明示的に指定されたものをそのまま使う
    (壁から離れた自由な位置も可)。
  - フロアは「1F/2F」の2つ固定ではなく、任意の数・任意の名前の floors リストで定義する
    (各フロアは高さ(height)と、電源配線で使う壁ループ(wiring_perimeter)を持つ)。
"""
import json

import numpy as np

from camera import Camera, intrinsics

# BGR
GRAY, WHITE, RED, GRID = (150, 150, 150), (235, 235, 235), (40, 40, 230), (80, 80, 80)
# フロアごとの平面図マーカー色(BGR)。フロア数がこれより多い場合は循環して使う
FLOOR_PALETTE = [
    (155, 219, 155),  # 緑
    (240, 200, 248),  # ピンク
    (130, 210, 255),  # 水色
    (140, 180, 255),  # オレンジ系
    (210, 210, 120),  # 水色寄りのシアン
]


def floor_color(index):
    return FLOOR_PALETTE[index % len(FLOOR_PALETTE)]


def polyline(pts, closed=False):
    pts = np.asarray(pts, float)
    if closed:
        pts = np.vstack([pts, pts[:1]])
    return np.stack([pts[:-1], pts[1:]], 1)


def rect(x, y, w, d, z=0.0):
    return polyline([(x, y, z), (x + w, y, z), (x + w, y + d, z), (x, y + d, z)], closed=True)


class World:
    def __init__(self, path):
        with open(path, encoding="utf-8") as f:
            s = json.load(f)
        self.scene = s
        g, ta = s["gym"], s["target_area"]
        self.gym = g
        cx, cy = ta["x"] + ta["width"] / 2, ta["y"] + ta["depth"] / 2
        self.target_height = s.get("target_height", 1.5)
        self.target = np.array([cx, cy, self.target_height])  # 狙い点(撮影対象エリア中心, Z=target_height)
        self.red = rect(ta["x"], ta["y"], ta["width"], ta["depth"])  # 撮影対象エリア(床面)

        grid_lines = [polyline([(x, 0, 0), (x, g["depth"], 0)]) for x in np.arange(5, g["width"], 5)]
        grid_lines += [polyline([(0, y, 0), (g["width"], y, 0)]) for y in np.arange(5, g["depth"], 5)]
        grid = np.concatenate(grid_lines) if grid_lines else np.zeros((0, 2, 3))
        self.layers = [("grid", grid, GRID, 1),
                       ("floor", rect(0, 0, g["width"], g["depth"]), GRAY, 2),
                       ("target", self.red, RED, 3)]

        m = s["camera_model"]
        self.img_w, self.img_h = m["image_width"], m["image_height"]
        self.K0 = intrinsics(m["focal_length_mm"], m["sensor_width_mm"], self.img_w, self.img_h)

        # フロア定義: {id: {"height":, "wiring_perimeter": {x,y,width,depth}}}。順序はコンフィグ記載順を保持
        self.floors = {fl["id"]: fl for fl in s["floors"]}
        self.floor_order = [fl["id"] for fl in s["floors"]]

        self.cam_defs = {c["id"]: c for c in s["cameras"]}  # id -> {x,y,floor,focal_mm,f_number}
        self.ids = [c["id"] for c in s["cameras"]]

    def floor_color_of(self, cid):
        floor_id = self.cam_defs[cid]["floor"]
        return floor_color(self.floor_order.index(floor_id))

    def make_camera(self, cid):
        c = self.cam_defs[cid]
        z = self.floors[c["floor"]]["height"]
        return Camera(cid, (c["x"], c["y"], z), self.target, self.K0.copy(), (self.img_w, self.img_h))
