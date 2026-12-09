"""scene.json(汎用72カメラ配置)からワールド座標系(単位 m, Z上向き)の線分ジオメトリとカメラを構築する。"""
import json

import numpy as np

from camera import Camera, intrinsics

# BGR
GRAY, WHITE, RED, GRID = (150, 150, 150), (235, 235, 235), (40, 40, 230), (80, 80, 80)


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
        self.red = rect(ta["x"], ta["y"], ta["width"], ta["depth"])  # 撮影対象エリア(床面)。画角内外/被写界深度の判定に使用

        grid_lines = [polyline([(x, 0, 0), (x, g["depth"], 0)]) for x in np.arange(5, g["width"], 5)]
        grid_lines += [polyline([(0, y, 0), (g["width"], y, 0)]) for y in np.arange(5, g["depth"], 5)]
        grid = np.concatenate(grid_lines) if grid_lines else np.zeros((0, 2, 3))
        # (名前, 線分, 色, 太さ) — 後ろほど手前に描画
        self.layers = [("grid", grid, GRID, 1),
                       ("floor", rect(0, 0, g["width"], g["depth"]), GRAY, 2),
                       ("target", self.red, RED, 3)]

        m = s["camera_model"]
        self.img_w, self.img_h = m["image_width"], m["image_height"]
        self.K0 = intrinsics(m["focal_length_mm"], m["sensor_width_mm"], self.img_w, self.img_h)
        self.camera_height = s["camera_height"]              # {"1F": 1.0, "2F": 5.0}
        self.cam_defs = {c["id"]: c for c in s["cameras"]}   # id -> {x,y,angle_deg,wall,group,focal_mm,f_number}
        self.ids = [c["id"] for c in s["cameras"]]

    def make_camera(self, cid, group=None):
        """指定カメラを、指定グループ(省略時は配置時のgroup)の高さで構築する。

        group を切り替えると、同じ(x,y)のまま高さと光軸(look_at)だけ変わる
        (ビューアの 1F/2F トグル機能で使用)。
        """
        c = self.cam_defs[cid]
        group = group or c["group"]
        z = self.camera_height[group]
        return Camera(cid, (c["x"], c["y"], z), self.target, self.K0.copy(), (self.img_w, self.img_h))
